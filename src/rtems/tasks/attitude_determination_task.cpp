/*
 * attitude_determination_task.cpp
 *
 * Copyright (C) 2026, SpaceLab.
 * Copyright (C) 2026, Felipe Juliano.
 *
 * This file is part of AOCS.
 *
 * AOCS is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * AOCS is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with AOCS. If not, see <http://www.gnu.org/licenses/>.
 *
 */

#include "attitude_determination_task.h"

#include <cmath>
#include <cstring>

#include "watchdogtask.h"
#include <attitude_determination/attitude_math.h>
#include <attitude_determination/mekf.h>
#include "../../drivers/a3g4250d/a3g4250d.h"
#include "../../drivers/hmc100x/hmc100x_mag.h"

namespace {

constexpr float DEG_TO_RAD = 0.017453292519943295f;
constexpr float RAD_TO_DEG = 57.29577951308232f;
constexpr float NOMINAL_DT_S = 0.1f;
constexpr float MIN_DT_S = 0.01f;
constexpr float MAX_DT_S = 0.50f;
constexpr uint32_t MAX_COAST_STEPS_WITHOUT_VEC = 300U; /* 30 s gyro-only hold before losing lock */

constexpr float CSS_NORMALS[CSS_CHANNEL_COUNT][3] = {
    { ADCS_CSS_NORMAL_0_X, ADCS_CSS_NORMAL_0_Y, ADCS_CSS_NORMAL_0_Z },
    { ADCS_CSS_NORMAL_1_X, ADCS_CSS_NORMAL_1_Y, ADCS_CSS_NORMAL_1_Z }
};

adcs_mekf_t mekf_state = {};
bool mekf_initialized = false;
uint32_t steps_since_vec_update = 0U;

volatile rtems_id adet_task_id = RTEMS_ID_NONE;

attitude_estimate_t latest_estimate = {
    ADCS_ATT_STATUS_NO_ORBIT,
    0U,
    false,
    { 1.0f, 0.0f, 0.0f, 0.0f },
    { 0.0f, 0.0f, 0.0f },
    { 0.0f, 0.0f, 0.0f },
    180.0f,
    0U,
    0U
};

void ensure_initialized()
{
    if (!mekf_initialized) {
        adcs_mekf_init(&mekf_state);
        steps_since_vec_update = 0U;
        mekf_initialized = true;
    }
}

void publish_estimate(const attitude_estimate_t &est)
{
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    latest_estimate = est;
    rtems_interrupt_enable(level);
}

bool css_channel_cosine(float volts, float *cos_out)
{
    if (!cos_out || !std::isfinite(volts) ||
        ADCS_CSS_VMAX_VOLTS <= ADCS_CSS_DARK_VOLTS) {
        return false;
    }
    if (volts < ADCS_CSS_DARK_VOLTS || volts > ADCS_CSS_VMAX_VOLTS * 1.05f) {
        return false;
    }
    float c = volts / ADCS_CSS_VMAX_VOLTS;
    if (c > 1.0f) {
        c = 1.0f;
    }
    *cos_out = c;
    return true;
}

} // namespace

extern "C" void attitude_determination_set_task_id(rtems_id task_id)
{
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    adet_task_id = task_id;
    rtems_interrupt_enable(level);
}

extern "C" void attitude_determination_notify_sensors(void)
{
    const rtems_id tid = adet_task_id;
    if (tid != RTEMS_ID_NONE) {
        (void) rtems_event_send(tid, ADET_EVENT_NEW_SENSORS);
    }
}

extern "C" void attitude_determination_reset(void)
{
    adcs_mekf_init(&mekf_state);
    mekf_initialized = true;
    steps_since_vec_update = 0U;

    attitude_estimate_t est = {};
    est.status = ADCS_ATT_STATUS_NO_ORBIT;
    est.flags = 0U;
    est.converged = false;
    adcs_quat_identity(est.q_b2i);
    est.att_sigma_deg = adcs_mekf_attitude_sigma_deg(&mekf_state);
    est.last_update_tick = static_cast<uint32_t>(rtems_clock_get_ticks_since_boot());
    publish_estimate(est);
}

extern "C" bool attitude_determination_step_once(
    float dt_s,
    bool gyro_valid,
    const float gyro_dps[3],
    bool mag_valid,
    const float mag_tesla[3],
    bool css_valid,
    const css_sample_t *css_sample,
    const orbit_reference_t *orbit_ref)
{
    ensure_initialized();

    if (!std::isfinite(dt_s) || dt_s < MIN_DT_S) {
        dt_s = NOMINAL_DT_S;
    } else if (dt_s > MAX_DT_S) {
        dt_s = MAX_DT_S;
    }

    uint8_t flags = 0U;
    float omega_corr_rad_s[3] = {0.0f, 0.0f, 0.0f};
    const bool gyro_ok = gyro_valid && adcs_vec3_is_finite(gyro_dps);

    if (gyro_ok) {
        flags |= ADCS_ATT_FLAG_GYRO_VALID;
        const float omega_meas_rad_s[3] = {
            gyro_dps[0] * DEG_TO_RAD,
            gyro_dps[1] * DEG_TO_RAD,
            gyro_dps[2] * DEG_TO_RAD
        };
        (void) adcs_mekf_predict(&mekf_state, omega_meas_rad_s, dt_s, omega_corr_rad_s);
    }

    const bool orbit_ok = (orbit_ref != nullptr) && orbit_ref->valid;
    if (orbit_ok && orbit_ref->eclipsed) {
        flags |= ADCS_ATT_FLAG_ECLIPSED;
    }

    bool mag_used = false;
    bool sun_used = false;
    bool triad_used = false;

    if (orbit_ok) {
        bool mag_sane = false;
        float b_body_unit[3] = {0.0f, 0.0f, 0.0f};
        float b_eci_unit[3] = {0.0f, 0.0f, 0.0f};
        if (mag_valid && adcs_vec3_is_finite(mag_tesla)) {
            const float b_norm = adcs_vec3_norm(mag_tesla);
            if (b_norm >= ADET_MAG_MIN_NORM_TESLA &&
                b_norm <= ADET_MAG_MAX_NORM_TESLA &&
                adcs_vec3_normalize(mag_tesla, b_body_unit) &&
                adcs_vec3_normalize(orbit_ref->b_eci_tesla, b_eci_unit)) {
                mag_sane = true;
            }
        }

        const bool css_sunlight_ready =
            !orbit_ref->eclipsed &&
            css_valid &&
            (css_sample != nullptr) &&
            (css_sample->status == CSS_STATUS_VALID);

        float cos_ch[CSS_CHANNEL_COUNT] = {0.0f, 0.0f};
        bool ch_illum[CSS_CHANNEL_COUNT] = {false, false};
        if (css_sunlight_ready) {
            for (uint8_t ch = 0U; ch < CSS_CHANNEL_COUNT; ++ch) {
                ch_illum[ch] = css_channel_cosine(css_sample->volts[ch], &cos_ch[ch]);
            }
        }

        /*
         * Cold-start TRIAD initialization when uninitialized and both
         * Magnetometer + dual-channel illuminated CSS are available.
         */
        if (!mekf_state.triad_initialized &&
            mag_sane && ch_illum[0] && ch_illum[1]) {
            float s_body[3] = {0.0f, 0.0f, 0.0f};
            float q_triad[4] = {1.0f, 0.0f, 0.0f, 0.0f};
            if (adcs_css_reconstruct_sun_body_2ch(
                    cos_ch[0],
                    cos_ch[1],
                    CSS_NORMALS[0],
                    CSS_NORMALS[1],
                    b_body_unit,
                    b_eci_unit,
                    orbit_ref->sun_eci_unit,
                    s_body) &&
                adcs_triad_estimate(
                    b_body_unit,
                    b_eci_unit,
                    s_body,
                    orbit_ref->sun_eci_unit,
                    q_triad) &&
                adcs_mekf_set_coarse_attitude(&mekf_state, q_triad)) {
                triad_used = true;
                mag_used = true;
                sun_used = true;
            }
        }

        /* 1. Magnetometer 3-axis vector measurement update against IGRF-14. */
        if (mag_sane) {
            if (adcs_mekf_update_vector(
                    &mekf_state,
                    b_body_unit,
                    b_eci_unit,
                    MEKF_MAG_DIR_SIGMA)) {
                mag_used = true;
            }
        }

        /* 2. Individual CSS photodiode scalar cosine updates when illuminated. */
        if (css_sunlight_ready) {
            for (uint8_t ch = 0U; ch < CSS_CHANNEL_COUNT; ++ch) {
                if (ch_illum[ch] &&
                    adcs_mekf_update_sun_cosine(
                        &mekf_state,
                        orbit_ref->sun_eci_unit,
                        CSS_NORMALS[ch],
                        cos_ch[ch],
                        MEKF_CSS_COSINE_SIGMA)) {
                    sun_used = true;
                }
            }
        }
    }

    if (triad_used) {
        flags |= ADCS_ATT_FLAG_TRIAD_USED;
    }
    if (mag_used) {
        flags |= ADCS_ATT_FLAG_MAG_USED;
    }
    if (sun_used) {
        flags |= ADCS_ATT_FLAG_SUN_USED;
    }

    if (mag_used || sun_used) {
        steps_since_vec_update = 0U;
    } else if (steps_since_vec_update < UINT32_MAX) {
        ++steps_since_vec_update;
    }

    const float sigma_deg = adcs_mekf_attitude_sigma_deg(&mekf_state);
    const bool filter_locked =
        orbit_ok &&
        gyro_ok &&
        adcs_mekf_is_converged(&mekf_state) &&
        (steps_since_vec_update <= MAX_COAST_STEPS_WITHOUT_VEC);

    uint8_t status = ADCS_ATT_STATUS_NO_ORBIT;
    if (!gyro_ok && !mag_used) {
        status = ADCS_ATT_STATUS_FAULT;
    } else if (!orbit_ok) {
        status = ADCS_ATT_STATUS_NO_ORBIT;
    } else if (filter_locked) {
        flags |= ADCS_ATT_FLAG_CONVERGED;
        status = sun_used
            ? ADCS_ATT_STATUS_CONVERGED_FULL
            : ADCS_ATT_STATUS_CONVERGED_ECLIPSE;
    } else if (mag_used || sun_used || mekf_state.update_count > 0U) {
        status = ADCS_ATT_STATUS_CONVERGING;
    } else {
        status = ADCS_ATT_STATUS_GYRO_ONLY;
    }

    attitude_estimate_t est = {};
    est.status = status;
    est.flags = flags;
    est.converged = filter_locked;
    for (uint8_t i = 0U; i < 4U; ++i) {
        est.q_b2i[i] = mekf_state.q[i];
    }
    for (uint8_t i = 0U; i < 3U; ++i) {
        est.omega_corr_rad_s[i] = omega_corr_rad_s[i];
        est.gyro_bias_dps[i] = mekf_state.gyro_bias_rad_s[i] * RAD_TO_DEG;
    }
    est.att_sigma_deg = sigma_deg;
    est.update_count = mekf_state.update_count;
    est.last_update_tick = static_cast<uint32_t>(rtems_clock_get_ticks_since_boot());

    publish_estimate(est);
    return filter_locked;
}

extern "C" bool attitude_determination_get_estimate(attitude_estimate_t *out)
{
    if (!out) {
        return false;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    *out = latest_estimate;
    rtems_interrupt_enable(level);
    return out->status != ADCS_ATT_STATUS_FAULT;
}

extern "C" bool attitude_determination_is_converged(void)
{
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    const bool converged = latest_estimate.converged;
    rtems_interrupt_enable(level);
    return converged;
}

extern "C" bool attitude_determination_is_healthy(void)
{
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    const uint8_t status = latest_estimate.status;
    rtems_interrupt_enable(level);
    return status != ADCS_ATT_STATUS_FAULT;
}

extern "C" rtems_task attitude_determination_task(rtems_task_argument argument)
{
    (void) argument;

    attitude_determination_reset();

    const rtems_interval tps = rtems_clock_get_ticks_per_second();
    const rtems_interval timeout_ticks = (tps >= 10U) ? (tps / 10U) : 1U;
    uint32_t last_tick = static_cast<uint32_t>(rtems_clock_get_ticks_since_boot());

    while (true) {
        rtems_event_set events_out = 0U;
        (void) rtems_event_receive(
            ADET_EVENT_NEW_SENSORS,
            RTEMS_EVENT_ANY | RTEMS_WAIT,
            timeout_ticks,
            &events_out);

        watchdog_register_heartbeat(WDOG_TASK_ADET);

        const uint32_t now_tick = static_cast<uint32_t>(rtems_clock_get_ticks_since_boot());
        const uint32_t delta_ticks = now_tick - last_tick;
        last_tick = now_tick;

        float dt_s = NOMINAL_DT_S;
        if (tps > 0U && delta_ticks > 0U) {
            dt_s = static_cast<float>(delta_ticks) / static_cast<float>(tps);
        }

        /* Sample CSS at 10 Hz on independent SPI3 bus (zero MTQ interference). */
        (void) css_sample();
        css_sample_t css = {};
        const bool css_ok = css_get_last(&css);

        /* Consume fresh quiet-window Gyro + Magnetometer caches from control_task. */
        float gyro_dps[3] = {0.0f, 0.0f, 0.0f};
        const bool gyro_ok = gyro_a3g4250d_get_last_dps(
            &gyro_dps[0], &gyro_dps[1], &gyro_dps[2]);

        float mag_tesla[3] = {0.0f, 0.0f, 0.0f};
        const bool mag_ok = hmc100x_mag_get_last_tesla(
            &mag_tesla[0], &mag_tesla[1], &mag_tesla[2]);

        orbit_reference_t orbit_ref = {};
        (void) orbit_prediction_get_reference(&orbit_ref);

        (void) attitude_determination_step_once(
            dt_s,
            gyro_ok,
            gyro_dps,
            mag_ok,
            mag_tesla,
            css_ok,
            &css,
            &orbit_ref);
    }
}
