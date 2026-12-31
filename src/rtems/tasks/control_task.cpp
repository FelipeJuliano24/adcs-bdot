/*
 * control_task.cpp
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

#include "control_task.h"

#include <cmath>
#include <cstring>

#include "watchdogtask.h"
#include <attitude_determination/attitude_math.h>
#include "../../drivers/utils/adcs.h"
#include "../../drivers/telemetry/adcs_telemetry.h"
#include "../../drivers/utils/HK_ADCS_STATUS.h"
#include "../../drivers/a3g4250d/a3g4250d.h"
#include "../../drivers/hmc100x/hmc100x_mag.h"
#include "../../drivers/drv8833/drv8833_mtq.h"
#include "../../drivers/reaction_wheels/rw_i2c.h"

/*
 * Quiet window (in RTEMS ticks; 1 tick = 1 ms) with torquers in Coast/Sleep
 * before triggering an HMC100x/ADS1257 magnetometer sample, allowing inductive
 * coil current to decay so self-generated magnetic fields do not corrupt dB/dt
 * or MEKF attitude determination.
 */
#ifndef BDOT_MAG_SETTLE_TICKS
#define BDOT_MAG_SETTLE_TICKS 5U
#endif

/* Provisional Reaction-Wheel rate-damping & magnetic desaturation parameters. */
#ifndef ADCS_RW_RATE_DAMP_GAIN_MNM_PER_DPS
#define ADCS_RW_RATE_DAMP_GAIN_MNM_PER_DPS 0.05f /* 1.0 mN*m at 20 dps */
#endif

#ifndef ADCS_RW_DESAT_GAIN_PER_S
#define ADCS_RW_DESAT_GAIN_PER_S           0.50f /* Provisional k_d (1/s) */
#endif

#ifndef ADCS_RW_DESAT_MIN_BFIELD_TESLA
#define ADCS_RW_DESAT_MIN_BFIELD_TESLA     5.0e-6f /* 5 uT min ||B|| guard */
#endif

/* Provisional 3U CubeSat inertia tensor diagonal (kg*m^2; override via -D). */
#ifndef ADCS_SPACECRAFT_IXX_KGM2
#define ADCS_SPACECRAFT_IXX_KGM2           0.035f
#endif
#ifndef ADCS_SPACECRAFT_IYY_KGM2
#define ADCS_SPACECRAFT_IYY_KGM2           0.035f
#endif
#ifndef ADCS_SPACECRAFT_IZZ_KGM2
#define ADCS_SPACECRAFT_IZZ_KGM2           0.008f
#endif

/* Provisional 3-axis quaternion feedback pointing gains (override via -D or CSP). */
#ifndef ADCS_POINTING_DEFAULT_KP_NM
#define ADCS_POINTING_DEFAULT_KP_NM        0.0065f /* N*m */
#endif
#ifndef ADCS_POINTING_DEFAULT_KD_NMS
#define ADCS_POINTING_DEFAULT_KD_NMS       0.0200f /* N*m*s */
#endif

#ifndef ADCS_POINTING_MAX_KP_NM
#define ADCS_POINTING_MAX_KP_NM            1.0f
#endif
#ifndef ADCS_POINTING_MAX_KD_NMS
#define ADCS_POINTING_MAX_KD_NMS           2.0f
#endif

/* Pointing lock threshold (degrees). */
#ifndef ADCS_POINTING_LOCKED_ERR_DEG
#define ADCS_POINTING_LOCKED_ERR_DEG       5.0f
#endif

/* Provisional body axis aligned toward Sun in ADCS_MODE_POINTING_SUN (+Z face). */
#ifndef ADCS_SUN_BODY_AXIS_X
#define ADCS_SUN_BODY_AXIS_X               0.0f
#define ADCS_SUN_BODY_AXIS_Y               0.0f
#define ADCS_SUN_BODY_AXIS_Z               1.0f
#endif

/*
 * Post-detumbling autonomous transition & tumble recovery FDIR parameters
 * (in 10 Hz cycles: 50 cycles = 5.0 s, 20 cycles = 2.0 s).
 */
#ifndef ADCS_AUTO_TRANSITION_DEFAULT
#define ADCS_AUTO_TRANSITION_DEFAULT       1U
#endif
#ifndef ADCS_POST_DETUMBLE_DEFAULT_MODE
#define ADCS_POST_DETUMBLE_DEFAULT_MODE    ADCS_MODE_POINTING_NADIR
#endif
#ifndef ADCS_DETUMBLE_DWELL_CYCLES
#define ADCS_DETUMBLE_DWELL_CYCLES         50U  /* 5.0 s below ROTATION_THRESHOLD_DPS */
#endif
#ifndef ADCS_TUMBLE_RECOVERY_DPS
#define ADCS_TUMBLE_RECOVERY_DPS           25.0f /* Exceeds RW authority -> return to B-dot */
#endif
#ifndef ADCS_TUMBLE_RECOVERY_CYCLES
#define ADCS_TUMBLE_RECOVERY_CYCLES        20U  /* 2.0 s sustained high rate -> B-dot */
#endif

namespace {

/* The control loop runs at 10 Hz. */
constexpr float BDOT_PERIOD_SECONDS = 0.1f;

/*
 * m = -K * dB/dt
 *
 * With a 50 uT field changing by roughly 50 uT/s, the default gain commands
 * 0.2 A*m^2. Tune this value for the satellite inertia and torquer hardware.
 */
constexpr float BDOT_DEFAULT_GAIN_AM2_S_PER_TESLA = 4000.0f;
constexpr float BDOT_MAX_GAIN_AM2_S_PER_TESLA = 1000000.0f;
constexpr float BDOT_MAX_DIPOLE_AM2 = 0.2f;

/*
 * Honeywell HMC1001/HMC1002 official linear range is +/-6 gauss (+/-0.6 mT).
 * Reject samples outside this range or non-finite values as sensor faults.
 */
constexpr float BDOT_MAX_VALID_FIELD_TESLA = HMC100X_MAX_FIELD_TESLA;

constexpr float RPM_TO_RAD_PER_SEC = 0.104719755f; /* 2*pi / 60 */
constexpr float DEG_TO_RAD = 0.017453292519943295f;

constexpr float SPACECRAFT_INERTIA_KGM2[3] = {
    ADCS_SPACECRAFT_IXX_KGM2,
    ADCS_SPACECRAFT_IYY_KGM2,
    ADCS_SPACECRAFT_IZZ_KGM2
};

constexpr float SUN_BODY_AXIS[3] = {
    ADCS_SUN_BODY_AXIS_X,
    ADCS_SUN_BODY_AXIS_Y,
    ADCS_SUN_BODY_AXIS_Z
};

struct bdot_controller_t {
    float previous_bx;
    float previous_by;
    float previous_bz;
    bool has_previous_sample;
};

/* Runtime control state (updated via adcs_set_* / CSP telecommands). */
volatile float bdot_gain_am2_s_per_tesla = BDOT_DEFAULT_GAIN_AM2_S_PER_TESLA;
volatile uint8_t active_adcs_mode = ADCS_MODE_DETUMBLING;
volatile uint8_t bdot_latest_status = ADCS_BDOT_STATUS_NO_FIELD;

uint8_t manual_rw_mode = RW_CMD_MODE_COAST;
float manual_rw_target[3] = {0.0f, 0.0f, 0.0f};

float inertial_target_quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
float pointing_kp_nm = ADCS_POINTING_DEFAULT_KP_NM;
float pointing_kd_nms = ADCS_POINTING_DEFAULT_KD_NMS;

bool auto_transition_after_detumble = (ADCS_AUTO_TRANSITION_DEFAULT != 0U);
uint8_t post_detumble_target_mode = static_cast<uint8_t>(ADCS_POST_DETUMBLE_DEFAULT_MODE);

/* Internal controller state (reset by adcs_control_reset()). */
bdot_controller_t bdot_ctrl = {};
bool rw_desat_active = false;
bool pending_pointing_upgrade = false;
uint32_t detumble_dwell_count = 0U;
uint32_t tumble_recovery_count = 0U;
bool has_last_sun_target = false;
float last_sun_target_quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};

bdot_telemetry_snapshot_t latest_snapshot = {
    ADCS_BDOT_STATUS_NO_FIELD,
    ADCS_GYRO_STATUS_ERROR,
    {0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f},
    BDOT_DEFAULT_GAIN_AM2_S_PER_TESLA
};

adcs_pointing_snapshot_t latest_pointing_snapshot = {
    ADCS_MODE_DETUMBLING,
    ADCS_BDOT_STATUS_NO_FIELD,
    {1.0f, 0.0f, 0.0f, 0.0f},
    180.0f,
    {0.0f, 0.0f, 0.0f}
};

bool is_finite_vec3(float x, float y, float z)
{
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

bool is_valid_magnetic_field(float bx, float by, float bz)
{
    if (!is_finite_vec3(bx, by, bz)) {
        return false;
    }

    return std::fabs(bx) <= BDOT_MAX_VALID_FIELD_TESLA &&
        std::fabs(by) <= BDOT_MAX_VALID_FIELD_TESLA &&
        std::fabs(bz) <= BDOT_MAX_VALID_FIELD_TESLA;
}

float clamp(float value, float limit)
{
    if (!std::isfinite(value) || !std::isfinite(limit) || limit < 0.0f) {
        return 0.0f;
    }
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

void bdot_reset(bdot_controller_t *controller)
{
    controller->previous_bx = 0.0f;
    controller->previous_by = 0.0f;
    controller->previous_bz = 0.0f;
    controller->has_previous_sample = false;
}

/*
 * Returns true only after two valid samples are available.  The first sample
 * establishes the reference, so commanding zero avoids a start-up pulse.
 * Any non-finite input or intermediate result resets the controller to fail-safe.
 */
bool bdot_update(
    bdot_controller_t *controller,
    float bx,
    float by,
    float bz,
    float period_seconds,
    float gain,
    float *bdot_x_out,
    float *bdot_y_out,
    float *bdot_z_out,
    float *mx,
    float *my,
    float *mz)
{
    if (!controller || !bdot_x_out || !bdot_y_out || !bdot_z_out ||
        !mx || !my || !mz ||
        !is_valid_magnetic_field(bx, by, bz) ||
        !std::isfinite(period_seconds) || period_seconds <= 0.0f ||
        !std::isfinite(gain) || gain < 0.0f) {
        if (controller) {
            bdot_reset(controller);
        }
        return false;
    }

    if (!controller->has_previous_sample) {
        controller->previous_bx = bx;
        controller->previous_by = by;
        controller->previous_bz = bz;
        controller->has_previous_sample = true;
        return false;
    }

    const float bdot_x = (bx - controller->previous_bx) / period_seconds;
    const float bdot_y = (by - controller->previous_by) / period_seconds;
    const float bdot_z = (bz - controller->previous_bz) / period_seconds;

    if (!is_finite_vec3(bdot_x, bdot_y, bdot_z)) {
        bdot_reset(controller);
        return false;
    }

    const float cmd_mx = clamp(-gain * bdot_x, BDOT_MAX_DIPOLE_AM2);
    const float cmd_my = clamp(-gain * bdot_y, BDOT_MAX_DIPOLE_AM2);
    const float cmd_mz = clamp(-gain * bdot_z, BDOT_MAX_DIPOLE_AM2);

    if (!is_finite_vec3(cmd_mx, cmd_my, cmd_mz)) {
        bdot_reset(controller);
        return false;
    }

    controller->previous_bx = bx;
    controller->previous_by = by;
    controller->previous_bz = bz;

    *bdot_x_out = bdot_x;
    *bdot_y_out = bdot_y;
    *bdot_z_out = bdot_z;
    *mx = cmd_mx;
    *my = cmd_my;
    *mz = cmd_mz;
    return true;
}

void zero_vec3(float v[3])
{
    v[0] = 0.0f;
    v[1] = 0.0f;
    v[2] = 0.0f;
}

bool is_valid_post_detumble_mode(uint8_t mode)
{
    return mode == static_cast<uint8_t>(ADCS_MODE_RW_CONTROL) ||
        mode == static_cast<uint8_t>(ADCS_MODE_POINTING_INERTIAL) ||
        mode == static_cast<uint8_t>(ADCS_MODE_POINTING_NADIR) ||
        mode == static_cast<uint8_t>(ADCS_MODE_POINTING_SUN);
}

bool is_pointing_mode(uint8_t mode)
{
    return mode == static_cast<uint8_t>(ADCS_MODE_POINTING_INERTIAL) ||
        mode == static_cast<uint8_t>(ADCS_MODE_POINTING_NADIR) ||
        mode == static_cast<uint8_t>(ADCS_MODE_POINTING_SUN);
}

bool update_desat_hysteresis_and_dipole(
    bool field_is_valid,
    const float b_tesla[3],
    const float wheel_rpm[3],
    float dipole_out[3])
{
    zero_vec3(dipole_out);

    float max_abs_rpm = 0.0f;
    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        const float abs_rpm = std::fabs(wheel_rpm[axis]);
        if (abs_rpm > max_abs_rpm) {
            max_abs_rpm = abs_rpm;
        }
    }

    if (!rw_desat_active && max_abs_rpm >= RW_DESAT_START_RPM) {
        rw_desat_active = true;
    } else if (rw_desat_active && max_abs_rpm <= RW_DESAT_STOP_RPM) {
        rw_desat_active = false;
    }

    if (rw_desat_active && field_is_valid &&
        adcs_compute_momentum_dump_dipole(
            b_tesla,
            wheel_rpm,
            RW_WHEEL_INERTIA_KGM2,
            ADCS_RW_DESAT_GAIN_PER_S,
            BDOT_MAX_DIPOLE_AM2,
            dipole_out)) {
        return true;
    }

    zero_vec3(dipole_out);
    return false;
}

void quiet_torquers_if_active(const float dipole_am2[3], rtems_interval settle_ticks)
{
    if (dipole_am2[0] != 0.0f || dipole_am2[1] != 0.0f || dipole_am2[2] != 0.0f) {
        bdot_set_magnetic_dipole_am2(0.0f, 0.0f, 0.0f);
        if (settle_ticks > 0U) {
            (void) rtems_task_wake_after(settle_ticks);
        }
    }
}

void set_active_mode_internal(uint8_t mode, bool keep_pending_upgrade)
{
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    active_adcs_mode = mode;
    if (!keep_pending_upgrade) {
        pending_pointing_upgrade = false;
    }
    rtems_interrupt_enable(level);
}

} // namespace

/*
 * Default board hooks.  They make this task safe to link in host tests without
 * board drivers; hmc100x_mag.cpp and drv8833_mtq.cpp supply strong overrides.
 */
extern "C" bool __attribute__((weak))
bdot_read_magnetic_field_tesla(float *bx, float *by, float *bz)
{
    (void) bx;
    (void) by;
    (void) bz;
    return false;
}

extern "C" void __attribute__((weak))
bdot_set_magnetic_dipole_am2(float mx, float my, float mz)
{
    (void) mx;
    (void) my;
    (void) mz;
}

extern "C" void adcs_compute_rw_rate_damping_mnm(
    const float gyro_dps[3],
    float gain_mnm_per_dps,
    float max_torque_mnm,
    float torque_mnm_out[3])
{
    if (!torque_mnm_out) {
        return;
    }

    if (!gyro_dps || !std::isfinite(gain_mnm_per_dps) || gain_mnm_per_dps < 0.0f ||
        !std::isfinite(max_torque_mnm) || max_torque_mnm < 0.0f ||
        !is_finite_vec3(gyro_dps[0], gyro_dps[1], gyro_dps[2])) {
        zero_vec3(torque_mnm_out);
        return;
    }

    /*
     * Spacecraft dynamics: J * d(omega)/dt = -tau_w + tau_ext.
     * Commanding wheel motor torque tau_w = +K_w * omega accelerates the wheel
     * to absorb spacecraft angular momentum, producing reaction torque -K_w * omega.
     */
    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        torque_mnm_out[axis] = clamp(gain_mnm_per_dps * gyro_dps[axis], max_torque_mnm);
    }
}

extern "C" bool adcs_compute_momentum_dump_dipole(
    const float b_tesla[3],
    const float wheel_rpm[3],
    float wheel_inertia_kgm2,
    float desat_gain_per_s,
    float max_dipole_am2,
    float dipole_out[3])
{
    if (!dipole_out) {
        return false;
    }
    zero_vec3(dipole_out);

    if (!b_tesla || !wheel_rpm ||
        !is_finite_vec3(b_tesla[0], b_tesla[1], b_tesla[2]) ||
        !is_finite_vec3(wheel_rpm[0], wheel_rpm[1], wheel_rpm[2]) ||
        !std::isfinite(wheel_inertia_kgm2) || wheel_inertia_kgm2 <= 0.0f ||
        !std::isfinite(desat_gain_per_s) || desat_gain_per_s <= 0.0f ||
        !std::isfinite(max_dipole_am2) || max_dipole_am2 <= 0.0f) {
        return false;
    }

    const float b_norm_sq =
        b_tesla[0] * b_tesla[0] +
        b_tesla[1] * b_tesla[1] +
        b_tesla[2] * b_tesla[2];
    const float min_b_sq =
        ADCS_RW_DESAT_MIN_BFIELD_TESLA * ADCS_RW_DESAT_MIN_BFIELD_TESLA;

    if (!std::isfinite(b_norm_sq) || b_norm_sq < min_b_sq) {
        return false;
    }

    /* Excess wheel angular momentum dh = I_w * (2*pi/60) * RPM (N*m*s). */
    const float scale_h = wheel_inertia_kgm2 * RPM_TO_RAD_PER_SEC;
    const float dh[3] = {
        scale_h * wheel_rpm[0],
        scale_h * wheel_rpm[1],
        scale_h * wheel_rpm[2]
    };

    /*
     * m = (k_d / ||B||^2) * (dh x B)
     * External magnetic torque tau_mag = m x B = -k_d * dh_perp, strictly
     * reducing the wheel momentum component orthogonal to B.
     */
    const float cross_x = dh[1] * b_tesla[2] - dh[2] * b_tesla[1];
    const float cross_y = dh[2] * b_tesla[0] - dh[0] * b_tesla[2];
    const float cross_z = dh[0] * b_tesla[1] - dh[1] * b_tesla[0];
    const float gain_over_b2 = desat_gain_per_s / b_norm_sq;

    const float mx = clamp(gain_over_b2 * cross_x, max_dipole_am2);
    const float my = clamp(gain_over_b2 * cross_y, max_dipole_am2);
    const float mz = clamp(gain_over_b2 * cross_z, max_dipole_am2);

    if (!is_finite_vec3(mx, my, mz)) {
        return false;
    }

    dipole_out[0] = mx;
    dipole_out[1] = my;
    dipole_out[2] = mz;
    return true;
}

extern "C" bool bdot_set_gain(float gain_am2_s_per_tesla)
{
    if (!std::isfinite(gain_am2_s_per_tesla) ||
        gain_am2_s_per_tesla < 0.0f ||
        gain_am2_s_per_tesla > BDOT_MAX_GAIN_AM2_S_PER_TESLA) {
        return false;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    bdot_gain_am2_s_per_tesla = gain_am2_s_per_tesla;
    rtems_interrupt_enable(level);
    return true;
}

extern "C" float bdot_get_gain(void)
{
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    const float gain = bdot_gain_am2_s_per_tesla;
    rtems_interrupt_enable(level);
    return gain;
}

extern "C" bool adcs_set_mode(uint8_t mode)
{
    if (mode > static_cast<uint8_t>(ADCS_MODE_MAX)) {
        return false;
    }

    set_active_mode_internal(mode, false);
    return true;
}

extern "C" uint8_t adcs_get_mode(void)
{
    return active_adcs_mode;
}

extern "C" bool adcs_set_rw_manual_cmd(uint8_t rw_mode, const float target[3])
{
    if (!target || rw_mode > RW_CMD_MODE_SPEED_RPM ||
        !is_finite_vec3(target[0], target[1], target[2])) {
        return false;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    manual_rw_mode = rw_mode;
    manual_rw_target[0] = target[0];
    manual_rw_target[1] = target[1];
    manual_rw_target[2] = target[2];
    rtems_interrupt_enable(level);
    return true;
}

extern "C" bool adcs_set_target_quaternion(const float q_target[4])
{
    float q_norm[4];
    if (!adcs_quat_normalize(q_target, q_norm)) {
        return false;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    for (uint8_t i = 0U; i < 4U; ++i) {
        inertial_target_quat[i] = q_norm[i];
    }
    rtems_interrupt_enable(level);
    return true;
}

extern "C" void adcs_get_target_quaternion(float q_target_out[4])
{
    if (!q_target_out) {
        return;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    for (uint8_t i = 0U; i < 4U; ++i) {
        q_target_out[i] = inertial_target_quat[i];
    }
    rtems_interrupt_enable(level);
}

extern "C" bool adcs_set_pointing_gains(float kp_nm, float kd_nms)
{
    if (!std::isfinite(kp_nm) || !std::isfinite(kd_nms) ||
        kp_nm < 0.0f || kp_nm > ADCS_POINTING_MAX_KP_NM ||
        kd_nms < 0.0f || kd_nms > ADCS_POINTING_MAX_KD_NMS) {
        return false;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    pointing_kp_nm = kp_nm;
    pointing_kd_nms = kd_nms;
    rtems_interrupt_enable(level);
    return true;
}

extern "C" void adcs_get_pointing_gains(float *kp_nm_out, float *kd_nms_out)
{
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    const float kp = pointing_kp_nm;
    const float kd = pointing_kd_nms;
    rtems_interrupt_enable(level);

    if (kp_nm_out) {
        *kp_nm_out = kp;
    }
    if (kd_nms_out) {
        *kd_nms_out = kd;
    }
}

extern "C" bool adcs_set_post_detumble_config(bool auto_transition, uint8_t target_mode)
{
    if (!is_valid_post_detumble_mode(target_mode)) {
        return false;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    auto_transition_after_detumble = auto_transition;
    post_detumble_target_mode = target_mode;
    rtems_interrupt_enable(level);
    return true;
}

extern "C" void adcs_get_post_detumble_config(
    bool *auto_transition_out,
    uint8_t *target_mode_out)
{
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    const bool enabled = auto_transition_after_detumble;
    const uint8_t mode = post_detumble_target_mode;
    rtems_interrupt_enable(level);

    if (auto_transition_out) {
        *auto_transition_out = enabled;
    }
    if (target_mode_out) {
        *target_mode_out = mode;
    }
}

extern "C" void bdot_set_enabled(uint8_t enabled)
{
    (void) adcs_set_mode(enabled != 0U
        ? static_cast<uint8_t>(ADCS_MODE_DETUMBLING)
        : static_cast<uint8_t>(ADCS_MODE_SAFE));
}

extern "C" uint8_t bdot_get_enabled(void)
{
    return (active_adcs_mode == static_cast<uint8_t>(ADCS_MODE_DETUMBLING)) ? 1U : 0U;
}

extern "C" uint8_t bdot_get_status(void)
{
    return bdot_latest_status;
}

extern "C" void bdot_get_telemetry_snapshot(bdot_telemetry_snapshot_t *out)
{
    if (!out) {
        return;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    *out = latest_snapshot;
    rtems_interrupt_enable(level);
}

extern "C" void adcs_get_pointing_snapshot(adcs_pointing_snapshot_t *out)
{
    if (!out) {
        return;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    *out = latest_pointing_snapshot;
    rtems_interrupt_enable(level);
}

/* Interfaces used by CSP telecommands in csp_node.cpp. */
extern "C" bool adcs_set_bdot_gain(float gain)
{
    return bdot_set_gain(gain);
}

extern "C" void adcs_set_bdot_enabled(uint8_t enabled)
{
    bdot_set_enabled(enabled);
}

extern "C" void adcs_control_reset(void)
{
    bdot_reset(&bdot_ctrl);
    rw_desat_active = false;
    pending_pointing_upgrade = false;
    detumble_dwell_count = 0U;
    tumble_recovery_count = 0U;
    has_last_sun_target = false;
    adcs_quat_identity(last_sun_target_quat);
}

extern "C" void adcs_control_step_once(
    bool gyro_is_valid,
    const float gyro_dps[3],
    bool field_is_valid,
    const float b_tesla[3],
    bool rw_online,
    bool rw_faulted,
    const rw_telemetry_t *rw_tm,
    const attitude_estimate_t *att_est,
    const orbit_reference_t *orbit_ref,
    adcs_control_step_output_t *out)
{
    if (!out) {
        return;
    }

    std::memset(out, 0, sizeof(*out));
    out->rw_cmd_mode = RW_CMD_MODE_COAST;
    adcs_quat_identity(out->q_target);
    out->pointing_error_deg = 180.0f;

    const float current_gain = bdot_get_gain();
    uint8_t mode = adcs_get_mode();

    float gyro_safe[3] = {0.0f, 0.0f, 0.0f};
    if (gyro_is_valid && gyro_dps && is_finite_vec3(gyro_dps[0], gyro_dps[1], gyro_dps[2])) {
        gyro_safe[0] = gyro_dps[0];
        gyro_safe[1] = gyro_dps[1];
        gyro_safe[2] = gyro_dps[2];
    } else {
        gyro_is_valid = false;
    }

    const float gyro_mag_sq =
        gyro_safe[0] * gyro_safe[0] +
        gyro_safe[1] * gyro_safe[1] +
        gyro_safe[2] * gyro_safe[2];

    const bool att_converged = (att_est != nullptr) && att_est->converged;
    const float rw_rpm[3] = {
        rw_tm ? rw_tm->rpm[0] : 0.0f,
        rw_tm ? rw_tm->rpm[1] : 0.0f,
        rw_tm ? rw_tm->rpm[2] : 0.0f
    };

    /*
     * FDIR Tumble-Recovery Guard: if angular rate exceeds RW authority
     * (> ADCS_TUMBLE_RECOVERY_DPS) continuously while in RW_CONTROL or any
     * POINTING mode, fall back automatically to B-dot magnetic detumbling.
     */
    if (mode == static_cast<uint8_t>(ADCS_MODE_RW_CONTROL) || is_pointing_mode(mode)) {
        const float tumble_sq = ADCS_TUMBLE_RECOVERY_DPS * ADCS_TUMBLE_RECOVERY_DPS;
        if (gyro_is_valid && gyro_mag_sq >= tumble_sq) {
            ++tumble_recovery_count;
            if (tumble_recovery_count >= ADCS_TUMBLE_RECOVERY_CYCLES) {
                tumble_recovery_count = 0U;
                detumble_dwell_count = 0U;
                rw_desat_active = false;
                bdot_reset(&bdot_ctrl);
                set_active_mode_internal(static_cast<uint8_t>(ADCS_MODE_DETUMBLING), false);
                mode = static_cast<uint8_t>(ADCS_MODE_DETUMBLING);
            }
        } else {
            tumble_recovery_count = 0U;
        }
    } else {
        tumble_recovery_count = 0U;
    }

    /*
     * If we auto-transitioned from DETUMBLING into RW_CONTROL while waiting for
     * MEKF + Orbit convergence, promote automatically to the configured pointing
     * target mode the instant attitude lock is achieved.
     */
    bool auto_trans = false;
    uint8_t post_target = static_cast<uint8_t>(ADCS_MODE_POINTING_NADIR);
    adcs_get_post_detumble_config(&auto_trans, &post_target);

    if (mode == static_cast<uint8_t>(ADCS_MODE_RW_CONTROL) &&
        pending_pointing_upgrade && auto_trans &&
        is_pointing_mode(post_target) &&
        rw_online && !rw_faulted && att_converged) {
        set_active_mode_internal(post_target, false);
        mode = post_target;
    }

    switch (mode) {

        case ADCS_MODE_SAFE:
            bdot_reset(&bdot_ctrl);
            rw_desat_active = false;
            detumble_dwell_count = 0U;
            out->rw_cmd_mode = RW_CMD_MODE_COAST;
            zero_vec3(out->rw_cmd_target);
            zero_vec3(out->magnetic_dipole_am2);
            out->status = ADCS_BDOT_STATUS_DISABLED;
            break;

        case ADCS_MODE_DETUMBLING:
        {
            rw_desat_active = false;
            out->rw_cmd_mode = RW_CMD_MODE_COAST;
            zero_vec3(out->rw_cmd_target);

            const float detumble_sq =
                static_cast<float>(ROTATION_THRESHOLD_DPS) * ROTATION_THRESHOLD_DPS;

            if (!field_is_valid || !b_tesla ||
                !is_valid_magnetic_field(b_tesla[0], b_tesla[1], b_tesla[2])) {
                bdot_reset(&bdot_ctrl);
                detumble_dwell_count = 0U;
                zero_vec3(out->magnetic_dipole_am2);
                out->status = ADCS_BDOT_STATUS_NO_FIELD;
                break;
            }

            float mx = 0.0f, my = 0.0f, mz = 0.0f;
            if (bdot_update(
                    &bdot_ctrl,
                    b_tesla[0],
                    b_tesla[1],
                    b_tesla[2],
                    BDOT_PERIOD_SECONDS,
                    current_gain,
                    &out->magnetic_field_rate_tesla_per_second[0],
                    &out->magnetic_field_rate_tesla_per_second[1],
                    &out->magnetic_field_rate_tesla_per_second[2],
                    &mx,
                    &my,
                    &mz)) {
                if (gyro_is_valid && gyro_mag_sq < detumble_sq) {
                    zero_vec3(out->magnetic_dipole_am2);
                    out->status = ADCS_BDOT_STATUS_DETUMBLED;

                    if (detumble_dwell_count < ADCS_DETUMBLE_DWELL_CYCLES) {
                        ++detumble_dwell_count;
                    }

                    /*
                     * Sustained detumbling completion -> automatic handover to
                     * Reaction Wheels + Attitude Pointing (if RW board online).
                     */
                    if (auto_trans &&
                        detumble_dwell_count >= ADCS_DETUMBLE_DWELL_CYCLES &&
                        rw_online && !rw_faulted) {
                        detumble_dwell_count = 0U;
                        bdot_reset(&bdot_ctrl);

                        if (is_pointing_mode(post_target) && att_converged) {
                            set_active_mode_internal(post_target, false);
                            mode = post_target;
                        } else if (post_target == static_cast<uint8_t>(ADCS_MODE_RW_CONTROL)) {
                            set_active_mode_internal(
                                static_cast<uint8_t>(ADCS_MODE_RW_CONTROL), false);
                            mode = static_cast<uint8_t>(ADCS_MODE_RW_CONTROL);
                        } else {
                            /* Hold zero rate with RWs until MEKF/orbit converges. */
                            pending_pointing_upgrade = true;
                            set_active_mode_internal(
                                static_cast<uint8_t>(ADCS_MODE_RW_CONTROL), true);
                            mode = static_cast<uint8_t>(ADCS_MODE_RW_CONTROL);
                        }
                    }
                } else {
                    detumble_dwell_count = 0U;
                    out->magnetic_dipole_am2[0] = mx;
                    out->magnetic_dipole_am2[1] = my;
                    out->magnetic_dipole_am2[2] = mz;
                    out->status = gyro_is_valid
                        ? ADCS_BDOT_STATUS_ACTIVE
                        : ADCS_BDOT_STATUS_GYRO_ERROR;
                }
            } else {
                detumble_dwell_count = 0U;
                zero_vec3(out->magnetic_dipole_am2);
                out->status = ADCS_BDOT_STATUS_INITIALIZING;
            }
            break;
        }

        case ADCS_MODE_RW_CONTROL:
        {
            bdot_reset(&bdot_ctrl);
            detumble_dwell_count = 0U;

            if (!rw_online || rw_faulted || !gyro_is_valid) {
                rw_desat_active = false;
                out->rw_cmd_mode = RW_CMD_MODE_COAST;
                zero_vec3(out->rw_cmd_target);
                zero_vec3(out->magnetic_dipole_am2);
                out->status = ADCS_BDOT_STATUS_RW_FAULT;
                break;
            }

            out->rw_cmd_mode = RW_CMD_MODE_TORQUE_MNM;
            adcs_compute_rw_rate_damping_mnm(
                gyro_safe,
                ADCS_RW_RATE_DAMP_GAIN_MNM_PER_DPS,
                RW_MAX_TORQUE_MNM,
                out->rw_cmd_target);

            const bool desat = update_desat_hysteresis_and_dipole(
                field_is_valid && b_tesla != nullptr,
                b_tesla,
                rw_rpm,
                out->magnetic_dipole_am2);
            out->status = desat ? ADCS_BDOT_STATUS_RW_DESAT : ADCS_BDOT_STATUS_RW_ACTIVE;
            break;
        }

        case ADCS_MODE_RW_MANUAL_TEST:
        {
            bdot_reset(&bdot_ctrl);
            rw_desat_active = false;
            detumble_dwell_count = 0U;
            zero_vec3(out->magnetic_dipole_am2);

            uint8_t cmd_mode = RW_CMD_MODE_COAST;
            float cmd_target[3] = {0.0f, 0.0f, 0.0f};
            {
                rtems_interrupt_level level;
                rtems_interrupt_disable(level);
                cmd_mode = manual_rw_mode;
                cmd_target[0] = manual_rw_target[0];
                cmd_target[1] = manual_rw_target[1];
                cmd_target[2] = manual_rw_target[2];
                rtems_interrupt_enable(level);
            }

            if (!rw_online || rw_faulted) {
                out->rw_cmd_mode = RW_CMD_MODE_COAST;
                zero_vec3(out->rw_cmd_target);
                out->status = ADCS_BDOT_STATUS_RW_FAULT;
            } else {
                out->rw_cmd_mode = cmd_mode;
                out->rw_cmd_target[0] = cmd_target[0];
                out->rw_cmd_target[1] = cmd_target[1];
                out->rw_cmd_target[2] = cmd_target[2];
                out->status = ADCS_BDOT_STATUS_RW_MANUAL;
            }
            break;
        }

        case ADCS_MODE_POINTING_INERTIAL:
        case ADCS_MODE_POINTING_NADIR:
        case ADCS_MODE_POINTING_SUN:
        {
            bdot_reset(&bdot_ctrl);
            detumble_dwell_count = 0U;

            if (!rw_online || rw_faulted || !gyro_is_valid) {
                rw_desat_active = false;
                out->rw_cmd_mode = RW_CMD_MODE_COAST;
                zero_vec3(out->rw_cmd_target);
                zero_vec3(out->magnetic_dipole_am2);
                out->status = ADCS_BDOT_STATUS_RW_FAULT;
                break;
            }

            float q_target[4] = {1.0f, 0.0f, 0.0f, 0.0f};
            float omega_target[3] = {0.0f, 0.0f, 0.0f};
            bool target_valid = false;

            if (att_converged) {
                if (mode == static_cast<uint8_t>(ADCS_MODE_POINTING_INERTIAL)) {
                    adcs_get_target_quaternion(q_target);
                    target_valid = adcs_quat_is_finite(q_target);
                } else if (mode == static_cast<uint8_t>(ADCS_MODE_POINTING_NADIR)) {
                    if (orbit_ref && orbit_ref->valid) {
                        target_valid = adcs_compute_lvlh_target(
                            orbit_ref->r_eci_km,
                            orbit_ref->v_eci_km_s,
                            q_target,
                            omega_target);
                    }
                } else {
                    /* ADCS_MODE_POINTING_SUN */
                    if (orbit_ref && orbit_ref->valid) {
                        if (!orbit_ref->eclipsed) {
                            if (adcs_compute_sun_target(
                                    orbit_ref->sun_eci_unit,
                                    att_est->q_b2i,
                                    SUN_BODY_AXIS,
                                    q_target)) {
                                for (uint8_t i = 0U; i < 4U; ++i) {
                                    last_sun_target_quat[i] = q_target[i];
                                }
                                has_last_sun_target = true;
                                target_valid = true;
                            }
                        } else if (has_last_sun_target) {
                            /* Smooth inertial sun-attitude hold across Earth eclipse. */
                            for (uint8_t i = 0U; i < 4U; ++i) {
                                q_target[i] = last_sun_target_quat[i];
                            }
                            target_valid = true;
                        }
                    }
                }
            }

            for (uint8_t i = 0U; i < 4U; ++i) {
                out->q_target[i] = q_target[i];
            }

            if (!att_converged || !target_valid) {
                /* Graceful wait: damp body rates cleanly with RWs until lock is ready. */
                out->rw_cmd_mode = RW_CMD_MODE_TORQUE_MNM;
                adcs_compute_rw_rate_damping_mnm(
                    gyro_safe,
                    ADCS_RW_RATE_DAMP_GAIN_MNM_PER_DPS,
                    RW_MAX_TORQUE_MNM,
                    out->rw_cmd_target);
                (void) update_desat_hysteresis_and_dipole(
                    field_is_valid && b_tesla != nullptr,
                    b_tesla,
                    rw_rpm,
                    out->magnetic_dipole_am2);
                out->status = ADCS_BDOT_STATUS_POINTING_WAIT_ATT;
                break;
            }

            /* Prefer MEKF bias-corrected angular rate when available. */
            float omega_body_rad_s[3] = {
                gyro_safe[0] * DEG_TO_RAD,
                gyro_safe[1] * DEG_TO_RAD,
                gyro_safe[2] * DEG_TO_RAD
            };
            if (att_est && (att_est->flags & ADCS_ATT_FLAG_GYRO_VALID) != 0U &&
                adcs_vec3_is_finite(att_est->omega_corr_rad_s)) {
                omega_body_rad_s[0] = att_est->omega_corr_rad_s[0];
                omega_body_rad_s[1] = att_est->omega_corr_rad_s[1];
                omega_body_rad_s[2] = att_est->omega_corr_rad_s[2];
            }

            float kp_nm = ADCS_POINTING_DEFAULT_KP_NM;
            float kd_nms = ADCS_POINTING_DEFAULT_KD_NMS;
            adcs_get_pointing_gains(&kp_nm, &kd_nms);

            float err_deg = 180.0f;
            if (!adcs_compute_rw_attitude_pointing_mnm(
                    att_est->q_b2i,
                    q_target,
                    omega_body_rad_s,
                    omega_target,
                    rw_rpm,
                    SPACECRAFT_INERTIA_KGM2,
                    RW_WHEEL_INERTIA_KGM2,
                    kp_nm,
                    kd_nms,
                    RW_MAX_TORQUE_MNM,
                    out->rw_cmd_target,
                    &err_deg)) {
                out->rw_cmd_mode = RW_CMD_MODE_COAST;
                zero_vec3(out->rw_cmd_target);
                zero_vec3(out->magnetic_dipole_am2);
                out->status = ADCS_BDOT_STATUS_RW_FAULT;
                break;
            }

            out->rw_cmd_mode = RW_CMD_MODE_TORQUE_MNM;
            out->pointing_error_deg = err_deg;

            const bool desat = update_desat_hysteresis_and_dipole(
                field_is_valid && b_tesla != nullptr,
                b_tesla,
                rw_rpm,
                out->magnetic_dipole_am2);

            if (desat) {
                out->status = ADCS_BDOT_STATUS_POINTING_DESAT;
            } else if (err_deg <= ADCS_POINTING_LOCKED_ERR_DEG) {
                out->status = ADCS_BDOT_STATUS_POINTING_LOCKED;
            } else {
                out->status = ADCS_BDOT_STATUS_POINTING_SLEW;
            }
            break;
        }

        default:
            bdot_reset(&bdot_ctrl);
            rw_desat_active = false;
            detumble_dwell_count = 0U;
            out->rw_cmd_mode = RW_CMD_MODE_COAST;
            zero_vec3(out->rw_cmd_target);
            zero_vec3(out->magnetic_dipole_am2);
            out->status = ADCS_BDOT_STATUS_DISABLED;
            break;
    }

    out->active_mode = mode;
    bdot_latest_status = out->status;

    /* Publish pointing telemetry snapshot atomically for housekeeping_task. */
    adcs_pointing_snapshot_t pt_snap = {};
    pt_snap.mode = mode;
    pt_snap.status = out->status;
    for (uint8_t i = 0U; i < 4U; ++i) {
        pt_snap.q_target[i] = out->q_target[i];
    }
    pt_snap.pointing_error_deg = out->pointing_error_deg;
    for (uint8_t i = 0U; i < 3U; ++i) {
        pt_snap.rw_torque_cmd_mnm[i] =
            (out->rw_cmd_mode == RW_CMD_MODE_TORQUE_MNM) ? out->rw_cmd_target[i] : 0.0f;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    latest_pointing_snapshot = pt_snap;
    rtems_interrupt_enable(level);
}

extern "C" rtems_task control_task(rtems_task_argument argument)
{
    (void) argument;

    adcs_control_reset();

    const rtems_interval ticks_per_second = rtems_clock_get_ticks_per_second();
    const rtems_interval period_ticks =
        (ticks_per_second >= 10U) ? ticks_per_second / 10U : 1U;
    const rtems_interval settle_ticks =
        (BDOT_MAG_SETTLE_TICKS < period_ticks) ? BDOT_MAG_SETTLE_TICKS : 0U;

    float active_dipole_am2[3] = {0.0f, 0.0f, 0.0f};
    float magnetic_field_tesla[3] = {0.0f, 0.0f, 0.0f};
    float gyro_dps[3] = {0.0f, 0.0f, 0.0f};

    /* Keep actuators safe until the first valid control cycle runs. */
    bdot_set_magnetic_dipole_am2(0.0f, 0.0f, 0.0f);
    (void) rw_coast_all();

    while (true) {
        const rtems_interval cycle_start_tick = rtems_clock_get_ticks_since_boot();
        watchdog_register_heartbeat(WDOG_TASK_CTRL);

        /*
         * Check DRV8833 nFAULT and TMCS1101 coil currents while coils from the
         * previous cycle are still energised, before cutting to Coast for mag read.
         */
        (void) drv8833_mtq_monitor_fdir();

        const bool gyro_read_ok = gyro_a3g4250d_read_dps(
            &gyro_dps[0],
            &gyro_dps[1],
            &gyro_dps[2]);
        const bool gyro_is_valid =
            gyro_read_ok && is_finite_vec3(gyro_dps[0], gyro_dps[1], gyro_dps[2]);
        const uint8_t gyro_status =
            gyro_is_valid ? ADCS_GYRO_STATUS_VALID : ADCS_GYRO_STATUS_ERROR;
        if (!gyro_is_valid) {
            zero_vec3(gyro_dps);
        }

        /*
         * Always acquire a clean, quiet-window magnetometer sample across all
         * modes so attitude_determination_task (ADET) maintains uninterrupted lock.
         */
        quiet_torquers_if_active(active_dipole_am2, settle_ticks);

        float bx = 0.0f, by = 0.0f, bz = 0.0f;
        const bool field_is_valid =
            bdot_read_magnetic_field_tesla(&bx, &by, &bz) &&
            is_valid_magnetic_field(bx, by, bz);
        if (field_is_valid) {
            magnetic_field_tesla[0] = bx;
            magnetic_field_tesla[1] = by;
            magnetic_field_tesla[2] = bz;
        } else {
            zero_vec3(magnetic_field_tesla);
        }

        /* Wake attitude_determination_task (priority 11) for fresh MEKF update. */
        attitude_determination_notify_sensors();

        /* Poll Reaction Wheels over I2C1 (uses 2 s backoff when offline). */
        (void) rw_poll_telemetry();
        rw_telemetry_t rw_tm = {};
        const bool rw_online = rw_get_last_telemetry(&rw_tm);
        const bool rw_faulted = rw_has_fault();

        attitude_estimate_t att_est = {};
        (void) attitude_determination_get_estimate(&att_est);

        orbit_reference_t orbit_ref = {};
        (void) orbit_prediction_get_reference(&orbit_ref);

        adcs_control_step_output_t step_out = {};
        adcs_control_step_once(
            gyro_is_valid,
            gyro_dps,
            field_is_valid,
            magnetic_field_tesla,
            rw_online,
            rw_faulted,
            &rw_tm,
            &att_est,
            &orbit_ref,
            &step_out);

        /* Apply actuator commands. */
        bdot_set_magnetic_dipole_am2(
            step_out.magnetic_dipole_am2[0],
            step_out.magnetic_dipole_am2[1],
            step_out.magnetic_dipole_am2[2]);
        for (uint8_t axis = 0U; axis < 3U; ++axis) {
            active_dipole_am2[axis] = step_out.magnetic_dipole_am2[axis];
        }

        if (step_out.rw_cmd_mode == RW_CMD_MODE_COAST) {
            (void) rw_coast_all();
        } else {
            (void) rw_send_command(step_out.rw_cmd_mode, step_out.rw_cmd_target);
        }

        /* Publish 10 Hz B-dot/sensor snapshot for housekeeping_task. */
        {
            bdot_telemetry_snapshot_t snap;
            snap.status = step_out.status;
            snap.gyro_status = gyro_status;
            for (uint8_t axis = 0U; axis < 3U; ++axis) {
                snap.gyro_dps[axis] = gyro_dps[axis];
                snap.magnetic_field_tesla[axis] = magnetic_field_tesla[axis];
                snap.magnetic_field_rate_tesla_per_second[axis] =
                    step_out.magnetic_field_rate_tesla_per_second[axis];
                snap.magnetic_dipole_am2[axis] = step_out.magnetic_dipole_am2[axis];
            }
            snap.gain_am2_s_per_tesla = bdot_get_gain();

            rtems_interrupt_level level;
            rtems_interrupt_disable(level);
            latest_snapshot = snap;
            rtems_interrupt_enable(level);
        }

        const rtems_interval elapsed_ticks =
            rtems_clock_get_ticks_since_boot() - cycle_start_tick;
        const rtems_interval sleep_ticks =
            (elapsed_ticks < period_ticks) ? (period_ticks - elapsed_ticks) : 1U;
        (void) rtems_task_wake_after(sleep_ticks);
    }
}
