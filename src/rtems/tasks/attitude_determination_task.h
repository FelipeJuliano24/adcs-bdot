/*
 * attitude_determination_task.h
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

/**
 * \brief Dedicated 10 Hz RTEMS Attitude Determination Task (ADET).
 *
 * Runs TRIAD cold-start initialization + 6-state Multiplicative Extended
 * Kalman Filter (MEKF) fusing:
 *   - ST A3G4250D 3-axis gyroscope (cached from 10 Hz control loop)
 *   - Honeywell HMC100x/ADS1257 3-axis magnetometer (quiet-window sample)
 *   - 2-channel Coarse Sun Sensor U23 ADS1257 (sampled at 10 Hz on SPI3)
 *   - Onboard ECI Sun vector (libpredict) & IGRF-14 geomagnetic model
 */

#ifndef ATTITUDE_DETERMINATION_TASK_H
#define ATTITUDE_DETERMINATION_TASK_H

#include <stdbool.h>
#include <stdint.h>

#include <rtems.h>

#include "orbit_prediction_task.h"
#include "../../drivers/sun_sensor/coarse_sun_sensor.h"

/* RTEMS event sent by control_task after quiet-window Gyro+Mag acquisition. */
#define ADET_EVENT_NEW_SENSORS          RTEMS_EVENT_2

/* Attitude estimator status codes (also reported in ADCS_TM_ATTITUDE). */
#define ADCS_ATT_STATUS_NO_ORBIT          0x00U
#define ADCS_ATT_STATUS_GYRO_ONLY         0x01U
#define ADCS_ATT_STATUS_CONVERGING        0x02U
#define ADCS_ATT_STATUS_CONVERGED_FULL    0x03U /* Gyro + Mag + CSS locked */
#define ADCS_ATT_STATUS_CONVERGED_ECLIPSE 0x04U /* Gyro + Mag locked (eclipse/dark CSS) */
#define ADCS_ATT_STATUS_FAULT             0xFFU

/* Bit flags in attitude_estimate_t::flags. */
#define ADCS_ATT_FLAG_CONVERGED           (1U << 0U)
#define ADCS_ATT_FLAG_TRIAD_USED          (1U << 1U)
#define ADCS_ATT_FLAG_MAG_USED            (1U << 2U)
#define ADCS_ATT_FLAG_SUN_USED            (1U << 3U)
#define ADCS_ATT_FLAG_ECLIPSED            (1U << 4U)
#define ADCS_ATT_FLAG_GYRO_VALID          (1U << 5U)

/* Physical LEO geomagnetic magnitude sanity window for MEKF updates (Tesla). */
#ifndef ADET_MAG_MIN_NORM_TESLA
#define ADET_MAG_MIN_NORM_TESLA         1.0e-5f  /* 10 uT */
#endif

#ifndef ADET_MAG_MAX_NORM_TESLA
#define ADET_MAG_MAX_NORM_TESLA         1.0e-4f  /* 100 uT */
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t status;                  /* ADCS_ATT_STATUS_* */
    uint8_t flags;                   /* ADCS_ATT_FLAG_* */
    bool converged;                  /* True when 3-axis lock is safe for pointing */
    float q_b2i[4];                  /* Estimated quaternion q_B2I [w, x, y, z] */
    float omega_corr_rad_s[3];       /* Bias-corrected body rate (rad/s) */
    float gyro_bias_dps[3];          /* Estimated gyro bias (deg/s) */
    float att_sigma_deg;             /* 1-sigma RMS attitude uncertainty (deg) */
    uint32_t update_count;           /* Accepted sensor updates */
    uint32_t last_update_tick;       /* Monotonic RTEMS boot tick of last step */
} attitude_estimate_t;

/* RTEMS task entry point (Priority 11, synchronized to 10 Hz sensor cycle). */
rtems_task attitude_determination_task(rtems_task_argument argument);

/* Registers the created RTEMS task ID so control_task can wake ADET via event. */
void attitude_determination_set_task_id(rtems_id task_id);

/* Signals ADET that fresh quiet-window Gyro + Magnetometer samples are ready. */
void attitude_determination_notify_sensors(void);

/* Resets the MEKF state and published estimate cleanly. */
void attitude_determination_reset(void);

/*
 * Executes one deterministic estimation step (used both by the RTEMS task and
 * host unit/closed-loop tests).
 */
bool attitude_determination_step_once(
    float dt_s,
    bool gyro_valid,
    const float gyro_dps[3],
    bool mag_valid,
    const float mag_tesla[3],
    bool css_valid,
    const css_sample_t *css_sample,
    const orbit_reference_t *orbit_ref);

/* Thread-safe accessors consumed by control_task and adcs_telemetry. */
bool attitude_determination_get_estimate(attitude_estimate_t *out);
bool attitude_determination_is_converged(void);
bool attitude_determination_is_healthy(void);

#ifdef __cplusplus
}
#endif

#endif /* ATTITUDE_DETERMINATION_TASK_H */
