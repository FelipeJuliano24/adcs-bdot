/*
 * control_task.h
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

#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

#include <stdbool.h>
#include <stdint.h>
#include <rtems.h>

#include "attitude_determination_task.h"
#include "orbit_prediction_task.h"
#include "../../drivers/reaction_wheels/rw_i2c.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ADCS 10 Hz attitude-control task entry point (CTRL).
 * Runs B-dot detumbling, automatic post-detumble transition, 3-axis RW rate
 * damping / Inertial / Nadir / Sun pointing + magnetic momentum dumping, or
 * manual RW test according to the active adcs_mode_t, and publishes thread-safe
 * telemetry snapshots for housekeeping_task.
 */
rtems_task control_task(rtems_task_argument argument);

/*
 * Board integration points.
 *
 * control_task.cpp supplies weak, safe defaults.  The board-specific
 * magnetometer (hmc100x_mag.cpp) and magnetic-torquer (drv8833_mtq.cpp)
 * drivers provide strong overrides of these functions.  Magnetic field is
 * expressed in tesla and dipole command in A*m^2.
 */
bool bdot_read_magnetic_field_tesla(float *bx, float *by, float *bz);
void bdot_set_magnetic_dipole_am2(float mx, float my, float mz);

/*
 * B-dot gain unit: A*m^2*s/T.
 * Returns true if the gain is finite and within [0, BDOT_MAX_GAIN], false
 * otherwise (in which case the previous gain is preserved).
 */
bool bdot_set_gain(float gain_am2_s_per_tesla);
float bdot_get_gain(void);

/* Enable (non-zero -> DETUMBLING) or disable (zero -> SAFE) the controller. */
void bdot_set_enabled(uint8_t enabled);
uint8_t bdot_get_enabled(void);

/* Latest control-loop status byte (ADCS_BDOT_STATUS_*). */
uint8_t bdot_get_status(void);

/*
 * Pure Reaction-Wheel control & magnetic momentum dumping helpers exposed for
 * host unit testing:
 *   - Rate damping: tau_w = clamp(K_w * omega_dps, max_torque_mnm)
 *   - Momentum dumping: m_dump = clamp((k_d / ||B||^2) * (dh x B), max_dipole)
 *     so tau_mag = m_dump x B = -k_d * dh_perp strictly reduces wheel momentum.
 */
void adcs_compute_rw_rate_damping_mnm(
    const float gyro_dps[3],
    float gain_mnm_per_dps,
    float max_torque_mnm,
    float torque_mnm_out[3]);

bool adcs_compute_momentum_dump_dipole(
    const float b_tesla[3],
    const float wheel_rpm[3],
    float wheel_inertia_kgm2,
    float desat_gain_per_s,
    float max_dipole_am2,
    float dipole_out[3]);

/*
 * Thread-safe snapshot of the latest ADCS control and sensor state,
 * updated at 10 Hz by control_task and collected by housekeeping_task /
 * on-demand telemetry (control_task never sends CSP packets directly).
 */
typedef struct {
    uint8_t status;
    uint8_t gyro_status;
    float gyro_dps[3];
    float magnetic_field_tesla[3];
    float magnetic_field_rate_tesla_per_second[3];
    float magnetic_dipole_am2[3];
    float gain_am2_s_per_tesla;
} bdot_telemetry_snapshot_t;

typedef struct {
    uint8_t mode;
    uint8_t status;
    float q_target[4];
    float pointing_error_deg;
    float rw_torque_cmd_mnm[3];
} adcs_pointing_snapshot_t;

typedef struct {
    uint8_t status;
    uint8_t active_mode;
    uint8_t rw_cmd_mode;
    float rw_cmd_target[3];
    float magnetic_dipole_am2[3];
    float magnetic_field_rate_tesla_per_second[3];
    float q_target[4];
    float pointing_error_deg;
} adcs_control_step_output_t;

void bdot_get_telemetry_snapshot(bdot_telemetry_snapshot_t *out);
void adcs_get_pointing_snapshot(adcs_pointing_snapshot_t *out);

/*
 * Resets internal B-dot derivative history, detumble dwell counters, and
 * desaturation hysteresis (used at task startup and in host tests).
 */
void adcs_control_reset(void);

/*
 * Pure 10 Hz control-law & mode-transition step used directly by control_task
 * and by host 6-DOF closed-loop tests.
 */
void adcs_control_step_once(
    bool gyro_is_valid,
    const float gyro_dps[3],
    bool field_is_valid,
    const float b_tesla[3],
    bool rw_online,
    bool rw_faulted,
    const rw_telemetry_t *rw_tm,
    const attitude_estimate_t *att_est,
    const orbit_reference_t *orbit_ref,
    adcs_control_step_output_t *out);

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_TASK_H */
