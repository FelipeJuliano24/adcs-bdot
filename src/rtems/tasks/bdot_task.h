#ifndef BDOT_TASK_H
#define BDOT_TASK_H

#include <stdbool.h>
#include <stdint.h>
#include <rtems.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ADCS 10 Hz control-loop task entry point.
 * Runs B-dot detumbling, RW rate damping + magnetic momentum dumping, or
 * manual RW test according to the active adcs_mode_t, and publishes a
 * thread-safe telemetry snapshot for housekeeping_task.
 */
rtems_task bdot_task(rtems_task_argument argument);

/*
 * Board integration points.
 *
 * bdot_task.cpp supplies weak, safe defaults.  The board-specific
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
 * updated at 10 Hz by bdot_task and collected by housekeeping_task /
 * on-demand telemetry (bdot_task never sends CSP packets directly).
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

void bdot_get_telemetry_snapshot(bdot_telemetry_snapshot_t *out);

#ifdef __cplusplus
}
#endif

#endif /* BDOT_TASK_H */
