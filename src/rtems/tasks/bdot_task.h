#ifndef BDOT_TASK_H
#define BDOT_TASK_H

#include <stdbool.h>
#include <stdint.h>
#include <rtems.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * B-dot task entry point.  The task executes at 10 Hz and commands a
 * magnetic dipole from the derivative of the measured magnetic field.
 */
rtems_task bdot_task(rtems_task_argument argument);

/*
 * Board integration points.
 *
 * bdot_task.cpp supplies weak, safe defaults.  The board-specific
 * magnetometer and magnetic-torquer drivers should provide strong versions
 * of these functions.  Magnetic field is expressed in tesla and dipole
 * command in A*m^2.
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

/* Enable (non-zero) or disable (zero) the B-dot controller. */
void bdot_set_enabled(uint8_t enabled);
uint8_t bdot_get_enabled(void);

/* Latest B-dot status byte (ADCS_BDOT_STATUS_*). */
uint8_t bdot_get_status(void);

/*
 * Thread-safe snapshot of the latest B-dot control and sensor state,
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
