/*
 * orbit_prediction_task.h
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

#ifndef ORBIT_PREDICTION_TASK_H
#define ORBIT_PREDICTION_TASK_H

#include <stdbool.h>
#include <stdint.h>

#include <rtems.h>

/*
 * This event is deliberately not consumed yet.  It is emitted by the orbit
 * task on an outside-to-inside transition through the Brazil geofence, so a
 * future subsystem can subscribe to the same bit without changing prediction.
 */
#define ORBIT_PREDICTION_EVENT_ENTERED_BRAZIL RTEMS_EVENT_1

/* Status byte appended to every housekeeping packet with the coordinates. */
#define ORBIT_PREDICTION_STATUS_UNAVAILABLE       0x00U
#define ORBIT_PREDICTION_STATUS_VALID             0x01U
#define ORBIT_PREDICTION_STATUS_INSIDE_BRAZIL     0x02U
#define ORBIT_PREDICTION_STATUS_INVALID_TLE       0x03U
#define ORBIT_PREDICTION_STATUS_INVALID_TIME      0x04U
#define ORBIT_PREDICTION_STATUS_PROPAGATION_ERROR 0x05U

/* Minimum accepted UTC epoch: 2020-01-01T00:00:00Z. */
#define ORBIT_PREDICTION_MIN_UNIX_TIME            1577836800U
#define ORBIT_PREDICTION_TLE_LINE_LENGTH          69U

#ifdef __cplusplus
extern "C" {
#endif

/* Creates the lock used to safely share TLE and latest location with telemetry. */
rtems_status_code orbit_prediction_init(void);

/* Periodically propagates the configured TLE and updates the latest location. */
rtems_task orbit_prediction_task(rtems_task_argument argument);

/* Executes one propagation/geofence evaluation step (used by the task and tests). */
bool orbit_prediction_step_once(void);

/*
 * Complete orbital & inertial reference snapshot updated at 1 Hz by
 * orbit_prediction_task for attitude determination (MEKF) and Nadir/Sun pointing.
 */
typedef struct {
    bool valid;
    bool eclipsed;
    uint8_t status;
    uint64_t unix_time_s;
    float latitude_degrees;
    float longitude_degrees;
    float altitude_km;
    float r_eci_km[3];
    float v_eci_km_s[3];
    float sun_eci_unit[3];
    float b_eci_tesla[3];
} orbit_reference_t;

/*
 * Gets the latest sub-satellite latitude/longitude in degrees (WGS-84).
 * Coordinates are zero when the return value is false; status always explains
 * the state if a non-null status pointer is supplied.
 */
bool orbit_prediction_get_latest(
    float *latitude_degrees,
    float *longitude_degrees,
    uint8_t *status);

/*
 * Gets the latest ECI orbital state, Sun direction, IGRF-14 magnetic field,
 * and eclipse flag. Returns true when valid references are available.
 */
bool orbit_prediction_get_reference(orbit_reference_t *out);

/*
 * Sets the RTEMS UTC wall clock from a Unix timestamp (seconds since 1970-01-01).
 * Rejects timestamps earlier than ORBIT_PREDICTION_MIN_UNIX_TIME.
 */
bool orbit_prediction_set_unix_time(uint32_t unix_seconds);

/*
 * Validates (prefix + NORAD modulo-10 checksum + libpredict SGP4/SDP4 parse)
 * and atomically installs a new 2-line TLE at runtime.  On failure, any
 * previously loaded TLE remains active.
 */
bool orbit_prediction_set_tle(
    const char line_1[ORBIT_PREDICTION_TLE_LINE_LENGTH],
    const char line_2[ORBIT_PREDICTION_TLE_LINE_LENGTH]);

/* Pure conversion and checksum helpers (deterministic, allocation-free). */
bool orbit_unix_to_rtems_tod(uint32_t unix_seconds, rtems_time_of_day *tod);
bool orbit_rtems_tod_to_unix(const rtems_time_of_day *tod, uint64_t *unix_seconds);
bool orbit_tle_verify_checksum(const char line[ORBIT_PREDICTION_TLE_LINE_LENGTH]);

#ifdef __cplusplus
}
#endif

#endif /* ORBIT_PREDICTION_TASK_H */
