/*
 * orbit_prediction_task.cpp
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

#include "orbit_prediction_task.h"

#include <cmath>
#include <cstring>

#include "watchdogtask.h"
#include <attitude_determination/igrf14.h>

extern "C" {
#include <predict/predict.h>
#include <predict/sun.h>
#include <predict/unsorted.h>
}

namespace {

/* 1 Hz propagation keeps ECI Sun/IGRF-14/LVLH vectors within < 0.06 deg in LEO. */
#ifndef ORBIT_PREDICTION_PERIOD_SECONDS
#define ORBIT_PREDICTION_PERIOD_SECONDS 1U
#endif

constexpr uint32_t MINIMUM_VALID_UTC_YEAR = 2020U;
constexpr double RADIANS_TO_DEGREES = 57.2957795130823208768;
constexpr double UNIX_EPOCH_2025_0_S = 1735689600.0; /* 2025-01-01T00:00:00Z */
constexpr double SECONDS_PER_JULIAN_YEAR = 365.25 * 86400.0;

/*
 * Supply the mission TLE through the CMake cache variables
 * ORBIT_PREDICTION_TLE_LINE_1 and ORBIT_PREDICTION_TLE_LINE_2, or upload one
 * at runtime via the CSP ADCS_CMD_SET_TLE telecommand.
 */
#ifndef ORBIT_PREDICTION_TLE_LINE_1
#define ORBIT_PREDICTION_TLE_LINE_1 ""
#endif

#ifndef ORBIT_PREDICTION_TLE_LINE_2
#define ORBIT_PREDICTION_TLE_LINE_2 ""
#endif

struct location_t {
    float latitude_degrees;
    float longitude_degrees;
    uint8_t status;
};

struct geo_point_t {
    double latitude_degrees;
    double longitude_degrees;
};

/*
 * Each slot owns its sgp4/sdp4 storage so predict_orbital_elements_t::ephemeris_data
 * always points to valid static memory (never a stack temporary).
 */
struct tle_slot_t {
    predict_orbital_elements_t elements;
    predict_sgp4 sgp4;
    predict_sdp4 sdp4;
};

/*
 * Coarse continental Brazil geofence.  It rejects the surrounding oceans and
 * countries while keeping the implementation deterministic and allocation-free.
 * It is intentionally used only for a dummy notification event, not control.
 */
constexpr geo_point_t BRAZIL_GEOFENCE[] = {
    { -33.75, -53.39 }, { -31.78, -53.74 }, { -30.18, -50.21 },
    { -28.48, -48.65 }, { -25.95, -48.35 }, { -23.98, -46.35 },
    { -22.91, -43.17 }, { -20.28, -40.20 }, { -18.10, -39.20 },
    { -15.00, -38.80 }, { -12.00, -38.70 }, {  -9.00, -35.00 },
    {  -5.00, -35.00 }, {  -1.00, -48.00 }, {   1.30, -50.80 },
    {   4.50, -51.70 }, {   5.30, -57.50 }, {   3.50, -60.00 },
    {   2.20, -60.50 }, {   1.20, -66.70 }, {  -1.00, -69.50 },
    {  -4.50, -73.00 }, {  -8.00, -73.50 }, { -10.50, -70.00 },
    { -12.50, -65.00 }, { -15.00, -60.00 }, { -17.50, -58.50 },
    { -20.00, -58.00 }, { -22.00, -57.00 }, { -24.00, -58.00 },
    { -26.00, -57.00 }, { -28.00, -57.50 }, { -30.00, -57.00 }
};

rtems_id location_lock = RTEMS_ID_NONE;
location_t latest_location = { 0.0f, 0.0f, ORBIT_PREDICTION_STATUS_UNAVAILABLE };
orbit_reference_t latest_reference = {};

tle_slot_t tle_slots[2] = {};
uint8_t active_tle_slot = 0U;
bool has_valid_tle = false;
bool was_inside_brazil = false;
volatile bool orbit_force_recompute = false;

bool lock_orbit()
{
    return location_lock != RTEMS_ID_NONE &&
        rtems_semaphore_obtain(location_lock, RTEMS_WAIT, RTEMS_NO_TIMEOUT) ==
            RTEMS_SUCCESSFUL;
}

void unlock_orbit()
{
    if (location_lock != RTEMS_ID_NONE) {
        (void) rtems_semaphore_release(location_lock);
    }
}

bool is_compile_time_tle_configured()
{
    const char *const line_1 = ORBIT_PREDICTION_TLE_LINE_1;
    const char *const line_2 = ORBIT_PREDICTION_TLE_LINE_2;

    return std::strlen(line_1) >= ORBIT_PREDICTION_TLE_LINE_LENGTH &&
        std::strlen(line_2) >= ORBIT_PREDICTION_TLE_LINE_LENGTH &&
        line_1[0] == '1' && line_2[0] == '2';
}

bool current_unix_time(uint64_t *timestamp)
{
    if (!timestamp) {
        return false;
    }

    rtems_time_of_day tod = {};
    if (rtems_clock_get_tod(&tod) != RTEMS_SUCCESSFUL ||
        tod.year < MINIMUM_VALID_UTC_YEAR) {
        return false;
    }

    return orbit_rtems_tod_to_unix(&tod, timestamp);
}

void publish_invalid_locked(uint8_t status)
{
    latest_location.latitude_degrees = 0.0f;
    latest_location.longitude_degrees = 0.0f;
    latest_location.status = status;

    std::memset(&latest_reference, 0, sizeof(latest_reference));
    latest_reference.valid = false;
    latest_reference.status = status;
}

void publish_location_locked(
    float latitude_degrees,
    float longitude_degrees,
    uint8_t status)
{
    latest_location.latitude_degrees = latitude_degrees;
    latest_location.longitude_degrees = longitude_degrees;
    latest_location.status = status;
}

bool is_inside_brazil(double latitude_degrees, double longitude_degrees)
{
    if (latitude_degrees < -34.0 || latitude_degrees > 6.0 ||
        longitude_degrees < -75.0 || longitude_degrees > -33.0) {
        return false;
    }

    bool inside = false;
    size_t previous = sizeof(BRAZIL_GEOFENCE) / sizeof(BRAZIL_GEOFENCE[0]) - 1U;

    for (size_t current = 0U;
         current < sizeof(BRAZIL_GEOFENCE) / sizeof(BRAZIL_GEOFENCE[0]);
         previous = current++) {
        const geo_point_t &first = BRAZIL_GEOFENCE[current];
        const geo_point_t &second = BRAZIL_GEOFENCE[previous];
        const bool crosses_latitude =
            (first.latitude_degrees > latitude_degrees) !=
            (second.latitude_degrees > latitude_degrees);

        if (crosses_latitude &&
            longitude_degrees <
                (second.longitude_degrees - first.longitude_degrees) *
                    (latitude_degrees - first.latitude_degrees) /
                    (second.latitude_degrees - first.latitude_degrees) +
                    first.longitude_degrees) {
            inside = !inside;
        }
    }

    return inside;
}

void wait_for_next_prediction()
{
    const rtems_interval ticks_per_second = rtems_clock_get_ticks_per_second();
    const rtems_interval one_second_ticks =
        ticks_per_second == 0U ? 1U : ticks_per_second;

    for (rtems_interval elapsed_seconds = 0U;
         elapsed_seconds < ORBIT_PREDICTION_PERIOD_SECONDS;
         ++elapsed_seconds) {
        watchdog_register_heartbeat(WDOG_TASK_ORBT);
        if (orbit_force_recompute) {
            orbit_force_recompute = false;
            return;
        }
        (void) rtems_task_wake_after(one_second_ticks);
    }
    watchdog_register_heartbeat(WDOG_TASK_ORBT);
    orbit_force_recompute = false;
}

} // namespace

extern "C" bool orbit_tle_verify_checksum(
    const char line[ORBIT_PREDICTION_TLE_LINE_LENGTH])
{
    if (!line) {
        return false;
    }

    uint32_t sum = 0U;
    for (size_t i = 0U; i < ORBIT_PREDICTION_TLE_LINE_LENGTH - 1U; ++i) {
        const char ch = line[i];
        if (ch >= '0' && ch <= '9') {
            sum += static_cast<uint32_t>(ch - '0');
        } else if (ch == '-') {
            sum += 1U;
        }
    }

    const char expected = static_cast<char>('0' + (sum % 10U));
    return line[ORBIT_PREDICTION_TLE_LINE_LENGTH - 1U] == expected;
}

extern "C" bool orbit_unix_to_rtems_tod(
    uint32_t unix_seconds,
    rtems_time_of_day *tod)
{
    if (!tod) {
        return false;
    }

    /* Howard Hinnant's civil-from-days algorithm (allocation-free, exact leap years). */
    const uint32_t days_since_epoch = unix_seconds / 86400U;
    const uint32_t seconds_of_day = unix_seconds % 86400U;

    const int64_t z = static_cast<int64_t>(days_since_epoch) + 719468LL;
    const int64_t era = (z >= 0 ? z : z - 146096LL) / 146097LL;
    const uint64_t doe = static_cast<uint64_t>(z - era * 146097LL);
    const uint64_t yoe =
        (doe - doe / 1460ULL + doe / 36524ULL - doe / 146096ULL) / 365ULL;
    int64_t y = static_cast<int64_t>(yoe) + era * 400LL;
    const uint64_t doy = doe - (365ULL * yoe + yoe / 4ULL - yoe / 100ULL);
    const uint64_t mp = (5ULL * doy + 2ULL) / 153ULL;
    const uint64_t d = doy - (153ULL * mp + 2ULL) / 5ULL + 1ULL;
    const uint64_t m = (mp < 10ULL) ? (mp + 3ULL) : (mp - 9ULL);
    y += (m <= 2ULL) ? 1LL : 0LL;

    tod->year = static_cast<uint32_t>(y);
    tod->month = static_cast<uint32_t>(m);
    tod->day = static_cast<uint32_t>(d);
    tod->hour = seconds_of_day / 3600U;
    tod->minute = (seconds_of_day % 3600U) / 60U;
    tod->second = seconds_of_day % 60U;
    tod->ticks = 0U;
    return true;
}

extern "C" bool orbit_rtems_tod_to_unix(
    const rtems_time_of_day *tod,
    uint64_t *unix_seconds)
{
    if (!tod || !unix_seconds ||
        tod->year < 1970U || tod->month < 1U || tod->month > 12U ||
        tod->day < 1U || tod->day > 31U ||
        tod->hour > 23U || tod->minute > 59U || tod->second > 59U) {
        return false;
    }

    int64_t y = static_cast<int64_t>(tod->year) - (tod->month <= 2U ? 1LL : 0LL);
    const int64_t era = (y >= 0 ? y : y - 399LL) / 400LL;
    const uint64_t yoe = static_cast<uint64_t>(y - era * 400LL);
    const uint64_t m = static_cast<uint64_t>(tod->month);
    const uint64_t doy =
        (153ULL * (m > 2ULL ? (m - 3ULL) : (m + 9ULL)) + 2ULL) / 5ULL +
        static_cast<uint64_t>(tod->day) - 1ULL;
    const uint64_t doe = yoe * 365ULL + yoe / 4ULL - yoe / 100ULL + doy;
    const int64_t days = era * 146097LL + static_cast<int64_t>(doe) - 719468LL;

    if (days < 0) {
        return false;
    }

    *unix_seconds = static_cast<uint64_t>(days) * 86400ULL +
        static_cast<uint64_t>(tod->hour) * 3600ULL +
        static_cast<uint64_t>(tod->minute) * 60ULL +
        static_cast<uint64_t>(tod->second);
    return true;
}

extern "C" bool orbit_prediction_set_unix_time(uint32_t unix_seconds)
{
    if (unix_seconds < ORBIT_PREDICTION_MIN_UNIX_TIME) {
        return false;
    }

    rtems_time_of_day tod = {};
    if (!orbit_unix_to_rtems_tod(unix_seconds, &tod)) {
        return false;
    }

    if (rtems_clock_set(&tod) != RTEMS_SUCCESSFUL) {
        return false;
    }

    orbit_force_recompute = true;
    return true;
}

extern "C" bool orbit_prediction_set_tle(
    const char line_1[ORBIT_PREDICTION_TLE_LINE_LENGTH],
    const char line_2[ORBIT_PREDICTION_TLE_LINE_LENGTH])
{
    if (!line_1 || !line_2) {
        return false;
    }

    char buf_1[ORBIT_PREDICTION_TLE_LINE_LENGTH + 1U];
    char buf_2[ORBIT_PREDICTION_TLE_LINE_LENGTH + 1U];
    std::memcpy(buf_1, line_1, ORBIT_PREDICTION_TLE_LINE_LENGTH);
    std::memcpy(buf_2, line_2, ORBIT_PREDICTION_TLE_LINE_LENGTH);
    buf_1[ORBIT_PREDICTION_TLE_LINE_LENGTH] = '\0';
    buf_2[ORBIT_PREDICTION_TLE_LINE_LENGTH] = '\0';

    if (buf_1[0] != '1' || buf_2[0] != '2' ||
        !orbit_tle_verify_checksum(buf_1) ||
        !orbit_tle_verify_checksum(buf_2)) {
        return false;
    }

    if (!lock_orbit()) {
        return false;
    }

    const uint8_t next_slot = static_cast<uint8_t>(active_tle_slot ^ 1U);
    tle_slot_t &slot = tle_slots[next_slot];
    std::memset(&slot, 0, sizeof(slot));

    const predict_orbital_elements_t *const parsed = predict_parse_tle(
        &slot.elements,
        &slot.sgp4,
        &slot.sdp4,
        buf_1,
        buf_2);

    if (!parsed) {
        unlock_orbit();
        return false;
    }

    active_tle_slot = next_slot;
    has_valid_tle = true;
    was_inside_brazil = false;
    orbit_force_recompute = true;
    unlock_orbit();
    return true;
}

extern "C" rtems_status_code orbit_prediction_init(void)
{
    if (location_lock == RTEMS_ID_NONE) {
        const rtems_status_code status = rtems_semaphore_create(
            rtems_build_name('O', 'R', 'B', 'L'),
            1U,
            RTEMS_BINARY_SEMAPHORE | RTEMS_PRIORITY | RTEMS_INHERIT_PRIORITY,
            0U,
            &location_lock);
        if (status != RTEMS_SUCCESSFUL) {
            return status;
        }
    }

    /* Load optional compile-time mission TLE if provided via CMake. */
    if (is_compile_time_tle_configured()) {
        (void) orbit_prediction_set_tle(
            ORBIT_PREDICTION_TLE_LINE_1,
            ORBIT_PREDICTION_TLE_LINE_2);
    }

    return RTEMS_SUCCESSFUL;
}

extern "C" bool orbit_prediction_get_latest(
    float *latitude_degrees,
    float *longitude_degrees,
    uint8_t *status)
{
    if (!latitude_degrees || !longitude_degrees || !status) {
        return false;
    }

    *latitude_degrees = 0.0f;
    *longitude_degrees = 0.0f;
    *status = ORBIT_PREDICTION_STATUS_UNAVAILABLE;

    if (!lock_orbit()) {
        return false;
    }

    *latitude_degrees = latest_location.latitude_degrees;
    *longitude_degrees = latest_location.longitude_degrees;
    *status = latest_location.status;
    unlock_orbit();

    return *status == ORBIT_PREDICTION_STATUS_VALID ||
        *status == ORBIT_PREDICTION_STATUS_INSIDE_BRAZIL;
}

extern "C" bool orbit_prediction_get_reference(orbit_reference_t *out)
{
    if (!out) {
        return false;
    }

    std::memset(out, 0, sizeof(*out));
    out->status = ORBIT_PREDICTION_STATUS_UNAVAILABLE;

    if (!lock_orbit()) {
        return false;
    }

    *out = latest_reference;
    unlock_orbit();
    return out->valid;
}

extern "C" bool orbit_prediction_step_once(void)
{
    if (!lock_orbit()) {
        return false;
    }

    if (!has_valid_tle) {
        was_inside_brazil = false;
        publish_invalid_locked(ORBIT_PREDICTION_STATUS_INVALID_TLE);
        unlock_orbit();
        return false;
    }

    uint64_t unix_time = 0U;
    if (!current_unix_time(&unix_time)) {
        was_inside_brazil = false;
        publish_invalid_locked(ORBIT_PREDICTION_STATUS_INVALID_TIME);
        unlock_orbit();
        return false;
    }

    struct predict_position position = {};
    const predict_orbital_elements_t *const elements =
        &tle_slots[active_tle_slot].elements;
    const predict_julian_date_t julian_utc = julian_from_timestamp(unix_time);

    if (predict_orbit(
            elements,
            &position,
            julian_utc) != 0 ||
        position.decayed ||
        !std::isfinite(position.latitude) ||
        !std::isfinite(position.longitude) ||
        !std::isfinite(position.position[0]) ||
        !std::isfinite(position.position[1]) ||
        !std::isfinite(position.position[2]) ||
        !std::isfinite(position.velocity[0]) ||
        !std::isfinite(position.velocity[1]) ||
        !std::isfinite(position.velocity[2])) {
        was_inside_brazil = false;
        publish_invalid_locked(ORBIT_PREDICTION_STATUS_PROPAGATION_ERROR);
        unlock_orbit();
        return false;
    }

    const float latitude_degrees = static_cast<float>(
        position.latitude * RADIANS_TO_DEGREES);
    const float longitude_degrees = static_cast<float>(
        position.longitude * RADIANS_TO_DEGREES);
    const bool is_now_inside_brazil =
        is_inside_brazil(latitude_degrees, longitude_degrees);
    const uint8_t status = is_now_inside_brazil
        ? ORBIT_PREDICTION_STATUS_INSIDE_BRAZIL
        : ORBIT_PREDICTION_STATUS_VALID;

    /* Compute inertial Sun unit vector from satellite to Sun in ECI. */
    double solar_eci_km[3] = {0.0, 0.0, 0.0};
    sun_predict(julian_utc, solar_eci_km);
    const double rel_sun[3] = {
        solar_eci_km[0] - position.position[0],
        solar_eci_km[1] - position.position[1],
        solar_eci_km[2] - position.position[2]
    };
    const double rel_sun_norm = std::sqrt(
        rel_sun[0] * rel_sun[0] +
        rel_sun[1] * rel_sun[1] +
        rel_sun[2] * rel_sun[2]);

    float sun_eci_unit[3] = {0.0f, 0.0f, 0.0f};
    const bool sun_ok = std::isfinite(rel_sun_norm) && rel_sun_norm > 1.0e3;
    if (sun_ok) {
        sun_eci_unit[0] = static_cast<float>(rel_sun[0] / rel_sun_norm);
        sun_eci_unit[1] = static_cast<float>(rel_sun[1] / rel_sun_norm);
        sun_eci_unit[2] = static_cast<float>(rel_sun[2] / rel_sun_norm);
    }

    /* Compute official IGRF-14 (2025.0 + SV) geomagnetic field in ECI (Tesla). */
    const double gmst_rad = ThetaG_JD(julian_utc);
    const double decimal_year = IGRF14_EPOCH_YEAR +
        (static_cast<double>(unix_time) - UNIX_EPOCH_2025_0_S) /
            SECONDS_PER_JULIAN_YEAR;
    float b_eci_tesla[3] = {0.0f, 0.0f, 0.0f};
    const bool igrf_ok = igrf14_compute_eci_tesla(
        position.position,
        gmst_rad,
        decimal_year,
        b_eci_tesla);

    const bool entered_brazil = is_now_inside_brazil && !was_inside_brazil;
    was_inside_brazil = is_now_inside_brazil;
    publish_location_locked(latitude_degrees, longitude_degrees, status);

    latest_reference.valid = sun_ok && igrf_ok;
    latest_reference.eclipsed = (position.eclipsed != 0);
    latest_reference.status = status;
    latest_reference.unix_time_s = unix_time;
    latest_reference.latitude_degrees = latitude_degrees;
    latest_reference.longitude_degrees = longitude_degrees;
    latest_reference.altitude_km = static_cast<float>(position.altitude);
    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        latest_reference.r_eci_km[axis] = static_cast<float>(position.position[axis]);
        latest_reference.v_eci_km_s[axis] = static_cast<float>(position.velocity[axis]);
        latest_reference.sun_eci_unit[axis] = sun_eci_unit[axis];
        latest_reference.b_eci_tesla[axis] = b_eci_tesla[axis];
    }

    unlock_orbit();

    if (entered_brazil) {
        /* Intentionally no receiver or action is attached to this event. */
        (void) rtems_event_send(
            RTEMS_SELF,
            ORBIT_PREDICTION_EVENT_ENTERED_BRAZIL);
    }

    return true;
}

extern "C" rtems_task orbit_prediction_task(rtems_task_argument argument)
{
    (void) argument;

    while (true) {
        (void) orbit_prediction_step_once();
        wait_for_next_prediction();
    }
}
