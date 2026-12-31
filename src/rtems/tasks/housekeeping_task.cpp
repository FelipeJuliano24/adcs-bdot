/*
 * housekeeping_task.cpp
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

#include <rtems.h>
#include <stdint.h>
#include <stdbool.h>

#include "housekeeping_task.h"
#include "watchdogtask.h"

#include "../../csp/csp_packet.h"
#include "../../drivers/telemetry/adcs_telemetry.h"

// --------------------------------------
// TASK HOUSEKEEPING (unica produtora periodica de TM/HK)
// --------------------------------------
static inline void send_pkt(const csp_packet_t *pkt)
{
    /* Unsolicited CSP packets addressed to the OBDH; dropped if queue is full. */
    (void) adcs_send_telemetry(pkt);
}

extern "C" rtems_task housekeeping_task(rtems_task_argument arg)
{
    (void) arg;

    const rtems_interval ticks_per_second = rtems_clock_get_ticks_per_second();
    const rtems_interval step_ticks =
        (ticks_per_second >= 10U) ? (ticks_per_second / 10U) : 1U; /* 100 ms base step */

    csp_packet_t pkt;
    uint32_t tick = 1U;

    while (1) {
        watchdog_register_heartbeat(WDOG_TASK_HKEP);

        /* 1 Hz sensor, quaternion, B-dot, CSS & RW telemetry (staggered across 100 ms slots). */
        if (tick % 10U == 0U) {
            if (check_telemetry(&pkt, false, ADCS_TM_GYRO) == 0)
                send_pkt(&pkt);
        }

        if (tick % 10U == 2U) {
            if (check_telemetry(&pkt, false, ADCS_TM_BFIELD) == 0)
                send_pkt(&pkt);
        }

        if (tick % 10U == 3U) {
            if (check_telemetry(&pkt, false, ADCS_TM_QUATERNION) == 0)
                send_pkt(&pkt);
        }

        if (tick % 10U == 4U) {
            /* CSS is sampled at 10 Hz by attitude_determination_task; HK reads cache. */
            if (check_telemetry(&pkt, false, ADCS_TM_SUN) == 0)
                send_pkt(&pkt);
        }

        if (tick % 10U == 5U) {
            if (check_telemetry(&pkt, false, ADCS_TM_BDOT) == 0)
                send_pkt(&pkt);
        }

        if (tick % 10U == 7U) {
            if (check_telemetry(&pkt, false, ADCS_TM_RW) == 0)
                send_pkt(&pkt);
        }

        /* 0.2 Hz (every 5 s) detailed attitude determination & pointing telemetry. */
        if (tick % 50U == 8U) {
            if (check_telemetry(&pkt, false, ADCS_TM_ATTITUDE) == 0)
                send_pkt(&pkt);
        }

        /* 0.1 Hz (every 10 s) housekeeping & control mode reports (staggered off 1 Hz slots). */
        if (tick % 100U == 1U) {
            if (check_telemetry(&pkt, true, HK_ADCS_STATUS) == 0)
                send_pkt(&pkt);
        }

        if (tick % 100U == 11U) {
            if (check_telemetry(&pkt, false, ADCS_TM_CONTROL_MODE) == 0)
                send_pkt(&pkt);
        }

        if (tick % 100U == 26U) {
            if (check_telemetry(&pkt, true, HK_ADCS_TEMPERATURE) == 0)
                send_pkt(&pkt);
        }

        if (tick % 100U == 51U) {
            if (check_telemetry(&pkt, true, HK_ADCS_POWER) == 0)
                send_pkt(&pkt);
        }

        if (tick % 100U == 76U) {
            if (check_telemetry(&pkt, true, HK_ADCS_FAULTS) == 0)
                send_pkt(&pkt);
        }

        tick++;
        if (tick >= 1000U) tick = 0U;

        (void) rtems_task_wake_after(step_ticks);
    }
}
