/*
 * adcs_csp.h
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

#ifndef ADCS_CSP_H
#define ADCS_CSP_H

/*
 * ADCS node definition on the CubeSat Space Protocol (CSP v1) network
 * (CAN/CFP over MCP2515 on SPI4).
 *
 * All values can be overridden at build time (e.g. -DADCS_CSP_ADDRESS=5) to
 * match the mission address/port plan agreed with the OBDH.
 *
 * Application payload convention (ports 10..13):
 *
 *   data[0]      message ID (HK_ADCS_*, ADCS_TM_* or ADCS_CMD_*)
 *   data[1..n]   message payload
 *
 * Request/response: the ADCS always replies from the port that received the
 * request to the requester's source address/port (standard CSP behaviour).
 * Periodic telemetry is sent unsolicited to ADCS_CSP_OBDH_ADDRESS.
 */

#include "csp_packet.h"

/* -------- Addresses -------- */
#ifndef ADCS_CSP_ADDRESS
#define ADCS_CSP_ADDRESS        4U
#endif

#ifndef ADCS_CSP_OBDH_ADDRESS
#define ADCS_CSP_OBDH_ADDRESS   1U
#endif

/* CSP v1 broadcast address: accepted, replies come from ADCS_CSP_ADDRESS. */
#define CSP_BROADCAST_ADDRESS   CSP_MAX_ADDRESS

/* -------- ADCS service ports (bound on the ADCS node) -------- */
#define ADCS_CSP_PORT_HK        10U   /* Housekeeping (request + periodic). */
#define ADCS_CSP_PORT_TM        11U   /* Attitude telemetry (request + periodic). */
#define ADCS_CSP_PORT_CMD       12U   /* Telecommands. */
#define ADCS_CSP_PORT_EVENT     13U   /* Link/parser error events (TX only). */

/* -------- OBDH destination ports for unsolicited ADCS packets -------- */
#ifndef ADCS_CSP_OBDH_HK_PORT
#define ADCS_CSP_OBDH_HK_PORT     ADCS_CSP_PORT_HK
#endif

#ifndef ADCS_CSP_OBDH_TM_PORT
#define ADCS_CSP_OBDH_TM_PORT     ADCS_CSP_PORT_TM
#endif

#ifndef ADCS_CSP_OBDH_EVENT_PORT
#define ADCS_CSP_OBDH_EVENT_PORT  ADCS_CSP_PORT_EVENT
#endif

/* -------- Application message layout -------- */
#define ADCS_MSG_ID_SIZE        1U
#define ADCS_MSG_MAX_PAYLOAD    (CSP_MAX_DATA_SIZE - ADCS_MSG_ID_SIZE)

/* Reply to an HK/TM request whose ID is unknown: [ADCS_MSG_ID_NACK][requested ID]. */
#define ADCS_MSG_ID_NACK        0xFFU

/* -------- Telecommands (port ADCS_CSP_PORT_CMD) -------- */
#define ADCS_CMD_SET_MODE           0x01U  /* [mode u8]: 0=SAFE..3=RW_TEST, 4=INERTIAL, 5=NADIR, 6=SUN. */
#define ADCS_CMD_SET_BDOT_GAIN      0x02U  /* [gain float32, native IEEE-754 LE]. */
#define ADCS_CMD_SET_BDOT_ENABLED   0x03U  /* [0 | 1]: 0=SAFE, 1=DETUMBLE. */
#define ADCS_CMD_SET_TIME           0x04U  /* [unix_utc_s u32 BE] (>= 2020-01-01). */
#define ADCS_CMD_SET_TLE            0x05U  /* [line1 69B][line2 69B] = 138B NORAD TLE. */
#define ADCS_CMD_SET_RW_CMD         0x06U  /* [rw_mode u8 (0..2)][cmd0..2 float32 LE] = 13B. */
#define ADCS_CMD_SET_EHS            0x07U  /* [enable u8 (0|1)][boot u8 (0|1)] = 2B. */
#define ADCS_CMD_CLEAR_MTQ_FAULTS   0x08U  /* [] = 0B: clears latched DRV8833 SW/HW faults. */
#define ADCS_CMD_SET_TARGET_QUAT    0x09U  /* [qw, qx, qy, qz float32 LE] = 16B: inertial target q_B2I. */
#define ADCS_CMD_SET_POINTING_GAINS 0x0AU  /* [kp_nm float32 LE][kd_nms float32 LE] = 8B. */
#define ADCS_CMD_SET_AUTO_POINTING  0x0BU  /* [enable u8 (0|1)][target_mode u8 (2|4|5|6)] = 2B. */

#define ADCS_CMD_SET_TIME_ARGS_SIZE           4U
#define ADCS_CMD_SET_TLE_LINE_SIZE            69U
#define ADCS_CMD_SET_TLE_ARGS_SIZE            (2U * ADCS_CMD_SET_TLE_LINE_SIZE)
#define ADCS_CMD_SET_RW_CMD_ARGS_SIZE         13U
#define ADCS_CMD_SET_EHS_ARGS_SIZE            2U
#define ADCS_CMD_CLEAR_MTQ_FAULTS_ARGS_SIZE   0U
#define ADCS_CMD_SET_TARGET_QUAT_ARGS_SIZE    16U
#define ADCS_CMD_SET_POINTING_GAINS_ARGS_SIZE 8U
#define ADCS_CMD_SET_AUTO_POINTING_ARGS_SIZE  2U

/* Command reply payload: [command ID][result]. */
#define ADCS_CMD_RESULT_OK                0x00U
#define ADCS_CMD_RESULT_UNKNOWN_COMMAND   0x01U
#define ADCS_CMD_RESULT_INVALID_LENGTH    0x02U
#define ADCS_CMD_RESULT_INVALID_ARGUMENT  0x03U

#endif /* ADCS_CSP_H */
