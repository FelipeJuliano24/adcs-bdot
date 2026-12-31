/*
 * csp_packet.h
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
 * \brief CubeSat Space Protocol (CSP v1) packet definition.
 *
 * Lightweight, dependency-free implementation of the CSP v1 network layer,
 * wire-compatible with libcsp 1.x nodes using the KISS interface.
 *
 * CSP v1 header (32 bits, transmitted big-endian):
 *
 *   31..30  priority
 *   29..25  source address        (0..31)
 *   24..20  destination address   (0..31)
 *   19..14  destination port      (0..63)
 *   13..8   source port           (0..63)
 *    7..4   reserved (zero)
 *    3      HMAC flag
 *    2      XTEA flag
 *    1      RDP flag
 *    0      CRC32 flag
 *
 * \author Felipe Costa Juliano <felipecostajuliano@live.com>
 *
 * \version 0.2
 *
 * \date 17/12/2026
 */

#ifndef CSP_PACKET_H
#define CSP_PACKET_H

#include <stdint.h>

#define CSP_HEADER_SIZE    4U
#define CSP_CRC32_SIZE     4U
#define CSP_MAX_DATA_SIZE  256U

/* Raw CSP frame carried by the link layer: header | data | CRC32. */
#define CSP_FRAME_MAX_SIZE (CSP_HEADER_SIZE + CSP_MAX_DATA_SIZE + CSP_CRC32_SIZE)

#define CSP_MAX_ADDRESS    31U
#define CSP_MAX_PORT       63U

/* Priorities (lower value = more urgent). */
#define CSP_PRIO_CRITICAL  0U
#define CSP_PRIO_HIGH      1U
#define CSP_PRIO_NORM      2U
#define CSP_PRIO_LOW       3U

/* Header flags. */
#define CSP_FCRC32         0x01U
#define CSP_FRDP           0x02U
#define CSP_FXTEA          0x04U
#define CSP_FHMAC          0x08U

/* Reserved CSP service ports (see libcsp csp_types.h). */
#define CSP_PORT_CMP       0U
#define CSP_PORT_PING      1U
#define CSP_PORT_PS        2U
#define CSP_PORT_MEMFREE   3U
#define CSP_PORT_REBOOT    4U
#define CSP_PORT_BUF_FREE  5U
#define CSP_PORT_UPTIME    6U

/* Standard libcsp 1.x reboot magic word (transmitted 32-bit big-endian). */
#define CSP_REBOOT_MAGIC   0x80078007U

typedef struct {
    uint8_t priority;
    uint8_t source;
    uint8_t destination;
    uint8_t source_port;
    uint8_t destination_port;
    uint8_t flags;
    uint16_t length;                 /* Number of valid bytes in data. */
    uint8_t data[CSP_MAX_DATA_SIZE];
} csp_packet_t;

#endif /* CSP_PACKET_H */
