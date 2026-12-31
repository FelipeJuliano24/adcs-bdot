/*
 * csp_node.h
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

#ifndef CSP_NODE_H
#define CSP_NODE_H

#include <stdint.h>

#include "csp_packet.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Routes a decoded/reassembled CSP v1 packet (e.g. from CAN/CFP) by
 * destination port and queues any reply on queue_tx.  Must run in task context.
 */
void csp_node_handle_packet(const csp_packet_t *request);

/*
 * Decodes one raw CSP frame ([header | data | CRC32]), routes it by
 * destination port and queues any reply.  Must run in task context.
 */
void csp_node_handle_frame(const uint8_t *frame, uint16_t size);

/* Weak Cortex-M4 SCB->AIRCR SYSRESETREQ hook (overridable in host tests). */
void adcs_hw_system_reset(void);

#ifdef __cplusplus
}
#endif

#endif /* CSP_NODE_H */
