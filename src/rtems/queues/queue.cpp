/*
 * queue.cpp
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

#include "queues.h"

// Fila global de telemetria.
rtems_id queue_tx;

// construtor genérico
static rtems_id create_queue(
    char a, char b, char c, char d,
    uint32_t depth,
    size_t msg_size
) {
    rtems_id id;
    rtems_status_code status;

    status = rtems_message_queue_create(
        rtems_build_name(a, b, c, d),
        depth,
        msg_size,
        RTEMS_DEFAULT_ATTRIBUTES,
        &id
    );

    if (status != RTEMS_SUCCESSFUL) {
        return RTEMS_ID_NONE;
    }

    return id;
}

// inicialização centralizada
void queues_init(void) {

    // fila de pacotes CSP (struct)
    queue_tx = create_queue(
        'A','D','C','Q',
        10,
        sizeof(csp_packet_t)
    );

    if (queue_tx == RTEMS_ID_NONE) {
        /* No task can operate safely without the downlink queue. */
        while (1);
    }
}
