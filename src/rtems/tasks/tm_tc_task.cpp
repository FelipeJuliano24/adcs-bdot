/*
 * tm_tc_task.cpp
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
 * \brief OBDH TM/TC communication task (CSP v1 over CAN/CFP via MCP2515 on SPI4).
 *
 * Sole owner of the OBDH CAN link in both directions:
 *   - RX (TC): services MCP2515 interrupts (EXTI3 / periodic poll), reassembles
 *     29-bit CFP fragments into CSP packets, and dispatches telecommands and
 *     on-demand HK/TM requests via csp_node_handle_packet().
 *   - TX (TM): drains queue_tx (populated by housekeeping_task, CSP replies,
 *     and link/parser error events), fragments via CFP, and transmits on CAN.
 */

#include "tm_tc_task.h"

#include <rtems.h>

#include "../../drivers/can/mcp2515.h"
#include "../../drivers/telemetry/adcs_telemetry.h"
#include "../../csp/csp_cfp.h"
#include "../../csp/csp_codec.h"
#include "../../csp/csp_node.h"
#include "../../csp/csp_packet.h"
#include "watchdogtask.h"
#include "../queues/queues.h"

namespace {

constexpr rtems_interval CAN_REINIT_RETRY_TICKS = 1000U;
constexpr rtems_interval CAN_WORKER_POLL_TICKS = 10U;

/* Owned exclusively by tm_tc_task; kept off the task stack. */
csp_cfp_ctx_t cfp_ctx;
csp_packet_t rx_packet;
csp_packet_t tx_packet;

void report_receive_error(int error, uint16_t received_size)
{
    csp_packet_t error_packet;

    adcs_build_parser_error_telemetry(&error_packet, error, received_size);
    (void) adcs_send_telemetry(&error_packet);
}

void report_link_error(const mcp2515_diagnostics_t &diagnostics)
{
    if (diagnostics.flags == 0U && diagnostics.dropped_frames == 0U) {
        return;
    }

    csp_packet_t error_packet;
    adcs_build_uart_link_error_telemetry(
        &error_packet,
        diagnostics.flags,
        diagnostics.dropped_frames);
    (void) adcs_send_telemetry(&error_packet);
}

void receive_tc_frames()
{
    mcp2515_service_interrupts();

    const uint32_t now = static_cast<uint32_t>(rtems_clock_get_ticks_since_boot());
    can_frame_t frame{};

    while (mcp2515_read_frame(&frame)) {
        switch (csp_cfp_rx_push(&cfp_ctx, &frame, now, &rx_packet)) {

            case CSP_CFP_RX_COMPLETE:
                csp_node_handle_packet(&rx_packet);
                break;

            case CSP_CFP_RX_ERROR:
                report_receive_error(cfp_ctx.last_error, cfp_ctx.last_error_size);
                break;

            case CSP_CFP_RX_NONE:
            default:
                break;
        }
    }

    if (csp_cfp_purge_expired(&cfp_ctx, now) > 0U) {
        report_receive_error(CSP_PARSE_ERROR_TRANSPORT, 0U);
    }
}

void flush_rx_and_diagnostics()
{
    receive_tc_frames();

    mcp2515_diagnostics_t diagnostics{};
    mcp2515_take_diagnostics(&diagnostics);
    report_link_error(diagnostics);
}

void transmit_pending_tm()
{
    size_t received_size = 0U;

    while (rtems_message_queue_receive(
               queue_tx,
               &tx_packet,
               &received_size,
               RTEMS_NO_WAIT,
               0U) == RTEMS_SUCCESSFUL) {
        if (received_size == sizeof(tx_packet)) {
            (void) csp_cfp_tx(&cfp_ctx, &tx_packet, mcp2515_send_frame);
        }

        /* Keep RX responsive and heartbeat fresh during multi-packet bursts. */
        watchdog_register_heartbeat(WDOG_TASK_TMTC);
        flush_rx_and_diagnostics();
    }
}

} // namespace

extern "C" rtems_task tm_tc_task(rtems_task_argument argument)
{
    (void) argument;

    rtems_status_code init_status = RTEMS_UNSATISFIED;
    while (init_status != RTEMS_SUCCESSFUL) {
        watchdog_register_heartbeat(WDOG_TASK_TMTC);
        init_status = mcp2515_init(rtems_task_self());
        if (init_status != RTEMS_SUCCESSFUL) {
            (void) rtems_task_wake_after(CAN_REINIT_RETRY_TICKS);
        }
    }

    csp_cfp_init(&cfp_ctx);

    while (true) {
        watchdog_register_heartbeat(WDOG_TASK_TMTC);

        rtems_event_set events = 0U;
        (void) rtems_event_receive(
            OBDH_CAN_RX_EVENT,
            RTEMS_EVENT_ANY | RTEMS_WAIT,
            CAN_WORKER_POLL_TICKS,
            &events);

        flush_rx_and_diagnostics();
        transmit_pending_tm();
    }
}
