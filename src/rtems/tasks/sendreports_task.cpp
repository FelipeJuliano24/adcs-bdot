#include <rtems.h>

#include "../../drivers/uart/obdh_uart.h"
#include "../../drivers/telemetry/adcs_telemetry.h"
#include "../../csp/csp_codec.h"
#include "../../csp/csp_kiss.h"
#include "../../csp/csp_node.h"
#include "../../csp/csp_packet.h"
#include "watchdogtask.h"
#include "../queues/queues.h"

namespace {

constexpr rtems_interval UART_REINITIALISATION_TICKS = 1000U;
constexpr rtems_interval UART_WORKER_TICKS = 10U;

/* Owned exclusively by send_reports_task; kept off its stack. */
csp_kiss_decoder_t kiss_decoder;
csp_packet_t tx_packet;
uint8_t tx_frame[CSP_FRAME_MAX_SIZE];
uint8_t tx_kiss[CSP_KISS_ENCODED_MAX_SIZE];

void report_receive_error(int error, uint16_t received_size)
{
    csp_packet_t error_packet;

    adcs_build_parser_error_telemetry(&error_packet, error, received_size);
    (void) adcs_send_telemetry(&error_packet);
}

void report_link_error(const obdh_uart_rx_diagnostics_t &diagnostics)
{
    if (diagnostics.flags == 0U && diagnostics.dropped_bytes == 0U) {
        return;
    }

    csp_packet_t error_packet;
    adcs_build_uart_link_error_telemetry(
        &error_packet,
        diagnostics.flags,
        diagnostics.dropped_bytes);
    (void) adcs_send_telemetry(&error_packet);
}

void receive_obdh_telecommands()
{
    uint8_t byte = 0U;

    while (obdh_uart_read_byte(&byte)) {
        switch (csp_kiss_decoder_push(&kiss_decoder, byte)) {

            case CSP_KISS_RX_FRAME:
                csp_node_handle_frame(kiss_decoder.frame, kiss_decoder.length);
                break;

            case CSP_KISS_RX_ERROR:
                report_receive_error(CSP_PARSE_ERROR_TRANSPORT, kiss_decoder.length);
                break;

            case CSP_KISS_RX_NONE:
            default:
                break;
        }
    }
}

void transmit_packet(const csp_packet_t *packet)
{
    const uint16_t frame_size = csp_encode(packet, tx_frame, sizeof(tx_frame));
    if (frame_size == 0U) {
        return;
    }

    const uint16_t kiss_size = csp_kiss_encode(tx_frame, frame_size, tx_kiss, sizeof(tx_kiss));
    if (kiss_size != 0U) {
        (void) obdh_uart_write(tx_kiss, kiss_size);
    }
}

} // namespace

/*
 * OBDH CSP link task.
 *
 * Every producer (B-dot, housekeeping, CSP replies and parser errors) sends a
 * fully-addressed csp_packet_t to queue_tx.  This is the only UART
 * transmitter: it serialises each packet as a CSP v1 frame (header | data |
 * CRC32C) wrapped in KISS framing.  The USART RX ISR only buffers bytes and
 * signals this task, so KISS decoding, CSP routing and command execution never
 * run in interrupt context.
 */
extern "C" rtems_task send_reports_task(rtems_task_argument argument)
{
    (void) argument;

    rtems_status_code init_status = RTEMS_UNSATISFIED;
    while (init_status != RTEMS_SUCCESSFUL) {
        watchdog_register_heartbeat(WDOG_TASK_TMTX);
        init_status = obdh_uart_init(rtems_task_self());
        if (init_status != RTEMS_SUCCESSFUL) {
            /* USART3 is the CSP link; never emit console bytes on this port. */
            rtems_task_wake_after(UART_REINITIALISATION_TICKS);
        }
    }

    csp_kiss_decoder_reset(&kiss_decoder);

    while (true) {
        size_t received_size = 0U;

        watchdog_register_heartbeat(WDOG_TASK_TMTX);

        rtems_event_set events = 0U;
        const rtems_status_code event_status = rtems_event_receive(
            OBDH_UART_RX_EVENT,
            RTEMS_EVENT_ANY | RTEMS_WAIT,
            UART_WORKER_TICKS,
            &events);

        if (event_status == RTEMS_SUCCESSFUL &&
            (events & OBDH_UART_RX_EVENT) != 0U) {
            receive_obdh_telecommands();
        }

        obdh_uart_rx_diagnostics_t diagnostics = {};
        obdh_uart_take_rx_diagnostics(&diagnostics);
        report_link_error(diagnostics);

        const rtems_status_code queue_status = rtems_message_queue_receive(
            queue_tx,
            &tx_packet,
            &received_size,
            RTEMS_NO_WAIT,
            0U);

        if (queue_status == RTEMS_SUCCESSFUL && received_size == sizeof(tx_packet)) {
            transmit_packet(&tx_packet);
        }
    }
}
