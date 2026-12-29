#include "tm_tc_task.h"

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

/* Owned exclusively by tm_tc_task; kept off its stack. */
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

void receive_tc_frames()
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

void transmit_tm_packet(const csp_packet_t *packet)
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

void flush_rx_and_diagnostics()
{
    receive_tc_frames();

    obdh_uart_rx_diagnostics_t diagnostics = {};
    obdh_uart_take_rx_diagnostics(&diagnostics);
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
            transmit_tm_packet(&tx_packet);
        }

        /* Keep RX responsive and heartbeat fresh during multi-packet bursts. */
        watchdog_register_heartbeat(WDOG_TASK_TMTC);
        flush_rx_and_diagnostics();
    }
}

} // namespace

/*
 * OBDH TM/TC communication task (CSP v1 over KISS on USART3).
 *
 * Sole owner of the OBDH UART link in both directions:
 *   - RX (TC): drains ISR-buffered bytes, decodes KISS/CSP frames, and
 *     dispatches telecommands and on-demand HK/TM requests via csp_node.
 *   - TX (TM): drains queue_tx (populated by housekeeping_task, CSP replies,
 *     and link/parser error events), encodes CSP+KISS, and writes to USART3.
 */
extern "C" rtems_task tm_tc_task(rtems_task_argument argument)
{
    (void) argument;

    rtems_status_code init_status = RTEMS_UNSATISFIED;
    while (init_status != RTEMS_SUCCESSFUL) {
        watchdog_register_heartbeat(WDOG_TASK_TMTC);
        init_status = obdh_uart_init(rtems_task_self());
        if (init_status != RTEMS_SUCCESSFUL) {
            /* USART3 is the CSP link; never emit console bytes on this port. */
            (void) rtems_task_wake_after(UART_REINITIALISATION_TICKS);
        }
    }

    csp_kiss_decoder_reset(&kiss_decoder);

    while (true) {
        watchdog_register_heartbeat(WDOG_TASK_TMTC);

        rtems_event_set events = 0U;
        (void) rtems_event_receive(
            OBDH_UART_RX_EVENT,
            RTEMS_EVENT_ANY | RTEMS_WAIT,
            UART_WORKER_TICKS,
            &events);

        flush_rx_and_diagnostics();
        transmit_pending_tm();
    }
}
