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
