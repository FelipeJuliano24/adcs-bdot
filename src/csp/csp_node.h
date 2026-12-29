#ifndef CSP_NODE_H
#define CSP_NODE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Decodes one raw CSP frame received from the OBDH link (already stripped of
 * KISS framing), routes it by destination port and queues any reply.
 * Must run in task context.
 */
void csp_node_handle_frame(const uint8_t *frame, uint16_t size);

/* Weak Cortex-M4 SCB->AIRCR SYSRESETREQ hook (overridable in host tests). */
void adcs_hw_system_reset(void);

#ifdef __cplusplus
}
#endif

#endif /* CSP_NODE_H */
