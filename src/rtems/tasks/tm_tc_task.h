#ifndef TM_TC_TASK_H
#define TM_TC_TASK_H

#include <rtems.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Bidirectional OBDH TM/TC communication task over USART3 (CSP v1 / KISS):
 * receives telecommands/requests from the OBDH and transmits telemetry/HK
 * packets queued on queue_tx.
 */
rtems_task tm_tc_task(rtems_task_argument argument);

#ifdef __cplusplus
}
#endif

#endif /* TM_TC_TASK_H */
