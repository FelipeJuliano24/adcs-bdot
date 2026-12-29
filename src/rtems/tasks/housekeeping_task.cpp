#include <rtems.h>
#include <stdint.h>
#include <stdbool.h>

#include "housekeeping_task.h"
#include "watchdogtask.h"

#include "../../csp/csp_packet.h"
#include "../../drivers/telemetry/adcs_telemetry.h"

// --------------------------------------
// TASK ADCS
// --------------------------------------
static inline void send_pkt(const csp_packet_t *pkt)
{
    /* Unsolicited CSP packets addressed to the OBDH; dropped if queue is full. */
    (void) adcs_send_telemetry(pkt);
}

extern "C" rtems_task housekeeping_task(rtems_task_argument arg)
{
    (void) arg;

    csp_packet_t pkt;
    uint32_t tick = 1;

    while (1) {
        watchdog_register_heartbeat(WDOG_TASK_HKEP);

        if (tick % 10 == 0) {
            if (check_telemetry(&pkt, false, ADCS_TM_GYRO) == 0)
                send_pkt(&pkt);
        }

        if (tick % 100 == 0) {
            if (check_telemetry(&pkt, true, HK_ADCS_STATUS) == 0)
                send_pkt(&pkt);
        }

        if (tick % 100 == 50) {
            if (check_telemetry(&pkt, true, HK_ADCS_POWER) == 0)
                send_pkt(&pkt);
        }

        if (tick % 100 == 75) {
            if (check_telemetry(&pkt, true, HK_ADCS_FAULTS) == 0)
                send_pkt(&pkt);
        }

        tick++;
        if (tick >= 1000) tick = 0;

        rtems_task_wake_after(10);
    }
}
