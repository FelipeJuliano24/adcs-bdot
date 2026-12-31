/*
 * watchdogtask.h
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
 * \brief Software task-heartbeat supervisor and STM32F4 IWDG hardware driver.
 *
 * Hardware registers follow STMicroelectronics RM0090 Section 21 (Independent
 * watchdog, IWDG) and Section 7.3.21 (RCC_CSR reset flags), sized for worst-case
 * LSI frequency tolerance (17..47 kHz, DS8626).
 */

#ifndef WATCHDOG_TASK_H
#define WATCHDOG_TASK_H

#include <stdbool.h>
#include <stdint.h>

#include <rtems.h>

typedef enum {
    WDOG_TASK_CTRL = 0,
    WDOG_TASK_TMTC = 1,
    WDOG_TASK_HKEP = 2,
    WDOG_TASK_ORBT = 3,
    WDOG_TASK_ADET = 4,
    WDOG_TASK_COUNT = 5
} wdog_task_id_t;

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Captures and clears STM32F4 RCC_CSR reset flags, seeds all task heartbeat
 * timestamps to the current boot tick, and starts the hardware IWDG.
 *
 * Safe to call once early in Init so boot hangs are also recovered by IWDG.
 */
void watchdog_init(void);

/*
 * Records a liveness heartbeat for a supervised task.  Non-blocking and safe
 * to call from any task context.
 */
void watchdog_register_heartbeat(wdog_task_id_t task_id);

/*
 * Evaluates whether all supervised tasks reported within their configured
 * deadlines at the given monotonic tick.  Writes a bitmask of expired tasks
 * (bit i corresponds to wdog_task_id_t i) when expired_mask_out is non-null.
 */
bool watchdog_check_all_alive(uint32_t now_ticks, uint32_t *expired_mask_out);

/* Returns raw RCC_CSR reset flags captured during watchdog_init() (bits 25..31). */
uint32_t watchdog_get_reset_flags(void);

/* Returns true if the previous MCU reset was triggered by the IWDG. */
bool watchdog_was_iwdg_reset(void);

/* Returns the latched expired-task bitmask (0 while all tasks are healthy). */
uint32_t watchdog_get_expired_mask(void);

/*
 * Low-priority supervisor task (priority 25).  Refreshes the IWDG only while
 * every task stays within its deadline; on expiration it commands torquers to
 * safe zero and lets the IWDG reset the MCU.
 */
rtems_task watchdog_task(rtems_task_argument argument);

/*
 * Hardware hooks (weak defaults drive STM32F4 IWDG/RCC registers per RM0090).
 * Can be overridden in host unit tests to verify supervision without MMIO.
 */
uint32_t watchdog_hw_read_and_clear_reset_flags(void);
void watchdog_hw_iwdg_start(uint32_t prescaler_code, uint32_t reload_value);
void watchdog_hw_iwdg_refresh(void);

#ifdef __cplusplus
}
#endif

#endif /* WATCHDOG_TASK_H */
