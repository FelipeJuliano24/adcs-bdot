/*
 * tm_tc_task.h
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
