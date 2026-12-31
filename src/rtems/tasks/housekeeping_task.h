/*
 * housekeeping_task.h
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

#ifndef HOUSEKEEPING_TASK_H
#define HOUSEKEEPING_TASK_H

#include <rtems.h>

#ifdef __cplusplus
extern "C" {
#endif

rtems_task housekeeping_task(rtems_task_argument argument);

#ifdef __cplusplus
}
#endif

#endif /* HOUSEKEEPING_TASK_H */
