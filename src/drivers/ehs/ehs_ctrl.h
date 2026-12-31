/*
 * ehs_ctrl.h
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
 * \brief EHS control GPIO driver (PC7 enable_ehs, PC8 boot_ehs) on J6.
 *        Both outputs are initialised safely LOW at boot.
 */

#ifndef EHS_CTRL_H
#define EHS_CTRL_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Initialises PC7 (enable_ehs) and PC8 (boot_ehs) as push-pull outputs, LOW. */
bool ehs_init(void);

/* Updates enable_ehs (PC7) and boot_ehs (PC8) outputs. */
void ehs_set_state(bool enable, bool boot);

/* Reads the commanded EHS output state (thread-safe). */
void ehs_get_state(bool *enable_out, bool *boot_out);

/* Weak hardware hooks (overridable in host unit tests). */
void ehs_hw_init(void);
void ehs_hw_write_pins(bool enable, bool boot);

#ifdef __cplusplus
}
#endif

#endif /* EHS_CTRL_H */
