/*
 * debug_uart2.h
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
 * \brief Optional bench-only debug UART helper on USART2 (PD5 TX / PD6 RX, AF07).
 *        Compiles to no-ops unless ADCS_ENABLE_DEBUG_CONSOLE is defined.
 */

#ifndef DEBUG_UART2_H
#define DEBUG_UART2_H

#include <stddef.h>
#include <stdint.h>

#ifndef ADCS_DEBUG_UART_BAUD_RATE
#define ADCS_DEBUG_UART_BAUD_RATE 115200UL
#endif

#ifdef __cplusplus
extern "C" {
#endif

void debug_uart2_init(void);
void debug_uart2_write(const char *str);

#ifdef __cplusplus
}
#endif

#endif /* DEBUG_UART2_H */
