/*
 * mcp2515.h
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
 * \brief Microchip MCP2515 Stand-Alone CAN 2.0B Controller driver over SPI4.
 *
 * Official datasheet reference:
 *   - Microchip DS20001801K (MCP2515 Stand-Alone CAN Controller with SPI Interface):
 *       * Section 5.0  Bit Timing (CNF1/CNF2/CNF3, TQ = 2*(BRP+1)/Fosc)
 *       * Section 3/4  TX/RX Buffers & Acceptance Filters/Masks (29-bit EID)
 *       * Section 6.0  Error Detection (EFLG, TEC, REC, Bus-Off)
 *       * Table 11-1   Register Map
 *       * Table 12-1   SPI Instruction Set (RESET, READ, WRITE, LOAD TX, READ RX, RTS, BIT MODIFY)
 *   - Texas Instruments SLLS551 (SN65HVD230DR 3.3 V CAN Transceiver, up to 1 Mbps)
 */

#ifndef MCP2515_H
#define MCP2515_H

#include <stdbool.h>
#include <stdint.h>
#include <rtems.h>

#define OBDH_CAN_RX_EVENT RTEMS_EVENT_0

/* Diagnostic flags reported in ADCS_TM_LINK_ERROR (0x16). */
#define MCP2515_DIAG_EFLG_EWARN     (1UL << 0U)
#define MCP2515_DIAG_EFLG_RXWAR     (1UL << 1U)
#define MCP2515_DIAG_EFLG_TXWAR     (1UL << 2U)
#define MCP2515_DIAG_EFLG_RXEP      (1UL << 3U)
#define MCP2515_DIAG_EFLG_TXEP      (1UL << 4U)
#define MCP2515_DIAG_EFLG_TXBO      (1UL << 5U)
#define MCP2515_DIAG_EFLG_RX0OVR    (1UL << 6U)
#define MCP2515_DIAG_EFLG_RX1OVR    (1UL << 7U)
#define MCP2515_DIAG_MERRF          (1UL << 8U)
#define MCP2515_DIAG_SW_RX_OVERFLOW (1UL << 9U)
#define MCP2515_DIAG_TX_TIMEOUT     (1UL << 10U)
#define MCP2515_DIAG_BUS_RECOVERY   (1UL << 11U)

#define CAN_FRAME_MAX_DLC 8U

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t id;          /* 29-bit extended (or 11-bit standard) CAN ID */
    bool is_extended;
    bool is_rtr;
    uint8_t dlc;          /* 0..8 */
    uint8_t data[CAN_FRAME_MAX_DLC];
} can_frame_t;

typedef struct {
    uint32_t flags;
    uint32_t dropped_frames;
    uint8_t tec;
    uint8_t rec;
    uint8_t eflg;
} mcp2515_diagnostics_t;

/*
 * Computes MCP2515 CNF1/CNF2/CNF3 registers per DS20001801K Section 5.
 * Supports Fosc = 16 MHz (125k, 250k, 500k, 1M) and Fosc = 8 MHz (125k, 250k, 500k).
 */
bool mcp2515_compute_bit_timing(
    uint32_t fosc_hz,
    uint32_t bitrate_bps,
    uint8_t *cnf1_out,
    uint8_t *cnf2_out,
    uint8_t *cnf3_out);

/* Encodes/decodes 29-bit extended CAN ID into MCP2515 SIDH/SIDL/EID8/EID0 bytes. */
void mcp2515_encode_ext_id(uint32_t ext_id, bool set_exide, uint8_t regs[4]);
uint32_t mcp2515_decode_ext_id(const uint8_t regs[4], bool *is_extended_out);

/*
 * Initialises SPI4, resets MCP2515 via PC13 + SPI RESET, programs bit timing,
 * sets hardware acceptance filters for ADCS_CSP_ADDRESS & CSP_BROADCAST_ADDRESS,
 * enters Normal mode, and installs the EXTI3 (PE3) interrupt handler to wake
 * target_task with OBDH_CAN_RX_EVENT.
 */
rtems_status_code mcp2515_init(rtems_id target_task);

/*
 * Must be called in task context (never ISR!) whenever OBDH_CAN_RX_EVENT fires
 * or during periodic polling: drains RXB0/RXB1 into the SW ring buffer, clears
 * error interrupts, and executes Bus-Off recovery if TXBO is latched.
 */
void mcp2515_service_interrupts(void);

/* Pops one received CAN frame from the SW ring buffer. */
bool mcp2515_read_frame(can_frame_t *frame_out);

/* Transmits one CAN frame via the first available TX buffer (TXB0..TXB2). */
bool mcp2515_send_frame(const can_frame_t *frame);

/* Reads and clears latched diagnostic flags and dropped-frame count. */
void mcp2515_take_diagnostics(mcp2515_diagnostics_t *diag_out);

/* FDIR health indicators for HK_ADCS_FAULTS. */
bool mcp2515_is_healthy(void);
bool mcp2515_is_bus_off(void);

/* Weak hardware hooks (overridable in host unit tests). */
bool mcp2515_hw_gpio_irq_init(void (*isr_fn)(void *));
void mcp2515_hw_set_reset_pin(bool assert_low);
void mcp2515_hw_delay_ms(uint32_t ms);

#ifdef __cplusplus
}
#endif

#endif /* MCP2515_H */
