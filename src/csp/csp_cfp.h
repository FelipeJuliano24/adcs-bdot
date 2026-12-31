/*
 * csp_cfp.h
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
 * \brief CubeSat Space Protocol (CSP v1) CAN Fragmentation Protocol (CFP).
 *
 * Wire-compatible with libcsp 1.x (src/interfaces/csp_if_can.c):
 *
 * 29-bit CAN extended identifier layout:
 *   bits 28..24 : SRC    (5 bits) - CSP source node address
 *   bits 23..19 : DST    (5 bits) - CSP destination node address
 *   bit  18     : TYPE   (1 bit)  - 0 = CFP_BEGIN, 1 = CFP_MORE
 *   bits 17..10 : REMAIN (8 bits) - remaining CAN frames after this frame
 *   bits  9..0  : ID     (10 bits)- rolling session identifier
 *
 * CFP_BEGIN payload (6..8 bytes):
 *   bytes 0..3 : 32-bit CSP v1 header (big-endian)
 *   bytes 4..5 : 16-bit CSP data length (big-endian)
 *   bytes 6..7 : first 0..2 bytes of CSP payload
 *
 * CFP_MORE payload (1..8 bytes):
 *   continuation bytes of CSP payload
 */

#ifndef CSP_CFP_H
#define CSP_CFP_H

#include <stdbool.h>
#include <stdint.h>

#include "csp_packet.h"
#include "../drivers/can/mcp2515.h"

/* Set to 1 at build time if the OBDH expects end-to-end CSP_FCRC32 on TX. */
#ifndef CSP_CFP_APPEND_CRC32
#define CSP_CFP_APPEND_CRC32 0
#endif

/* Static reassembly session pool (zero dynamic memory allocation). */
#ifndef CSP_CFP_MAX_SESSIONS
#define CSP_CFP_MAX_SESSIONS 4U
#endif

/* Discard incomplete fragmented packets after 1000 ticks (1 s at 1 kHz). */
#ifndef CSP_CFP_SESSION_TIMEOUT_TICKS
#define CSP_CFP_SESSION_TIMEOUT_TICKS 1000U
#endif

/* 29-bit CFP CAN ID field macros (libcsp 1.x compatible). */
#define CFP_HOST_SIZE    5U
#define CFP_TYPE_SIZE    1U
#define CFP_REMAIN_SIZE  8U
#define CFP_ID_SIZE      10U

#define CFP_TYPE_BEGIN   0U
#define CFP_TYPE_MORE    1U

#define CFP_MAKE_SRC(v)    ((((uint32_t)(v)) & 0x1FUL) << 24U)
#define CFP_MAKE_DST(v)    ((((uint32_t)(v)) & 0x1FUL) << 19U)
#define CFP_MAKE_TYPE(v)   ((((uint32_t)(v)) & 0x01UL) << 18U)
#define CFP_MAKE_REMAIN(v) ((((uint32_t)(v)) & 0xFFUL) << 10U)
#define CFP_MAKE_ID(v)     (((uint32_t)(v)) & 0x3FFUL)

#define CFP_GET_SRC(id)    ((uint8_t)((((uint32_t)(id)) >> 24U) & 0x1FUL))
#define CFP_GET_DST(id)    ((uint8_t)((((uint32_t)(id)) >> 19U) & 0x1FUL))
#define CFP_GET_TYPE(id)   ((uint8_t)((((uint32_t)(id)) >> 18U) & 0x01UL))
#define CFP_GET_REMAIN(id) ((uint8_t)((((uint32_t)(id)) >> 10U) & 0xFFUL))
#define CFP_GET_ID(id)     ((uint16_t)(((uint32_t)(id)) & 0x3FFUL))

#define CFP_CONN_KEY_MASK  ((0x1FUL << 24U) | (0x1FUL << 19U) | 0x3FFUL)

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CSP_CFP_RX_NONE     = 0, /* Fragment buffered, waiting for more frames */
    CSP_CFP_RX_COMPLETE = 1, /* Full CSP packet reassembled into pkt_out */
    CSP_CFP_RX_ERROR    = 2  /* Malformed/corrupt/dropped fragment */
} csp_cfp_rx_status_t;

typedef struct {
    bool in_use;
    uint32_t conn_key;
    uint32_t last_tick;
    uint16_t expected_length;
    uint16_t rx_count;
    uint16_t expected_remain;
    uint32_t raw_header_be;
    csp_packet_t packet;
} csp_cfp_session_t;

typedef struct {
    csp_cfp_session_t sessions[CSP_CFP_MAX_SESSIONS];
    uint16_t next_tx_id;
    int last_error;
    uint16_t last_error_size;
} csp_cfp_ctx_t;

typedef bool (*csp_cfp_send_frame_fn)(const can_frame_t *frame);

void csp_cfp_init(csp_cfp_ctx_t *ctx);

/*
 * Fragments a CSP packet into 1..N extended CAN frames and transmits them
 * sequentially via send_fn.  Returns true if all frames were sent.
 */
bool csp_cfp_tx(
    csp_cfp_ctx_t *ctx,
    const csp_packet_t *pkt,
    csp_cfp_send_frame_fn send_fn);

/*
 * Pushes one received CAN frame into the static CFP reassembly pool.
 * On CSP_CFP_RX_COMPLETE, pkt_out holds a validated CSP packet (with optional
 * CSP_FCRC32 verified and stripped).  On CSP_CFP_RX_ERROR, ctx->last_error
 * contains a negative CSP_PARSE_ERROR_* code.
 */
csp_cfp_rx_status_t csp_cfp_rx_push(
    csp_cfp_ctx_t *ctx,
    const can_frame_t *frame,
    uint32_t now_ticks,
    csp_packet_t *pkt_out);

/* Frees any incomplete RX reassembly sessions older than CSP_CFP_SESSION_TIMEOUT_TICKS. */
uint32_t csp_cfp_purge_expired(csp_cfp_ctx_t *ctx, uint32_t now_ticks);

#ifdef __cplusplus
}
#endif

#endif /* CSP_CFP_H */
