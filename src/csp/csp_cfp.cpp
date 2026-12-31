/*
 * csp_cfp.cpp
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
 * \brief CSP v1 CAN Fragmentation Protocol (CFP) implementation (libcsp 1.x compatible).
 */

#include "csp_cfp.h"

#include <string.h>

#include "csp_codec.h"
#include "csp_crc32.h"

namespace {

constexpr uint8_t CFP_BEGIN_OVERHEAD = 6U; /* 4 B CSP header + 2 B CSP length */
constexpr uint8_t UNSUPPORTED_FLAGS = CSP_FHMAC | CSP_FXTEA | CSP_FRDP;

void put_u32_be(uint8_t *dst, uint32_t v)
{
    dst[0] = static_cast<uint8_t>(v >> 24U);
    dst[1] = static_cast<uint8_t>(v >> 16U);
    dst[2] = static_cast<uint8_t>(v >> 8U);
    dst[3] = static_cast<uint8_t>(v);
}

void put_u16_be(uint8_t *dst, uint16_t v)
{
    dst[0] = static_cast<uint8_t>(v >> 8U);
    dst[1] = static_cast<uint8_t>(v);
}

uint32_t get_u32_be(const uint8_t *src)
{
    return (static_cast<uint32_t>(src[0]) << 24U) |
           (static_cast<uint32_t>(src[1]) << 16U) |
           (static_cast<uint32_t>(src[2]) << 8U) |
           static_cast<uint32_t>(src[3]);
}

uint16_t get_u16_be(const uint8_t *src)
{
    return static_cast<uint16_t>(
        (static_cast<uint16_t>(src[0]) << 8U) | static_cast<uint16_t>(src[1]));
}

void free_session(csp_cfp_session_t *s)
{
    memset(s, 0, sizeof(*s));
}

csp_cfp_session_t *find_session(csp_cfp_ctx_t *ctx, uint32_t conn_key)
{
    for (uint32_t i = 0U; i < CSP_CFP_MAX_SESSIONS; ++i) {
        if (ctx->sessions[i].in_use && ctx->sessions[i].conn_key == conn_key) {
            return &ctx->sessions[i];
        }
    }
    return nullptr;
}

csp_cfp_session_t *alloc_session(csp_cfp_ctx_t *ctx, uint32_t conn_key, uint32_t now_ticks)
{
    for (uint32_t i = 0U; i < CSP_CFP_MAX_SESSIONS; ++i) {
        if (!ctx->sessions[i].in_use) {
            free_session(&ctx->sessions[i]);
            ctx->sessions[i].in_use = true;
            ctx->sessions[i].conn_key = conn_key;
            ctx->sessions[i].last_tick = now_ticks;
            return &ctx->sessions[i];
        }
    }
    return nullptr;
}

uint32_t compute_packet_crc32(uint32_t header_host, const uint8_t *data, uint16_t data_len)
{
#if CSP_CRC32_INCLUDE_HEADER
    uint8_t tmp[CSP_HEADER_SIZE + CSP_MAX_DATA_SIZE];
    put_u32_be(tmp, header_host);
    if (data_len > 0U) {
        memcpy(&tmp[CSP_HEADER_SIZE], data, data_len);
    }
    return csp_crc32_memory(tmp, static_cast<size_t>(CSP_HEADER_SIZE) + data_len);
#else
    (void) header_host;
    return csp_crc32_memory(data, data_len);
#endif
}

} // namespace

extern "C" void csp_cfp_init(csp_cfp_ctx_t *ctx)
{
    if (!ctx) {
        return;
    }
    memset(ctx, 0, sizeof(*ctx));
}

extern "C" bool csp_cfp_tx(
    csp_cfp_ctx_t *ctx,
    const csp_packet_t *pkt,
    csp_cfp_send_frame_fn send_fn)
{
    if (!ctx || !pkt || !send_fn || pkt->length > CSP_MAX_DATA_SIZE) {
        return false;
    }

    csp_packet_t work = *pkt;
#if CSP_CFP_APPEND_CRC32
    if (work.length > (CSP_MAX_DATA_SIZE - CSP_CRC32_SIZE)) {
        return false;
    }
    work.flags |= CSP_FCRC32;
    const uint32_t header_for_crc = csp_header_pack(&work);
    const uint32_t crc = compute_packet_crc32(header_for_crc, work.data, work.length);
    put_u32_be(&work.data[work.length], crc);
    work.length = static_cast<uint16_t>(work.length + CSP_CRC32_SIZE);
#endif

    const uint16_t cfp_id = static_cast<uint16_t>(ctx->next_tx_id & 0x3FFU);
    ctx->next_tx_id = static_cast<uint16_t>((ctx->next_tx_id + 1U) & 0x3FFU);

    const uint32_t csp_hdr = csp_header_pack(&work);
    const uint16_t total_len = work.length;
    /* libcsp 1.x formula: remain = (length + 6 - 1) / 8 (0 when length <= 2). */
    const uint8_t begin_remain = static_cast<uint8_t>(
        (static_cast<uint32_t>(total_len) + CFP_BEGIN_OVERHEAD - 1U) / 8U);

    can_frame_t frame{};
    frame.is_extended = true;
    frame.is_rtr = false;
    frame.id = CFP_MAKE_SRC(work.source) |
               CFP_MAKE_DST(work.destination) |
               CFP_MAKE_TYPE(CFP_TYPE_BEGIN) |
               CFP_MAKE_REMAIN(begin_remain) |
               CFP_MAKE_ID(cfp_id);

    const uint8_t first_avail = static_cast<uint8_t>(CAN_FRAME_MAX_DLC - CFP_BEGIN_OVERHEAD);
    const uint8_t first_bytes =
        (total_len <= first_avail) ? static_cast<uint8_t>(total_len) : first_avail;

    put_u32_be(&frame.data[0], csp_hdr);
    put_u16_be(&frame.data[4], total_len);
    if (first_bytes > 0U) {
        memcpy(&frame.data[CFP_BEGIN_OVERHEAD], work.data, first_bytes);
    }
    frame.dlc = static_cast<uint8_t>(CFP_BEGIN_OVERHEAD + first_bytes);

    if (!send_fn(&frame)) {
        return false;
    }

    uint16_t offset = first_bytes;
    while (offset < total_len) {
        const uint16_t left = static_cast<uint16_t>(total_len - offset);
        const uint8_t chunk = (left >= CAN_FRAME_MAX_DLC)
            ? CAN_FRAME_MAX_DLC
            : static_cast<uint8_t>(left);
        const uint16_t after = static_cast<uint16_t>(left - chunk);
        const uint8_t remain = static_cast<uint8_t>((after + 7U) / 8U);

        frame.id = CFP_MAKE_SRC(work.source) |
                   CFP_MAKE_DST(work.destination) |
                   CFP_MAKE_TYPE(CFP_TYPE_MORE) |
                   CFP_MAKE_REMAIN(remain) |
                   CFP_MAKE_ID(cfp_id);
        frame.dlc = chunk;
        memcpy(frame.data, &work.data[offset], chunk);

        if (!send_fn(&frame)) {
            return false;
        }
        offset = static_cast<uint16_t>(offset + chunk);
    }

    return true;
}

extern "C" csp_cfp_rx_status_t csp_cfp_rx_push(
    csp_cfp_ctx_t *ctx,
    const can_frame_t *frame,
    uint32_t now_ticks,
    csp_packet_t *pkt_out)
{
    if (!ctx || !frame || !pkt_out) {
        return CSP_CFP_RX_ERROR;
    }

    /* Ignore standard-ID frames and remote-request frames. */
    if (!frame->is_extended || frame->is_rtr || frame->dlc > CAN_FRAME_MAX_DLC) {
        return CSP_CFP_RX_NONE;
    }

    const uint32_t can_id = frame->id;
    const uint32_t conn_key = can_id & CFP_CONN_KEY_MASK;
    const uint8_t type = CFP_GET_TYPE(can_id);
    const uint8_t remain = CFP_GET_REMAIN(can_id);

    csp_cfp_session_t *session = find_session(ctx, conn_key);
    uint8_t payload_offset = 0U;

    if (type == CFP_TYPE_BEGIN) {
        if (frame->dlc < CFP_BEGIN_OVERHEAD) {
            if (session) {
                free_session(session);
            }
            ctx->last_error = CSP_PARSE_ERROR_FRAME_TOO_SHORT;
            ctx->last_error_size = frame->dlc;
            return CSP_CFP_RX_ERROR;
        }

        if (!session) {
            session = alloc_session(ctx, conn_key, now_ticks);
            if (!session) {
                ctx->last_error = CSP_PARSE_ERROR_TRANSPORT;
                ctx->last_error_size = frame->dlc;
                return CSP_CFP_RX_ERROR;
            }
        } else {
            /* Reuse slot if a previous session with same key was incomplete. */
            memset(&session->packet, 0, sizeof(session->packet));
        }

        const uint32_t csp_hdr = get_u32_be(&frame->data[0]);
        const uint16_t csp_len = get_u16_be(&frame->data[4]);

        if (csp_len > CSP_MAX_DATA_SIZE) {
            free_session(session);
            ctx->last_error = CSP_PARSE_ERROR_DATA_TOO_LARGE;
            ctx->last_error_size = csp_len;
            return CSP_CFP_RX_ERROR;
        }

        csp_header_unpack(csp_hdr, &session->packet);
        session->raw_header_be = csp_hdr;
        session->expected_length = csp_len;
        session->packet.length = csp_len;
        session->rx_count = 0U;
        session->expected_remain = static_cast<uint16_t>(remain) + 1U;
        session->last_tick = now_ticks;
        payload_offset = CFP_BEGIN_OVERHEAD;
    } else {
        if (!session) {
            ctx->last_error = CSP_PARSE_ERROR_TRANSPORT;
            ctx->last_error_size = frame->dlc;
            return CSP_CFP_RX_ERROR;
        }
        session->last_tick = now_ticks;
    }

    /* Validate strictly decreasing REMAIN counter (detects dropped CAN frames). */
    if (session->expected_remain == 0U ||
        static_cast<uint16_t>(remain) != (session->expected_remain - 1U)) {
        const uint16_t rx_so_far = session->rx_count;
        free_session(session);
        ctx->last_error = CSP_PARSE_ERROR_TRANSPORT;
        ctx->last_error_size = rx_so_far;
        return CSP_CFP_RX_ERROR;
    }
    --session->expected_remain;

    const uint16_t chunk_len = static_cast<uint16_t>(frame->dlc - payload_offset);
    if (static_cast<uint32_t>(session->rx_count) + chunk_len > session->expected_length) {
        const uint16_t total = static_cast<uint16_t>(session->rx_count + chunk_len);
        free_session(session);
        ctx->last_error = CSP_PARSE_ERROR_DATA_TOO_LARGE;
        ctx->last_error_size = total;
        return CSP_CFP_RX_ERROR;
    }

    if (chunk_len > 0U) {
        memcpy(&session->packet.data[session->rx_count],
               &frame->data[payload_offset],
               chunk_len);
        session->rx_count = static_cast<uint16_t>(session->rx_count + chunk_len);
    }

    if (session->rx_count < session->expected_length) {
        if (session->expected_remain == 0U) {
            /* Sender indicated last fragment but declared length was not reached. */
            const uint16_t got = session->rx_count;
            free_session(session);
            ctx->last_error = CSP_PARSE_ERROR_FRAME_TOO_SHORT;
            ctx->last_error_size = got;
            return CSP_CFP_RX_ERROR;
        }
        return CSP_CFP_RX_NONE;
    }

    /* Full length received: reject if REMAIN did not reach 0. */
    if (session->expected_remain != 0U) {
        const uint16_t got = session->rx_count;
        free_session(session);
        ctx->last_error = CSP_PARSE_ERROR_TRANSPORT;
        ctx->last_error_size = got;
        return CSP_CFP_RX_ERROR;
    }

    csp_packet_t assembled = session->packet;
    const uint32_t header_host = session->raw_header_be;
    free_session(session);

    if ((assembled.flags & UNSUPPORTED_FLAGS) != 0U) {
        ctx->last_error = CSP_PARSE_ERROR_UNSUPPORTED_FLAGS;
        ctx->last_error_size = assembled.length;
        return CSP_CFP_RX_ERROR;
    }

    /* Optional end-to-end CSP CRC-32C verification (when sender sets CSP_FCRC32). */
    if ((assembled.flags & CSP_FCRC32) != 0U) {
        if (assembled.length < CSP_CRC32_SIZE) {
            ctx->last_error = CSP_PARSE_ERROR_FRAME_TOO_SHORT;
            ctx->last_error_size = assembled.length;
            return CSP_CFP_RX_ERROR;
        }

        const uint16_t payload_len =
            static_cast<uint16_t>(assembled.length - CSP_CRC32_SIZE);
        const uint32_t expected_crc =
            get_u32_be(&assembled.data[payload_len]);
        const uint32_t actual_crc =
            compute_packet_crc32(header_host, assembled.data, payload_len);
        if (expected_crc != actual_crc) {
            ctx->last_error = CSP_PARSE_ERROR_CRC;
            ctx->last_error_size = assembled.length;
            return CSP_CFP_RX_ERROR;
        }

        assembled.length = payload_len;
        assembled.flags &= static_cast<uint8_t>(~CSP_FCRC32);
    }

    *pkt_out = assembled;
    ctx->last_error = CSP_PARSE_OK;
    ctx->last_error_size = assembled.length;
    return CSP_CFP_RX_COMPLETE;
}

extern "C" uint32_t csp_cfp_purge_expired(csp_cfp_ctx_t *ctx, uint32_t now_ticks)
{
    if (!ctx) {
        return 0U;
    }

    uint32_t purged = 0U;
    for (uint32_t i = 0U; i < CSP_CFP_MAX_SESSIONS; ++i) {
        if (ctx->sessions[i].in_use) {
            const uint32_t age = now_ticks - ctx->sessions[i].last_tick;
            if (age >= CSP_CFP_SESSION_TIMEOUT_TICKS) {
                free_session(&ctx->sessions[i]);
                ++purged;
            }
        }
    }
    return purged;
}
