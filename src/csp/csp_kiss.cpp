/*
 * csp_kiss.cpp
 *
 * Copyright (C) 2026, SpaceLab.
 *
 * This file is part of ACS B-DOT.
 *
 * ACS B-DOT is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * ACS B-DOT is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with ACS B-DOT. If not, see <http://www.gnu.org/licenses/>.
 *
 */

/**
 * \brief KISS framing for the CSP UART link.
 *
 * \author Felipe Costa Juliano <felipecostajuliano@live.com>
 *
 * \version 0.2
 *
 * \date 17/12/2026
 */

#include <string.h>

#include "csp_kiss.h"

namespace {

void start_frame(csp_kiss_decoder_t *decoder)
{
    decoder->length = 0U;
    decoder->in_frame = true;
    decoder->has_command = false;
    decoder->escaped = false;
    decoder->ignoring = false;
    decoder->corrupted = false;
    decoder->restart = false;
}

/* Called on FEND: classify the frame that has just been closed. */
csp_kiss_rx_result_t close_frame(const csp_kiss_decoder_t *decoder)
{
    if (!decoder->in_frame || decoder->ignoring) {
        return CSP_KISS_RX_NONE;
    }
    if (decoder->corrupted || decoder->escaped) {
        return CSP_KISS_RX_ERROR;
    }
    /* Back-to-back FENDs (or a lone command byte) are idle fill, not frames. */
    if (decoder->length == 0U) {
        return CSP_KISS_RX_NONE;
    }
    return CSP_KISS_RX_FRAME;
}

bool put_byte(uint8_t *out, uint16_t capacity, uint16_t *index, uint8_t byte)
{
    if (*index >= capacity) {
        return false;
    }
    out[(*index)++] = byte;
    return true;
}

} // namespace

extern "C" void csp_kiss_decoder_reset(csp_kiss_decoder_t *decoder)
{
    if (!decoder) {
        return;
    }
    memset(decoder, 0, sizeof(*decoder));
}

extern "C" csp_kiss_rx_result_t csp_kiss_decoder_push(
    csp_kiss_decoder_t *decoder,
    uint8_t byte)
{
    if (!decoder) {
        return CSP_KISS_RX_NONE;
    }

    if (decoder->restart) {
        start_frame(decoder);
    }

    if (byte == CSP_KISS_FEND) {
        const csp_kiss_rx_result_t result = close_frame(decoder);

        if (result == CSP_KISS_RX_NONE) {
            start_frame(decoder);
        } else {
            /* Keep frame/length readable by the caller until the next byte. */
            decoder->restart = true;
        }
        return result;
    }

    /* Bytes before the first FEND belong to no frame. */
    if (!decoder->in_frame || decoder->ignoring) {
        return CSP_KISS_RX_NONE;
    }

    if (!decoder->has_command) {
        decoder->has_command = true;
        /* Low nibble is the KISS command; only data frames carry CSP packets. */
        if ((byte & 0x0FU) != CSP_KISS_CMD_DATA) {
            decoder->ignoring = true;
        }
        return CSP_KISS_RX_NONE;
    }

    if (decoder->corrupted) {
        return CSP_KISS_RX_NONE;
    }

    if (decoder->escaped) {
        decoder->escaped = false;
        if (byte == CSP_KISS_TFEND) {
            byte = CSP_KISS_FEND;
        } else if (byte == CSP_KISS_TFESC) {
            byte = CSP_KISS_FESC;
        } else {
            decoder->corrupted = true;
            return CSP_KISS_RX_NONE;
        }
    } else if (byte == CSP_KISS_FESC) {
        decoder->escaped = true;
        return CSP_KISS_RX_NONE;
    }

    if (decoder->length >= CSP_FRAME_MAX_SIZE) {
        decoder->corrupted = true;
        return CSP_KISS_RX_NONE;
    }

    decoder->frame[decoder->length++] = byte;
    return CSP_KISS_RX_NONE;
}

extern "C" uint16_t csp_kiss_encode(
    const uint8_t *frame,
    uint16_t length,
    uint8_t *out,
    uint16_t capacity)
{
    if (!frame || !out || length == 0U) {
        return 0U;
    }

    uint16_t index = 0U;

    if (!put_byte(out, capacity, &index, CSP_KISS_FEND) ||
        !put_byte(out, capacity, &index, CSP_KISS_CMD_DATA)) {
        return 0U;
    }

    for (uint16_t i = 0U; i < length; ++i) {
        bool ok;

        if (frame[i] == CSP_KISS_FEND) {
            ok = put_byte(out, capacity, &index, CSP_KISS_FESC) &&
                 put_byte(out, capacity, &index, CSP_KISS_TFEND);
        } else if (frame[i] == CSP_KISS_FESC) {
            ok = put_byte(out, capacity, &index, CSP_KISS_FESC) &&
                 put_byte(out, capacity, &index, CSP_KISS_TFESC);
        } else {
            ok = put_byte(out, capacity, &index, frame[i]);
        }

        if (!ok) {
            return 0U;
        }
    }

    if (!put_byte(out, capacity, &index, CSP_KISS_FEND)) {
        return 0U;
    }

    return index;
}
