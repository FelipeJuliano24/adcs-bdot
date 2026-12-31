/*
 * csp_codec.cpp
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
 * \brief CSP v1 header and frame serialisation.
 *
 * \author Felipe Costa Juliano <felipecostajuliano@live.com>
 *
 * \version 0.2
 *
 * \date 17/12/2026
 */

#include <string.h>

#include "csp_codec.h"
#include "csp_crc32.h"

namespace {

constexpr uint32_t PRIORITY_SHIFT = 30U;
constexpr uint32_t SOURCE_SHIFT = 25U;
constexpr uint32_t DESTINATION_SHIFT = 20U;
constexpr uint32_t DESTINATION_PORT_SHIFT = 14U;
constexpr uint32_t SOURCE_PORT_SHIFT = 8U;

constexpr uint32_t PRIORITY_MASK = 0x3U;
constexpr uint32_t ADDRESS_MASK = 0x1FU;
constexpr uint32_t PORT_MASK = 0x3FU;
constexpr uint32_t FLAGS_MASK = 0x0FU;

/* Flags this node cannot honour: authentication, encryption, reliable transport. */
constexpr uint8_t UNSUPPORTED_FLAGS = CSP_FHMAC | CSP_FXTEA | CSP_FRDP;

void put_u32_be(uint8_t *destination, uint32_t value)
{
    destination[0] = (uint8_t) (value >> 24U);
    destination[1] = (uint8_t) (value >> 16U);
    destination[2] = (uint8_t) (value >> 8U);
    destination[3] = (uint8_t) value;
}

uint32_t get_u32_be(const uint8_t *source)
{
    return ((uint32_t) source[0] << 24U) |
           ((uint32_t) source[1] << 16U) |
           ((uint32_t) source[2] << 8U) |
           (uint32_t) source[3];
}

/* CRC over the frame as configured: data only, or header + data. */
uint32_t link_crc(const uint8_t *frame, uint16_t data_length)
{
#if CSP_CRC32_INCLUDE_HEADER
    return csp_crc32_memory(frame, (size_t) CSP_HEADER_SIZE + data_length);
#else
    return csp_crc32_memory(&frame[CSP_HEADER_SIZE], data_length);
#endif
}

} // namespace

extern "C" uint32_t csp_header_pack(const csp_packet_t *pkt)
{
    if (!pkt) {
        return 0U;
    }

    return (((uint32_t) pkt->priority & PRIORITY_MASK) << PRIORITY_SHIFT) |
           (((uint32_t) pkt->source & ADDRESS_MASK) << SOURCE_SHIFT) |
           (((uint32_t) pkt->destination & ADDRESS_MASK) << DESTINATION_SHIFT) |
           (((uint32_t) pkt->destination_port & PORT_MASK) << DESTINATION_PORT_SHIFT) |
           (((uint32_t) pkt->source_port & PORT_MASK) << SOURCE_PORT_SHIFT) |
           ((uint32_t) pkt->flags & FLAGS_MASK);
}

extern "C" void csp_header_unpack(uint32_t header, csp_packet_t *pkt)
{
    if (!pkt) {
        return;
    }

    pkt->priority = (uint8_t) ((header >> PRIORITY_SHIFT) & PRIORITY_MASK);
    pkt->source = (uint8_t) ((header >> SOURCE_SHIFT) & ADDRESS_MASK);
    pkt->destination = (uint8_t) ((header >> DESTINATION_SHIFT) & ADDRESS_MASK);
    pkt->destination_port = (uint8_t) ((header >> DESTINATION_PORT_SHIFT) & PORT_MASK);
    pkt->source_port = (uint8_t) ((header >> SOURCE_PORT_SHIFT) & PORT_MASK);
    pkt->flags = (uint8_t) (header & FLAGS_MASK);
}

extern "C" uint16_t csp_encode(const csp_packet_t *pkt, uint8_t *frame, uint16_t capacity)
{
    if (!pkt || !frame || pkt->length > CSP_MAX_DATA_SIZE) {
        return 0U;
    }

    const uint16_t frame_size =
        (uint16_t) (CSP_HEADER_SIZE + pkt->length + CSP_CRC32_SIZE);
    if (frame_size > capacity) {
        return 0U;
    }

    put_u32_be(frame, csp_header_pack(pkt));
    memcpy(&frame[CSP_HEADER_SIZE], pkt->data, pkt->length);
    put_u32_be(&frame[CSP_HEADER_SIZE + pkt->length], link_crc(frame, pkt->length));

    return frame_size;
}

extern "C" int csp_decode(const uint8_t *frame, uint16_t size, csp_packet_t *pkt)
{
    if (!frame || !pkt) {
        return CSP_PARSE_ERROR_INVALID_ARGUMENT;
    }

    if (size < CSP_HEADER_SIZE + CSP_CRC32_SIZE) {
        return CSP_PARSE_ERROR_FRAME_TOO_SHORT;
    }

    const uint16_t data_length = (uint16_t) (size - CSP_HEADER_SIZE - CSP_CRC32_SIZE);
    if (data_length > CSP_MAX_DATA_SIZE) {
        return CSP_PARSE_ERROR_DATA_TOO_LARGE;
    }

    if (get_u32_be(&frame[size - CSP_CRC32_SIZE]) != link_crc(frame, data_length)) {
        return CSP_PARSE_ERROR_CRC;
    }

    csp_header_unpack(get_u32_be(frame), pkt);
    pkt->length = data_length;
    memcpy(pkt->data, &frame[CSP_HEADER_SIZE], data_length);

    if ((pkt->flags & UNSUPPORTED_FLAGS) != 0U) {
        return CSP_PARSE_ERROR_UNSUPPORTED_FLAGS;
    }

    /* Optional end-to-end CRC32 placed by the originating node in data. */
    if ((pkt->flags & CSP_FCRC32) != 0U) {
        if (pkt->length < CSP_CRC32_SIZE) {
            return CSP_PARSE_ERROR_FRAME_TOO_SHORT;
        }

        const uint16_t payload_length = (uint16_t) (pkt->length - CSP_CRC32_SIZE);
        if (get_u32_be(&pkt->data[payload_length]) !=
            link_crc(frame, payload_length)) {
            return CSP_PARSE_ERROR_CRC;
        }

        pkt->length = payload_length;
        pkt->flags &= (uint8_t) ~CSP_FCRC32;
    }

    return CSP_PARSE_OK;
}
