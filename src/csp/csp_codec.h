/*
 * csp_codec.h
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

#ifndef CSP_CODEC_H
#define CSP_CODEC_H

#include <stdint.h>

#include "csp_packet.h"

/*
 * When non-zero, the link CRC32 covers header + data (libcsp option
 * "include header").  The default (0) covers the data field only, which
 * matches the libcsp 1.x KISS interface (csp_crc32_append(packet, false)).
 * Both ends of the OBDH link must use the same setting.
 */
#ifndef CSP_CRC32_INCLUDE_HEADER
#define CSP_CRC32_INCLUDE_HEADER 0
#endif

/* Decoder and link errors, reported in the ADCS_TM_PARSER_ERROR event. */
#define CSP_PARSE_OK                       0
#define CSP_PARSE_ERROR_FRAME_TOO_SHORT   -1
#define CSP_PARSE_ERROR_CRC               -2
#define CSP_PARSE_ERROR_DATA_TOO_LARGE    -3
#define CSP_PARSE_ERROR_UNSUPPORTED_FLAGS -4
#define CSP_PARSE_ERROR_INVALID_ARGUMENT  -5
#define CSP_PARSE_ERROR_TRANSPORT         -6
#define CSP_PARSE_ERROR_PORT              -7

#ifdef __cplusplus
extern "C" {
#endif

/* Packs/unpacks the 32-bit CSP v1 header (host value, not byte order). */
uint32_t csp_header_pack(const csp_packet_t *pkt);
void csp_header_unpack(uint32_t header, csp_packet_t *pkt);

/*
 * Serialises pkt into [header (BE) | data | CRC32 (BE)].
 * Returns the frame size, or 0 on invalid argument / insufficient capacity.
 */
uint16_t csp_encode(const csp_packet_t *pkt, uint8_t *frame, uint16_t capacity);

/*
 * Validates the link CRC32 and fills pkt.  If the packet carries the
 * end-to-end CSP_FCRC32 flag, that CRC is verified and stripped as well.
 * Returns CSP_PARSE_OK or a negative CSP_PARSE_ERROR_* value.
 */
int csp_decode(const uint8_t *frame, uint16_t size, csp_packet_t *pkt);

#ifdef __cplusplus
}
#endif

#endif /* CSP_CODEC_H */
