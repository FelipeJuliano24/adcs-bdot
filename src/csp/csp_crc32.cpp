/*
 * csp_crc32.cpp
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
 * \brief CRC-32C used by the CSP link.
 *
 * Bitwise implementation (no 1 KiB lookup table) to keep flash usage low;
 * frames are at most a few hundred bytes at 115200 bit/s.
 *
 * \author Felipe Costa Juliano <felipecostajuliano@live.com>
 *
 * \version 0.2
 *
 * \date 17/12/2026
 */

#include "csp_crc32.h"

extern "C" uint32_t csp_crc32_memory(const uint8_t *data, size_t length)
{
    uint32_t crc = 0xFFFFFFFFU;

    if (!data) {
        return 0U;
    }

    for (size_t i = 0U; i < length; ++i) {
        crc ^= data[i];

        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 1U) != 0U ? (crc >> 1) ^ 0x82F63B78U : (crc >> 1);
        }
    }

    return crc ^ 0xFFFFFFFFU;
}
