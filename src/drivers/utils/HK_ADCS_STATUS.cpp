/*
 * HK_ADCS_STATUS.cpp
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

#include "HK_ADCS_STATUS.h"

#include <stdbool.h>
#include <stdint.h>

#include "../a3g4250d/a3g4250d.h"

uint8_t get_status(void) {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    /* Usa o cache atualizado em 10 Hz pela control_task (evita leituras I2C redundantes). */
    if (!gyro_a3g4250d_get_last_dps(&x, &y, &z)) {
        return 0xFF;   /* erro de comunicação ou sensor indisponível */
    }

    /* Calcula a magnitude ao quadrado (evita sqrt). */
    const float magnitude_sq = x * x + y * y + z * z;
    const float threshold_sq =
        static_cast<float>(ROTATION_THRESHOLD_DPS) * ROTATION_THRESHOLD_DPS;

    if (magnitude_sq < threshold_sq) {
        return 0x01;   /* parado – detumbling concluído */
    } else {
        return 0x02;   /* girando – detumbling ativo */
    }
}