/*
 * HK_ADCS_STATUS.h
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

// adcs_status.h
#ifndef HK_ADCS_STATUS_H
#define HK_ADCS_STATUS_H

#include <stdint.h>

#define ROTATION_THRESHOLD_DPS  5   // ajuste conforme necessidade

/**
 * @brief Obtém o status do ADCS com base na leitura do giroscópio.
 * 
 * @return uint8_t
 *         - 0x01 : parado (detumbling concluído)
 *         - 0x02 : em rotação (detumbling ativo)
 *         - 0xFF : erro na leitura do giroscópio (opcional, se implementado)
 */
uint8_t get_status(void);

#endif // HK_ADCS_STATUS_H