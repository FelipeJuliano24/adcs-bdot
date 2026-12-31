/*
 * rw_i2c_protocol.h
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
 * \brief Pure-C I2C register protocol contract between the ADCS Rev. 2 master
 *        (STM32F411 I2C1, 400 kHz, PB6/PB7) and the dedicated Reaction Wheels
 *        (RW) slave controller board.
 *
 * This header has zero RTEMS or STM32 dependencies so it can be shared
 * directly with the future Reaction Wheels MCU firmware.
 *
 * Hardware interface on ADCS Rev. 2:
 *   - I2C1_SCL (PB6) / I2C1_SDA (PB7), 400 kHz Fast-Mode, 4.7 kOhm pull-ups to 3.3 V
 *   - RW_EN    (PD1): active-HIGH enable / reset from ADCS master
 *   - RW_FAULT (PD2): active-LOW open-drain fault interrupt from RW board
 *   - Default 7-bit I2C slave address: 0x42
 *
 * Byte ordering: little-endian (native ARM Cortex-M).
 * Integrity: CRC-8/SMBUS (polynomial 0x07, init 0x00, no final XOR) on both
 *            command (write) and telemetry (read) frames.
 */

#ifndef RW_I2C_PROTOCOL_H
#define RW_I2C_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#define RW_I2C_DEFAULT_ADDR       0x42U
#define RW_WHO_AM_I_VALUE         0x52U /* ASCII 'R' */
#define RW_PROTOCOL_VERSION       0x01U

/* I2C register base addresses. */
#define RW_REG_ID_STATUS          0x00U /* 4 bytes, Read-Only */
#define RW_REG_COMMAND            0x10U /* 16 bytes, Write-Only */
#define RW_REG_TELEMETRY          0x20U /* 24 bytes, Read-Only */

/* Payload sizes (excluding the 1-byte I2C register address byte). */
#define RW_ID_STATUS_FRAME_SIZE   4U
#define RW_COMMAND_FRAME_SIZE     16U
#define RW_TELEMETRY_FRAME_SIZE   24U

/* RW command modes (byte 0 of RW_REG_COMMAND). */
#define RW_CMD_MODE_COAST         0x00U /* Zero torque / motors disabled (safe) */
#define RW_CMD_MODE_TORQUE_MNM    0x01U /* Target wheel torque in mN*m (float32 x3) */
#define RW_CMD_MODE_SPEED_RPM     0x02U /* Target wheel speed in RPM (float32 x3) */

/* RW status codes (byte 2 of RW_REG_ID_STATUS, byte 19 of RW_REG_TELEMETRY). */
#define RW_STATUS_OFFLINE         0x00U
#define RW_STATUS_IDLE_COAST      0x01U
#define RW_STATUS_ACTIVE_TORQUE   0x02U
#define RW_STATUS_ACTIVE_SPEED    0x03U
#define RW_STATUS_FAULT           0xFFU

/* RW fault bitmask (byte 3 of RW_REG_ID_STATUS, byte 20 of RW_REG_TELEMETRY). */
#define RW_FAULT_NONE             0x00U
#define RW_FAULT_OVERCURRENT      (1U << 0U)
#define RW_FAULT_OVERTEMP         (1U << 1U)
#define RW_FAULT_OVERSPEED        (1U << 2U)
#define RW_FAULT_UNDERVOLTAGE     (1U << 3U)
#define RW_FAULT_DRIVER_HW        (1U << 4U)
#define RW_FAULT_CMD_TIMEOUT      (1U << 5U)
#define RW_FAULT_CRC_ERROR        (1U << 6U)
#define RW_FAULT_GPIO_PIN_LOW     (1U << 7U) /* Set by master when PD2 RW_FAULT is LOW */

/*
 * Register 0x00 (RW_REG_ID_STATUS, 4 B Read):
 *   [0] who_am_i         (must be RW_WHO_AM_I_VALUE = 0x52)
 *   [1] protocol_version (RW_PROTOCOL_VERSION = 0x01)
 *   [2] status           (RW_STATUS_*)
 *   [3] fault_mask       (RW_FAULT_*)
 *
 * Register 0x10 (RW_REG_COMMAND, 16 B Write):
 *   [0]      mode        (RW_CMD_MODE_*)
 *   [1]      seq         (rolling sequence counter 0..255)
 *   [2..5]   cmd[0]      (float32 LE: X wheel torque mN*m or speed RPM)
 *   [6..9]   cmd[1]      (float32 LE: Y wheel)
 *   [10..13] cmd[2]      (float32 LE: Z wheel)
 *   [14]     reserved    (0x00)
 *   [15]     crc8        (rw_crc8_smbus(frame, 15))
 *
 * Register 0x20 (RW_REG_TELEMETRY, 24 B Read):
 *   [0..3]   rpm[0]      (float32 LE: X wheel speed in RPM)
 *   [4..7]   rpm[1]      (float32 LE: Y wheel speed in RPM)
 *   [8..11]  rpm[2]      (float32 LE: Z wheel speed in RPM)
 *   [12..13] curr_mA[0]  (int16 LE: X motor current in mA)
 *   [14..15] curr_mA[1]  (int16 LE: Y motor current in mA)
 *   [16..17] curr_mA[2]  (int16 LE: Z motor current in mA)
 *   [18]     temp_c      (int8: RW board temperature in deg C)
 *   [19]     status      (RW_STATUS_*)
 *   [20]     fault_mask  (RW_FAULT_*)
 *   [21]     seq_ack     (last valid command seq accepted by RW MCU)
 *   [22]     reserved
 *   [23]     crc8        (rw_crc8_smbus(frame, 23))
 */

static inline uint8_t rw_crc8_smbus(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00U;
    size_t i = 0U;

    if (!data) {
        return 0x00U;
    }

    for (i = 0U; i < len; ++i) {
        uint8_t bit = 0U;
        crc ^= data[i];
        for (bit = 0U; bit < 8U; ++bit) {
            if ((crc & 0x80U) != 0U) {
                crc = (uint8_t) ((crc << 1U) ^ 0x07U);
            } else {
                crc = (uint8_t) (crc << 1U);
            }
        }
    }

    return crc;
}

#endif /* RW_I2C_PROTOCOL_H */
