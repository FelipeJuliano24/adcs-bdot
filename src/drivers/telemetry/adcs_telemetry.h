/*
 * adcs_telemetry.h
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

#ifndef ADCS_TELEMETRY_H
#define ADCS_TELEMETRY_H

#include <stdbool.h>
#include <stdint.h>

#include "../../csp/csp_packet.h"
#include "../../csp/adcs_csp.h"

/*
 * Every ADCS application packet carries [message ID | payload] in the CSP
 * data field (see csp/adcs_csp.h).  Payload offsets below exclude the ID.
 */

// =========================
// HOUSEKEEPING (saude do sistema) - porta ADCS_CSP_PORT_HK
// =========================
#define HK_ADCS_STATUS      0x01
#define HK_ADCS_POWER       0x02
#define HK_ADCS_TEMPERATURE 0x03
#define HK_ADCS_FAULTS      0x04

/* Appended to every HK payload: prediction status plus latitude/longitude. */
#define ADCS_HK_ORBIT_LOCATION_PAYLOAD_SIZE 9U

/*
 * HK_ADCS_POWER base payload (before 9 B orbit record):
 *   [0]      validity mask (bit0=+5V ADC, bit1=coils ADC, bit2=RW online)
 *   [1..2]   +5 V input rail current (mA, int16 BE)
 *   [3..4]   Coil X current          (mA, int16 BE)
 *   [5..6]   Coil Y current          (mA, int16 BE)
 *   [7..8]   Coil Z current          (mA, int16 BE)
 *   [9..10]  RW total current        (mA, int16 BE)
 */
#define ADCS_HK_POWER_BASE_PAYLOAD_SIZE 11U

/*
 * HK_ADCS_TEMPERATURE base payload (before 9 B orbit record):
 *   [0]      validity mask (bit0=A3G4250D die temp, bit1=RW board temp)
 *   [1]      A3G4250D estimated die temperature (int8, deg C)
 *   [2]      Reaction Wheels board temperature  (int8, deg C)
 */
#define ADCS_HK_TEMP_BASE_PAYLOAD_SIZE 3U

/* HK_ADCS_FAULTS bitmask (byte 0). */
#define ADCS_FAULT_BIT_GYRO     (1U << 0U) /* A3G4250D (I2C3) unhealthy */
#define ADCS_FAULT_BIT_MAG      (1U << 1U) /* HMC100x/ADS1257 (SPI5) unhealthy */
#define ADCS_FAULT_BIT_IWDG     (1U << 2U) /* Previous boot caused by IWDG reset */
#define ADCS_FAULT_BIT_MTQ      (1U << 3U) /* DRV8833 nFAULT / OC / open-coil */
#define ADCS_FAULT_BIT_CAN      (1U << 4U) /* MCP2515 CAN unhealthy / Bus-Off */
#define ADCS_FAULT_BIT_CSS      (1U << 5U) /* Coarse Sun Sensor (SPI3) unhealthy */
#define ADCS_FAULT_BIT_RW       (1U << 6U) /* Reaction Wheels (I2C1) offline/fault */
#define ADCS_FAULT_BIT_ADC      (1U << 7U) /* STM32F411 ADC1 monitor unavailable */

// =========================
// ADCS TELEMETRY (dados de controle) - porta ADCS_CSP_PORT_TM
// =========================
#define ADCS_TM_QUATERNION   0x10
#define ADCS_TM_GYRO         0x11
#define ADCS_TM_BFIELD       0x12
#define ADCS_TM_CONTROL_MODE 0x13
#define ADCS_TM_BDOT         0x14
#define ADCS_TM_SUN          0x17
#define ADCS_TM_RW           0x18
#define ADCS_TM_ATTITUDE     0x19

// =========================
// EVENTS - porta ADCS_CSP_PORT_EVENT
// =========================
#define ADCS_TM_PARSER_ERROR    0x15
#define ADCS_TM_UART_LINK_ERROR 0x16
#define ADCS_TM_LINK_ERROR      ADCS_TM_UART_LINK_ERROR

#define ADCS_GYRO_STATUS_VALID 0x01
#define ADCS_GYRO_STATUS_ERROR 0xff

/* Values stored in byte 0 of an ADCS_TM_BDOT / ADCS_TM_CONTROL_MODE payload. */
#define ADCS_BDOT_STATUS_NO_FIELD          0x00
#define ADCS_BDOT_STATUS_ACTIVE            0x01
#define ADCS_BDOT_STATUS_INITIALIZING      0x02
#define ADCS_BDOT_STATUS_DETUMBLED         0x03
#define ADCS_BDOT_STATUS_GYRO_ERROR        0x04
#define ADCS_BDOT_STATUS_DISABLED          0x05
#define ADCS_BDOT_STATUS_RW_ACTIVE         0x06
#define ADCS_BDOT_STATUS_RW_DESAT          0x07
#define ADCS_BDOT_STATUS_RW_MANUAL         0x08
#define ADCS_BDOT_STATUS_RW_FAULT          0x09
#define ADCS_BDOT_STATUS_POINTING_SLEW     0x0A
#define ADCS_BDOT_STATUS_POINTING_LOCKED   0x0B
#define ADCS_BDOT_STATUS_POINTING_DESAT    0x0C
#define ADCS_BDOT_STATUS_POINTING_WAIT_ATT 0x0D

/* ADCS_TM_QUATERNION: estimated attitude quaternion q_B2I [w, x, y, z] (float32 LE). */
#define ADCS_TM_QUATERNION_PAYLOAD_SIZE 16U

/* ADCS_TM_GYRO: status byte followed by X, Y and Z angular rates in dps. */
#define ADCS_TM_GYRO_PAYLOAD_SIZE 13U

/* ADCS_TM_CONTROL_MODE: [0] control status (ADCS_BDOT_STATUS_*), [1] active mode (ADCS_MODE_*). */
#define ADCS_TM_CONTROL_MODE_PAYLOAD_SIZE 2U

/*
 * ADCS_TM_BDOT payload, encoded in the native IEEE-754 float format
 * (little-endian on the STM32F4):
 *   [0]      ADCS control status
 *   [1]      gyro status
 *   [2..13]  Gx, Gy, Gz                 (dps)
 *   [14..25] Bx, By, Bz                 (tesla)
 *   [26..37] dBx/dt, dBy/dt, dBz/dt     (tesla/s)
 *   [38..49] Mx, My, Mz                 (A*m^2)
 *   [50..53] K gain                     (A*m^2*s/T)
 */
#define ADCS_TM_BDOT_PAYLOAD_SIZE 54U

/*
 * ADCS_TM_SUN payload:
 *   [0]     CSS status (CSS_STATUS_*)
 *   [1..4]  channel 0 voltage (float32 LE, volts)
 *   [5..8]  channel 1 voltage (float32 LE, volts)
 */
#define ADCS_TM_SUN_PAYLOAD_SIZE 9U

/*
 * ADCS_TM_RW payload:
 *   [0]      RW status (RW_STATUS_*)
 *   [1]      RW fault mask (RW_FAULT_*)
 *   [2..13]  Wheel speeds X, Y, Z (float32 LE, RPM)
 *   [14..19] Wheel currents X, Y, Z (int16 LE, mA)
 *   [20]     RW board temperature (int8, deg C)
 */
#define ADCS_TM_RW_PAYLOAD_SIZE 21U

/*
 * ADCS_TM_ATTITUDE payload (66 bytes, float32 LE):
 *   [0]      attitude estimator status (ADCS_ATT_STATUS_*)
 *   [1]      attitude flags (ADCS_ATT_FLAG_*)
 *   [2..17]  q_est[0..3]         (estimated q_B2I [w, x, y, z])
 *   [18..33] q_target[0..3]      (active pointing target q_T2I [w, x, y, z])
 *   [34..45] gyro_bias_dps[0..2] (estimated gyro bias, deg/s)
 *   [46..49] pointing_error_deg  (shortest-path angle error, deg)
 *   [50..53] att_sigma_deg       (MEKF 1-sigma RMS uncertainty, deg)
 *   [54..65] rw_torque_cmd_mnm[0..2] (commanded RW torque, mN*m)
 */
#define ADCS_TM_ATTITUDE_PAYLOAD_SIZE 66U

/*
 * ADCS_TM_PARSER_ERROR payload:
 *   [0] CSP_PARSE_ERROR_* value, as signed 8-bit two's-complement
 *   [1] received frame size MSB
 *   [2] received frame size LSB
 */
#define ADCS_TM_PARSER_ERROR_PAYLOAD_SIZE 3U

/* ADCS_TM_LINK_ERROR: link diagnostic flags and dropped-frame count, big-endian. */
#define ADCS_TM_UART_LINK_ERROR_PAYLOAD_SIZE 8U
#define ADCS_TM_LINK_ERROR_PAYLOAD_SIZE      ADCS_TM_UART_LINK_ERROR_PAYLOAD_SIZE

/*
 * Every housekeeping payload ends with:
 *   [base]        orbit-prediction status
 *   [base + 1..4] latitude in degrees, native IEEE-754 float
 *   [base + 5..8] longitude in degrees, native IEEE-754 float
 */

void adcs_build_bdot_telemetry(
    csp_packet_t *pkt,
    uint8_t status,
    uint8_t gyro_status,
    const float gyro_dps[3],
    const float magnetic_field_tesla[3],
    const float magnetic_field_rate_tesla_per_second[3],
    const float magnetic_dipole_am2[3],
    float gain_am2_s_per_tesla);

void adcs_build_gyro_telemetry(
    csp_packet_t *pkt,
    uint8_t gyro_status,
    const float gyro_dps[3]);

void adcs_build_parser_error_telemetry(
    csp_packet_t *pkt,
    int parser_status,
    uint16_t received_size);

void adcs_build_uart_link_error_telemetry(
    csp_packet_t *pkt,
    uint32_t error_flags,
    uint32_t dropped_bytes);

/* Queue a fully-addressed CSP packet for transmission on the OBDH CAN link. */
bool adcs_send_telemetry(const csp_packet_t *pkt);

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Builds one HK (hk = true, port ADCS_CSP_PORT_HK) or attitude telemetry
 * (hk = false, port ADCS_CSP_PORT_TM) packet addressed to the OBDH.
 * Returns 0 on success, negative if the message ID is unknown.
 */
int check_telemetry(csp_packet_t *pkt, bool hk, uint8_t id);

#ifdef __cplusplus
}
#endif

#endif
