/*
 * a3g4250d.h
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
 * \brief STMicroelectronics A3G4250D 3-axis MEMS gyroscope driver over I2C3
 *        with FDIR supervision and embedded die-temperature readout.
 *
 * Official datasheet references:
 *   - STMicroelectronics A3G4250D Datasheet (Doc 022768 Rev. 3):
 *       * Section 5.1.1 (Table 13/17): I2C SAD = 0x68 (SA0=0), CS=HIGH,
 *         SUB[7]=1 enables register address auto-increment.
 *       * Table 4: FS = +/-245 dps, So = 8.75 mdps/digit (0.00875 dps/LSB).
 *       * Table 6: Temperature sensor TSDr = -1 degC/digit, 1 Hz refresh.
 *   - STMicroelectronics AN5148 (DocID031623 Rev. 1):
 *       * Section 2 (Table 2): WHO_AM_I (0x0F) = 0xD3, CTRL_REG1 (0x20),
 *         CTRL_REG4 (0x23, bit 7 = 0), CTRL_REG5 (0x24, BOOT = 0x80),
 *         OUT_TEMP (0x26), STATUS_REG (0x27, ZYXDA = 0x08), OUT_X_L..Z_H (0x28..0x2D).
 */

#ifndef A3G4250D_H
#define A3G4250D_H

#include <stdbool.h>
#include <stdint.h>

/* Register map (Doc 022768 Rev 3, Table 18). */
#define A3G4250D_WHO_AM_I           0x0FU
#define A3G4250D_CTRL_REG1          0x20U
#define A3G4250D_CTRL_REG2          0x21U
#define A3G4250D_CTRL_REG3          0x22U
#define A3G4250D_CTRL_REG4          0x23U
#define A3G4250D_CTRL_REG5          0x24U
#define A3G4250D_OUT_TEMP           0x26U
#define A3G4250D_STATUS_REG         0x27U
#define A3G4250D_OUT_X_L            0x28U

#define A3G4250D_WHO_AM_I_VALUE     0xD3U
#define A3G4250D_CTRL_REG1_NORMAL   0x0FU /* 100 Hz ODR, 12.5 Hz BW, PD=1, XYZ on */
#define A3G4250D_CTRL_REG4_245DPS   0x00U /* Bit 7=0, BLE=0 (LE), +/-245 dps */
#define A3G4250D_CTRL_REG5_BOOT     0x80U /* Reboot factory calibration memory */
#define A3G4250D_STATUS_ZYXDA       0x08U /* New XYZ angular-rate sample ready */

#define A3G4250D_SENSITIVITY_DPS    0.00875f /* 8.75 mdps/LSB */

/*
 * Nominal offset (deg C) for converting relative OUT_TEMP (-1 deg C/LSB)
 * into approximate die temperature: temp_c = OFFSET - (int8_t)OUT_TEMP.
 * Perform a 1-point room-temperature bench calibration and override via -D.
 */
#ifndef A3G4250D_TEMP_OFFSET_C
#define A3G4250D_TEMP_OFFSET_C      40
#endif

/* FDIR tuning parameters (in 10 Hz control-loop cycles). */
#ifndef A3G4250D_HEALTH_CHECK_INTERVAL
#define A3G4250D_HEALTH_CHECK_INTERVAL 50U /* Verify config every 5 s */
#endif

#ifndef A3G4250D_REINIT_BACKOFF_CALLS
#define A3G4250D_REINIT_BACKOFF_CALLS  10U /* Wait 1 s between recovery attempts */
#endif

#ifndef A3G4250D_NO_DRDY_LIMIT
#define A3G4250D_NO_DRDY_LIMIT         5U  /* 500 ms without ZYXDA -> fault */
#endif

#ifndef A3G4250D_STUCK_SAMPLE_LIMIT
#define A3G4250D_STUCK_SAMPLE_LIMIT    20U /* 2.0 s of identical raw XYZ -> fault */
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Configures CS=HIGH, SA0=LOW, I2C3 bus, verifies WHO_AM_I, and configures A3G4250D. */
int gyro_a3g4250d_init(void);

/*
 * Reads OUT_TEMP + STATUS_REG + OUT_X..Z in one 8-byte I2C3 burst, applies
 * FDIR checks (SEU, ZYXDA stall, stuck sensor, BOOT recovery) and caches results.
 */
bool gyro_a3g4250d_read_dps(float *gx, float *gy, float *gz);

/* Returns the latest valid angular rate from thread-safe cache without bus I/O. */
bool gyro_a3g4250d_get_last_dps(float *gx, float *gy, float *gz);

/* Returns the latest valid estimated die temperature (deg C) from cache. */
bool gyro_a3g4250d_get_last_temp_c(int8_t *temp_c_out);

/* Pure conversion helpers exposed for host unit tests. */
bool gyro_a3g4250d_parse_raw_dps(
    const uint8_t raw[6],
    float *gx,
    float *gy,
    float *gz);
int8_t gyro_a3g4250d_convert_temp_c(uint8_t raw_out_temp);

/* Returns true if the last A3G4250D initialisation/read passed FDIR checks. */
bool gyro_a3g4250d_is_healthy(void);

/* Weak hardware hook to drive PA10 (CS=HIGH) and PA9 (SA0=LOW). */
void a3g4250d_hw_configure_pins(void);

#ifdef __cplusplus
}
#endif

#endif /* A3G4250D_H */
