/*
 * i3g4250d.h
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
 * \brief STMicroelectronics I3G4250D 3-axis digital gyroscope driver.
 *
 * Official datasheet reference:
 *   STMicroelectronics I3G4250D Datasheet (DS10938 - Rev 3, October 2024).
 */

#ifndef GYRO_I3G4250D_H
#define GYRO_I3G4250D_H

#include <stdint.h>
#include <stdbool.h>

/* Official Register Address Map (DS10938 Table 17, p. 22). */
#define I3G4250D_WHO_AM_I          0x0FU
#define I3G4250D_CTRL_REG1         0x20U
#define I3G4250D_CTRL_REG2         0x21U
#define I3G4250D_CTRL_REG3         0x22U
#define I3G4250D_CTRL_REG4         0x23U
#define I3G4250D_CTRL_REG5         0x24U
#define I3G4250D_OUT_TEMP          0x26U
#define I3G4250D_STATUS_REG        0x27U
#define I3G4250D_OUT_X_L           0x28U

/* Expected WHO_AM_I value (DS10938 Section 7.1, p. 23). */
#define I3G4250D_WHO_AM_I_VALUE    0xD3U

/*
 * CTRL_REG1 = 0x0F (DS10938 Tables 19-22, pp. 23-24):
 *   DR=00, BW=00 -> ODR 100 Hz, Cut-off 12.5 Hz
 *   PD=1 (Normal mode), Zen=1, Yen=1, Xen=1
 */
#define I3G4250D_CTRL_REG1_NORMAL  0x0FU

/*
 * CTRL_REG4 = 0x00 (DS10938 Tables 29-30, p. 26):
 *   Bit 7 MUST be 0 (fixed reserved bit; I3G4250D has no BDU bit).
 *   BLE=0 (little-endian), FS=00 (+/-245 dps), ST=00 (normal), SIM=0 (4-wire SPI).
 */
#define I3G4250D_CTRL_REG4_245DPS  0x00U

/* CTRL_REG5 bit 7: BOOT = reboot internal calibration memory (Table 32, p. 27). */
#define I3G4250D_CTRL_REG5_BOOT    0x80U

/* STATUS_REG bit 3: ZYXDA = new X/Y/Z angular rate data available (Table 40, p. 28). */
#define I3G4250D_STATUS_ZYXDA      0x08U

/* Sensitivity for +/-245 dps full scale: 8.75 mdps/digit (DS10938 Table 3, p. 5). */
#define SENSITIVITY_245DPS         0.00875f

/* Tunable FDIR thresholds (override via -D build flags if needed). */
#ifndef I3G4250D_HEALTH_CHECK_INTERVAL
#define I3G4250D_HEALTH_CHECK_INTERVAL 50U /* Verify WHO_AM_I/CTRL_REGs every ~5 s at 10 Hz */
#endif

#ifndef I3G4250D_REINIT_BACKOFF_CALLS
#define I3G4250D_REINIT_BACKOFF_CALLS  10U /* Retry recovery every ~1 s at 10 Hz */
#endif

#ifndef I3G4250D_STUCK_SAMPLE_LIMIT
#define I3G4250D_STUCK_SAMPLE_LIMIT    20U /* 20 identical raw tuples (~2 s) -> stuck fault */
#endif

#ifndef I3G4250D_NO_DRDY_LIMIT
#define I3G4250D_NO_DRDY_LIMIT         5U  /* 5 consecutive cycles with ZYXDA=0 -> stall fault */
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Verifies WHO_AM_I == 0xD3 and configures CTRL_REG1/CTRL_REG4 per DS10938. */
int gyro_i3g4250d_init(void);

/*
 * Performs a live SPI burst read of STATUS_REG + OUT_X..OUT_Z with FDIR
 * checks (periodic WHO_AM_I/CTRL_REG validation, ZYXDA stall detection,
 * stuck-sensor detection, and throttled BOOT + re-init recovery).
 * Intended to be called at 10 Hz by bdot_task; updates the shared cache.
 */
bool gyro_i3g4250d_read_dps(float *gx, float *gy, float *gz);

/* Pure helper: converts 6 raw little-endian bytes (OUT_X_L..OUT_Z_H) to dps. */
bool gyro_i3g4250d_parse_raw_dps(
    const uint8_t raw[6],
    float *gx,
    float *gy,
    float *gz);

/*
 * Returns the latest valid angular rate cached by gyro_i3g4250d_read_dps()
 * without issuing an SPI transaction (used by housekeeping / status).
 */
bool gyro_i3g4250d_get_last_dps(float *gx, float *gy, float *gz);

/* Returns true if the last live gyroscope read / health check succeeded. */
bool gyro_i3g4250d_is_healthy(void);

#ifdef __cplusplus
}
#endif

#endif /* GYRO_I3G4250D_H */
