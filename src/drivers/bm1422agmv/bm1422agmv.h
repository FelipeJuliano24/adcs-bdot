/*
 * bm1422agmv.h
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
 * \brief ROHM BM1422AGMV 3-Axis Digital Magnetometer driver.
 *
 * All register addresses, bit definitions, startup sequence and conversion
 * factors come strictly from the official ROHM BM1422AGMV Datasheet
 * (TSZ02201-0M2M0F916070-1-2, Rev.001, 17.Oct.2016).
 */

#ifndef BM1422AGMV_H
#define BM1422AGMV_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Official 7-bit I2C slave addresses (Datasheet p. 10):
 *   ADDR pin = GND  -> 0001110b (0x0E)  [Matches dev_hardware U4 schematic]
 *   ADDR pin = DVDD -> 0001111b (0x0F)
 */
#define BM1422AGMV_I2C_ADDR_GND   0x0EU
#define BM1422AGMV_I2C_ADDR_DVDD  0x0FU

#ifndef BM1422AGMV_I2C_ADDR
#define BM1422AGMV_I2C_ADDR BM1422AGMV_I2C_ADDR_GND
#endif

/* Official Register Map (Datasheet pp. 10-14). */
#define BM1422AGMV_REG_INFO_LSB   0x0DU
#define BM1422AGMV_REG_INFO_MSB   0x0EU
#define BM1422AGMV_REG_WIA        0x0FU
#define BM1422AGMV_REG_DATAX_LSB  0x10U
#define BM1422AGMV_REG_DATAX_MSB  0x11U
#define BM1422AGMV_REG_DATAY_LSB  0x12U
#define BM1422AGMV_REG_DATAY_MSB  0x13U
#define BM1422AGMV_REG_DATAZ_LSB  0x14U
#define BM1422AGMV_REG_DATAZ_MSB  0x15U
#define BM1422AGMV_REG_STA1       0x18U
#define BM1422AGMV_REG_CNTL1      0x1BU
#define BM1422AGMV_REG_CNTL2      0x1CU
#define BM1422AGMV_REG_CNTL3      0x1DU
#define BM1422AGMV_REG_AVE_A      0x40U
#define BM1422AGMV_REG_CNTL4_LSB  0x5CU
#define BM1422AGMV_REG_CNTL4_MSB  0x5DU
#define BM1422AGMV_REG_TEMP_LSB   0x60U
#define BM1422AGMV_REG_TEMP_MSB   0x61U
#define BM1422AGMV_REG_OFF_X_LSB  0x6CU
#define BM1422AGMV_REG_OFF_Y_LSB  0x72U
#define BM1422AGMV_REG_OFF_Z_LSB  0x78U

/* Expected WIA register value (Datasheet p. 12). */
#define BM1422AGMV_WIA_VALUE      0x41U

/* STA1 bit 6: RD_DRDY (1 = Ready OK, 0 = Not ready; Datasheet p. 12). */
#define BM1422AGMV_STA1_RD_DRDY   0x40U

/* CNTL1 bitfields (Datasheet pp. 10, 12, 17). */
#define BM1422AGMV_CNTL1_PC1      0x80U /* 1 = Active, 0 = PowerDown */
#define BM1422AGMV_CNTL1_OUT_14B  0x40U /* 1 = 14-bit, 0 = 12-bit */
#define BM1422AGMV_CNTL1_RST_LV   0x20U /* 0 = Reset release, 1 = Reset */
#define BM1422AGMV_CNTL1_FS1      0x02U /* 0 = Continuous, 1 = Single mode */

/* CNTL2 bitfields (Datasheet pp. 10, 12, 17). */
#define BM1422AGMV_CNTL2_DREN     0x08U /* DRDY pin enable */
#define BM1422AGMV_CNTL2_DRP      0x04U /* DRDY active high */

/* CNTL3 bitfields (Datasheet pp. 10, 13, 17). */
#define BM1422AGMV_CNTL3_FORCE    0x40U /* Start single/continuous measurement */

/* AVE_A: 000 = 4x averaging, Tms = 0.5 ms typ (Datasheet pp. 6, 13). */
#define BM1422AGMV_AVE_A_4X       0x00U

/*
 * Official Magnetic Sensitivity (Datasheet pp. 1, 6, Fig. 7 p. 8):
 *   0.042 uT/LSB (typ) = 4.2e-8 T/LSB in 14-bit mode (-8192..+8191 LSB).
 */
#define BM1422AGMV_SENSITIVITY_TESLA_PER_LSB 4.2e-8f

/* Axis mounting sign overrides (+1.0f or -1.0f) to align sensor to body frame. */
#ifndef BM1422AGMV_AXIS_X_SIGN
#define BM1422AGMV_AXIS_X_SIGN 1.0f
#endif

#ifndef BM1422AGMV_AXIS_Y_SIGN
#define BM1422AGMV_AXIS_Y_SIGN 1.0f
#endif

#ifndef BM1422AGMV_AXIS_Z_SIGN
#define BM1422AGMV_AXIS_Z_SIGN 1.0f
#endif

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Verifies WIA == 0x41 and configures the BM1422AGMV in 14-bit Single Mode
 * following Datasheet Section 2.2 (p. 17).  Returns 0 on success, -1 on error.
 */
int bm1422agmv_init(void);

/*
 * Triggers a Single Mode measurement (FORCE = 1), waits for STA1.RD_DRDY,
 * reads DATAX/DATAY/DATAZ and converts them to tesla.
 * Also performs periodic WIA/CNTL1 health verification and throttled re-init.
 */
bool bm1422agmv_read_tesla(float *bx, float *by, float *bz);

/*
 * Pure helper: converts 6 raw little-endian bytes from 0x10..0x15 (14-bit
 * signed mode) to tesla with mounting axis signs applied.
 */
bool bm1422agmv_parse_raw_tesla(
    const uint8_t raw[6],
    float *bx,
    float *by,
    float *bz);

/*
 * Returns the most recent valid magnetic field reading cached by
 * bm1422agmv_read_tesla() without issuing an I2C transaction.
 */
bool bm1422agmv_get_last_tesla(float *bx, float *by, float *bz);

/* Returns true if the last sensor communication / health check succeeded. */
bool bm1422agmv_is_healthy(void);

#ifdef __cplusplus
}
#endif

#endif /* BM1422AGMV_H */
