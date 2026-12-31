/*
 * ads1257.h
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
 * \brief Reusable Texas Instruments ADS1257 24-bit Delta-Sigma ADC driver.
 *
 * Official datasheet reference: Texas Instruments SBAS656B (Rev. B, April 2016):
 *   - SPI Mode 1 (CPOL=0, CPHA=1), fSCLK <= fCLKIN / 4 (1.92 MHz at 7.68 MHz).
 *   - Timing: t6 >= 50 * tCLKIN (~6.51 us) between RREG/RDATA cmd and data;
 *             t11 >= 24 * tCLKIN (~3.13 us) after SYNC/SDATAC/RDATAC;
 *             t10 >= 8 * tCLKIN (~1.04 us) before CS rises.
 *   - Input range (Section 7.3 & 9.3.1): BUFEN MUST be 0 (buffer OFF) so inputs
 *     above AVDD - 2.0 V (3.0 V on 5 V AVDD) do not clip.
 *   - Full-scale differential voltage: +/- (2 * VREF / PGA) -> 0x7FFFFF / -0x800000.
 *
 * Used by both ADS1257 devices on the ADCS Rev. 2 board:
 *   - ADS1257_DEV_MAG (U28 on SPI5, PE11 CS, PE9 DRDY, PE10 7.68 MHz)
 *   - ADS1257_DEV_SUN (U23 on SPI3, PA15 CS, PD1 DRDY, PB8  7.68 MHz)
 */

#ifndef ADS1257_H
#define ADS1257_H

#include <stdbool.h>
#include <stdint.h>

/* Register addresses (SBAS656B Section 9.6). */
#define ADS1257_REG_STATUS 0x00U
#define ADS1257_REG_MUX    0x01U
#define ADS1257_REG_ADCON  0x02U
#define ADS1257_REG_DRATE  0x03U
#define ADS1257_REG_IO     0x04U

/* Command opcodes (SBAS656B Table 21). */
#define ADS1257_CMD_WAKEUP   0x00U
#define ADS1257_CMD_RDATA    0x01U
#define ADS1257_CMD_RDATAC   0x03U
#define ADS1257_CMD_SDATAC   0x0FU
#define ADS1257_CMD_RREG     0x10U
#define ADS1257_CMD_WREG     0x50U
#define ADS1257_CMD_SELFCAL  0xF0U
#define ADS1257_CMD_SELFOCAL 0xF1U
#define ADS1257_CMD_SELFGCAL 0xF2U
#define ADS1257_CMD_SYNC     0xFCU
#define ADS1257_CMD_STANDBY  0xFDU
#define ADS1257_CMD_RESET    0xFEU

/* DRATE codes at fCLKIN = 7.68 MHz (SBAS656B Section 9.6.4). */
#define ADS1257_DRATE_30000SPS 0xF0U
#define ADS1257_DRATE_15000SPS 0xE0U
#define ADS1257_DRATE_7500SPS  0xD0U
#define ADS1257_DRATE_3750SPS  0xC0U
#define ADS1257_DRATE_2000SPS  0xB0U
#define ADS1257_DRATE_1000SPS  0xA1U
#define ADS1257_DRATE_500SPS   0x92U
#define ADS1257_DRATE_100SPS   0x82U

/* PGA gain codes in ADCON[2:0] (SBAS656B Section 9.6.3). */
#define ADS1257_PGA_1  0x00U
#define ADS1257_PGA_2  0x01U
#define ADS1257_PGA_4  0x02U
#define ADS1257_PGA_8  0x03U
#define ADS1257_PGA_16 0x04U
#define ADS1257_PGA_32 0x05U
#define ADS1257_PGA_64 0x06U

/* External REF5025 reference voltage on both U28 (U15) and U23 (U24). */
#ifndef ADS1257_VREF_VOLTS
#define ADS1257_VREF_VOLTS 2.500f
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ADS1257_DEV_MAG = 0, /* U28 on SPI5 (Magnetometer) */
    ADS1257_DEV_SUN = 1, /* U23 on SPI3 (Coarse Sun Sensor) */
    ADS1257_DEV_COUNT = 2
} ads1257_dev_t;

/* Initialises SPI bus (Mode 1, 1.2 MHz), resets ADS1257, configures BUFEN=0 and SELFOCAL. */
bool ads1257_init(ads1257_dev_t dev, uint8_t drate_code, uint8_t pga_code);

bool ads1257_is_ready(ads1257_dev_t dev);

/* Reads raw 24-bit signed sample (AIN_pos - AIN_neg) using MUX -> SYNC -> WAKEUP -> RDATA. */
bool ads1257_read_diff_raw(
    ads1257_dev_t dev,
    uint8_t pos_ain,
    uint8_t neg_ain,
    int32_t *raw24_out);

/* Reads differential voltage in volts; rejects ADC full-scale saturation (+/-0x7FFFFF). */
bool ads1257_read_diff_volts(
    ads1257_dev_t dev,
    uint8_t pos_ain,
    uint8_t neg_ain,
    float *volts_out,
    bool *saturated_out);

/* Pure conversion helpers exposed for host unit tests. */
int32_t ads1257_sign_extend_24(const uint8_t bytes[3]);
bool ads1257_is_saturated_24(int32_t raw24);
float ads1257_raw_to_volts(int32_t raw24, float vref_volts, uint8_t pga_code);

/* Weak hardware hooks (overridable in host unit tests). */
void ads1257_hw_configure_drdy_pin(ads1257_dev_t dev);
bool ads1257_hw_drdy_is_low(ads1257_dev_t dev);
void ads1257_hw_delay_us(uint32_t us);

#ifdef __cplusplus
}
#endif

#endif /* ADS1257_H */
