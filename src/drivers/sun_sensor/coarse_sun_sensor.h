/*
 * coarse_sun_sensor.h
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
 * \brief Coarse Sun Sensor (CSS) readout driver via TI ADS1257 (U23 on SPI3)
 *        and external REF5025 (U24, 2.500 V).
 *
 * ADCS Rev. 2 schematic mapping:
 *   - U23 ADS1257 on SPI3 (PC10/11/12, PA15 CS, PD1 DRDY, PB8 7.68 MHz CLKIN)
 *   - Channel 0: AIN0 - AIN3 (AIN3 = AGND)
 *   - Channel 1: AIN1 - AIN3 (AIN3 = AGND)
 */

#ifndef COARSE_SUN_SENSOR_H
#define COARSE_SUN_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

#include "../ads1257/ads1257.h"

#define CSS_CHANNEL_COUNT        2U

#define CSS_STATUS_ERROR         0xFFU
#define CSS_STATUS_VALID         0x01U
#define CSS_STATUS_SATURATED     0x02U

/* Provisional analog bounds for photodiode front-end (override via -D). */
#ifndef CSS_MIN_VALID_VOLTS
#define CSS_MIN_VALID_VOLTS      (-0.05f)
#endif

#ifndef CSS_MAX_VALID_VOLTS
#define CSS_MAX_VALID_VOLTS      4.95f
#endif

#ifndef CSS_ADS1257_DRATE
#define CSS_ADS1257_DRATE        ADS1257_DRATE_1000SPS
#endif

#ifndef CSS_ADS1257_PGA
#define CSS_ADS1257_PGA          ADS1257_PGA_1
#endif

#ifndef CSS_REINIT_BACKOFF_CALLS
#define CSS_REINIT_BACKOFF_CALLS 5U
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t status;                 /* CSS_STATUS_* */
    float volts[CSS_CHANNEL_COUNT]; /* Measured channel voltages in volts */
    bool saturated[CSS_CHANNEL_COUNT];
} css_sample_t;

/* Initialises U23 ADS1257 on SPI3 (BUFEN=0, CLKOUT=OFF, SELFOCAL). */
int css_init(void);

/* Samples both CSS channels (AIN0-AIN3, AIN1-AIN3), applies FDIR and caches result. */
bool css_sample(void);

/* Returns the latest cached CSS sample without touching SPI3. */
bool css_get_last(css_sample_t *out);

/* Returns true if U23 is online and the latest sample passed range/saturation checks. */
bool css_is_healthy(void);

#ifdef __cplusplus
}
#endif

#endif /* COARSE_SUN_SENSOR_H */
