/*
 * stm32f411_adc.h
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
 * \brief STM32F411 ADC1 driver and TI TMCS1101A3B Hall-effect current sensing
 *        layer (RM0383 Section 11, TI SBOS915).
 *
 * Channels on the ADCS Rev. 2 board:
 *   - ADCS_ADC_CH_COIL_X : PC5 (ADC1_IN15) <- U2  (currentcoilx)
 *   - ADCS_ADC_CH_COIL_Y : PB0 (ADC1_IN8)  <- U3  (currentcoily)
 *   - ADCS_ADC_CH_COIL_Z : PC4 (ADC1_IN14) <- U4  (currentcoilz)
 *   - ADCS_ADC_CH_BUS_5V : PB1 (ADC1_IN9)  <- U20 (currentin, +5 V rail)
 *
 * TI TMCS1101A3B official parameters (SBOS915):
 *   - Sensitivity S = 200 mV/A (0.200 V/A)
 *   - Bidirectional zero-current output VOUT,0A = 0.5 * VS (1.65 V at VS = 3.3 V)
 *   - Linear output swing: 0.05 V .. (VS - 0.10 V)
 */

#ifndef STM32F411_ADC_H
#define STM32F411_ADC_H

#include <stdbool.h>
#include <stdint.h>

#ifndef TMCS1101A3B_SENSITIVITY_V_PER_A
#define TMCS1101A3B_SENSITIVITY_V_PER_A 0.200f
#endif

#ifndef ADCS_ADC_AVG_SAMPLES
#define ADCS_ADC_AVG_SAMPLES 16U
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ADCS_ADC_CH_COIL_X = 0,
    ADCS_ADC_CH_COIL_Y = 1,
    ADCS_ADC_CH_COIL_Z = 2,
    ADCS_ADC_CH_BUS_5V = 3,
    ADCS_ADC_CH_COUNT  = 4
} adcs_adc_channel_t;

bool stm32f411_adc_init(void);
bool stm32f411_adc_is_ready(void);

/*
 * Measures zero-current offset voltages for the 3 magnetorquer channels
 * (must be called while both DRV8833 drivers are in Sleep/Coast).
 * Falls back to 0.5 * VDDA if a measured zero deviates by > 0.15 V.
 */
bool stm32f411_adc_calibrate_coil_zeros(void);

/* Reads averaged raw 12-bit code (0..4095) or voltage in volts. */
bool stm32f411_adc_read_voltage(adcs_adc_channel_t ch, float *volts_out);

/* Reads signed current in amperes through the TMCS1101A3B on channel ch. */
bool stm32f411_adc_read_current_amps(adcs_adc_channel_t ch, float *amps_out);

/* Pure conversion helper exposed for unit tests. */
float tmcs1101a3b_volts_to_amps(float vout_volts, float vzero_volts);

/* Weak hardware hooks (overridable in host unit tests). */
bool stm32f411_adc_hw_init(void);
bool stm32f411_adc_hw_sample_raw(uint8_t adc_channel, uint16_t *raw12_out);

#ifdef __cplusplus
}
#endif

#endif /* STM32F411_ADC_H */
