/*
 * stm32f411_clock.h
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
 * \brief STM32F411VCT6 clock tree (8 MHz HSE Bypass -> 76.8 MHz SYSCLK) and
 *        exact 7.68 MHz timer clock outputs for the two ADS1257 ADCs
 *        (TIM1_CH2N on PE10 and TIM10_CH1 on PB8).
 *
 * Official reference: STMicroelectronics RM0383 (Sections 3, 5, 6, 12, 14).
 */

#ifndef STM32F411_CLOCK_H
#define STM32F411_CLOCK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t vco_in_hz;
    uint32_t vco_out_hz;
    uint32_t sysclk_hz;
    uint32_t hclk_hz;
    uint32_t pclk1_hz;
    uint32_t pclk2_hz;
    uint32_t tim_apb1_hz;
    uint32_t tim_apb2_hz;
    uint32_t ads1257_clkin_hz;
    uint8_t flash_wait_states;
} stm32f411_clock_tree_t;

/*
 * Computes and validates the STM32F411 PLL + bus + ADS1257 clock tree against
 * RM0383 / DS10314 limits (VCO_in 1..2 MHz, VCO_out 100..432 MHz, SYSCLK <= 100 MHz,
 * APB1 <= 50 MHz, APB2 <= 100 MHz).
 */
bool stm32f411_clock_compute(
    uint32_t hse_hz,
    uint32_t pllm,
    uint32_t plln,
    uint32_t pllp,
    uint32_t ads_div,
    stm32f411_clock_tree_t *out);

/*
 * Initialises the board clock tree (76.8 MHz SYSCLK from 8 MHz HSE Bypass)
 * and starts the 7.68 MHz 50%-duty PWM clocks on PE10 (TIM1_CH2N) and
 * PB8 (TIM10_CH1) required by both ADS1257 converters.
 */
bool stm32f411_board_clock_init(void);

bool stm32f411_board_clock_is_ready(void);
uint32_t stm32f411_clock_get_sysclk_hz(void);
uint32_t stm32f411_clock_get_pclk1_hz(void);
uint32_t stm32f411_clock_get_pclk2_hz(void);
uint32_t stm32f411_clock_get_ads1257_clkin_hz(void);

/* Weak hardware hooks (overridable in host unit tests). */
bool stm32f411_hw_init_pll_76m8(void);
bool stm32f411_hw_init_ads1257_clocks(void);

#ifdef __cplusplus
}
#endif

#endif /* STM32F411_CLOCK_H */
