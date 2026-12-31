/*
 * stm32f411_adc.cpp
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
 * \brief STM32F411 ADC1 bare-metal driver + TI TMCS1101A3B current sensing
 *        (RM0383 Section 11, TI SBOS915).
 */

#include "stm32f411_adc.h"

#include <cmath>
#include <rtems.h>

#include "../board/adcs_v2_pinout.h"

namespace {

struct stm32f411_rcc_regs_t {
    volatile uint32_t cr;
    volatile uint32_t pllcfgr;
    volatile uint32_t cfgr;
    volatile uint32_t cir;
    volatile uint32_t ahb1rstr;
    volatile uint32_t ahb2rstr;
    volatile uint32_t reserved_18[2];
    volatile uint32_t apb1rstr;
    volatile uint32_t apb2rstr;
    volatile uint32_t reserved_28[2];
    volatile uint32_t ahb1enr;
    volatile uint32_t ahb2enr;
    volatile uint32_t reserved_38[2];
    volatile uint32_t apb1enr;
    volatile uint32_t apb2enr;
};

struct stm32f411_gpio_regs_t {
    volatile uint32_t moder;
    volatile uint32_t otyper;
    volatile uint32_t ospeedr;
    volatile uint32_t pupdr;
    volatile uint32_t idr;
    volatile uint32_t odr;
    volatile uint32_t bsrr;
    volatile uint32_t lckr;
    volatile uint32_t afr[2];
};

/* RM0383 Section 11.12 ADC1 register layout. */
struct stm32f411_adc_regs_t {
    volatile uint32_t sr;    /* +0x00 */
    volatile uint32_t cr1;   /* +0x04 */
    volatile uint32_t cr2;   /* +0x08 */
    volatile uint32_t smpr1; /* +0x0C */
    volatile uint32_t smpr2; /* +0x10 */
    volatile uint32_t jofr1; /* +0x14 */
    volatile uint32_t jofr2; /* +0x18 */
    volatile uint32_t jofr3; /* +0x1C */
    volatile uint32_t jofr4; /* +0x20 */
    volatile uint32_t htr;   /* +0x24 */
    volatile uint32_t ltr;   /* +0x28 */
    volatile uint32_t sqr1;  /* +0x2C */
    volatile uint32_t sqr2;  /* +0x30 */
    volatile uint32_t sqr3;  /* +0x34 */
    volatile uint32_t jsqr;  /* +0x38 */
    volatile uint32_t jdr1;  /* +0x3C */
    volatile uint32_t jdr2;  /* +0x40 */
    volatile uint32_t jdr3;  /* +0x44 */
    volatile uint32_t jdr4;  /* +0x48 */
    volatile uint32_t dr;    /* +0x4C */
};

struct stm32f411_adc_common_regs_t {
    volatile uint32_t reserved_00;
    volatile uint32_t ccr; /* +0x04 */
};

struct adc_channel_desc_t {
    uint32_t gpio_port;
    uint32_t gpio_pin;
    uint8_t adc_channel;
};

constexpr adc_channel_desc_t ADC_CHANNELS[ADCS_ADC_CH_COUNT] = {
    {ADCS_ADC_COIL_X_PORT, ADCS_ADC_COIL_X_PIN, ADCS_ADC_COIL_X_CH},
    {ADCS_ADC_COIL_Y_PORT, ADCS_ADC_COIL_Y_PIN, ADCS_ADC_COIL_Y_CH},
    {ADCS_ADC_COIL_Z_PORT, ADCS_ADC_COIL_Z_PIN, ADCS_ADC_COIL_Z_CH},
    {ADCS_ADC_BUS_5V_PORT, ADCS_ADC_BUS_5V_PIN, ADCS_ADC_BUS_5V_CH}
};

constexpr uint32_t RCC_APB2ENR_ADC1EN = (1UL << 8U);
constexpr uint32_t ADC_SR_EOC = (1UL << 1U);
constexpr uint32_t ADC_CR2_ADON = (1UL << 0U);
constexpr uint32_t ADC_CR2_SWSTART = (1UL << 30U);
/* ADCPRE = 01b -> PCLK2 / 4 = 76.8 MHz / 4 = 19.2 MHz (<= 36 MHz max). */
constexpr uint32_t ADC_CCR_ADCPRE_DIV4 = (0x1UL << 16U);
/* Sample time = 110b (144 ADCCLK cycles ~= 7.5 us at 19.2 MHz). */
constexpr uint32_t ADC_SMPR_144_CYCLES = 0x6UL;

constexpr uint32_t ADC_POLL_LIMIT = 100000U;
constexpr float ADC_FULL_SCALE_12BIT = 4095.0f;
constexpr float TMCS_NOMINAL_ZERO_V = 0.5f * ADCS_ADC_VDDA_VOLTS;
constexpr float TMCS_MAX_ZERO_DEV_V = 0.15f;
/* TI SBOS915 linear output voltage bounds at VS = 3.3 V. */
constexpr float TMCS_MIN_VALID_V = 0.02f;
constexpr float TMCS_MAX_VALID_V = ADCS_ADC_VDDA_VOLTS - 0.02f;

rtems_id adc_mutex = RTEMS_ID_NONE;
bool adc_ready = false;
float calibrated_zero_volts[ADCS_ADC_CH_COUNT] = {
    TMCS_NOMINAL_ZERO_V,
    TMCS_NOMINAL_ZERO_V,
    TMCS_NOMINAL_ZERO_V,
    TMCS_NOMINAL_ZERO_V
};

bool valid_channel(adcs_adc_channel_t ch)
{
    return static_cast<uint32_t>(ch) < static_cast<uint32_t>(ADCS_ADC_CH_COUNT);
}

stm32f411_rcc_regs_t *rcc_regs()
{
    return reinterpret_cast<stm32f411_rcc_regs_t *>(STM32F411_RCC_BASE);
}

stm32f411_gpio_regs_t *gpio_regs(uint32_t port)
{
    return reinterpret_cast<stm32f411_gpio_regs_t *>(
        STM32F411_GPIOA_BASE + port * STM32F411_GPIO_STRIDE);
}

stm32f411_adc_regs_t *adc1_regs()
{
    return reinterpret_cast<stm32f411_adc_regs_t *>(STM32F411_ADC1_BASE);
}

stm32f411_adc_common_regs_t *adc_common_regs()
{
    return reinterpret_cast<stm32f411_adc_common_regs_t *>(STM32F411_ADC_COMMON_BASE);
}

void configure_analog_pin(uint32_t port, uint32_t pin)
{
    rcc_regs()->ahb1enr |= (1UL << port);
    (void) rcc_regs()->ahb1enr;

    stm32f411_gpio_regs_t *const gpio = gpio_regs(port);
    const uint32_t shift2 = pin * 2U;

    /* Analog mode (11b), no pull-up/pull-down (00b) per RM0383 Section 8.3. */
    gpio->pupdr &= ~(0x3UL << shift2);
    gpio->moder |= (0x3UL << shift2);
}

void set_channel_sample_time(stm32f411_adc_regs_t *adc, uint8_t channel)
{
    if (channel <= 9U) {
        const uint32_t shift = static_cast<uint32_t>(channel) * 3U;
        adc->smpr2 = (adc->smpr2 & ~(0x7UL << shift)) | (ADC_SMPR_144_CYCLES << shift);
    } else if (channel <= 18U) {
        const uint32_t shift = static_cast<uint32_t>(channel - 10U) * 3U;
        adc->smpr1 = (adc->smpr1 & ~(0x7UL << shift)) | (ADC_SMPR_144_CYCLES << shift);
    }
}

bool adc_lock()
{
    return adc_mutex != RTEMS_ID_NONE &&
        rtems_semaphore_obtain(adc_mutex, RTEMS_WAIT, RTEMS_NO_TIMEOUT) ==
            RTEMS_SUCCESSFUL;
}

void adc_unlock()
{
    if (adc_mutex != RTEMS_ID_NONE) {
        (void) rtems_semaphore_release(adc_mutex);
    }
}

} // namespace

extern "C" bool __attribute__((weak)) stm32f411_adc_hw_init(void)
{
    for (uint32_t i = 0U; i < static_cast<uint32_t>(ADCS_ADC_CH_COUNT); ++i) {
        configure_analog_pin(ADC_CHANNELS[i].gpio_port, ADC_CHANNELS[i].gpio_pin);
    }

    stm32f411_rcc_regs_t *const rcc = rcc_regs();
    rcc->apb2enr |= RCC_APB2ENR_ADC1EN;
    (void) rcc->apb2enr;

    stm32f411_adc_regs_t *const adc = adc1_regs();
    adc->cr2 = 0U;
    adc->cr1 = 0U; /* 12-bit resolution (RES=00), scan disabled. */

    adc_common_regs()->ccr = ADC_CCR_ADCPRE_DIV4;

    for (uint32_t i = 0U; i < static_cast<uint32_t>(ADCS_ADC_CH_COUNT); ++i) {
        set_channel_sample_time(adc, ADC_CHANNELS[i].adc_channel);
    }

    adc->sqr1 = 0U; /* L = 0 -> 1 conversion per sequence. */
    adc->cr2 = ADC_CR2_ADON;
    return true;
}

extern "C" bool __attribute__((weak)) stm32f411_adc_hw_sample_raw(
    uint8_t adc_channel,
    uint16_t *raw12_out)
{
    if (!raw12_out || adc_channel > 18U) {
        return false;
    }

    stm32f411_adc_regs_t *const adc = adc1_regs();
    adc->sr = 0U;
    adc->sqr3 = static_cast<uint32_t>(adc_channel) & 0x1FU;
    adc->cr2 |= ADC_CR2_SWSTART;

    uint32_t guard = ADC_POLL_LIMIT;
    while ((adc->sr & ADC_SR_EOC) == 0U) {
        if (guard == 0U) {
            return false;
        }
        --guard;
    }

    *raw12_out = static_cast<uint16_t>(adc->dr & 0x0FFFU);
    return true;
}

extern "C" float tmcs1101a3b_volts_to_amps(float vout_volts, float vzero_volts)
{
    if (!std::isfinite(vout_volts) || !std::isfinite(vzero_volts) ||
        TMCS1101A3B_SENSITIVITY_V_PER_A <= 0.0f) {
        return 0.0f;
    }
    return (vout_volts - vzero_volts) / TMCS1101A3B_SENSITIVITY_V_PER_A;
}

extern "C" bool stm32f411_adc_init(void)
{
    if (adc_ready) {
        return true;
    }

    if (adc_mutex == RTEMS_ID_NONE) {
        const rtems_status_code status = rtems_semaphore_create(
            rtems_build_name('A', 'D', 'C', '1'),
            1U,
            RTEMS_BINARY_SEMAPHORE | RTEMS_PRIORITY | RTEMS_INHERIT_PRIORITY,
            0U,
            &adc_mutex);
        if (status != RTEMS_SUCCESSFUL) {
            adc_mutex = RTEMS_ID_NONE;
            return false;
        }
    }

    for (uint32_t i = 0U; i < static_cast<uint32_t>(ADCS_ADC_CH_COUNT); ++i) {
        calibrated_zero_volts[i] = TMCS_NOMINAL_ZERO_V;
    }

    if (!stm32f411_adc_hw_init()) {
        return false;
    }

    adc_ready = true;
    return true;
}

extern "C" bool stm32f411_adc_is_ready(void)
{
    return adc_ready;
}

extern "C" bool stm32f411_adc_read_voltage(adcs_adc_channel_t ch, float *volts_out)
{
    if (!adc_ready || !valid_channel(ch) || !volts_out) {
        return false;
    }
    if (!adc_lock()) {
        return false;
    }

    uint32_t sum = 0U;
    bool ok = true;
    const uint8_t hw_ch = ADC_CHANNELS[ch].adc_channel;

    for (uint32_t s = 0U; s < ADCS_ADC_AVG_SAMPLES; ++s) {
        uint16_t raw = 0U;
        if (!stm32f411_adc_hw_sample_raw(hw_ch, &raw)) {
            ok = false;
            break;
        }
        sum += static_cast<uint32_t>(raw & 0x0FFFU);
    }

    adc_unlock();

    if (!ok) {
        return false;
    }

    const float avg_code =
        static_cast<float>(sum) / static_cast<float>(ADCS_ADC_AVG_SAMPLES);
    const float volts = (avg_code * ADCS_ADC_VDDA_VOLTS) / ADC_FULL_SCALE_12BIT;
    if (!std::isfinite(volts)) {
        return false;
    }

    *volts_out = volts;
    return true;
}

extern "C" bool stm32f411_adc_calibrate_coil_zeros(void)
{
    if (!adc_ready) {
        return false;
    }

    bool all_ok = true;
    for (uint32_t i = 0U; i < 3U; ++i) {
        float vzero = TMCS_NOMINAL_ZERO_V;
        if (stm32f411_adc_read_voltage(static_cast<adcs_adc_channel_t>(i), &vzero) &&
            std::fabs(vzero - TMCS_NOMINAL_ZERO_V) <= TMCS_MAX_ZERO_DEV_V) {
            calibrated_zero_volts[i] = vzero;
        } else {
            calibrated_zero_volts[i] = TMCS_NOMINAL_ZERO_V;
            all_ok = false;
        }
    }

    /* +5 V input rail is carrying live quiescent current at boot: keep nominal 0.5*VDDA. */
    calibrated_zero_volts[ADCS_ADC_CH_BUS_5V] = TMCS_NOMINAL_ZERO_V;
    return all_ok;
}

extern "C" bool stm32f411_adc_read_current_amps(adcs_adc_channel_t ch, float *amps_out)
{
    if (!valid_channel(ch) || !amps_out) {
        return false;
    }

    float vout = 0.0f;
    if (!stm32f411_adc_read_voltage(ch, &vout)) {
        return false;
    }

    /* Reject open/shorted ADC pin hitting rail extremes outside TMCS1101 linear swing. */
    if (vout < TMCS_MIN_VALID_V || vout > TMCS_MAX_VALID_V) {
        return false;
    }

    const float amps = tmcs1101a3b_volts_to_amps(vout, calibrated_zero_volts[ch]);
    if (!std::isfinite(amps)) {
        return false;
    }

    *amps_out = amps;
    return true;
}
