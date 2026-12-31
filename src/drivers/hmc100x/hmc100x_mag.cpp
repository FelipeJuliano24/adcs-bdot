/*
 * hmc100x_mag.cpp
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
 * \brief Honeywell HMC1002 (X/Y) + HMC1001 (Z) magnetometer implementation
 *        over TI ADS1257 (SPI5) with 8 V Set/Reset chopping (AN-201).
 */

#include "hmc100x_mag.h"

#include <cmath>
#include <rtems.h>

#include "../../board/adcs_v2_pinout.h"
#include "../../rtems/tasks/control_task.h"
#include "../ads1257/ads1257.h"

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
};

struct stm32f411_gpio_regs_t {
    volatile uint32_t moder;
    volatile uint32_t otyper;
    volatile uint32_t ospeedr;
    volatile uint32_t pupdr;
    volatile uint32_t idr;
    volatile uint32_t odr;
    volatile uint32_t bsrr;
};

constexpr float GAUSS_TO_TESLA = 1.0e-4f;
constexpr float AXIS_SCALES[3] = {
    HMC100X_AXIS_X_SCALE,
    HMC100X_AXIS_Y_SCALE,
    HMC100X_AXIS_Z_SCALE
};

/* ADS1257 U28 channel mapping: AIN0=X, AIN1=Y, AIN2=Z vs AIN3=vref (2.5 V). */
constexpr uint8_t MAG_POS_AIN[3] = {0U, 1U, 2U};
constexpr uint8_t MAG_REF_AIN = 3U;

bool mag_initialised = false;
bool mag_healthy = false;
uint32_t reinit_backoff = 0U;

float cached_b_tesla[3] = {0.0f, 0.0f, 0.0f};
bool has_cached_b = false;

void configure_sr_output_pin(uint32_t port, uint32_t pin)
{
    stm32f411_rcc_regs_t *const rcc =
        reinterpret_cast<stm32f411_rcc_regs_t *>(STM32F411_RCC_BASE);
    rcc->ahb1enr |= (1UL << port);
    (void) rcc->ahb1enr;

    stm32f411_gpio_regs_t *const gpio = reinterpret_cast<stm32f411_gpio_regs_t *>(
        STM32F411_GPIOA_BASE + port * STM32F411_GPIO_STRIDE);
    const uint32_t shift2 = pin * 2U;

    gpio->bsrr = (1UL << (pin + 16U)); /* Start LOW */
    gpio->otyper &= ~(1UL << pin);
    gpio->ospeedr = (gpio->ospeedr & ~(0x3UL << shift2)) | (0x2UL << shift2);
    gpio->pupdr &= ~(0x3UL << shift2);
    gpio->moder = (gpio->moder & ~(0x3UL << shift2)) | (0x1UL << shift2);
}

void update_cache(float bx, float by, float bz, bool valid)
{
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    if (valid) {
        cached_b_tesla[0] = bx;
        cached_b_tesla[1] = by;
        cached_b_tesla[2] = bz;
    }
    has_cached_b = valid;
    mag_healthy = valid;
    rtems_interrupt_enable(level);
}

void mark_fault()
{
    mag_initialised = false;
    reinit_backoff = HMC100X_REINIT_BACKOFF_CALLS;
    update_cache(0.0f, 0.0f, 0.0f, false);
}

bool read_three_axes_volts(float volts_out[3])
{
    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        bool saturated = false;
        if (!ads1257_read_diff_volts(
                ADS1257_DEV_MAG,
                MAG_POS_AIN[axis],
                MAG_REF_AIN,
                &volts_out[axis],
                &saturated) ||
            saturated) {
            return false;
        }
    }
    return true;
}

} // namespace

extern "C" void __attribute__((weak)) hmc100x_hw_sr_pins_init(void)
{
    configure_sr_output_pin(ADCS_MAG_SR_XY_PORT, ADCS_MAG_SR_XY_PIN);
    configure_sr_output_pin(ADCS_MAG_SR_Z_PORT, ADCS_MAG_SR_Z_PIN);
}

extern "C" void __attribute__((weak)) hmc100x_hw_sr_set_polarity(bool set_high)
{
    stm32f411_gpio_regs_t *const xy_gpio = reinterpret_cast<stm32f411_gpio_regs_t *>(
        STM32F411_GPIOA_BASE + ADCS_MAG_SR_XY_PORT * STM32F411_GPIO_STRIDE);
    stm32f411_gpio_regs_t *const z_gpio = reinterpret_cast<stm32f411_gpio_regs_t *>(
        STM32F411_GPIOA_BASE + ADCS_MAG_SR_Z_PORT * STM32F411_GPIO_STRIDE);

    if (set_high) {
        xy_gpio->bsrr = (1UL << ADCS_MAG_SR_XY_PIN);
        z_gpio->bsrr = (1UL << ADCS_MAG_SR_Z_PIN);
    } else {
        xy_gpio->bsrr = (1UL << (ADCS_MAG_SR_XY_PIN + 16U));
        z_gpio->bsrr = (1UL << (ADCS_MAG_SR_Z_PIN + 16U));
    }
}

extern "C" void __attribute__((weak)) hmc100x_hw_delay_ms(uint32_t ms)
{
    (void) rtems_task_wake_after(ms > 0U ? ms : 1U);
}

extern "C" bool hmc100x_convert_chopped_volts_to_tesla(
    const float v_set[3],
    const float v_reset[3],
    float b_tesla_out[3])
{
    if (!v_set || !v_reset || !b_tesla_out) {
        return false;
    }

    const float denom =
        HMC100X_AMP_GAIN * HMC100X_SENSITIVITY_V_V_GAUSS * HMC100X_VBRIDGE_VOLTS;
    if (!std::isfinite(denom) || denom <= 0.0f) {
        return false;
    }

    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        if (!std::isfinite(v_set[axis]) || !std::isfinite(v_reset[axis])) {
            return false;
        }
        /* AN-201 Set/Reset chopping eliminates bridge and op-amp DC offsets. */
        const float v_sig = 0.5f * (v_set[axis] - v_reset[axis]);
        const float b_gauss = v_sig / denom;
        const float b_tesla = b_gauss * GAUSS_TO_TESLA * AXIS_SCALES[axis];

        if (!std::isfinite(b_tesla) || std::fabs(b_tesla) > HMC100X_MAX_FIELD_TESLA) {
            return false;
        }
        b_tesla_out[axis] = b_tesla;
    }

    return true;
}

extern "C" int hmc100x_mag_init(void)
{
    hmc100x_hw_sr_pins_init();
    reinit_backoff = 0U;

    /* 2000 SPS on U28 gives ~0.7 ms/channel -> 6 chopped readings in ~4.2 ms. */
    if (!ads1257_init(ADS1257_DEV_MAG, ADS1257_DRATE_2000SPS, ADS1257_PGA_1)) {
        mag_initialised = false;
        update_cache(0.0f, 0.0f, 0.0f, false);
        return -1;
    }

    mag_initialised = true;
    mag_healthy = true;
    return 0;
}

extern "C" bool hmc100x_mag_read_tesla(float *bx, float *by, float *bz)
{
    if (!bx || !by || !bz) {
        return false;
    }

    if (!mag_initialised) {
        if (reinit_backoff > 0U) {
            --reinit_backoff;
            return false;
        }
        if (hmc100x_mag_init() != 0) {
            mark_fault();
            return false;
        }
    }

    float v_set[3] = {0.0f, 0.0f, 0.0f};
    float v_reset[3] = {0.0f, 0.0f, 0.0f};

    /* Phase 1: SET magnetic domains (rising edge on U32 INA/INB -> 8 V capacitive pulse). */
    hmc100x_hw_sr_set_polarity(true);
    hmc100x_hw_delay_ms(HMC100X_SR_SETTLE_MS);
    if (!read_three_axes_volts(v_set)) {
        mark_fault();
        return false;
    }

    /* Phase 2: RESET magnetic domains (falling edge -> opposite 8 V capacitive pulse). */
    hmc100x_hw_sr_set_polarity(false);
    hmc100x_hw_delay_ms(HMC100X_SR_SETTLE_MS);
    if (!read_three_axes_volts(v_reset)) {
        mark_fault();
        return false;
    }

    float b_tesla[3] = {0.0f, 0.0f, 0.0f};
    if (!hmc100x_convert_chopped_volts_to_tesla(v_set, v_reset, b_tesla)) {
        mark_fault();
        return false;
    }

    *bx = b_tesla[0];
    *by = b_tesla[1];
    *bz = b_tesla[2];
    update_cache(b_tesla[0], b_tesla[1], b_tesla[2], true);
    return true;
}

extern "C" bool hmc100x_mag_get_last_tesla(float *bx, float *by, float *bz)
{
    if (!bx || !by || !bz) {
        return false;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    const bool valid = has_cached_b && mag_healthy;
    if (valid) {
        *bx = cached_b_tesla[0];
        *by = cached_b_tesla[1];
        *bz = cached_b_tesla[2];
    } else {
        *bx = 0.0f;
        *by = 0.0f;
        *bz = 0.0f;
    }
    rtems_interrupt_enable(level);
    return valid;
}

extern "C" bool hmc100x_mag_is_healthy(void)
{
    return mag_healthy;
}

/* Strong override of the weak B-dot magnetometer board hook in control_task.cpp. */
extern "C" bool bdot_read_magnetic_field_tesla(float *bx, float *by, float *bz)
{
    return hmc100x_mag_read_tesla(bx, by, bz);
}
