/*
 * ehs_ctrl.cpp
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
 * \brief EHS control GPIO driver implementation (PC7 enable_ehs, PC8 boot_ehs).
 */

#include "ehs_ctrl.h"

#include <stdint.h>
#include <rtems.h>

#include "../../board/adcs_v2_pinout.h"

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

bool ehs_ready = false;
bool ehs_enable_state = false;
bool ehs_boot_state = false;

stm32f411_rcc_regs_t *rcc_regs()
{
    return reinterpret_cast<stm32f411_rcc_regs_t *>(STM32F411_RCC_BASE);
}

stm32f411_gpio_regs_t *gpio_regs(uint32_t port)
{
    return reinterpret_cast<stm32f411_gpio_regs_t *>(
        STM32F411_GPIOA_BASE + port * STM32F411_GPIO_STRIDE);
}

void configure_output_low(uint32_t port, uint32_t pin)
{
    rcc_regs()->ahb1enr |= (1UL << port);
    (void) rcc_regs()->ahb1enr;

    stm32f411_gpio_regs_t *const gpio = gpio_regs(port);
    const uint32_t shift2 = pin * 2U;

    gpio->bsrr = (1UL << (pin + 16U)); /* Safe LOW before driving mode */
    gpio->otyper &= ~(1UL << pin);
    gpio->ospeedr &= ~(0x3UL << shift2);
    gpio->pupdr &= ~(0x3UL << shift2);
    gpio->moder = (gpio->moder & ~(0x3UL << shift2)) | (0x1UL << shift2);
}

} // namespace

extern "C" void __attribute__((weak)) ehs_hw_init(void)
{
    configure_output_low(ADCS_EHS_ENABLE_PORT, ADCS_EHS_ENABLE_PIN);
    configure_output_low(ADCS_EHS_BOOT_PORT, ADCS_EHS_BOOT_PIN);
}

extern "C" void __attribute__((weak)) ehs_hw_write_pins(bool enable, bool boot)
{
    stm32f411_gpio_regs_t *const en_gpio = gpio_regs(ADCS_EHS_ENABLE_PORT);
    stm32f411_gpio_regs_t *const bt_gpio = gpio_regs(ADCS_EHS_BOOT_PORT);

    en_gpio->bsrr = enable
        ? (1UL << ADCS_EHS_ENABLE_PIN)
        : (1UL << (ADCS_EHS_ENABLE_PIN + 16U));
    bt_gpio->bsrr = boot
        ? (1UL << ADCS_EHS_BOOT_PIN)
        : (1UL << (ADCS_EHS_BOOT_PIN + 16U));
}

extern "C" bool ehs_init(void)
{
    ehs_hw_init();
    ehs_hw_write_pins(false, false);

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    ehs_enable_state = false;
    ehs_boot_state = false;
    ehs_ready = true;
    rtems_interrupt_enable(level);
    return true;
}

extern "C" void ehs_set_state(bool enable, bool boot)
{
    if (!ehs_ready) {
        (void) ehs_init();
    }

    ehs_hw_write_pins(enable, boot);

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    ehs_enable_state = enable;
    ehs_boot_state = boot;
    rtems_interrupt_enable(level);
}

extern "C" void ehs_get_state(bool *enable_out, bool *boot_out)
{
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    if (enable_out) {
        *enable_out = ehs_enable_state;
    }
    if (boot_out) {
        *boot_out = ehs_boot_state;
    }
    rtems_interrupt_enable(level);
}
