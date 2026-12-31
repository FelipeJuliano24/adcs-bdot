/*
 * debug_uart2.cpp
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
 * \brief Optional bench-only debug UART implementation on USART2 (PD5/PD6 AF07).
 */

#include "debug_uart2.h"

#ifdef ADCS_ENABLE_DEBUG_CONSOLE

#include "../../board/adcs_v2_pinout.h"
#include "../../board/stm32f411_clock.h"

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

struct stm32f411_usart_regs_t {
    volatile uint32_t sr;
    volatile uint32_t dr;
    volatile uint32_t brr;
    volatile uint32_t cr1;
    volatile uint32_t cr2;
    volatile uint32_t cr3;
};

constexpr uint32_t RCC_APB1ENR_USART2EN = (1UL << 17U);
constexpr uint32_t USART_SR_TXE = (1UL << 7U);
constexpr uint32_t USART_CR1_TE = (1UL << 3U);
constexpr uint32_t USART_CR1_UE = (1UL << 13U);

bool uart2_ready = false;

void configure_af_pin(uint32_t port, uint32_t pin, uint32_t af)
{
    auto *const rcc = reinterpret_cast<stm32f411_rcc_regs_t *>(STM32F411_RCC_BASE);
    rcc->ahb1enr |= (1UL << port);
    (void) rcc->ahb1enr;

    auto *const gpio = reinterpret_cast<stm32f411_gpio_regs_t *>(
        STM32F411_GPIOA_BASE + port * STM32F411_GPIO_STRIDE);
    const uint32_t shift2 = pin * 2U;
    gpio->otyper &= ~(1UL << pin);
    gpio->ospeedr = (gpio->ospeedr & ~(0x3UL << shift2)) | (0x2UL << shift2);
    gpio->pupdr = (gpio->pupdr & ~(0x3UL << shift2)) | (0x1UL << shift2);

    const uint32_t afr_idx = pin >> 3U;
    const uint32_t afr_shift = (pin & 0x7U) * 4U;
    gpio->afr[afr_idx] =
        (gpio->afr[afr_idx] & ~(0xFUL << afr_shift)) |
        ((af & 0xFUL) << afr_shift);
    gpio->moder = (gpio->moder & ~(0x3UL << shift2)) | (0x2UL << shift2);
}

} // namespace

extern "C" void debug_uart2_init(void)
{
    configure_af_pin(ADCS_DEBUG_UART_TX_PORT, ADCS_DEBUG_UART_TX_PIN, ADCS_DEBUG_UART_AF);
    configure_af_pin(ADCS_DEBUG_UART_RX_PORT, ADCS_DEBUG_UART_RX_PIN, ADCS_DEBUG_UART_AF);

    auto *const rcc = reinterpret_cast<stm32f411_rcc_regs_t *>(STM32F411_RCC_BASE);
    rcc->apb1enr |= RCC_APB1ENR_USART2EN;
    (void) rcc->apb1enr;

    auto *const usart = reinterpret_cast<stm32f411_usart_regs_t *>(STM32F411_USART2_BASE);
    const uint32_t pclk1 = stm32f411_clock_get_pclk1_hz();
    usart->cr1 = 0U;
    usart->cr2 = 0U;
    usart->cr3 = 0U;
    usart->brr = (pclk1 + (ADCS_DEBUG_UART_BAUD_RATE / 2U)) / ADCS_DEBUG_UART_BAUD_RATE;
    usart->cr1 = USART_CR1_UE | USART_CR1_TE;
    uart2_ready = true;
}

extern "C" void debug_uart2_write(const char *str)
{
    if (!uart2_ready || !str) {
        return;
    }

    auto *const usart = reinterpret_cast<stm32f411_usart_regs_t *>(STM32F411_USART2_BASE);
    while (*str != '\0') {
        uint32_t guard = 50000U;
        while ((usart->sr & USART_SR_TXE) == 0U && guard > 0U) {
            --guard;
        }
        usart->dr = static_cast<uint8_t>(*str++);
    }
}

#else

extern "C" void debug_uart2_init(void)
{
}

extern "C" void debug_uart2_write(const char *str)
{
    (void) str;
}

#endif /* ADCS_ENABLE_DEBUG_CONSOLE */
