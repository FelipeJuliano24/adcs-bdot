/*
 * stm32f411_spi.cpp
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
 * \brief Multi-bus STM32F411 bare-metal SPI master implementation (RM0383 §20).
 */

#include "stm32f411_spi.h"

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

/* RM0383 Section 20.5 SPI register layout. */
struct stm32f411_spi_regs_t {
    volatile uint32_t cr1;     /* +0x00 */
    volatile uint32_t cr2;     /* +0x04 */
    volatile uint32_t sr;      /* +0x08 */
    volatile uint32_t dr;      /* +0x0C */
    volatile uint32_t crcpr;   /* +0x10 */
    volatile uint32_t rxcrcr;  /* +0x14 */
    volatile uint32_t txcrcr;  /* +0x18 */
    volatile uint32_t i2scfgr; /* +0x1C */
    volatile uint32_t i2spr;   /* +0x20 */
};

struct spi_bus_hw_desc_t {
    uintptr_t spi_base;
    bool on_apb2;
    uint32_t rcc_bit;
    uint32_t sck_port;
    uint32_t sck_pin;
    uint32_t miso_port;
    uint32_t miso_pin;
    uint32_t mosi_port;
    uint32_t mosi_pin;
    uint32_t af;
    uint32_t cs_port;
    uint32_t cs_pin;
    char lock_name[4];
};

/* RM0383 RCC_APB1ENR / RCC_APB2ENR enable bits. */
constexpr uint32_t RCC_APB1ENR_SPI3EN = (1UL << 15U);
constexpr uint32_t RCC_APB2ENR_SPI4EN = (1UL << 13U);
constexpr uint32_t RCC_APB2ENR_SPI5EN = (1UL << 20U);

/* RM0383 Section 20.5.1 SPI_CR1 & Section 20.5.3 SPI_SR bits. */
constexpr uint32_t SPI_CR1_CPHA = (1UL << 0U);
constexpr uint32_t SPI_CR1_CPOL = (1UL << 1U);
constexpr uint32_t SPI_CR1_MSTR = (1UL << 2U);
constexpr uint32_t SPI_CR1_BR_SHIFT = 3U;
constexpr uint32_t SPI_CR1_SPE = (1UL << 6U);
constexpr uint32_t SPI_CR1_SSI = (1UL << 8U);
constexpr uint32_t SPI_CR1_SSM = (1UL << 9U);

constexpr uint32_t SPI_SR_RXNE = (1UL << 0U);
constexpr uint32_t SPI_SR_TXE = (1UL << 1U);
constexpr uint32_t SPI_SR_BSY = (1UL << 7U);

constexpr uint32_t SPI_POLL_TIMEOUT_LOOPS = 200000U;

constexpr spi_bus_hw_desc_t SPI_HW_DESC[SPI_BUS_COUNT] = {
    {
        STM32F411_SPI3_BASE,
        false,
        RCC_APB1ENR_SPI3EN,
        ADCS_SUN_SPI_SCK_PORT, ADCS_SUN_SPI_SCK_PIN,
        ADCS_SUN_SPI_MISO_PORT, ADCS_SUN_SPI_MISO_PIN,
        ADCS_SUN_SPI_MOSI_PORT, ADCS_SUN_SPI_MOSI_PIN,
        ADCS_SUN_SPI_AF,
        ADCS_SUN_CS_PORT, ADCS_SUN_CS_PIN,
        {'S', 'P', '3', 'L'}
    },
    {
        STM32F411_SPI4_BASE,
        true,
        RCC_APB2ENR_SPI4EN,
        ADCS_CAN_SPI_SCK_PORT, ADCS_CAN_SPI_SCK_PIN,
        ADCS_CAN_SPI_MISO_PORT, ADCS_CAN_SPI_MISO_PIN,
        ADCS_CAN_SPI_MOSI_PORT, ADCS_CAN_SPI_MOSI_PIN,
        ADCS_CAN_SPI_AF,
        ADCS_CAN_CS_PORT, ADCS_CAN_CS_PIN,
        {'S', 'P', '4', 'L'}
    },
    {
        STM32F411_SPI5_BASE,
        true,
        RCC_APB2ENR_SPI5EN,
        ADCS_MAG_SPI_SCK_PORT, ADCS_MAG_SPI_SCK_PIN,
        ADCS_MAG_SPI_MISO_PORT, ADCS_MAG_SPI_MISO_PIN,
        ADCS_MAG_SPI_MOSI_PORT, ADCS_MAG_SPI_MOSI_PIN,
        ADCS_MAG_SPI_AF,
        ADCS_MAG_CS_PORT, ADCS_MAG_CS_PIN,
        {'S', 'P', '5', 'L'}
    }
};

rtems_id spi_mutexes[SPI_BUS_COUNT] = {
    RTEMS_ID_NONE, RTEMS_ID_NONE, RTEMS_ID_NONE
};
bool spi_ready[SPI_BUS_COUNT] = {false, false, false};

bool valid_bus(stm32f411_spi_bus_t bus)
{
    return static_cast<uint32_t>(bus) < static_cast<uint32_t>(SPI_BUS_COUNT);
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

stm32f411_spi_regs_t *spi_regs(stm32f411_spi_bus_t bus)
{
    return reinterpret_cast<stm32f411_spi_regs_t *>(SPI_HW_DESC[bus].spi_base);
}

void configure_af_pin(uint32_t port, uint32_t pin, uint32_t af)
{
    rcc_regs()->ahb1enr |= (1UL << port);
    (void) rcc_regs()->ahb1enr;

    stm32f411_gpio_regs_t *const gpio = gpio_regs(port);
    const uint32_t shift2 = pin * 2U;

    gpio->otyper &= ~(1UL << pin);
    gpio->ospeedr = (gpio->ospeedr & ~(0x3UL << shift2)) | (0x2UL << shift2);
    gpio->pupdr &= ~(0x3UL << shift2);

    const uint32_t afr_idx = pin >> 3U;
    const uint32_t afr_shift = (pin & 0x7U) * 4U;
    gpio->afr[afr_idx] =
        (gpio->afr[afr_idx] & ~(0xFUL << afr_shift)) |
        ((af & 0xFUL) << afr_shift);
    gpio->moder = (gpio->moder & ~(0x3UL << shift2)) | (0x2UL << shift2);
}

void configure_cs_pin(uint32_t port, uint32_t pin)
{
    rcc_regs()->ahb1enr |= (1UL << port);
    (void) rcc_regs()->ahb1enr;

    stm32f411_gpio_regs_t *const gpio = gpio_regs(port);
    const uint32_t shift2 = pin * 2U;

    /* Idle HIGH before switching pin to push-pull output. */
    gpio->bsrr = (1UL << pin);
    gpio->otyper &= ~(1UL << pin);
    gpio->ospeedr = (gpio->ospeedr & ~(0x3UL << shift2)) | (0x2UL << shift2);
    gpio->pupdr &= ~(0x3UL << shift2);
    gpio->moder = (gpio->moder & ~(0x3UL << shift2)) | (0x1UL << shift2);
}

bool wait_spi_sr(stm32f411_spi_regs_t *spi, uint32_t mask, uint32_t expected)
{
    uint32_t guard = SPI_POLL_TIMEOUT_LOOPS;
    while ((spi->sr & mask) != expected) {
        if (guard == 0U) {
            return false;
        }
        --guard;
    }
    return true;
}

} // namespace

extern "C" bool __attribute__((weak)) stm32f411_spi_hw_init(
    stm32f411_spi_bus_t bus,
    stm32f411_spi_mode_t mode,
    stm32f411_spi_br_t prescaler)
{
    if (!valid_bus(bus)) {
        return false;
    }

    const spi_bus_hw_desc_t &desc = SPI_HW_DESC[bus];
    stm32f411_rcc_regs_t *const rcc = rcc_regs();

    configure_af_pin(desc.sck_port, desc.sck_pin, desc.af);
    configure_af_pin(desc.miso_port, desc.miso_pin, desc.af);
    configure_af_pin(desc.mosi_port, desc.mosi_pin, desc.af);
    configure_cs_pin(desc.cs_port, desc.cs_pin);

    if (desc.on_apb2) {
        rcc->apb2enr |= desc.rcc_bit;
        (void) rcc->apb2enr;
        rcc->apb2rstr |= desc.rcc_bit;
        rcc->apb2rstr &= ~desc.rcc_bit;
    } else {
        rcc->apb1enr |= desc.rcc_bit;
        (void) rcc->apb1enr;
        rcc->apb1rstr |= desc.rcc_bit;
        rcc->apb1rstr &= ~desc.rcc_bit;
    }

    stm32f411_spi_regs_t *const spi = spi_regs(bus);
    spi->cr1 = 0U;
    spi->cr2 = 0U;
    spi->i2scfgr = 0U; /* Ensure SPI mode (not I2S). */

    uint32_t cr1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI |
        ((static_cast<uint32_t>(prescaler) & 0x7U) << SPI_CR1_BR_SHIFT);
    if (mode == SPI_MODE_1 || mode == SPI_MODE_3) {
        cr1 |= SPI_CR1_CPHA;
    }
    if (mode == SPI_MODE_2 || mode == SPI_MODE_3) {
        cr1 |= SPI_CR1_CPOL;
    }

    spi->cr1 = cr1;
    spi->cr1 = cr1 | SPI_CR1_SPE;
    return true;
}

extern "C" void __attribute__((weak)) stm32f411_spi_hw_cs_set(
    stm32f411_spi_bus_t bus,
    bool active_low)
{
    if (!valid_bus(bus)) {
        return;
    }

    const spi_bus_hw_desc_t &desc = SPI_HW_DESC[bus];
    stm32f411_gpio_regs_t *const gpio = gpio_regs(desc.cs_port);
    if (active_low) {
        gpio->bsrr = (1UL << (desc.cs_pin + 16U)); /* CS LOW */
    } else {
        gpio->bsrr = (1UL << desc.cs_pin);         /* CS HIGH */
    }
}

extern "C" bool __attribute__((weak)) stm32f411_spi_hw_transfer_raw(
    stm32f411_spi_bus_t bus,
    const uint8_t *tx,
    uint8_t *rx,
    size_t length)
{
    if (!valid_bus(bus)) {
        return false;
    }
    if (length == 0U) {
        return true;
    }

    stm32f411_spi_regs_t *const spi = spi_regs(bus);

    /* Drain any stale unread byte in DR/OVR before starting a new transfer. */
    while ((spi->sr & SPI_SR_RXNE) != 0U) {
        (void) spi->dr;
    }
    (void) spi->sr;

    for (size_t i = 0U; i < length; ++i) {
        if (!wait_spi_sr(spi, SPI_SR_TXE, SPI_SR_TXE)) {
            return false;
        }
        spi->dr = tx ? static_cast<uint32_t>(tx[i]) : 0x00U;

        if (!wait_spi_sr(spi, SPI_SR_RXNE, SPI_SR_RXNE)) {
            return false;
        }
        const uint8_t received = static_cast<uint8_t>(spi->dr);
        if (rx) {
            rx[i] = received;
        }
    }

    return wait_spi_sr(spi, SPI_SR_BSY, 0U);
}

extern "C" bool stm32f411_spi_init(
    stm32f411_spi_bus_t bus,
    stm32f411_spi_mode_t mode,
    stm32f411_spi_br_t prescaler)
{
    if (!valid_bus(bus)) {
        return false;
    }

    if (spi_mutexes[bus] == RTEMS_ID_NONE) {
        const spi_bus_hw_desc_t &desc = SPI_HW_DESC[bus];
        const rtems_status_code status = rtems_semaphore_create(
            rtems_build_name(
                desc.lock_name[0],
                desc.lock_name[1],
                desc.lock_name[2],
                desc.lock_name[3]),
            1U,
            RTEMS_BINARY_SEMAPHORE | RTEMS_PRIORITY | RTEMS_INHERIT_PRIORITY,
            0U,
            &spi_mutexes[bus]);
        if (status != RTEMS_SUCCESSFUL) {
            spi_mutexes[bus] = RTEMS_ID_NONE;
            spi_ready[bus] = false;
            return false;
        }
    }

    if (!stm32f411_spi_hw_init(bus, mode, prescaler)) {
        spi_ready[bus] = false;
        return false;
    }

    stm32f411_spi_hw_cs_set(bus, false);
    spi_ready[bus] = true;
    return true;
}

extern "C" bool stm32f411_spi_is_ready(stm32f411_spi_bus_t bus)
{
    return valid_bus(bus) && spi_ready[bus];
}

extern "C" bool stm32f411_spi_lock(stm32f411_spi_bus_t bus)
{
    if (!valid_bus(bus) || !spi_ready[bus] || spi_mutexes[bus] == RTEMS_ID_NONE) {
        return false;
    }

    return rtems_semaphore_obtain(
        spi_mutexes[bus],
        RTEMS_WAIT,
        RTEMS_NO_TIMEOUT) == RTEMS_SUCCESSFUL;
}

extern "C" void stm32f411_spi_unlock(stm32f411_spi_bus_t bus)
{
    if (valid_bus(bus) && spi_mutexes[bus] != RTEMS_ID_NONE) {
        (void) rtems_semaphore_release(spi_mutexes[bus]);
    }
}

extern "C" void stm32f411_spi_cs_assert(stm32f411_spi_bus_t bus, bool active_low)
{
    if (!valid_bus(bus)) {
        return;
    }
    stm32f411_spi_hw_cs_set(bus, active_low);
}

extern "C" bool stm32f411_spi_transfer_unlocked(
    stm32f411_spi_bus_t bus,
    const uint8_t *tx,
    uint8_t *rx,
    size_t length)
{
    if (!valid_bus(bus) || !spi_ready[bus]) {
        return false;
    }
    return stm32f411_spi_hw_transfer_raw(bus, tx, rx, length);
}

extern "C" bool stm32f411_spi_transfer(
    stm32f411_spi_bus_t bus,
    const uint8_t *tx,
    uint8_t *rx,
    size_t length)
{
    if (!stm32f411_spi_lock(bus)) {
        return false;
    }

    stm32f411_spi_hw_cs_set(bus, true);
    const bool ok = stm32f411_spi_hw_transfer_raw(bus, tx, rx, length);
    stm32f411_spi_hw_cs_set(bus, false);

    stm32f411_spi_unlock(bus);
    return ok;
}
