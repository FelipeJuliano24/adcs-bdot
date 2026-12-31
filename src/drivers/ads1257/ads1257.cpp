/*
 * ads1257.cpp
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
 * \brief Texas Instruments ADS1257 24-bit ADC driver implementation (SBAS656B).
 */

#include "ads1257.h"

#include <cmath>
#include <rtems.h>

#include "../../board/adcs_v2_pinout.h"
#include "../stm32f411_spi.h"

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
};

struct ads1257_hw_desc_t {
    stm32f411_spi_bus_t spi_bus;
    stm32f411_spi_br_t spi_br; /* Keeps fSCLK = 1.2 MHz <= 1.92 MHz (fCLKIN/4) */
    uint32_t drdy_port;
    uint32_t drdy_pin;
};

constexpr ads1257_hw_desc_t ADS_HW[ADS1257_DEV_COUNT] = {
    {
        SPI_BUS_MAG,
        SPI_BR_DIV64, /* APB2 76.8 MHz / 64 = 1.20 MHz */
        ADCS_MAG_DRDY_PORT,
        ADCS_MAG_DRDY_PIN
    },
    {
        SPI_BUS_SUN,
        SPI_BR_DIV32, /* APB1 38.4 MHz / 32 = 1.20 MHz */
        ADCS_SUN_DRDY_PORT,
        ADCS_SUN_DRDY_PIN
    }
};

/* SBAS656B Section 7.6 conservative timing margins at fCLKIN = 7.68 MHz. */
constexpr uint32_t DELAY_T6_US = 10U;  /* >= 50 * tCLKIN (6.51 us) */
constexpr uint32_t DELAY_T11_US = 5U;  /* >= 24 * tCLKIN (3.13 us) */
constexpr uint32_t DELAY_T10_US = 2U;  /* >=  8 * tCLKIN (1.04 us) */
constexpr rtems_interval DRDY_TIMEOUT_TICKS = 50U;
constexpr rtems_interval CAL_TIMEOUT_TICKS = 150U;

constexpr int32_t ADS1257_MAX_POS_CODE = 0x007FFFFF;
constexpr int32_t ADS1257_MIN_NEG_CODE = -0x00800000;

bool dev_ready[ADS1257_DEV_COUNT] = {false, false};
uint8_t dev_pga[ADS1257_DEV_COUNT] = {ADS1257_PGA_1, ADS1257_PGA_1};

bool valid_dev(ads1257_dev_t dev)
{
    return static_cast<uint32_t>(dev) < static_cast<uint32_t>(ADS1257_DEV_COUNT);
}

bool wait_drdy_low(ads1257_dev_t dev, rtems_interval timeout_ticks)
{
    const rtems_interval start = rtems_clock_get_ticks_since_boot();
    while (!ads1257_hw_drdy_is_low(dev)) {
        if ((rtems_clock_get_ticks_since_boot() - start) >= timeout_ticks) {
            return false;
        }
    }
    return true;
}

bool send_standalone_cmd(ads1257_dev_t dev, uint8_t cmd)
{
    const stm32f411_spi_bus_t bus = ADS_HW[dev].spi_bus;
    if (!stm32f411_spi_lock(bus)) {
        return false;
    }

    stm32f411_spi_cs_assert(bus, true);
    const bool ok = stm32f411_spi_transfer_unlocked(bus, &cmd, nullptr, 1U);
    ads1257_hw_delay_us(DELAY_T10_US);
    stm32f411_spi_cs_assert(bus, false);
    ads1257_hw_delay_us(DELAY_T11_US);

    stm32f411_spi_unlock(bus);
    return ok;
}

bool write_register(ads1257_dev_t dev, uint8_t reg, uint8_t value)
{
    const stm32f411_spi_bus_t bus = ADS_HW[dev].spi_bus;
    const uint8_t tx[3] = {
        static_cast<uint8_t>(ADS1257_CMD_WREG | (reg & 0x0FU)),
        0x00U, /* Write 1 register (n - 1 = 0) */
        value
    };

    if (!stm32f411_spi_lock(bus)) {
        return false;
    }

    stm32f411_spi_cs_assert(bus, true);
    const bool ok = stm32f411_spi_transfer_unlocked(bus, tx, nullptr, sizeof(tx));
    ads1257_hw_delay_us(DELAY_T10_US);
    stm32f411_spi_cs_assert(bus, false);
    ads1257_hw_delay_us(DELAY_T11_US);

    stm32f411_spi_unlock(bus);
    return ok;
}

bool read_register(ads1257_dev_t dev, uint8_t reg, uint8_t *val_out)
{
    if (!val_out) {
        return false;
    }

    const stm32f411_spi_bus_t bus = ADS_HW[dev].spi_bus;
    const uint8_t cmd[2] = {
        static_cast<uint8_t>(ADS1257_CMD_RREG | (reg & 0x0FU)),
        0x00U /* Read 1 register (n - 1 = 0) */
    };
    uint8_t rx = 0U;

    if (!stm32f411_spi_lock(bus)) {
        return false;
    }

    stm32f411_spi_cs_assert(bus, true);
    bool ok = stm32f411_spi_transfer_unlocked(bus, cmd, nullptr, sizeof(cmd));
    if (ok) {
        /* SBAS656B Figure 1: wait t6 >= 50*tCLKIN before clocking out register data. */
        ads1257_hw_delay_us(DELAY_T6_US);
        ok = stm32f411_spi_transfer_unlocked(bus, nullptr, &rx, 1U);
    }
    ads1257_hw_delay_us(DELAY_T10_US);
    stm32f411_spi_cs_assert(bus, false);
    ads1257_hw_delay_us(DELAY_T11_US);

    stm32f411_spi_unlock(bus);

    if (ok) {
        *val_out = rx;
    }
    return ok;
}

} // namespace

extern "C" void __attribute__((weak)) ads1257_hw_configure_drdy_pin(ads1257_dev_t dev)
{
    if (!valid_dev(dev)) {
        return;
    }

    const ads1257_hw_desc_t &hw = ADS_HW[dev];
    stm32f411_rcc_regs_t *const rcc =
        reinterpret_cast<stm32f411_rcc_regs_t *>(STM32F411_RCC_BASE);
    rcc->ahb1enr |= (1UL << hw.drdy_port);
    (void) rcc->ahb1enr;

    stm32f411_gpio_regs_t *const gpio = reinterpret_cast<stm32f411_gpio_regs_t *>(
        STM32F411_GPIOA_BASE + hw.drdy_port * STM32F411_GPIO_STRIDE);
    const uint32_t shift2 = hw.drdy_pin * 2U;
    gpio->moder &= ~(0x3UL << shift2);
    /* Pull-up keeps DRDY HIGH if ADS1257 is unpowered or disconnected. */
    gpio->pupdr = (gpio->pupdr & ~(0x3UL << shift2)) | (0x1UL << shift2);
}

extern "C" bool __attribute__((weak)) ads1257_hw_drdy_is_low(ads1257_dev_t dev)
{
    if (!valid_dev(dev)) {
        return false;
    }
    const ads1257_hw_desc_t &hw = ADS_HW[dev];
    stm32f411_gpio_regs_t *const gpio = reinterpret_cast<stm32f411_gpio_regs_t *>(
        STM32F411_GPIOA_BASE + hw.drdy_port * STM32F411_GPIO_STRIDE);
    return (gpio->idr & (1UL << hw.drdy_pin)) == 0U;
}

extern "C" void __attribute__((weak)) ads1257_hw_delay_us(uint32_t us)
{
    /* Conservative spin delay at 76.8 MHz (~20 loop iterations per us). */
    const uint32_t cycles = us * 20U;
    for (volatile uint32_t i = 0U; i < cycles; ++i) {
        __asm__ volatile("" ::: "memory");
    }
}

extern "C" int32_t ads1257_sign_extend_24(const uint8_t bytes[3])
{
    if (!bytes) {
        return 0;
    }
    uint32_t u = (static_cast<uint32_t>(bytes[0]) << 16U) |
                 (static_cast<uint32_t>(bytes[1]) << 8U) |
                 static_cast<uint32_t>(bytes[2]);
    if ((u & 0x00800000UL) != 0U) {
        u |= 0xFF000000UL;
    }
    return static_cast<int32_t>(u);
}

extern "C" bool ads1257_is_saturated_24(int32_t raw24)
{
    return raw24 >= ADS1257_MAX_POS_CODE || raw24 <= ADS1257_MIN_NEG_CODE;
}

extern "C" float ads1257_raw_to_volts(int32_t raw24, float vref_volts, uint8_t pga_code)
{
    if (!std::isfinite(vref_volts) || vref_volts <= 0.0f || pga_code > ADS1257_PGA_64) {
        return 0.0f;
    }
    const float gain = static_cast<float>(1U << pga_code);
    /* SBAS656B Section 9.5.4: Full-Scale = +/- (2 * VREF / PGA) for +/- (2^23 - 1). */
    const float full_scale_v = (2.0f * vref_volts) / gain;
    return (static_cast<float>(raw24) / 8388607.0f) * full_scale_v;
}

extern "C" bool ads1257_init(ads1257_dev_t dev, uint8_t drate_code, uint8_t pga_code)
{
    if (!valid_dev(dev) || pga_code > ADS1257_PGA_64) {
        return false;
    }

    dev_ready[dev] = false;
    ads1257_hw_configure_drdy_pin(dev);

    const ads1257_hw_desc_t &hw = ADS_HW[dev];
    if (!stm32f411_spi_init(hw.spi_bus, SPI_MODE_1, hw.spi_br)) {
        return false;
    }

    if (!send_standalone_cmd(dev, ADS1257_CMD_RESET)) {
        return false;
    }
    if (!wait_drdy_low(dev, DRDY_TIMEOUT_TICKS)) {
        return false;
    }

    /* Exit Read Data Continuous mode before accessing registers (SBAS656B §9.5.3). */
    if (!send_standalone_cmd(dev, ADS1257_CMD_SDATAC)) {
        return false;
    }

    /*
     * STATUS = 0x00: ORDER=0 (MSB first), ACAL=0 (manual cal), BUFEN=0 (OFF!).
     * Buffer OFF is mandatory because HMC100x outputs swing above AVDD - 2.0 V (3.0 V).
     * ADCON  = pga_code: CLKOUT=00 (OFF), SDCS=00 (OFF), PGA=pga_code.
     */
    const uint8_t adcon_val = static_cast<uint8_t>(pga_code & 0x07U);
    if (!write_register(dev, ADS1257_REG_STATUS, 0x00U) ||
        !write_register(dev, ADS1257_REG_ADCON, adcon_val) ||
        !write_register(dev, ADS1257_REG_DRATE, drate_code) ||
        !write_register(dev, ADS1257_REG_IO, 0x00U)) {
        return false;
    }

    /* Read back ADCON and DRATE to verify SPI communication with the ADC. */
    uint8_t adcon_rb = 0xFFU;
    uint8_t drate_rb = 0xFFU;
    if (!read_register(dev, ADS1257_REG_ADCON, &adcon_rb) ||
        !read_register(dev, ADS1257_REG_DRATE, &drate_rb) ||
        adcon_rb != adcon_val ||
        drate_rb != drate_code) {
        return false;
    }

    /* Run internal self-offset calibration (SELFOCAL) and wait for DRDY LOW. */
    if (!send_standalone_cmd(dev, ADS1257_CMD_SELFOCAL) ||
        !wait_drdy_low(dev, CAL_TIMEOUT_TICKS)) {
        return false;
    }

    dev_pga[dev] = pga_code;
    dev_ready[dev] = true;
    return true;
}

extern "C" bool ads1257_is_ready(ads1257_dev_t dev)
{
    return valid_dev(dev) && dev_ready[dev];
}

extern "C" bool ads1257_read_diff_raw(
    ads1257_dev_t dev,
    uint8_t pos_ain,
    uint8_t neg_ain,
    int32_t *raw24_out)
{
    if (!valid_dev(dev) || !dev_ready[dev] || !raw24_out ||
        pos_ain > 3U || neg_ain > 3U) {
        return false;
    }

    const uint8_t mux_val =
        static_cast<uint8_t>(((pos_ain & 0x0FU) << 4U) | (neg_ain & 0x0FU));

    /* SBAS656B Section 9.4.1 clean multiplexing sequence: WREG MUX -> SYNC -> WAKEUP -> DRDY -> RDATA. */
    if (!write_register(dev, ADS1257_REG_MUX, mux_val) ||
        !send_standalone_cmd(dev, ADS1257_CMD_SYNC) ||
        !send_standalone_cmd(dev, ADS1257_CMD_WAKEUP)) {
        dev_ready[dev] = false;
        return false;
    }

    if (!wait_drdy_low(dev, DRDY_TIMEOUT_TICKS)) {
        dev_ready[dev] = false;
        return false;
    }

    const stm32f411_spi_bus_t bus = ADS_HW[dev].spi_bus;
    if (!stm32f411_spi_lock(bus)) {
        return false;
    }

    const uint8_t cmd = ADS1257_CMD_RDATA;
    uint8_t rx[3] = {};

    stm32f411_spi_cs_assert(bus, true);
    bool ok = stm32f411_spi_transfer_unlocked(bus, &cmd, nullptr, 1U);
    if (ok) {
        ads1257_hw_delay_us(DELAY_T6_US);
        ok = stm32f411_spi_transfer_unlocked(bus, nullptr, rx, sizeof(rx));
    }
    ads1257_hw_delay_us(DELAY_T10_US);
    stm32f411_spi_cs_assert(bus, false);
    ads1257_hw_delay_us(DELAY_T11_US);

    stm32f411_spi_unlock(bus);

    if (!ok) {
        dev_ready[dev] = false;
        return false;
    }

    *raw24_out = ads1257_sign_extend_24(rx);
    return true;
}

extern "C" bool ads1257_read_diff_volts(
    ads1257_dev_t dev,
    uint8_t pos_ain,
    uint8_t neg_ain,
    float *volts_out,
    bool *saturated_out)
{
    if (!volts_out) {
        return false;
    }

    int32_t raw = 0;
    if (!ads1257_read_diff_raw(dev, pos_ain, neg_ain, &raw)) {
        return false;
    }

    const bool sat = ads1257_is_saturated_24(raw);
    if (saturated_out) {
        *saturated_out = sat;
    }
    if (sat) {
        return false;
    }

    const float v = ads1257_raw_to_volts(raw, ADS1257_VREF_VOLTS, dev_pga[dev]);
    if (!std::isfinite(v)) {
        return false;
    }

    *volts_out = v;
    return true;
}
