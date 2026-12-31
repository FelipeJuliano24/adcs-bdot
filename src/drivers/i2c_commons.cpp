/*
 * i2c_commons.cpp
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
 * \brief Multi-bus STM32F411 I2C master driver following STMicroelectronics
 *        RM0383 Section 18 (Inter-integrated circuit interface, I2C).
 *
 * Implements independent RTEMS mutexes, exact 1/2/N-byte Repeated-START RX
 * sequences, deterministic tick timeouts, and 9-clock SCL bus-hang recovery
 * for both I2C1 (Reaction Wheels) and I2C3 (A3G4250D gyroscope).
 */

#include "i2c_commons.h"

#include <rtems.h>

#include "../board/adcs_v2_pinout.h"
#include "../board/stm32f411_clock.h"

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

struct stm32f411_i2c_regs_t {
    volatile uint32_t cr1;
    volatile uint32_t cr2;
    volatile uint32_t oar1;
    volatile uint32_t oar2;
    volatile uint32_t dr;
    volatile uint32_t sr1;
    volatile uint32_t sr2;
    volatile uint32_t ccr;
    volatile uint32_t trise;
};

struct i2c_bus_desc_t {
    uintptr_t i2c_base;
    uint32_t apb1_bit;
    uint32_t scl_port;
    uint32_t scl_pin;
    uint32_t sda_port;
    uint32_t sda_pin;
    uint32_t gpio_af;
    uint32_t speed_hz;
    char lock_name[4];
};

constexpr uint32_t RCC_APB1ENR_I2C1EN = (1UL << 21U);
constexpr uint32_t RCC_APB1ENR_I2C3EN = (1UL << 23U);

constexpr i2c_bus_desc_t I2C_BUS_DESC[I2C_BUS_COUNT] = {
    {
        STM32F411_I2C1_BASE,
        RCC_APB1ENR_I2C1EN,
        ADCS_RW_I2C_SCL_PORT, ADCS_RW_I2C_SCL_PIN,
        ADCS_RW_I2C_SDA_PORT, ADCS_RW_I2C_SDA_PIN,
        ADCS_RW_I2C_AF,
        ADCS_RW_I2C_SPEED_HZ,
        {'I', '2', 'C', '1'}
    },
    {
        STM32F411_I2C3_BASE,
        RCC_APB1ENR_I2C3EN,
        ADCS_GYRO_I2C_SCL_PORT, ADCS_GYRO_I2C_SCL_PIN,
        ADCS_GYRO_I2C_SDA_PORT, ADCS_GYRO_I2C_SDA_PIN,
        ADCS_GYRO_I2C_AF,
        ADCS_GYRO_I2C_SPEED_HZ,
        {'I', '2', 'C', '3'}
    }
};

/* RM0383 Section 18.6 I2C register bit definitions. */
constexpr uint32_t I2C_CR1_PE = (1UL << 0U);
constexpr uint32_t I2C_CR1_START = (1UL << 8U);
constexpr uint32_t I2C_CR1_STOP = (1UL << 9U);
constexpr uint32_t I2C_CR1_ACK = (1UL << 10U);
constexpr uint32_t I2C_CR1_POS = (1UL << 11U);
constexpr uint32_t I2C_CR1_SWRST = (1UL << 15U);

constexpr uint32_t I2C_OAR1_KEEP_BIT14 = (1UL << 14U);

constexpr uint32_t I2C_SR1_SB = (1UL << 0U);
constexpr uint32_t I2C_SR1_ADDR = (1UL << 1U);
constexpr uint32_t I2C_SR1_BTF = (1UL << 2U);
constexpr uint32_t I2C_SR1_RXNE = (1UL << 6U);
constexpr uint32_t I2C_SR1_TXE = (1UL << 7U);
constexpr uint32_t I2C_SR1_BERR = (1UL << 8U);
constexpr uint32_t I2C_SR1_ARLO = (1UL << 9U);
constexpr uint32_t I2C_SR1_AF = (1UL << 10U);
constexpr uint32_t I2C_SR1_OVR = (1UL << 11U);
constexpr uint32_t I2C_SR1_ERROR_MASK =
    I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR;

constexpr uint32_t I2C_SR2_BUSY = (1UL << 1U);
constexpr uint32_t I2C_CCR_FS = (1UL << 15U);

/* Deterministic timeout per flag wait (~20 ms at 1 kHz RTEMS tick). */
constexpr rtems_interval I2C_TIMEOUT_TICKS = 20U;
constexpr uint32_t I2C_RECOVERY_DELAY_CYCLES = 400U;

rtems_id i2c_mutexes[I2C_BUS_COUNT] = {RTEMS_ID_NONE, RTEMS_ID_NONE};
bool i2c_ready[I2C_BUS_COUNT] = {false, false};

bool valid_bus(i2c_bus_id_t bus)
{
    return static_cast<uint32_t>(bus) < static_cast<uint32_t>(I2C_BUS_COUNT);
}

stm32f411_rcc_regs_t *rcc_regs()
{
    return reinterpret_cast<stm32f411_rcc_regs_t *>(STM32F411_RCC_BASE);
}

stm32f411_gpio_regs_t *gpio_regs(uint32_t port_index)
{
    return reinterpret_cast<stm32f411_gpio_regs_t *>(
        STM32F411_GPIOA_BASE + port_index * STM32F411_GPIO_STRIDE);
}

stm32f411_i2c_regs_t *i2c_regs(i2c_bus_id_t bus)
{
    return reinterpret_cast<stm32f411_i2c_regs_t *>(I2C_BUS_DESC[bus].i2c_base);
}

bool i2c_lock(i2c_bus_id_t bus)
{
    return valid_bus(bus) &&
        i2c_mutexes[bus] != RTEMS_ID_NONE &&
        rtems_semaphore_obtain(i2c_mutexes[bus], RTEMS_WAIT, RTEMS_NO_TIMEOUT) ==
            RTEMS_SUCCESSFUL;
}

void i2c_unlock(i2c_bus_id_t bus)
{
    if (valid_bus(bus) && i2c_mutexes[bus] != RTEMS_ID_NONE) {
        (void) rtems_semaphore_release(i2c_mutexes[bus]);
    }
}

void short_bus_delay()
{
    for (volatile uint32_t i = 0U; i < I2C_RECOVERY_DELAY_CYCLES; ++i) {
        __asm__ volatile("" ::: "memory");
    }
}

void configure_gpio_pin(uint32_t port, uint32_t pin, uint32_t mode, uint32_t af)
{
    rcc_regs()->ahb1enr |= (1UL << port);
    (void) rcc_regs()->ahb1enr;

    stm32f411_gpio_regs_t *const gpio = gpio_regs(port);
    const uint32_t shift2 = pin * 2U;

    gpio->otyper |= (1UL << pin); /* Open-drain output type. */
    gpio->ospeedr = (gpio->ospeedr & ~(0x3UL << shift2)) | (0x2UL << shift2);
    gpio->pupdr = (gpio->pupdr & ~(0x3UL << shift2)) | (0x1UL << shift2);

    if (mode == 2U) {
        const uint32_t afr_idx = pin >> 3U;
        const uint32_t afr_shift = (pin & 0x7U) * 4U;
        gpio->afr[afr_idx] =
            (gpio->afr[afr_idx] & ~(0xFUL << afr_shift)) |
            ((af & 0xFUL) << afr_shift);
    }

    gpio->moder = (gpio->moder & ~(0x3UL << shift2)) | ((mode & 0x3UL) << shift2);
}

void configure_i2c_pins_af(i2c_bus_id_t bus)
{
    const i2c_bus_desc_t &desc = I2C_BUS_DESC[bus];
    configure_gpio_pin(desc.scl_port, desc.scl_pin, 2U, desc.gpio_af);
    configure_gpio_pin(desc.sda_port, desc.sda_pin, 2U, desc.gpio_af);
}

void configure_i2c_peripheral(i2c_bus_id_t bus)
{
    const i2c_bus_desc_t &desc = I2C_BUS_DESC[bus];
    stm32f411_rcc_regs_t *const rcc = rcc_regs();
    stm32f411_i2c_regs_t *const i2c = i2c_regs(bus);

    rcc->apb1enr |= desc.apb1_bit;
    (void) rcc->apb1enr;

    rcc->apb1rstr |= desc.apb1_bit;
    short_bus_delay();
    rcc->apb1rstr &= ~desc.apb1_bit;

    i2c->cr1 = I2C_CR1_SWRST;
    short_bus_delay();
    i2c->cr1 = 0U;

    const uint32_t pclk1_hz = stm32f411_clock_get_pclk1_hz();
    uint32_t freq_mhz = pclk1_hz / 1000000UL;
    if (freq_mhz < 2U) {
        freq_mhz = 2U;
    } else if (freq_mhz > 50U) {
        freq_mhz = 50U;
    }

    i2c->cr2 = freq_mhz & 0x3FU;
    i2c->oar1 = I2C_OAR1_KEEP_BIT14;

    if (desc.speed_hz <= 100000UL) {
        uint32_t ccr = pclk1_hz / (2U * desc.speed_hz);
        if (ccr < 4U) {
            ccr = 4U;
        } else if (ccr > 0x0FFFU) {
            ccr = 0x0FFFU;
        }
        i2c->ccr = ccr;
        i2c->trise = (freq_mhz + 1U) & 0x3FU;
    } else {
        /* RM0383 Section 18.6.8: Fast mode (DUTY=0 -> Tlow = 2*Thigh). */
        uint32_t ccr = pclk1_hz / (3U * desc.speed_hz);
        if (ccr < 1U) {
            ccr = 1U;
        } else if (ccr > 0x0FFFU) {
            ccr = 0x0FFFU;
        }
        i2c->ccr = I2C_CCR_FS | ccr;
        i2c->trise = (((freq_mhz * 300U) / 1000U) + 1U) & 0x3FU;
    }

    i2c->cr1 = I2C_CR1_PE;
}

void recover_i2c_bus(i2c_bus_id_t bus)
{
    const i2c_bus_desc_t &desc = I2C_BUS_DESC[bus];
    stm32f411_i2c_regs_t *const i2c = i2c_regs(bus);
    i2c->cr1 &= ~I2C_CR1_PE;

    stm32f411_gpio_regs_t *const scl_gpio = gpio_regs(desc.scl_port);
    stm32f411_gpio_regs_t *const sda_gpio = gpio_regs(desc.sda_port);
    const uint32_t scl_set = (1UL << desc.scl_pin);
    const uint32_t scl_clr = (1UL << (desc.scl_pin + 16U));
    const uint32_t sda_set = (1UL << desc.sda_pin);
    const uint32_t sda_clr = (1UL << (desc.sda_pin + 16U));

    scl_gpio->bsrr = scl_set;
    sda_gpio->bsrr = sda_set;
    configure_gpio_pin(desc.scl_port, desc.scl_pin, 1U, 0U);
    configure_gpio_pin(desc.sda_port, desc.sda_pin, 1U, 0U);

    for (uint8_t pulse = 0U; pulse < 9U; ++pulse) {
        if ((sda_gpio->idr & sda_set) != 0U) {
            break;
        }
        scl_gpio->bsrr = scl_clr;
        short_bus_delay();
        scl_gpio->bsrr = scl_set;
        short_bus_delay();
    }

    sda_gpio->bsrr = sda_clr;
    short_bus_delay();
    scl_gpio->bsrr = scl_set;
    short_bus_delay();
    sda_gpio->bsrr = sda_set;
    short_bus_delay();

    configure_i2c_pins_af(bus);
    configure_i2c_peripheral(bus);
}

bool timed_out(rtems_interval start)
{
    return (rtems_clock_get_ticks_since_boot() - start) >= I2C_TIMEOUT_TICKS;
}

bool wait_sr1_flag(stm32f411_i2c_regs_t *i2c, uint32_t flag)
{
    const rtems_interval start = rtems_clock_get_ticks_since_boot();
    while ((i2c->sr1 & flag) == 0U) {
        if ((i2c->sr1 & I2C_SR1_ERROR_MASK) != 0U || timed_out(start)) {
            return false;
        }
    }
    return true;
}

bool wait_bus_idle(stm32f411_i2c_regs_t *i2c)
{
    const rtems_interval start = rtems_clock_get_ticks_since_boot();
    while ((i2c->sr2 & I2C_SR2_BUSY) != 0U) {
        if (timed_out(start)) {
            return false;
        }
    }
    return true;
}

void abort_and_recover(i2c_bus_id_t bus)
{
    stm32f411_i2c_regs_t *const i2c = i2c_regs(bus);
    i2c->cr1 |= I2C_CR1_STOP;
    i2c->sr1 &= ~I2C_SR1_ERROR_MASK;
    recover_i2c_bus(bus);
}

void clear_addr_flag(stm32f411_i2c_regs_t *i2c)
{
    (void) i2c->sr1;
    (void) i2c->sr2;
}

} // namespace

extern "C" bool __attribute__((weak)) i2c_hw_init_bus(i2c_bus_id_t bus)
{
    if (!valid_bus(bus)) {
        return false;
    }
    recover_i2c_bus(bus);
    return true;
}

extern "C" bool __attribute__((weak)) i2c_hw_write_registers(
    i2c_bus_id_t bus,
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    const uint8_t *data,
    size_t length)
{
    stm32f411_i2c_regs_t *const i2c = i2c_regs(bus);
    bool ok = false;

    do {
        if (!wait_bus_idle(i2c)) {
            break;
        }

        i2c->cr1 &= ~I2C_CR1_POS;
        i2c->cr1 |= I2C_CR1_START;
        if (!wait_sr1_flag(i2c, I2C_SR1_SB)) {
            break;
        }

        i2c->dr = static_cast<uint32_t>(slave_addr_7bit << 1U);
        if (!wait_sr1_flag(i2c, I2C_SR1_ADDR)) {
            break;
        }
        clear_addr_flag(i2c);

        if (!wait_sr1_flag(i2c, I2C_SR1_TXE)) {
            break;
        }
        i2c->dr = reg_addr;

        bool tx_ok = true;
        for (size_t i = 0U; i < length; ++i) {
            if (!wait_sr1_flag(i2c, I2C_SR1_TXE)) {
                tx_ok = false;
                break;
            }
            i2c->dr = data[i];
        }
        if (!tx_ok || !wait_sr1_flag(i2c, I2C_SR1_BTF)) {
            break;
        }

        i2c->cr1 |= I2C_CR1_STOP;
        ok = true;
    } while (false);

    if (!ok) {
        abort_and_recover(bus);
    }

    return ok;
}

extern "C" bool __attribute__((weak)) i2c_hw_read_registers(
    i2c_bus_id_t bus,
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    uint8_t *buffer,
    size_t length)
{
    stm32f411_i2c_regs_t *const i2c = i2c_regs(bus);
    bool ok = false;

    do {
        if (!wait_bus_idle(i2c)) {
            break;
        }

        i2c->cr1 &= ~I2C_CR1_POS;
        i2c->cr1 |= I2C_CR1_ACK | I2C_CR1_START;
        if (!wait_sr1_flag(i2c, I2C_SR1_SB)) {
            break;
        }

        i2c->dr = static_cast<uint32_t>(slave_addr_7bit << 1U);
        if (!wait_sr1_flag(i2c, I2C_SR1_ADDR)) {
            break;
        }
        clear_addr_flag(i2c);

        if (!wait_sr1_flag(i2c, I2C_SR1_TXE)) {
            break;
        }
        i2c->dr = reg_addr;
        if (!wait_sr1_flag(i2c, I2C_SR1_BTF)) {
            break;
        }

        if (length == 2U) {
            i2c->cr1 |= I2C_CR1_POS | I2C_CR1_ACK;
        }
        i2c->cr1 |= I2C_CR1_START;
        if (!wait_sr1_flag(i2c, I2C_SR1_SB)) {
            break;
        }

        i2c->dr = static_cast<uint32_t>((slave_addr_7bit << 1U) | 0x01U);
        if (!wait_sr1_flag(i2c, I2C_SR1_ADDR)) {
            break;
        }

        rtems_interrupt_level level;

        if (length == 1U) {
            i2c->cr1 &= ~I2C_CR1_ACK;
            rtems_interrupt_disable(level);
            clear_addr_flag(i2c);
            i2c->cr1 |= I2C_CR1_STOP;
            rtems_interrupt_enable(level);

            if (!wait_sr1_flag(i2c, I2C_SR1_RXNE)) {
                break;
            }
            buffer[0] = static_cast<uint8_t>(i2c->dr);
            ok = true;
        } else if (length == 2U) {
            rtems_interrupt_disable(level);
            clear_addr_flag(i2c);
            i2c->cr1 &= ~I2C_CR1_ACK;
            rtems_interrupt_enable(level);

            if (!wait_sr1_flag(i2c, I2C_SR1_BTF)) {
                break;
            }

            rtems_interrupt_disable(level);
            i2c->cr1 |= I2C_CR1_STOP;
            buffer[0] = static_cast<uint8_t>(i2c->dr);
            rtems_interrupt_enable(level);
            buffer[1] = static_cast<uint8_t>(i2c->dr);

            i2c->cr1 &= ~I2C_CR1_POS;
            ok = true;
        } else {
            clear_addr_flag(i2c);
            size_t index = 0U;
            bool rx_ok = true;

            while (length - index > 3U) {
                if (!wait_sr1_flag(i2c, I2C_SR1_RXNE)) {
                    rx_ok = false;
                    break;
                }
                buffer[index++] = static_cast<uint8_t>(i2c->dr);
            }
            if (!rx_ok) {
                break;
            }

            if (!wait_sr1_flag(i2c, I2C_SR1_BTF)) {
                break;
            }
            i2c->cr1 &= ~I2C_CR1_ACK;
            buffer[index++] = static_cast<uint8_t>(i2c->dr);

            if (!wait_sr1_flag(i2c, I2C_SR1_BTF)) {
                break;
            }
            rtems_interrupt_disable(level);
            i2c->cr1 |= I2C_CR1_STOP;
            buffer[index++] = static_cast<uint8_t>(i2c->dr);
            rtems_interrupt_enable(level);

            buffer[index] = static_cast<uint8_t>(i2c->dr);
            ok = true;
        }
    } while (false);

    if (!ok) {
        abort_and_recover(bus);
    }

    return ok;
}

extern "C" bool i2c_bus_init(i2c_bus_id_t bus)
{
    if (!valid_bus(bus)) {
        return false;
    }
    if (i2c_ready[bus]) {
        return true;
    }

    if (i2c_mutexes[bus] == RTEMS_ID_NONE) {
        const i2c_bus_desc_t &desc = I2C_BUS_DESC[bus];
        const rtems_status_code status = rtems_semaphore_create(
            rtems_build_name(
                desc.lock_name[0],
                desc.lock_name[1],
                desc.lock_name[2],
                desc.lock_name[3]),
            1U,
            RTEMS_BINARY_SEMAPHORE | RTEMS_PRIORITY | RTEMS_INHERIT_PRIORITY,
            0U,
            &i2c_mutexes[bus]);
        if (status != RTEMS_SUCCESSFUL) {
            i2c_mutexes[bus] = RTEMS_ID_NONE;
            return false;
        }
    }

    if (!i2c_hw_init_bus(bus)) {
        return false;
    }

    i2c_ready[bus] = true;
    return true;
}

extern "C" bool i2c_bus_is_ready(i2c_bus_id_t bus)
{
    return valid_bus(bus) && i2c_ready[bus];
}

extern "C" bool i2c_bus_write_registers(
    i2c_bus_id_t bus,
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    const uint8_t *data,
    size_t length)
{
    if (!valid_bus(bus) || !i2c_ready[bus] || (length > 0U && !data)) {
        return false;
    }
    if (!i2c_lock(bus)) {
        return false;
    }

    const bool ok = i2c_hw_write_registers(bus, slave_addr_7bit, reg_addr, data, length);
    i2c_unlock(bus);
    return ok;
}

extern "C" bool i2c_bus_write_register(
    i2c_bus_id_t bus,
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    uint8_t value)
{
    return i2c_bus_write_registers(bus, slave_addr_7bit, reg_addr, &value, 1U);
}

extern "C" bool i2c_bus_read_registers(
    i2c_bus_id_t bus,
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    uint8_t *buffer,
    size_t length)
{
    if (!valid_bus(bus) || !i2c_ready[bus] || !buffer || length == 0U) {
        return false;
    }
    if (!i2c_lock(bus)) {
        return false;
    }

    const bool ok = i2c_hw_read_registers(bus, slave_addr_7bit, reg_addr, buffer, length);
    i2c_unlock(bus);
    return ok;
}

extern "C" bool i2c_bus_read_register(
    i2c_bus_id_t bus,
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    uint8_t *value)
{
    return i2c_bus_read_registers(bus, slave_addr_7bit, reg_addr, value, 1U);
}
