/*
 * i2c_commons.cpp
 *
 * Copyright (C) 2026, SpaceLab.
 *
 * This file is part of ACS B-DOT.
 *
 * ACS B-DOT is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * ACS B-DOT is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with ACS B-DOT. If not, see <http://www.gnu.org/licenses/>.
 *
 */

/**
 * \brief STM32F4 I2C master driver following STMicroelectronics RM0090
 *        Section 27 (Inter-integrated circuit interface, I2C).
 *
 * Implements:
 *   - RTEMS priority-inheriting binary semaphore ("I2CL") for bus exclusion.
 *   - RM0090 Section 27.3.3 exact 1-byte, 2-byte (POS), and N-byte master
 *     receive sequences with Repeated START.
 *   - Deterministic tick timeouts on every bus flag.
 *   - 9-clock SCL toggle + SWRST recovery if a slave holds SDA low.
 */

#include "i2c_commons.h"

#include <rtems.h>
#include <bsp/rcc.h>

namespace {

/* STM32F4 RM0090 memory-mapped register layouts. */
struct stm32f4_rcc_regs_t {
    volatile uint32_t cr;
    volatile uint32_t pllcfgr;
    volatile uint32_t cfgr;
    volatile uint32_t cir;
    volatile uint32_t ahb1rstr;
    volatile uint32_t ahb2rstr;
    volatile uint32_t ahb3rstr;
    volatile uint32_t reserved_1c;
    volatile uint32_t apb1rstr;
    volatile uint32_t apb2rstr;
    volatile uint32_t reserved_28[2];
    volatile uint32_t ahb1enr;
    volatile uint32_t ahb2enr;
    volatile uint32_t ahb3enr;
    volatile uint32_t reserved_3c;
    volatile uint32_t apb1enr;
    volatile uint32_t apb2enr;
};

struct stm32f4_gpio_regs_t {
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

struct stm32f4_i2c_regs_t {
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

constexpr uintptr_t STM32F4_RCC_BASE = 0x40023800U;
constexpr uintptr_t STM32F4_GPIOA_BASE = 0x40020000U;
constexpr uintptr_t STM32F4_GPIO_STRIDE = 0x0400U;

#if SENSOR_I2C_INSTANCE == 1U
constexpr uintptr_t SENSOR_I2C_BASE = 0x40005400U; /* I2C1 */
constexpr uint32_t SENSOR_I2C_APB1_BIT = (1UL << 21U);
#elif SENSOR_I2C_INSTANCE == 2U
constexpr uintptr_t SENSOR_I2C_BASE = 0x40005800U; /* I2C2 */
constexpr uint32_t SENSOR_I2C_APB1_BIT = (1UL << 22U);
#elif SENSOR_I2C_INSTANCE == 3U
constexpr uintptr_t SENSOR_I2C_BASE = 0x40005C00U; /* I2C3 */
constexpr uint32_t SENSOR_I2C_APB1_BIT = (1UL << 23U);
#else
#error "SENSOR_I2C_INSTANCE must be 1, 2, or 3"
#endif

/* RM0090 Section 27.6 I2C register bit definitions. */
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

stm32f4_rcc_regs_t *rcc_regs()
{
    return reinterpret_cast<stm32f4_rcc_regs_t *>(STM32F4_RCC_BASE);
}

stm32f4_gpio_regs_t *gpio_regs(uint32_t port_index)
{
    return reinterpret_cast<stm32f4_gpio_regs_t *>(
        STM32F4_GPIOA_BASE + port_index * STM32F4_GPIO_STRIDE);
}

stm32f4_i2c_regs_t *i2c_regs()
{
    return reinterpret_cast<stm32f4_i2c_regs_t *>(SENSOR_I2C_BASE);
}

rtems_id i2c_mutex = RTEMS_ID_NONE;
bool i2c_initialised = false;

bool i2c_lock()
{
    return i2c_mutex != RTEMS_ID_NONE &&
        rtems_semaphore_obtain(i2c_mutex, RTEMS_WAIT, RTEMS_NO_TIMEOUT) ==
            RTEMS_SUCCESSFUL;
}

void i2c_unlock()
{
    if (i2c_mutex != RTEMS_ID_NONE) {
        (void) rtems_semaphore_release(i2c_mutex);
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

    stm32f4_gpio_regs_t *const gpio = gpio_regs(port);
    const uint32_t shift2 = pin * 2U;

    /* Open-drain output type (bit = 1). */
    gpio->otyper |= (1UL << pin);
    /* High output speed (10b). */
    gpio->ospeedr = (gpio->ospeedr & ~(0x3UL << shift2)) | (0x2UL << shift2);
    /* Internal pull-up (01b) assisting external 4.7 kOhm pull-ups. */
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

void configure_i2c_pins_af()
{
    configure_gpio_pin(
        SENSOR_I2C_SCL_GPIO_PORT,
        SENSOR_I2C_SCL_GPIO_PIN,
        2U,
        SENSOR_I2C_GPIO_AF);
    configure_gpio_pin(
        SENSOR_I2C_SDA_GPIO_PORT,
        SENSOR_I2C_SDA_GPIO_PIN,
        2U,
        SENSOR_I2C_GPIO_AF);
}

void configure_i2c_peripheral()
{
    stm32f4_rcc_regs_t *const rcc = rcc_regs();
    stm32f4_i2c_regs_t *const i2c = i2c_regs();

    rcc->apb1enr |= SENSOR_I2C_APB1_BIT;
    (void) rcc->apb1enr;

    /* Hardware reset pulse on the I2C peripheral via RCC_APB1RSTR. */
    rcc->apb1rstr |= SENSOR_I2C_APB1_BIT;
    short_bus_delay();
    rcc->apb1rstr &= ~SENSOR_I2C_APB1_BIT;

    /* Software reset inside I2C_CR1 per RM0090 Section 27.6.1. */
    i2c->cr1 = I2C_CR1_SWRST;
    short_bus_delay();
    i2c->cr1 = 0U;

    const uint32_t pclk1_hz = static_cast<uint32_t>(STM32F4_PCLK1);
    uint32_t freq_mhz = pclk1_hz / 1000000U;
    if (freq_mhz < 2U) {
        freq_mhz = 2U;
    } else if (freq_mhz > 50U) {
        freq_mhz = 50U;
    }

    i2c->cr2 = freq_mhz & 0x3FU;
    i2c->oar1 = I2C_OAR1_KEEP_BIT14;

    if (SENSOR_I2C_SPEED_HZ <= 100000U) {
        /* RM0090 Section 27.6.8: Standard mode (Sm), Thigh = Tlow = CCR * Tpclk1. */
        uint32_t ccr = pclk1_hz / (2U * SENSOR_I2C_SPEED_HZ);
        if (ccr < 4U) {
            ccr = 4U;
        } else if (ccr > 0x0FFFU) {
            ccr = 0x0FFFU;
        }
        i2c->ccr = ccr;
        /* RM0090 Section 27.6.9: TRISE = (1000 ns / Tpclk1) + 1 = freq_mhz + 1. */
        i2c->trise = (freq_mhz + 1U) & 0x3FU;
    } else {
        /* RM0090 Section 27.6.8: Fast mode (Fm, DUTY=0 -> Tlow = 2*Thigh). */
        uint32_t ccr = pclk1_hz / (3U * SENSOR_I2C_SPEED_HZ);
        if (ccr < 1U) {
            ccr = 1U;
        } else if (ccr > 0x0FFFU) {
            ccr = 0x0FFFU;
        }
        i2c->ccr = I2C_CCR_FS | ccr;
        /* RM0090 Section 27.6.9: TRISE = (300 ns / Tpclk1) + 1. */
        i2c->trise = (((freq_mhz * 300U) / 1000U) + 1U) & 0x3FU;
    }

    i2c->cr1 = I2C_CR1_PE;
}

/*
 * Recovers a wedged I2C bus by clocking up to 9 SCL pulses as open-drain GPIO
 * until SDA releases, issuing a manual STOP, then re-initialising I2C.
 */
void recover_i2c_bus()
{
    stm32f4_i2c_regs_t *const i2c = i2c_regs();
    i2c->cr1 &= ~I2C_CR1_PE;

    stm32f4_gpio_regs_t *const scl_gpio = gpio_regs(SENSOR_I2C_SCL_GPIO_PORT);
    stm32f4_gpio_regs_t *const sda_gpio = gpio_regs(SENSOR_I2C_SDA_GPIO_PORT);
    const uint32_t scl_set = (1UL << SENSOR_I2C_SCL_GPIO_PIN);
    const uint32_t scl_clr = (1UL << (SENSOR_I2C_SCL_GPIO_PIN + 16U));
    const uint32_t sda_set = (1UL << SENSOR_I2C_SDA_GPIO_PIN);
    const uint32_t sda_clr = (1UL << (SENSOR_I2C_SDA_GPIO_PIN + 16U));

    /* Set SCL and SDA high before switching to open-drain GPIO output mode. */
    scl_gpio->bsrr = scl_set;
    sda_gpio->bsrr = sda_set;
    configure_gpio_pin(SENSOR_I2C_SCL_GPIO_PORT, SENSOR_I2C_SCL_GPIO_PIN, 1U, 0U);
    configure_gpio_pin(SENSOR_I2C_SDA_GPIO_PORT, SENSOR_I2C_SDA_GPIO_PIN, 1U, 0U);

    for (uint8_t pulse = 0U; pulse < 9U; ++pulse) {
        if ((sda_gpio->idr & sda_set) != 0U) {
            break;
        }
        scl_gpio->bsrr = scl_clr;
        short_bus_delay();
        scl_gpio->bsrr = scl_set;
        short_bus_delay();
    }

    /* Issue STOP condition: SDA low -> SCL high -> SDA high. */
    sda_gpio->bsrr = sda_clr;
    short_bus_delay();
    scl_gpio->bsrr = scl_set;
    short_bus_delay();
    sda_gpio->bsrr = sda_set;
    short_bus_delay();

    configure_i2c_pins_af();
    configure_i2c_peripheral();
}

bool timed_out(rtems_interval start)
{
    return (rtems_clock_get_ticks_since_boot() - start) >= I2C_TIMEOUT_TICKS;
}

bool wait_sr1_flag(uint32_t flag)
{
    stm32f4_i2c_regs_t *const i2c = i2c_regs();
    const rtems_interval start = rtems_clock_get_ticks_since_boot();

    while ((i2c->sr1 & flag) == 0U) {
        if ((i2c->sr1 & I2C_SR1_ERROR_MASK) != 0U || timed_out(start)) {
            return false;
        }
    }
    return true;
}

bool wait_bus_idle()
{
    stm32f4_i2c_regs_t *const i2c = i2c_regs();
    const rtems_interval start = rtems_clock_get_ticks_since_boot();

    while ((i2c->sr2 & I2C_SR2_BUSY) != 0U) {
        if (timed_out(start)) {
            return false;
        }
    }
    return true;
}

void abort_and_recover()
{
    stm32f4_i2c_regs_t *const i2c = i2c_regs();
    i2c->cr1 |= I2C_CR1_STOP;
    i2c->sr1 &= ~I2C_SR1_ERROR_MASK;
    recover_i2c_bus();
}

void clear_addr_flag()
{
    stm32f4_i2c_regs_t *const i2c = i2c_regs();
    (void) i2c->sr1;
    (void) i2c->sr2;
}

} // namespace

extern "C" bool init_sensor_i2c(void)
{
    if (i2c_initialised) {
        return true;
    }

    const rtems_status_code status = rtems_semaphore_create(
        rtems_build_name('I', '2', 'C', 'L'),
        1U,
        RTEMS_BINARY_SEMAPHORE | RTEMS_PRIORITY | RTEMS_INHERIT_PRIORITY,
        0U,
        &i2c_mutex);
    if (status != RTEMS_SUCCESSFUL) {
        i2c_mutex = RTEMS_ID_NONE;
        return false;
    }

    recover_i2c_bus();
    i2c_initialised = true;
    return true;
}

extern "C" bool sensor_i2c_is_ready(void)
{
    return i2c_initialised;
}

extern "C" bool i2c_write_registers(
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    const uint8_t *data,
    size_t length)
{
    if (!i2c_initialised || (length > 0U && !data)) {
        return false;
    }
    if (!i2c_lock()) {
        return false;
    }

    stm32f4_i2c_regs_t *const i2c = i2c_regs();
    bool ok = false;

    do {
        if (!wait_bus_idle()) {
            break;
        }

        i2c->cr1 &= ~I2C_CR1_POS;
        i2c->cr1 |= I2C_CR1_START;
        if (!wait_sr1_flag(I2C_SR1_SB)) {
            break;
        }

        i2c->dr = static_cast<uint32_t>(slave_addr_7bit << 1U);
        if (!wait_sr1_flag(I2C_SR1_ADDR)) {
            break;
        }
        clear_addr_flag();

        if (!wait_sr1_flag(I2C_SR1_TXE)) {
            break;
        }
        i2c->dr = reg_addr;

        bool tx_ok = true;
        for (size_t i = 0U; i < length; ++i) {
            if (!wait_sr1_flag(I2C_SR1_TXE)) {
                tx_ok = false;
                break;
            }
            i2c->dr = data[i];
        }
        if (!tx_ok || !wait_sr1_flag(I2C_SR1_BTF)) {
            break;
        }

        i2c->cr1 |= I2C_CR1_STOP;
        ok = true;
    } while (false);

    if (!ok) {
        abort_and_recover();
    }

    i2c_unlock();
    return ok;
}

extern "C" bool i2c_write_register(
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    uint8_t value)
{
    return i2c_write_registers(slave_addr_7bit, reg_addr, &value, 1U);
}

extern "C" bool i2c_read_registers(
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    uint8_t *buffer,
    size_t length)
{
    if (!i2c_initialised || !buffer || length == 0U) {
        return false;
    }
    if (!i2c_lock()) {
        return false;
    }

    stm32f4_i2c_regs_t *const i2c = i2c_regs();
    bool ok = false;

    do {
        if (!wait_bus_idle()) {
            break;
        }

        /* Phase 1: send slave address (W) + register address. */
        i2c->cr1 &= ~I2C_CR1_POS;
        i2c->cr1 |= I2C_CR1_ACK | I2C_CR1_START;
        if (!wait_sr1_flag(I2C_SR1_SB)) {
            break;
        }

        i2c->dr = static_cast<uint32_t>(slave_addr_7bit << 1U);
        if (!wait_sr1_flag(I2C_SR1_ADDR)) {
            break;
        }
        clear_addr_flag();

        if (!wait_sr1_flag(I2C_SR1_TXE)) {
            break;
        }
        i2c->dr = reg_addr;
        if (!wait_sr1_flag(I2C_SR1_BTF)) {
            break;
        }

        /* Phase 2: Repeated START + slave address (R), per RM0090 Section 27.3.3. */
        if (length == 2U) {
            i2c->cr1 |= I2C_CR1_POS | I2C_CR1_ACK;
        }
        i2c->cr1 |= I2C_CR1_START;
        if (!wait_sr1_flag(I2C_SR1_SB)) {
            break;
        }

        i2c->dr = static_cast<uint32_t>((slave_addr_7bit << 1U) | 0x01U);
        if (!wait_sr1_flag(I2C_SR1_ADDR)) {
            break;
        }

        rtems_interrupt_level level;

        if (length == 1U) {
            i2c->cr1 &= ~I2C_CR1_ACK;
            rtems_interrupt_disable(level);
            clear_addr_flag();
            i2c->cr1 |= I2C_CR1_STOP;
            rtems_interrupt_enable(level);

            if (!wait_sr1_flag(I2C_SR1_RXNE)) {
                break;
            }
            buffer[0] = static_cast<uint8_t>(i2c->dr);
            ok = true;
        } else if (length == 2U) {
            rtems_interrupt_disable(level);
            clear_addr_flag();
            i2c->cr1 &= ~I2C_CR1_ACK;
            rtems_interrupt_enable(level);

            if (!wait_sr1_flag(I2C_SR1_BTF)) {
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
            clear_addr_flag();
            size_t index = 0U;
            bool rx_ok = true;

            while (length - index > 3U) {
                if (!wait_sr1_flag(I2C_SR1_RXNE)) {
                    rx_ok = false;
                    break;
                }
                buffer[index++] = static_cast<uint8_t>(i2c->dr);
            }
            if (!rx_ok) {
                break;
            }

            /* Last 3 bytes (RM0090 Section 27.3.3 Method 2). */
            if (!wait_sr1_flag(I2C_SR1_BTF)) {
                break;
            }
            i2c->cr1 &= ~I2C_CR1_ACK;
            buffer[index++] = static_cast<uint8_t>(i2c->dr);

            if (!wait_sr1_flag(I2C_SR1_BTF)) {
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
        abort_and_recover();
    }

    i2c_unlock();
    return ok;
}

extern "C" bool i2c_read_register(
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    uint8_t *value)
{
    return i2c_read_registers(slave_addr_7bit, reg_addr, value, 1U);
}
