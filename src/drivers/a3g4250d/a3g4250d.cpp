/*
 * a3g4250d.cpp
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
 * \brief STMicroelectronics A3G4250D gyroscope driver over I2C3 with FDIR.
 *
 * Official references: ST Doc 022768 Rev 3 (A3G4250D) & AN5148 Rev 1.
 */

#include "a3g4250d.h"

#include <cmath>
#include <rtems.h>

#include "../../board/adcs_v2_pinout.h"
#include "../i2c_commons.h"

namespace {

/* Doc 022768 Rev 3 Section 5.1.1: SUB[7] = 1 enables I2C auto-increment. */
constexpr uint8_t I2C_AUTO_INCREMENT = 0x80U;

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
    volatile uint32_t lckr;
    volatile uint32_t afr[2];
};

bool gyro_initialised = false;
bool gyro_healthy = false;
uint32_t reads_since_health_check = 0U;
uint32_t reinit_backoff_counter = 0U;
uint32_t no_drdy_count = 0U;
uint32_t stuck_sample_count = 0U;
bool has_previous_raw = false;
int16_t previous_raw[3] = {0, 0, 0};

float cached_gyro_dps[3] = {0.0f, 0.0f, 0.0f};
int8_t cached_temp_c = 0;
bool has_cached_gyro = false;
bool has_cached_temp = false;

void configure_output_pin(uint32_t port, uint32_t pin, bool high)
{
    stm32f411_rcc_regs_t *const rcc =
        reinterpret_cast<stm32f411_rcc_regs_t *>(STM32F411_RCC_BASE);
    rcc->ahb1enr |= (1UL << port);
    (void) rcc->ahb1enr;

    stm32f411_gpio_regs_t *const gpio = reinterpret_cast<stm32f411_gpio_regs_t *>(
        STM32F411_GPIOA_BASE + port * STM32F411_GPIO_STRIDE);
    const uint32_t shift2 = pin * 2U;

    gpio->bsrr = high ? (1UL << pin) : (1UL << (pin + 16U));
    gpio->otyper &= ~(1UL << pin);
    gpio->ospeedr &= ~(0x3UL << shift2);
    gpio->pupdr &= ~(0x3UL << shift2);
    gpio->moder = (gpio->moder & ~(0x3UL << shift2)) | (0x1UL << shift2);
}

void configure_input_pin(uint32_t port, uint32_t pin)
{
    stm32f411_rcc_regs_t *const rcc =
        reinterpret_cast<stm32f411_rcc_regs_t *>(STM32F411_RCC_BASE);
    rcc->ahb1enr |= (1UL << port);
    (void) rcc->ahb1enr;

    stm32f411_gpio_regs_t *const gpio = reinterpret_cast<stm32f411_gpio_regs_t *>(
        STM32F411_GPIOA_BASE + port * STM32F411_GPIO_STRIDE);
    const uint32_t shift2 = pin * 2U;
    gpio->moder &= ~(0x3UL << shift2);
    gpio->pupdr &= ~(0x3UL << shift2);
}

void update_cache(float gx, float gy, float gz, int8_t temp_c, bool valid)
{
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    if (valid) {
        cached_gyro_dps[0] = gx;
        cached_gyro_dps[1] = gy;
        cached_gyro_dps[2] = gz;
        cached_temp_c = temp_c;
        has_cached_temp = true;
    } else {
        has_cached_temp = false;
    }
    has_cached_gyro = valid;
    gyro_healthy = valid;
    rtems_interrupt_enable(level);
}

void reset_fdir_counters()
{
    reads_since_health_check = 0U;
    no_drdy_count = 0U;
    stuck_sample_count = 0U;
    has_previous_raw = false;
}

void mark_sensor_fault(bool immediate_retry)
{
    gyro_initialised = false;
    reset_fdir_counters();
    reinit_backoff_counter = immediate_retry ? 0U : A3G4250D_REINIT_BACKOFF_CALLS;
    update_cache(0.0f, 0.0f, 0.0f, 0, false);
}

bool check_sensor_registers()
{
    uint8_t wia = 0U;
    if (!i2c_bus_read_register(I2C_BUS_GYRO, A3G4250D_I2C_ADDR_7BIT, A3G4250D_WHO_AM_I, &wia) ||
        wia != A3G4250D_WHO_AM_I_VALUE) {
        return false;
    }

    uint8_t ctrl1 = 0U;
    if (!i2c_bus_read_register(I2C_BUS_GYRO, A3G4250D_I2C_ADDR_7BIT, A3G4250D_CTRL_REG1, &ctrl1) ||
        ctrl1 != A3G4250D_CTRL_REG1_NORMAL) {
        return false;
    }

    uint8_t ctrl4 = 0U;
    return i2c_bus_read_register(I2C_BUS_GYRO, A3G4250D_I2C_ADDR_7BIT, A3G4250D_CTRL_REG4, &ctrl4) &&
        ctrl4 == A3G4250D_CTRL_REG4_245DPS;
}

int configure_sensor(bool perform_memory_boot)
{
    if (!i2c_bus_is_ready(I2C_BUS_GYRO)) {
        return -1;
    }

    uint8_t wia = 0U;
    if (!i2c_bus_read_register(I2C_BUS_GYRO, A3G4250D_I2C_ADDR_7BIT, A3G4250D_WHO_AM_I, &wia) ||
        wia != A3G4250D_WHO_AM_I_VALUE) {
        return -1;
    }

    if (perform_memory_boot) {
        /* Doc 022768 Table 34 / AN5148 §4.1: reboot internal calibration memory (10 ms). */
        if (!i2c_bus_write_register(
                I2C_BUS_GYRO,
                A3G4250D_I2C_ADDR_7BIT,
                A3G4250D_CTRL_REG5,
                A3G4250D_CTRL_REG5_BOOT)) {
            return -1;
        }
        (void) rtems_task_wake_after(10U);
    }

    if (!i2c_bus_write_register(
            I2C_BUS_GYRO,
            A3G4250D_I2C_ADDR_7BIT,
            A3G4250D_CTRL_REG1,
            A3G4250D_CTRL_REG1_NORMAL)) {
        return -1;
    }

    if (!i2c_bus_write_register(
            I2C_BUS_GYRO,
            A3G4250D_I2C_ADDR_7BIT,
            A3G4250D_CTRL_REG4,
            A3G4250D_CTRL_REG4_245DPS)) {
        return -1;
    }

    return check_sensor_registers() ? 0 : -1;
}

} // namespace

extern "C" void __attribute__((weak)) a3g4250d_hw_configure_pins(void)
{
    /* Doc 022768 Table 2: CS = HIGH enables I2C; SA0 = LOW selects 7-bit address 0x68. */
    configure_output_pin(ADCS_GYRO_CS_PORT, ADCS_GYRO_CS_PIN, true);
    configure_output_pin(ADCS_GYRO_SA0_PORT, ADCS_GYRO_SA0_PIN, false);
    configure_input_pin(ADCS_GYRO_DRDY_PORT, ADCS_GYRO_DRDY_PIN);
    configure_input_pin(ADCS_GYRO_INT_PORT, ADCS_GYRO_INT_PIN);
}

extern "C" bool gyro_a3g4250d_parse_raw_dps(
    const uint8_t raw[6],
    float *gx,
    float *gy,
    float *gz)
{
    if (!raw || !gx || !gy || !gz) {
        return false;
    }

    const int16_t raw_x = static_cast<int16_t>(
        (static_cast<uint16_t>(raw[1]) << 8U) | raw[0]);
    const int16_t raw_y = static_cast<int16_t>(
        (static_cast<uint16_t>(raw[3]) << 8U) | raw[2]);
    const int16_t raw_z = static_cast<int16_t>(
        (static_cast<uint16_t>(raw[5]) << 8U) | raw[4]);

    const float fx = static_cast<float>(raw_x) * A3G4250D_SENSITIVITY_DPS;
    const float fy = static_cast<float>(raw_y) * A3G4250D_SENSITIVITY_DPS;
    const float fz = static_cast<float>(raw_z) * A3G4250D_SENSITIVITY_DPS;

    if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(fz)) {
        return false;
    }

    *gx = fx;
    *gy = fy;
    *gz = fz;
    return true;
}

extern "C" int8_t gyro_a3g4250d_convert_temp_c(uint8_t raw_out_temp)
{
    /* Doc 022768 Table 6: 8-bit two's complement, -1 degC/digit. */
    const int16_t raw_signed = static_cast<int16_t>(static_cast<int8_t>(raw_out_temp));
    int16_t temp_c = static_cast<int16_t>(A3G4250D_TEMP_OFFSET_C - raw_signed);
    if (temp_c > 125) {
        temp_c = 125;
    } else if (temp_c < -55) {
        temp_c = -55;
    }
    return static_cast<int8_t>(temp_c);
}

extern "C" int gyro_a3g4250d_init(void)
{
    a3g4250d_hw_configure_pins();

    if (!i2c_bus_init(I2C_BUS_GYRO)) {
        gyro_initialised = false;
        update_cache(0.0f, 0.0f, 0.0f, 0, false);
        return -1;
    }

    reset_fdir_counters();
    reinit_backoff_counter = 0U;

    if (configure_sensor(false) != 0) {
        gyro_initialised = false;
        update_cache(0.0f, 0.0f, 0.0f, 0, false);
        return -1;
    }

    gyro_initialised = true;
    gyro_healthy = true;
    return 0;
}

extern "C" bool gyro_a3g4250d_read_dps(float *gx, float *gy, float *gz)
{
    if (!gx || !gy || !gz) {
        return false;
    }

    if (!gyro_initialised) {
        if (reinit_backoff_counter > 0U) {
            --reinit_backoff_counter;
            return false;
        }
        if (configure_sensor(true) != 0) {
            mark_sensor_fault(false);
            return false;
        }
        gyro_initialised = true;
        gyro_healthy = true;
        reset_fdir_counters();
    }

    ++reads_since_health_check;
    if (reads_since_health_check >= A3G4250D_HEALTH_CHECK_INTERVAL) {
        reads_since_health_check = 0U;
        if (!check_sensor_registers()) {
            mark_sensor_fault(true);
            return false;
        }
    }

    /*
     * Single 8-byte auto-increment I2C3 burst:
     *   [0]    OUT_TEMP   (0x26)
     *   [1]    STATUS_REG (0x27)
     *   [2..7] OUT_X_L..OUT_Z_H (0x28..0x2D)
     */
    uint8_t burst[8] = {};
    if (!i2c_bus_read_registers(
            I2C_BUS_GYRO,
            A3G4250D_I2C_ADDR_7BIT,
            static_cast<uint8_t>(A3G4250D_OUT_TEMP | I2C_AUTO_INCREMENT),
            burst,
            sizeof(burst))) {
        mark_sensor_fault(false);
        return false;
    }

    const int8_t temp_c = gyro_a3g4250d_convert_temp_c(burst[0]);
    const uint8_t status_reg = burst[1];

    if (status_reg == 0xFFU || (status_reg & A3G4250D_STATUS_ZYXDA) == 0U) {
        ++no_drdy_count;
        if (no_drdy_count >= A3G4250D_NO_DRDY_LIMIT) {
            mark_sensor_fault(false);
            return false;
        }
        return gyro_a3g4250d_get_last_dps(gx, gy, gz);
    }
    no_drdy_count = 0U;

    const int16_t raw_x = static_cast<int16_t>(
        (static_cast<uint16_t>(burst[3]) << 8U) | burst[2]);
    const int16_t raw_y = static_cast<int16_t>(
        (static_cast<uint16_t>(burst[5]) << 8U) | burst[4]);
    const int16_t raw_z = static_cast<int16_t>(
        (static_cast<uint16_t>(burst[7]) << 8U) | burst[6]);

    if (has_previous_raw &&
        raw_x == previous_raw[0] &&
        raw_y == previous_raw[1] &&
        raw_z == previous_raw[2]) {
        ++stuck_sample_count;
        if (stuck_sample_count >= A3G4250D_STUCK_SAMPLE_LIMIT) {
            mark_sensor_fault(false);
            return false;
        }
    } else {
        previous_raw[0] = raw_x;
        previous_raw[1] = raw_y;
        previous_raw[2] = raw_z;
        has_previous_raw = true;
        stuck_sample_count = 0U;
    }

    float fx = 0.0f;
    float fy = 0.0f;
    float fz = 0.0f;
    if (!gyro_a3g4250d_parse_raw_dps(&burst[2], &fx, &fy, &fz)) {
        mark_sensor_fault(false);
        return false;
    }

    *gx = fx;
    *gy = fy;
    *gz = fz;
    update_cache(fx, fy, fz, temp_c, true);
    return true;
}

extern "C" bool gyro_a3g4250d_get_last_dps(float *gx, float *gy, float *gz)
{
    if (!gx || !gy || !gz) {
        return false;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    const bool valid = has_cached_gyro && gyro_healthy;
    if (valid) {
        *gx = cached_gyro_dps[0];
        *gy = cached_gyro_dps[1];
        *gz = cached_gyro_dps[2];
    } else {
        *gx = 0.0f;
        *gy = 0.0f;
        *gz = 0.0f;
    }
    rtems_interrupt_enable(level);
    return valid;
}

extern "C" bool gyro_a3g4250d_get_last_temp_c(int8_t *temp_c_out)
{
    if (!temp_c_out) {
        return false;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    const bool valid = has_cached_temp && gyro_healthy;
    *temp_c_out = valid ? cached_temp_c : static_cast<int8_t>(0x7F);
    rtems_interrupt_enable(level);
    return valid;
}

extern "C" bool gyro_a3g4250d_is_healthy(void)
{
    return gyro_healthy;
}
