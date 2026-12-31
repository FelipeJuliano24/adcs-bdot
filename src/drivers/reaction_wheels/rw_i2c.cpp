/*
 * rw_i2c.cpp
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
 * \brief Reaction Wheels I2C1 master driver implementation.
 */

#include "rw_i2c.h"

#include <cmath>
#include <string.h>
#include <rtems.h>

#include "../../board/adcs_v2_pinout.h"
#include "../i2c_commons.h"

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

bool rw_bus_ready = false;
bool rw_online = false;
uint8_t tx_seq = 0U;
uint32_t consecutive_errors = 0U;
uint32_t reprobe_backoff = 0U;

rw_telemetry_t cached_tm = {
    false,
    false,
    RW_STATUS_OFFLINE,
    RW_FAULT_NONE,
    0U,
    0,
    {0.0f, 0.0f, 0.0f},
    {0, 0, 0}
};

stm32f411_rcc_regs_t *rcc_regs()
{
    return reinterpret_cast<stm32f411_rcc_regs_t *>(STM32F411_RCC_BASE);
}

stm32f411_gpio_regs_t *gpio_regs(uint32_t port)
{
    return reinterpret_cast<stm32f411_gpio_regs_t *>(
        STM32F411_GPIOA_BASE + port * STM32F411_GPIO_STRIDE);
}

float clamp_limit(float value, float limit)
{
    if (!std::isfinite(value) || limit <= 0.0f) {
        return 0.0f;
    }
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

bool probe_id_status(uint8_t *status_out, uint8_t *fault_out)
{
    uint8_t buf[RW_ID_STATUS_FRAME_SIZE] = {};
    if (!i2c_bus_read_registers(
            I2C_BUS_RW,
            ADCS_RW_I2C_ADDR_7BIT,
            RW_REG_ID_STATUS,
            buf,
            sizeof(buf))) {
        return false;
    }

    if (buf[0] != RW_WHO_AM_I_VALUE || buf[1] != RW_PROTOCOL_VERSION) {
        return false;
    }

    if (status_out) {
        *status_out = buf[2];
    }
    if (fault_out) {
        *fault_out = buf[3];
    }
    return true;
}

void record_io_error(bool hw_fault_low)
{
    if (consecutive_errors < 255U) {
        ++consecutive_errors;
    }

    if (consecutive_errors >= RW_MAX_CONSECUTIVE_ERRORS) {
        rw_online = false;
        reprobe_backoff = RW_REPROBE_BACKOFF_CALLS;

        rtems_interrupt_level level;
        rtems_interrupt_disable(level);
        cached_tm.online = false;
        cached_tm.hw_fault_pin = hw_fault_low;
        cached_tm.status = RW_STATUS_OFFLINE;
        if (hw_fault_low) {
            cached_tm.fault_mask |= RW_FAULT_GPIO_PIN_LOW;
        }
        rtems_interrupt_enable(level);
    } else if (hw_fault_low) {
        rtems_interrupt_level level;
        rtems_interrupt_disable(level);
        cached_tm.hw_fault_pin = true;
        cached_tm.fault_mask |= RW_FAULT_GPIO_PIN_LOW;
        rtems_interrupt_enable(level);
    }
}

} // namespace

extern "C" void __attribute__((weak)) rw_hw_gpio_init(void)
{
    rcc_regs()->ahb1enr |= (1UL << ADCS_RW_EN_PORT) | (1UL << ADCS_RW_FAULT_PORT);
    (void) rcc_regs()->ahb1enr;

    /* PD1: RW_EN push-pull output, starts LOW before controlled enable. */
    stm32f411_gpio_regs_t *const en_gpio = gpio_regs(ADCS_RW_EN_PORT);
    const uint32_t en_shift2 = ADCS_RW_EN_PIN * 2U;
    en_gpio->bsrr = (1UL << (ADCS_RW_EN_PIN + 16U));
    en_gpio->otyper &= ~(1UL << ADCS_RW_EN_PIN);
    en_gpio->ospeedr &= ~(0x3UL << en_shift2);
    en_gpio->pupdr &= ~(0x3UL << en_shift2);
    en_gpio->moder = (en_gpio->moder & ~(0x3UL << en_shift2)) | (0x1UL << en_shift2);

    /* PD2: RW_FAULT active-low open-drain input with internal pull-up. */
    stm32f411_gpio_regs_t *const flt_gpio = gpio_regs(ADCS_RW_FAULT_PORT);
    const uint32_t flt_shift2 = ADCS_RW_FAULT_PIN * 2U;
    flt_gpio->moder &= ~(0x3UL << flt_shift2);
    flt_gpio->pupdr = (flt_gpio->pupdr & ~(0x3UL << flt_shift2)) | (0x1UL << flt_shift2);
}

extern "C" void __attribute__((weak)) rw_hw_set_en(bool enable_high)
{
    stm32f411_gpio_regs_t *const en_gpio = gpio_regs(ADCS_RW_EN_PORT);
    en_gpio->bsrr = enable_high
        ? (1UL << ADCS_RW_EN_PIN)
        : (1UL << (ADCS_RW_EN_PIN + 16U));
}

extern "C" bool __attribute__((weak)) rw_hw_read_fault_low(void)
{
    stm32f411_gpio_regs_t *const flt_gpio = gpio_regs(ADCS_RW_FAULT_PORT);
    return (flt_gpio->idr & (1UL << ADCS_RW_FAULT_PIN)) == 0U;
}

extern "C" void __attribute__((weak)) rw_hw_delay_ms(uint32_t ms)
{
    if (ms == 0U) {
        return;
    }
    const rtems_interval tps = rtems_clock_get_ticks_per_second();
    rtems_interval ticks = (tps > 0U)
        ? static_cast<rtems_interval>((static_cast<uint64_t>(ms) * tps + 999ULL) / 1000ULL)
        : static_cast<rtems_interval>(ms);
    if (ticks == 0U) {
        ticks = 1U;
    }
    (void) rtems_task_wake_after(ticks);
}

extern "C" bool rw_pack_command_frame(
    uint8_t mode,
    uint8_t seq,
    const float target[3],
    uint8_t frame_out[RW_COMMAND_FRAME_SIZE])
{
    if (!target || !frame_out || mode > RW_CMD_MODE_SPEED_RPM) {
        return false;
    }

    float sanitized[3] = {0.0f, 0.0f, 0.0f};
    for (uint8_t i = 0U; i < 3U; ++i) {
        if (!std::isfinite(target[i])) {
            return false;
        }
        if (mode == RW_CMD_MODE_TORQUE_MNM) {
            sanitized[i] = clamp_limit(target[i], RW_MAX_TORQUE_MNM);
        } else if (mode == RW_CMD_MODE_SPEED_RPM) {
            sanitized[i] = clamp_limit(target[i], RW_MAX_RPM);
        } else {
            sanitized[i] = 0.0f;
        }
    }

    frame_out[0] = mode;
    frame_out[1] = seq;
    memcpy(&frame_out[2], &sanitized[0], sizeof(float));
    memcpy(&frame_out[6], &sanitized[1], sizeof(float));
    memcpy(&frame_out[10], &sanitized[2], sizeof(float));
    frame_out[14] = 0x00U;
    frame_out[15] = rw_crc8_smbus(frame_out, RW_COMMAND_FRAME_SIZE - 1U);
    return true;
}

extern "C" bool rw_unpack_telemetry_frame(
    const uint8_t frame[RW_TELEMETRY_FRAME_SIZE],
    rw_telemetry_t *out)
{
    if (!frame || !out) {
        return false;
    }

    const uint8_t expected_crc = rw_crc8_smbus(frame, RW_TELEMETRY_FRAME_SIZE - 1U);
    if (frame[RW_TELEMETRY_FRAME_SIZE - 1U] != expected_crc) {
        return false;
    }

    float rpm[3] = {0.0f, 0.0f, 0.0f};
    memcpy(&rpm[0], &frame[0], sizeof(float));
    memcpy(&rpm[1], &frame[4], sizeof(float));
    memcpy(&rpm[2], &frame[8], sizeof(float));

    if (!std::isfinite(rpm[0]) || !std::isfinite(rpm[1]) || !std::isfinite(rpm[2])) {
        return false;
    }

    int16_t curr[3] = {0, 0, 0};
    for (uint8_t i = 0U; i < 3U; ++i) {
        const uint16_t raw = static_cast<uint16_t>(frame[12U + i * 2U]) |
            (static_cast<uint16_t>(frame[13U + i * 2U]) << 8U);
        curr[i] = static_cast<int16_t>(raw);
    }

    out->online = true;
    out->hw_fault_pin = false;
    out->rpm[0] = rpm[0];
    out->rpm[1] = rpm[1];
    out->rpm[2] = rpm[2];
    out->curr_mA[0] = curr[0];
    out->curr_mA[1] = curr[1];
    out->curr_mA[2] = curr[2];
    out->temp_c = static_cast<int8_t>(frame[18]);
    out->status = frame[19];
    out->fault_mask = frame[20];
    out->seq_ack = frame[21];
    return true;
}

extern "C" int rw_init(void)
{
    rw_hw_gpio_init();
    rw_hw_set_en(true);
    rw_hw_delay_ms(RW_POWER_UP_DELAY_MS);

    rw_bus_ready = i2c_bus_init(I2C_BUS_RW);
    consecutive_errors = 0U;
    reprobe_backoff = 0U;
    tx_seq = 0U;

    const bool hw_flt = rw_hw_read_fault_low();
    uint8_t status = RW_STATUS_OFFLINE;
    uint8_t fault = RW_FAULT_NONE;

    if (!rw_bus_ready || !probe_id_status(&status, &fault)) {
        rw_online = false;
        reprobe_backoff = RW_REPROBE_BACKOFF_CALLS;

        rtems_interrupt_level level;
        rtems_interrupt_disable(level);
        memset(&cached_tm, 0, sizeof(cached_tm));
        cached_tm.online = false;
        cached_tm.hw_fault_pin = hw_flt;
        cached_tm.status = RW_STATUS_OFFLINE;
        cached_tm.fault_mask = hw_flt ? RW_FAULT_GPIO_PIN_LOW : RW_FAULT_NONE;
        rtems_interrupt_enable(level);
        return -1;
    }

    rw_online = true;

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    memset(&cached_tm, 0, sizeof(cached_tm));
    cached_tm.online = true;
    cached_tm.hw_fault_pin = hw_flt;
    cached_tm.status = status;
    cached_tm.fault_mask = static_cast<uint8_t>(fault | (hw_flt ? RW_FAULT_GPIO_PIN_LOW : 0U));
    rtems_interrupt_enable(level);

    /* Ensure wheels start in safe Coast mode on ADCS boot. */
    (void) rw_coast_all();
    return 0;
}

extern "C" bool rw_send_command(uint8_t mode, const float target[3])
{
    if (!rw_bus_ready || !rw_online || !target) {
        return false;
    }

    const bool hw_flt = rw_hw_read_fault_low();
    const float zeros[3] = {0.0f, 0.0f, 0.0f};
    uint8_t effective_mode = mode;
    const float *effective_target = target;

    /* Hardware RW_FAULT pin asserted LOW: override any active command to Coast. */
    if (hw_flt) {
        effective_mode = RW_CMD_MODE_COAST;
        effective_target = zeros;
    }

    uint8_t frame[RW_COMMAND_FRAME_SIZE] = {};
    const uint8_t seq = static_cast<uint8_t>(tx_seq + 1U);
    if (!rw_pack_command_frame(effective_mode, seq, effective_target, frame)) {
        return false;
    }

    if (!i2c_bus_write_registers(
            I2C_BUS_RW,
            ADCS_RW_I2C_ADDR_7BIT,
            RW_REG_COMMAND,
            frame,
            sizeof(frame))) {
        record_io_error(hw_flt);
        return false;
    }

    tx_seq = seq;
    consecutive_errors = 0U;
    return !hw_flt;
}

extern "C" bool rw_coast_all(void)
{
    const float zeros[3] = {0.0f, 0.0f, 0.0f};
    return rw_send_command(RW_CMD_MODE_COAST, zeros);
}

extern "C" bool rw_poll_telemetry(void)
{
    if (!rw_bus_ready) {
        return false;
    }

    const bool hw_flt = rw_hw_read_fault_low();

    if (!rw_online) {
        if (reprobe_backoff > 0U) {
            --reprobe_backoff;
            rtems_interrupt_level level;
            rtems_interrupt_disable(level);
            cached_tm.hw_fault_pin = hw_flt;
            if (hw_flt) {
                cached_tm.fault_mask |= RW_FAULT_GPIO_PIN_LOW;
            }
            rtems_interrupt_enable(level);
            return false;
        }

        uint8_t status = RW_STATUS_OFFLINE;
        uint8_t fault = RW_FAULT_NONE;
        if (!probe_id_status(&status, &fault)) {
            reprobe_backoff = RW_REPROBE_BACKOFF_CALLS;
            return false;
        }
        rw_online = true;
        consecutive_errors = 0U;
    }

    uint8_t raw[RW_TELEMETRY_FRAME_SIZE] = {};
    if (!i2c_bus_read_registers(
            I2C_BUS_RW,
            ADCS_RW_I2C_ADDR_7BIT,
            RW_REG_TELEMETRY,
            raw,
            sizeof(raw))) {
        record_io_error(hw_flt);
        return false;
    }

    rw_telemetry_t parsed{};
    if (!rw_unpack_telemetry_frame(raw, &parsed)) {
        record_io_error(hw_flt);
        return false;
    }

    parsed.online = true;
    parsed.hw_fault_pin = hw_flt;
    if (hw_flt) {
        parsed.fault_mask |= RW_FAULT_GPIO_PIN_LOW;
    }

    consecutive_errors = 0U;

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    cached_tm = parsed;
    rtems_interrupt_enable(level);
    return true;
}

extern "C" bool rw_power_cycle_recovery(void)
{
    rw_hw_set_en(false);
    rw_hw_delay_ms(RW_POWER_CYCLE_OFF_MS);
    rw_hw_set_en(true);
    rw_hw_delay_ms(RW_POWER_UP_DELAY_MS);

    consecutive_errors = 0U;
    reprobe_backoff = 0U;

    uint8_t status = RW_STATUS_OFFLINE;
    uint8_t fault = RW_FAULT_NONE;
    if (!rw_bus_ready || !probe_id_status(&status, &fault)) {
        rw_online = false;
        return false;
    }

    rw_online = true;
    (void) rw_coast_all();
    return true;
}

extern "C" bool rw_get_last_telemetry(rw_telemetry_t *out)
{
    if (!out) {
        return false;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    *out = cached_tm;
    rtems_interrupt_enable(level);
    return out->online;
}

extern "C" bool rw_is_online(void)
{
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    const bool online = cached_tm.online;
    rtems_interrupt_enable(level);
    return online;
}

extern "C" bool rw_has_fault(void)
{
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    const bool has_flt = (!cached_tm.online) ||
        cached_tm.hw_fault_pin ||
        (cached_tm.fault_mask != RW_FAULT_NONE) ||
        (cached_tm.status == RW_STATUS_FAULT);
    rtems_interrupt_enable(level);
    return has_flt;
}

extern "C" bool rw_get_last_temp_c(int8_t *temp_c_out)
{
    if (!temp_c_out) {
        return false;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    const bool valid = cached_tm.online;
    *temp_c_out = cached_tm.temp_c;
    rtems_interrupt_enable(level);
    return valid;
}
