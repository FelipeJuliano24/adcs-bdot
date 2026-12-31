/*
 * watchdogtask.cpp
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
 * \brief Software task-heartbeat supervisor and STM32F4 IWDG hardware driver.
 *
 * References:
 *   - STMicroelectronics RM0090, Section 21 (Independent watchdog, IWDG):
 *       Base address: 0x40003000
 *       IWDG_KR  (+0x00): 0x5555 unlock, 0xAAAA reload, 0xCCCC start
 *       IWDG_PR  (+0x04): prescaler PR[2:0] (0x04 = /64)
 *       IWDG_RLR (+0x08): 12-bit reload RL[11:0] (0..4095)
 *       IWDG_SR  (+0x0C): bit 0 PVU, bit 1 RVU
 *   - STMicroelectronics RM0090, Section 7.3.21 (RCC_CSR at 0x40023874):
 *       bit 24 RMVF, bit 29 IWDGRSTF
 *   - STMicroelectronics DS8626 (STM32F4 LSI oscillator):
 *       f_LSI nominal = 32 kHz, min = 17 kHz, max = 47 kHz.
 *       With PR = /64 and RLR = 3000:
 *         t_min (47 kHz) = 64 * 3001 / 47000 ~= 4.09 s
 *         t_nom (32 kHz) = 64 * 3001 / 32000 ~= 6.00 s
 *         t_max (17 kHz) = 64 * 3001 / 17000 ~= 11.30 s
 */

#include "watchdogtask.h"

#include "control_task.h"
#include "../../drivers/utils/adcs.h"
#include "../../drivers/drv8833/drv8833_mtq.h"
#include "../../drivers/reaction_wheels/rw_i2c.h"

namespace {

/* STM32F4 RM0090 memory-mapped IWDG registers (base 0x40003000). */
struct stm32f4_iwdg_regs_t {
    volatile uint32_t kr;  /* +0x00 Key register */
    volatile uint32_t pr;  /* +0x04 Prescaler register */
    volatile uint32_t rlr; /* +0x08 Reload register */
    volatile uint32_t sr;  /* +0x0C Status register */
};

constexpr uintptr_t STM32F4_IWDG_BASE_ADDRESS = 0x40003000U;
constexpr uintptr_t STM32F4_RCC_CSR_ADDRESS = 0x40023874U;

/* RM0090 Section 21.4.1 key values. */
constexpr uint32_t IWDG_KEY_UNLOCK = 0x5555U;
constexpr uint32_t IWDG_KEY_RELOAD = 0xAAAAU;
constexpr uint32_t IWDG_KEY_START = 0xCCCCU;

/* RM0090 Section 21.4.2 / 21.4.3 / 21.4.4. */
constexpr uint32_t IWDG_PRESCALER_DIV64 = 0x04U;
constexpr uint32_t IWDG_RELOAD_VALUE = 3000U;
constexpr uint32_t IWDG_SR_PVU = 0x00000001U;
constexpr uint32_t IWDG_SR_RVU = 0x00000002U;
constexpr uint32_t IWDG_SR_POLL_LIMIT = 100000U;

/* RM0090 Section 7.3.21 RCC_CSR bits. */
constexpr uint32_t RCC_CSR_RMVF = (1UL << 24U);
constexpr uint32_t RCC_CSR_IWDGRSTF = (1UL << 29U);
constexpr uint32_t RCC_CSR_RESET_FLAGS_MASK = 0xFE000000UL;

/* Supervisor loop period and per-task liveness deadlines (milliseconds). */
constexpr uint32_t WATCHDOG_PERIOD_MS = 500U;
constexpr uint32_t TASK_DEADLINE_MS[WDOG_TASK_COUNT] = {
    1500U, /* WDOG_TASK_CTRL: 100 ms nominal ADCS control period (15x margin) */
    2000U, /* WDOG_TASK_TMTC: 10 ms poll / 100 ms TX timeout */
    2000U, /* WDOG_TASK_HKEP: 100 ms base step */
    5000U, /* WDOG_TASK_ORBT: 1 s orbit/IGRF propagation step */
    1500U  /* WDOG_TASK_ADET: 100 ms nominal MEKF estimation period (15x margin) */
};

volatile uint32_t last_heartbeat_tick[WDOG_TASK_COUNT] = {};
volatile uint32_t cached_reset_flags = 0U;
volatile uint32_t latched_expired_mask = 0U;
volatile bool watchdog_initialised = false;

uint32_t ms_to_ticks(uint32_t ms)
{
    const uint32_t tps = static_cast<uint32_t>(rtems_clock_get_ticks_per_second());
    if (tps == 0U) {
        return ms > 0U ? ms : 1U;
    }
    const uint64_t ticks = (static_cast<uint64_t>(ms) * tps + 999ULL) / 1000ULL;
    return ticks == 0ULL ? 1U : static_cast<uint32_t>(ticks);
}

} // namespace

extern "C" uint32_t __attribute__((weak))
watchdog_hw_read_and_clear_reset_flags(void)
{
    volatile uint32_t *const rcc_csr =
        reinterpret_cast<volatile uint32_t *>(STM32F4_RCC_CSR_ADDRESS);
    const uint32_t flags = *rcc_csr & RCC_CSR_RESET_FLAGS_MASK;
    *rcc_csr |= RCC_CSR_RMVF;
    return flags;
}

extern "C" void __attribute__((weak))
watchdog_hw_iwdg_start(uint32_t prescaler_code, uint32_t reload_value)
{
    stm32f4_iwdg_regs_t *const iwdg =
        reinterpret_cast<stm32f4_iwdg_regs_t *>(STM32F4_IWDG_BASE_ADDRESS);

    /* Start IWDG (also enables LSI automatically per RM0090 Section 21.3). */
    iwdg->kr = IWDG_KEY_START;

    /* Unlock write access to IWDG_PR and IWDG_RLR. */
    iwdg->kr = IWDG_KEY_UNLOCK;

    uint32_t guard = IWDG_SR_POLL_LIMIT;
    while ((iwdg->sr & IWDG_SR_PVU) != 0U && guard > 0U) {
        --guard;
    }
    iwdg->pr = prescaler_code & 0x07U;

    guard = IWDG_SR_POLL_LIMIT;
    while ((iwdg->sr & IWDG_SR_RVU) != 0U && guard > 0U) {
        --guard;
    }
    iwdg->rlr = reload_value & 0x0FFFU;

    /* Wait until both prescaler and reload updates complete in the LSI domain. */
    guard = IWDG_SR_POLL_LIMIT;
    while ((iwdg->sr & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U && guard > 0U) {
        --guard;
    }

    /* Load the configured reload value into the down-counter. */
    iwdg->kr = IWDG_KEY_RELOAD;
}

extern "C" void __attribute__((weak))
watchdog_hw_iwdg_refresh(void)
{
    stm32f4_iwdg_regs_t *const iwdg =
        reinterpret_cast<stm32f4_iwdg_regs_t *>(STM32F4_IWDG_BASE_ADDRESS);
    iwdg->kr = IWDG_KEY_RELOAD;
}

extern "C" void watchdog_init(void)
{
    const uint32_t now = static_cast<uint32_t>(rtems_clock_get_ticks_since_boot());
    const uint32_t flags = watchdog_hw_read_and_clear_reset_flags();

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    cached_reset_flags = flags;
    latched_expired_mask = 0U;
    for (uint32_t i = 0U; i < static_cast<uint32_t>(WDOG_TASK_COUNT); ++i) {
        last_heartbeat_tick[i] = now;
    }
    watchdog_initialised = true;
    rtems_interrupt_enable(level);

    watchdog_hw_iwdg_start(IWDG_PRESCALER_DIV64, IWDG_RELOAD_VALUE);
}

extern "C" void watchdog_register_heartbeat(wdog_task_id_t task_id)
{
    const uint32_t index = static_cast<uint32_t>(task_id);
    if (index >= static_cast<uint32_t>(WDOG_TASK_COUNT)) {
        return;
    }

    const uint32_t now = static_cast<uint32_t>(rtems_clock_get_ticks_since_boot());
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    last_heartbeat_tick[index] = now;
    rtems_interrupt_enable(level);
}

extern "C" bool watchdog_check_all_alive(uint32_t now_ticks, uint32_t *expired_mask_out)
{
    uint32_t snapshot[WDOG_TASK_COUNT];
    rtems_interrupt_level level;

    rtems_interrupt_disable(level);
    const bool ready = watchdog_initialised;
    for (uint32_t i = 0U; i < static_cast<uint32_t>(WDOG_TASK_COUNT); ++i) {
        snapshot[i] = last_heartbeat_tick[i];
    }
    rtems_interrupt_enable(level);

    if (!ready) {
        if (expired_mask_out) {
            *expired_mask_out = 0U;
        }
        return false;
    }

    uint32_t expired_mask = 0U;
    for (uint32_t i = 0U; i < static_cast<uint32_t>(WDOG_TASK_COUNT); ++i) {
        /* Unsigned subtraction is wrap-around safe across 32-bit tick overflow. */
        const uint32_t elapsed = now_ticks - snapshot[i];
        const uint32_t deadline_ticks = ms_to_ticks(TASK_DEADLINE_MS[i]);
        if (elapsed > deadline_ticks) {
            expired_mask |= (1UL << i);
        }
    }

    if (expired_mask_out) {
        *expired_mask_out = expired_mask;
    }
    return expired_mask == 0U;
}

extern "C" uint32_t watchdog_get_reset_flags(void)
{
    return cached_reset_flags;
}

extern "C" bool watchdog_was_iwdg_reset(void)
{
    return (cached_reset_flags & RCC_CSR_IWDGRSTF) != 0U;
}

extern "C" uint32_t watchdog_get_expired_mask(void)
{
    return latched_expired_mask;
}

extern "C" rtems_task watchdog_task(rtems_task_argument argument)
{
    (void) argument;

    if (!watchdog_initialised) {
        watchdog_init();
    }

    const rtems_interval period_ticks = ms_to_ticks(WATCHDOG_PERIOD_MS);

    while (true) {
        const uint32_t now = static_cast<uint32_t>(rtems_clock_get_ticks_since_boot());
        uint32_t expired_mask = 0U;

        if (watchdog_check_all_alive(now, &expired_mask)) {
            watchdog_hw_iwdg_refresh();
        } else {
            /*
             * At least one supervised task missed its deadline: latch fault,
             * command torquers and reaction wheels to safe Coast/Sleep, and
             * withhold IWDG refresh so hardware triggers a clean recovery reset.
             */
            latched_expired_mask |= expired_mask;
            (void) adcs_set_mode(ADCS_MODE_SAFE);
            drv8833_mtq_coast_all();
            (void) rw_coast_all();
        }

        (void) rtems_task_wake_after(period_ticks);
    }
}
