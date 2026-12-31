/*
 * drv8833_mtq.cpp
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
 * \brief 3-Axis TI DRV8833RTYR magnetorquer PWM driver implementation (SLVSAR1E).
 */

#include "drv8833_mtq.h"

#include <cmath>
#include <rtems.h>

#include "../../board/adcs_v2_pinout.h"
#include "../../board/stm32f411_clock.h"
#include "../../rtems/tasks/control_task.h"
#include "../stm32f411_adc.h"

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

/* RM0383 Section 13.4 TIM2..TIM5 register map. */
struct stm32f411_tim_regs_t {
    volatile uint32_t cr1;
    volatile uint32_t cr2;
    volatile uint32_t smcr;
    volatile uint32_t dier;
    volatile uint32_t sr;
    volatile uint32_t egr;
    volatile uint32_t ccmr1;
    volatile uint32_t ccmr2;
    volatile uint32_t ccer;
    volatile uint32_t cnt;
    volatile uint32_t psc;
    volatile uint32_t arr;
    volatile uint32_t reserved_30;
    volatile uint32_t ccr1;
    volatile uint32_t ccr2;
    volatile uint32_t ccr3;
    volatile uint32_t ccr4;
};

constexpr uint32_t RCC_APB1ENR_TIM2EN = (1UL << 0U);
constexpr uint32_t RCC_APB1ENR_TIM4EN = (1UL << 2U);

constexpr uint32_t TIM_CR1_CEN = (1UL << 0U);
constexpr uint32_t TIM_CR1_ARPE = (1UL << 7U);
constexpr uint32_t TIM_EGR_UG = (1UL << 0U);

constexpr uint32_t TIM_CCMR_PWM1_CH_LOW = (0x6UL << 4U) | (1UL << 3U);
constexpr uint32_t TIM_CCMR_PWM1_CH_HIGH = (0x6UL << 12U) | (1UL << 11U);

constexpr uint32_t TIM_CCER_CC1E = (1UL << 0U);
constexpr uint32_t TIM_CCER_CC2E = (1UL << 4U);
constexpr uint32_t TIM_CCER_CC3E = (1UL << 8U);
constexpr uint32_t TIM_CCER_CC4E = (1UL << 12U);

constexpr uint16_t TIM_MAX_ARR = 65534U;
/* 76.8 MHz / 20 kHz = 3840 -> ARR = 3839. */
constexpr uint16_t DEFAULT_PWM_ARR = 3839U;

constexpr float AXIS_SIGNS[3] = {
    DRV8833_AXIS_X_SIGN,
    DRV8833_AXIS_Y_SIGN,
    DRV8833_AXIS_Z_SIGN
};

bool mtq_initialised = false;
uint16_t pwm_arr = DEFAULT_PWM_ARR;
bool u30_is_awake = false;
bool u31_is_awake = false;
float axis_max_dipole_am2[3] = {0.2f, 0.2f, 0.2f};
float commanded_duty[3] = {0.0f, 0.0f, 0.0f};
float cached_currents_amps[3] = {0.0f, 0.0f, 0.0f};
uint8_t open_coil_counter[3] = {0U, 0U, 0U};
volatile uint8_t fault_mask = DRV8833_FAULT_NONE;

stm32f411_rcc_regs_t *rcc_regs()
{
    return reinterpret_cast<stm32f411_rcc_regs_t *>(STM32F411_RCC_BASE);
}

stm32f411_gpio_regs_t *gpio_regs(uint32_t port)
{
    return reinterpret_cast<stm32f411_gpio_regs_t *>(
        STM32F411_GPIOA_BASE + port * STM32F411_GPIO_STRIDE);
}

stm32f411_tim_regs_t *tim2_regs()
{
    return reinterpret_cast<stm32f411_tim_regs_t *>(STM32F411_TIM2_BASE);
}

stm32f411_tim_regs_t *tim4_regs()
{
    return reinterpret_cast<stm32f411_tim_regs_t *>(STM32F411_TIM4_BASE);
}

void configure_pwm_gpio(uint32_t port, uint32_t pin, uint32_t af)
{
    rcc_regs()->ahb1enr |= (1UL << port);
    (void) rcc_regs()->ahb1enr;

    stm32f411_gpio_regs_t *const gpio = gpio_regs(port);
    const uint32_t shift2 = pin * 2U;

    gpio->otyper &= ~(1UL << pin);
    gpio->ospeedr = (gpio->ospeedr & ~(0x3UL << shift2)) | (0x1UL << shift2);
    gpio->pupdr &= ~(0x3UL << shift2); /* DRV8833 has 150 kOhm internal pulldowns. */

    const uint32_t afr_idx = pin >> 3U;
    const uint32_t afr_shift = (pin & 0x7U) * 4U;
    gpio->afr[afr_idx] =
        (gpio->afr[afr_idx] & ~(0xFUL << afr_shift)) |
        ((af & 0xFUL) << afr_shift);
    gpio->moder = (gpio->moder & ~(0x3UL << shift2)) | (0x2UL << shift2);
}

void configure_sleep_gpio(uint32_t port, uint32_t pin)
{
    rcc_regs()->ahb1enr |= (1UL << port);
    (void) rcc_regs()->ahb1enr;

    stm32f411_gpio_regs_t *const gpio = gpio_regs(port);
    const uint32_t shift2 = pin * 2U;

    gpio->bsrr = (1UL << (pin + 16U)); /* Start in safe Sleep (LOW). */
    gpio->otyper &= ~(1UL << pin);
    gpio->ospeedr &= ~(0x3UL << shift2);
    gpio->pupdr &= ~(0x3UL << shift2);
    gpio->moder = (gpio->moder & ~(0x3UL << shift2)) | (0x1UL << shift2);
}

void configure_nfault_gpio(uint32_t port, uint32_t pin)
{
    rcc_regs()->ahb1enr |= (1UL << port);
    (void) rcc_regs()->ahb1enr;

    stm32f411_gpio_regs_t *const gpio = gpio_regs(port);
    const uint32_t shift2 = pin * 2U;

    gpio->moder &= ~(0x3UL << shift2); /* Input */
    /* Open-drain nFAULT output: pull-up keeps HIGH when healthy. */
    gpio->pupdr = (gpio->pupdr & ~(0x3UL << shift2)) | (0x1UL << shift2);
}

void compute_timer_psc_arr(
    uint32_t tim_clk_hz,
    uint32_t freq_hz,
    uint16_t *psc_out,
    uint16_t *arr_out)
{
    if (freq_hz == 0U || tim_clk_hz <= freq_hz) {
        *psc_out = 0U;
        *arr_out = DEFAULT_PWM_ARR;
        return;
    }

    uint32_t total_counts = tim_clk_hz / freq_hz;
    uint32_t prescaler = 0U;

    while (total_counts > static_cast<uint32_t>(TIM_MAX_ARR) + 1U && prescaler < 65535U) {
        ++prescaler;
        total_counts = tim_clk_hz / ((prescaler + 1U) * freq_hz);
    }

    if (total_counts < 2U) {
        total_counts = 2U;
    } else if (total_counts > static_cast<uint32_t>(TIM_MAX_ARR) + 1U) {
        total_counts = static_cast<uint32_t>(TIM_MAX_ARR) + 1U;
    }

    *psc_out = static_cast<uint16_t>(prescaler);
    *arr_out = static_cast<uint16_t>(total_counts - 1U);
}

void configure_timer_pwm(
    stm32f411_tim_regs_t *tim,
    uint16_t psc,
    uint16_t arr,
    bool enable_ch3_ch4)
{
    tim->cr1 = 0U;
    tim->psc = psc;
    tim->arr = arr;

    tim->ccr1 = 0U;
    tim->ccr2 = 0U;
    tim->ccr3 = 0U;
    tim->ccr4 = 0U;

    tim->ccmr1 = TIM_CCMR_PWM1_CH_LOW | TIM_CCMR_PWM1_CH_HIGH;
    tim->ccmr2 = enable_ch3_ch4
        ? (TIM_CCMR_PWM1_CH_LOW | TIM_CCMR_PWM1_CH_HIGH)
        : 0U;

    tim->ccer = TIM_CCER_CC1E | TIM_CCER_CC2E |
        (enable_ch3_ch4 ? (TIM_CCER_CC3E | TIM_CCER_CC4E) : 0U);

    tim->cr1 = TIM_CR1_ARPE;
    tim->egr = TIM_EGR_UG;
    tim->cr1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

void emergency_shutdown()
{
    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        drv8833_hw_write_axis_ccr(axis, 0U, 0U);
        commanded_duty[axis] = 0.0f;
    }
    drv8833_hw_set_sleep(false, false);
    u30_is_awake = false;
    u31_is_awake = false;
}

} // namespace

extern "C" bool __attribute__((weak)) drv8833_hw_init(uint16_t *arr_out)
{
    /* X-axis: PA0/PA1 -> TIM2_CH1/2 (AF01). */
    configure_pwm_gpio(ADCS_MTQ_X_IN1_PORT, ADCS_MTQ_X_IN1_PIN, ADCS_MTQ_X_TIM_AF);
    configure_pwm_gpio(ADCS_MTQ_X_IN2_PORT, ADCS_MTQ_X_IN2_PIN, ADCS_MTQ_X_TIM_AF);

    /* Y-axis (U31 Bridge A): PD14/PD15 -> TIM4_CH3/4 (AF02). */
    configure_pwm_gpio(ADCS_MTQ_Y_IN1_PORT, ADCS_MTQ_Y_IN1_PIN, ADCS_MTQ_YZ_TIM_AF);
    configure_pwm_gpio(ADCS_MTQ_Y_IN2_PORT, ADCS_MTQ_Y_IN2_PIN, ADCS_MTQ_YZ_TIM_AF);

    /* Z-axis (U31 Bridge B): PD12/PD13 -> TIM4_CH1/2 (AF02). */
    configure_pwm_gpio(ADCS_MTQ_Z_IN1_PORT, ADCS_MTQ_Z_IN1_PIN, ADCS_MTQ_YZ_TIM_AF);
    configure_pwm_gpio(ADCS_MTQ_Z_IN2_PORT, ADCS_MTQ_Z_IN2_PIN, ADCS_MTQ_YZ_TIM_AF);

    /* nSLEEP outputs (LOW = Sleep) and nFAULT open-drain inputs (pull-up). */
    configure_sleep_gpio(ADCS_MTQ_U30_NSLEEP_PORT, ADCS_MTQ_U30_NSLEEP_PIN);
    configure_sleep_gpio(ADCS_MTQ_U31_NSLEEP_PORT, ADCS_MTQ_U31_NSLEEP_PIN);
    configure_nfault_gpio(ADCS_MTQ_U30_NFAULT_PORT, ADCS_MTQ_U30_NFAULT_PIN);
    configure_nfault_gpio(ADCS_MTQ_U31_NFAULT_PORT, ADCS_MTQ_U31_NFAULT_PIN);

    stm32f411_rcc_regs_t *const rcc = rcc_regs();
    rcc->apb1enr |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM4EN;
    (void) rcc->apb1enr;

    /* Both TIM2 and TIM4 sit on APB1 timer clock (2 * PCLK1 = 76.8 MHz). */
    const uint32_t tim_clk = stm32f411_clock_get_pclk1_hz() * 2U;
    uint16_t psc = 0U;
    uint16_t arr = DEFAULT_PWM_ARR;
    compute_timer_psc_arr(tim_clk, DRV8833_PWM_FREQ_HZ, &psc, &arr);

    configure_timer_pwm(tim2_regs(), psc, arr, false);
    configure_timer_pwm(tim4_regs(), psc, arr, true);

    if (arr_out) {
        *arr_out = arr;
    }
    return true;
}

extern "C" void __attribute__((weak))
drv8833_hw_write_axis_ccr(uint8_t axis, uint16_t ccr_in1, uint16_t ccr_in2)
{
    switch (axis) {
        case 0U: /* X (U30 Bridge A): TIM2 CH1 / CH2 (PA0 / PA1) */
            tim2_regs()->ccr1 = ccr_in1;
            tim2_regs()->ccr2 = ccr_in2;
            break;

        case 1U: /* Y (U31 Bridge A): TIM4 CH3 / CH4 (PD14 / PD15) */
            tim4_regs()->ccr3 = ccr_in1;
            tim4_regs()->ccr4 = ccr_in2;
            break;

        case 2U: /* Z (U31 Bridge B): TIM4 CH1 / CH2 (PD12 / PD13) */
            tim4_regs()->ccr1 = ccr_in1;
            tim4_regs()->ccr2 = ccr_in2;
            break;

        default:
            break;
    }
}

extern "C" void __attribute__((weak))
drv8833_hw_set_sleep(bool u30_awake, bool u31_awake)
{
    stm32f411_gpio_regs_t *const u30_gpio = gpio_regs(ADCS_MTQ_U30_NSLEEP_PORT);
    stm32f411_gpio_regs_t *const u31_gpio = gpio_regs(ADCS_MTQ_U31_NSLEEP_PORT);

    u30_gpio->bsrr = u30_awake
        ? (1UL << ADCS_MTQ_U30_NSLEEP_PIN)
        : (1UL << (ADCS_MTQ_U30_NSLEEP_PIN + 16U));
    u31_gpio->bsrr = u31_awake
        ? (1UL << ADCS_MTQ_U31_NSLEEP_PIN)
        : (1UL << (ADCS_MTQ_U31_NSLEEP_PIN + 16U));
}

extern "C" void __attribute__((weak))
drv8833_hw_read_nfault(bool *u30_fault_low, bool *u31_fault_low)
{
    if (u30_fault_low) {
        stm32f411_gpio_regs_t *const g = gpio_regs(ADCS_MTQ_U30_NFAULT_PORT);
        *u30_fault_low = (g->idr & (1UL << ADCS_MTQ_U30_NFAULT_PIN)) == 0U;
    }
    if (u31_fault_low) {
        stm32f411_gpio_regs_t *const g = gpio_regs(ADCS_MTQ_U31_NFAULT_PORT);
        *u31_fault_low = (g->idr & (1UL << ADCS_MTQ_U31_NFAULT_PIN)) == 0U;
    }
}

extern "C" void __attribute__((weak)) drv8833_hw_delay_wake_ms(void)
{
    /* SLVSAR1E Section 6.5 (p. 7): tWAKE <= 1 ms -> wait 2 ms (2 ticks @ 1 kHz). */
    (void) rtems_task_wake_after(2U);
}

extern "C" float drv8833_compute_max_dipole_am2(
    float turns,
    float area_m2,
    float coil_resistance_ohms,
    float vm_volts)
{
    if (!std::isfinite(turns) || !std::isfinite(area_m2) ||
        !std::isfinite(coil_resistance_ohms) || !std::isfinite(vm_volts) ||
        turns <= 0.0f || area_m2 <= 0.0f ||
        coil_resistance_ohms < 0.0f || vm_volts <= 0.0f) {
        return 0.0f;
    }

    const float total_r = coil_resistance_ohms + DRV8833_RDS_ON_TOTAL_OHMS;
    if (total_r <= 0.0f) {
        return 0.0f;
    }

    float i_max = vm_volts / total_r;
    if (i_max > DRV8833_MAX_COIL_CURRENT_AMPS) {
        i_max = DRV8833_MAX_COIL_CURRENT_AMPS;
    }

    const float m_max = turns * area_m2 * i_max;
    return (std::isfinite(m_max) && m_max > 0.0f) ? m_max : 0.0f;
}

extern "C" void drv8833_compute_axis_ccr(
    float dipole_am2,
    float max_dipole_am2,
    float axis_sign,
    uint16_t arr,
    uint16_t *ccr_in1_out,
    uint16_t *ccr_in2_out,
    float *duty_out)
{
    if (!ccr_in1_out || !ccr_in2_out) {
        return;
    }

    if (!std::isfinite(dipole_am2) || !std::isfinite(max_dipole_am2) ||
        !std::isfinite(axis_sign) || max_dipole_am2 <= 0.0f || arr == 0U) {
        *ccr_in1_out = 0U;
        *ccr_in2_out = 0U;
        if (duty_out) {
            *duty_out = 0.0f;
        }
        return;
    }

    float signed_duty = (dipole_am2 / max_dipole_am2) * (axis_sign >= 0.0f ? 1.0f : -1.0f);
    if (!std::isfinite(signed_duty)) {
        *ccr_in1_out = 0U;
        *ccr_in2_out = 0U;
        if (duty_out) {
            *duty_out = 0.0f;
        }
        return;
    }

    if (signed_duty > 1.0f) {
        signed_duty = 1.0f;
    } else if (signed_duty < -1.0f) {
        signed_duty = -1.0f;
    }

    const float mag = std::fabs(signed_duty);
    if (mag < DRV8833_MIN_ACTIVE_DUTY) {
        *ccr_in1_out = 0U;
        *ccr_in2_out = 0U;
        if (duty_out) {
            *duty_out = 0.0f;
        }
        return;
    }

    /*
     * SLVSAR1E Table 2: Slow-Decay (Drive/Brake) PWM modulation:
     *   Forward: xIN1 = 100% (ARR + 1), xIN2 = (1 - mag) * (ARR + 1)
     *   Reverse: xIN1 = (1 - mag) * (ARR + 1), xIN2 = 100% (ARR + 1)
     */
    const uint32_t full_high = static_cast<uint32_t>(arr) + 1U;
    uint32_t pwm_ccr = static_cast<uint32_t>(
        std::lround((1.0f - mag) * static_cast<float>(full_high)));
    if (pwm_ccr > full_high) {
        pwm_ccr = full_high;
    }

    if (signed_duty > 0.0f) {
        *ccr_in1_out = static_cast<uint16_t>(full_high);
        *ccr_in2_out = static_cast<uint16_t>(pwm_ccr);
    } else {
        *ccr_in1_out = static_cast<uint16_t>(pwm_ccr);
        *ccr_in2_out = static_cast<uint16_t>(full_high);
    }

    if (duty_out) {
        *duty_out = signed_duty;
    }
}

extern "C" bool drv8833_mtq_init(void)
{
    axis_max_dipole_am2[0] = drv8833_compute_max_dipole_am2(
        DRV8833_COIL_X_TURNS, DRV8833_COIL_X_AREA_M2,
        DRV8833_COIL_X_RESISTANCE_OHMS, DRV8833_VM_VOLTS);
    axis_max_dipole_am2[1] = drv8833_compute_max_dipole_am2(
        DRV8833_COIL_Y_TURNS, DRV8833_COIL_Y_AREA_M2,
        DRV8833_COIL_Y_RESISTANCE_OHMS, DRV8833_VM_VOLTS);
    axis_max_dipole_am2[2] = drv8833_compute_max_dipole_am2(
        DRV8833_COIL_Z_TURNS, DRV8833_COIL_Z_AREA_M2,
        DRV8833_COIL_Z_RESISTANCE_OHMS, DRV8833_VM_VOLTS);

    uint16_t arr = DEFAULT_PWM_ARR;
    if (!drv8833_hw_init(&arr) || arr == 0U) {
        mtq_initialised = false;
        return false;
    }

    pwm_arr = arr;
    fault_mask = DRV8833_FAULT_NONE;
    for (uint8_t i = 0U; i < 3U; ++i) {
        commanded_duty[i] = 0.0f;
        cached_currents_amps[i] = 0.0f;
        open_coil_counter[i] = 0U;
    }

    emergency_shutdown();
    mtq_initialised = true;
    return true;
}

extern "C" bool drv8833_mtq_is_ready(void)
{
    return mtq_initialised;
}

extern "C" void drv8833_mtq_coast_all(void)
{
    emergency_shutdown();
}

extern "C" void drv8833_mtq_set_dipole_am2(float mx, float my, float mz)
{
    if (!mtq_initialised) {
        return;
    }

    /* Check hardware nFAULT lines before waking or driving any H-bridge. */
    bool u30_flt = false;
    bool u31_flt = false;
    drv8833_hw_read_nfault(&u30_flt, &u31_flt);
    if (u30_flt || u31_flt) {
        if (u30_flt) {
            fault_mask |= DRV8833_FAULT_U30_HW_NFAULT;
        }
        if (u31_flt) {
            fault_mask |= DRV8833_FAULT_U31_HW_NFAULT;
        }
        emergency_shutdown();
        return;
    }

    /* Do not re-energise coils if a software overcurrent fault is latched. */
    constexpr uint8_t SW_OC_MASK =
        DRV8833_FAULT_OVERCURRENT_X |
        DRV8833_FAULT_OVERCURRENT_Y |
        DRV8833_FAULT_OVERCURRENT_Z;
    if ((fault_mask & SW_OC_MASK) != 0U) {
        emergency_shutdown();
        return;
    }

    const float dipoles[3] = {mx, my, mz};
    uint16_t ccr1[3] = {0U, 0U, 0U};
    uint16_t ccr2[3] = {0U, 0U, 0U};
    float duty[3] = {0.0f, 0.0f, 0.0f};

    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        drv8833_compute_axis_ccr(
            dipoles[axis],
            axis_max_dipole_am2[axis],
            AXIS_SIGNS[axis],
            pwm_arr,
            &ccr1[axis],
            &ccr2[axis],
            &duty[axis]);
    }

    /* U30 drives X (Bridge A); U31 drives Y (Bridge A) and Z (Bridge B). */
    const bool want_u30 = (ccr1[0] != 0U || ccr2[0] != 0U);
    const bool want_u31 = (ccr1[1] != 0U || ccr2[1] != 0U || ccr1[2] != 0U || ccr2[2] != 0U);
    const bool waking_up = (want_u30 && !u30_is_awake) || (want_u31 && !u31_is_awake);

    if (waking_up) {
        /* Keep outputs at Coast (0/0) during tWAKE <= 1 ms charge-pump startup. */
        if (want_u30 && !u30_is_awake) {
            drv8833_hw_write_axis_ccr(0U, 0U, 0U);
        }
        if (want_u31 && !u31_is_awake) {
            drv8833_hw_write_axis_ccr(1U, 0U, 0U);
            drv8833_hw_write_axis_ccr(2U, 0U, 0U);
        }
        drv8833_hw_set_sleep(want_u30, want_u31);
        drv8833_hw_delay_wake_ms();
    } else if (!want_u30 || !want_u31) {
        drv8833_hw_set_sleep(want_u30, want_u31);
    }

    u30_is_awake = want_u30;
    u31_is_awake = want_u31;

    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        drv8833_hw_write_axis_ccr(axis, ccr1[axis], ccr2[axis]);
        commanded_duty[axis] = duty[axis];
    }
}

extern "C" bool drv8833_mtq_monitor_fdir(void)
{
    if (!mtq_initialised) {
        return false;
    }

    bool critical_fault = false;

    bool u30_flt = false;
    bool u31_flt = false;
    drv8833_hw_read_nfault(&u30_flt, &u31_flt);
    if (u30_flt) {
        fault_mask |= DRV8833_FAULT_U30_HW_NFAULT;
        critical_fault = true;
    }
    if (u31_flt) {
        fault_mask |= DRV8833_FAULT_U31_HW_NFAULT;
        critical_fault = true;
    }

    if (stm32f411_adc_is_ready()) {
        constexpr adcs_adc_channel_t COIL_CH[3] = {
            ADCS_ADC_CH_COIL_X,
            ADCS_ADC_CH_COIL_Y,
            ADCS_ADC_CH_COIL_Z
        };
        constexpr uint8_t OC_BITS[3] = {
            DRV8833_FAULT_OVERCURRENT_X,
            DRV8833_FAULT_OVERCURRENT_Y,
            DRV8833_FAULT_OVERCURRENT_Z
        };
        constexpr uint8_t OPEN_BITS[3] = {
            DRV8833_FAULT_OPEN_COIL_X,
            DRV8833_FAULT_OPEN_COIL_Y,
            DRV8833_FAULT_OPEN_COIL_Z
        };

        for (uint8_t axis = 0U; axis < 3U; ++axis) {
            float amps = 0.0f;
            if (!stm32f411_adc_read_current_amps(COIL_CH[axis], &amps)) {
                continue;
            }

            rtems_interrupt_level level;
            rtems_interrupt_disable(level);
            cached_currents_amps[axis] = amps;
            rtems_interrupt_enable(level);

            const float abs_i = std::fabs(amps);
            if (abs_i > DRV8833_SW_OVERCURRENT_AMPS) {
                fault_mask |= OC_BITS[axis];
                critical_fault = true;
            }

            const float abs_duty = std::fabs(commanded_duty[axis]);
            if (abs_duty >= DRV8833_OPEN_COIL_MIN_DUTY &&
                abs_i < DRV8833_OPEN_COIL_MIN_AMPS) {
                if (open_coil_counter[axis] < 255U) {
                    ++open_coil_counter[axis];
                }
                if (open_coil_counter[axis] >= DRV8833_OPEN_COIL_COUNT_LIMIT) {
                    fault_mask |= OPEN_BITS[axis];
                }
            } else {
                open_coil_counter[axis] = 0U;
            }
        }
    }

    if (critical_fault) {
        emergency_shutdown();
    }

    return !critical_fault;
}

extern "C" void drv8833_mtq_get_last_currents_amps(float currents_out[3])
{
    if (!currents_out) {
        return;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    currents_out[0] = cached_currents_amps[0];
    currents_out[1] = cached_currents_amps[1];
    currents_out[2] = cached_currents_amps[2];
    rtems_interrupt_enable(level);
}

extern "C" uint8_t drv8833_mtq_get_fault_mask(void)
{
    return fault_mask;
}

extern "C" bool drv8833_mtq_has_fault(void)
{
    return fault_mask != DRV8833_FAULT_NONE;
}

extern "C" void drv8833_mtq_clear_faults(void)
{
    fault_mask = DRV8833_FAULT_NONE;
    open_coil_counter[0] = 0U;
    open_coil_counter[1] = 0U;
    open_coil_counter[2] = 0U;
}

/* Strong override of the weak B-dot actuator board hook in control_task.cpp. */
extern "C" void bdot_set_magnetic_dipole_am2(float mx, float my, float mz)
{
    drv8833_mtq_set_dipole_am2(mx, my, mz);
}
