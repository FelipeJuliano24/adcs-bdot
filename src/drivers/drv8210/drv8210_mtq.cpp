/*
 * drv8210_mtq.cpp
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
 * \brief 3-Axis TI DRV8210DSGR magnetorquer PWM driver implementation.
 *
 * References:
 *   - Texas Instruments DRV8210 Datasheet (SLVSFY8B, Rev. B, August 2021):
 *       * Table 8-3 (p. 14), PWM Control Mode (MODE = GND):
 *           IN1=0, IN2=0 -> Hi-Z / Hi-Z (Coast / Autosleep after 0.9..2.6 ms)
 *           IN1=1, IN2=0 -> H / L       (Forward: OUT1 -> OUT2)
 *           IN1=0, IN2=1 -> L / H       (Reverse: OUT2 -> OUT1)
 *           IN1=1, IN2=1 -> L / L       (Brake: low-side slow decay)
 *       * Section 8.4.1 / 8.4.2 (p. 16): waking from autosleep requires INx
 *         asserted high for > tWAKE (100 us max) before applying PWM.
 *   - STMicroelectronics RM0090, Section 18 (TIM3 at 0x40000400, TIM4 at
 *     0x40000800) and Section 7.2 (APB1 timer clock multiplier).
 */

#include "drv8210_mtq.h"

#include <cmath>
#include <rtems.h>
#include <bsp/rcc.h>

#include "../../rtems/tasks/bdot_task.h"

namespace {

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

/* RM0090 Section 18.4.21 TIM2..TIM5 register map. */
struct stm32f4_tim_regs_t {
    volatile uint32_t cr1;   /* +0x00 */
    volatile uint32_t cr2;   /* +0x04 */
    volatile uint32_t smcr;  /* +0x08 */
    volatile uint32_t dier;  /* +0x0C */
    volatile uint32_t sr;    /* +0x10 */
    volatile uint32_t egr;   /* +0x14 */
    volatile uint32_t ccmr1; /* +0x18 */
    volatile uint32_t ccmr2; /* +0x1C */
    volatile uint32_t ccer;  /* +0x20 */
    volatile uint32_t cnt;   /* +0x24 */
    volatile uint32_t psc;   /* +0x28 */
    volatile uint32_t arr;   /* +0x2C */
    volatile uint32_t reserved_30;
    volatile uint32_t ccr1;  /* +0x34 */
    volatile uint32_t ccr2;  /* +0x38 */
    volatile uint32_t ccr3;  /* +0x3C */
    volatile uint32_t ccr4;  /* +0x40 */
};

constexpr uintptr_t STM32F4_RCC_BASE = 0x40023800U;
constexpr uintptr_t STM32F4_GPIOA_BASE = 0x40020000U;
constexpr uintptr_t STM32F4_GPIO_STRIDE = 0x0400U;
constexpr uintptr_t STM32F4_TIM3_BASE = 0x40000400U;
constexpr uintptr_t STM32F4_TIM4_BASE = 0x40000800U;

constexpr uint32_t RCC_APB1ENR_TIM3EN = (1UL << 1U);
constexpr uint32_t RCC_APB1ENR_TIM4EN = (1UL << 2U);
constexpr uint32_t RCC_CFGR_PPRE1_SHIFT = 10U;
constexpr uint32_t RCC_CFGR_PPRE1_DIV_BIT = 0x04U; /* PPRE1[2] == 1 -> /2../16 */

constexpr uint32_t TIM_CR1_CEN = (1UL << 0U);
constexpr uint32_t TIM_CR1_ARPE = (1UL << 7U);
constexpr uint32_t TIM_EGR_UG = (1UL << 0U);

/* PWM Mode 1 (OCxM = 110b) + preload enable (OCxPE = 1) for both channels in CCMRx. */
constexpr uint32_t TIM_CCMR_PWM1_CH_LOW = (0x6UL << 4U) | (1UL << 3U);
constexpr uint32_t TIM_CCMR_PWM1_CH_HIGH = (0x6UL << 12U) | (1UL << 11U);

constexpr uint32_t TIM_CCER_CC1E = (1UL << 0U);
constexpr uint32_t TIM_CCER_CC2E = (1UL << 4U);
constexpr uint32_t TIM_CCER_CC3E = (1UL << 8U);
constexpr uint32_t TIM_CCER_CC4E = (1UL << 12U);

/*
 * Maximum 16-bit ARR kept <= 65534 so (ARR + 1) fits in 16-bit CCRx for exact
 * 100% constant-HIGH output in PWM Mode 1 (RM0090 Section 18.3.9).
 */
constexpr uint16_t TIM_MAX_ARR = 65534U;
constexpr uint16_t DEFAULT_PWM_ARR = 4199U;

stm32f4_rcc_regs_t *rcc_regs()
{
    return reinterpret_cast<stm32f4_rcc_regs_t *>(STM32F4_RCC_BASE);
}

stm32f4_gpio_regs_t *gpio_regs(uint32_t port_index)
{
    return reinterpret_cast<stm32f4_gpio_regs_t *>(
        STM32F4_GPIOA_BASE + port_index * STM32F4_GPIO_STRIDE);
}

stm32f4_tim_regs_t *tim3_regs()
{
    return reinterpret_cast<stm32f4_tim_regs_t *>(STM32F4_TIM3_BASE);
}

stm32f4_tim_regs_t *tim4_regs()
{
    return reinterpret_cast<stm32f4_tim_regs_t *>(STM32F4_TIM4_BASE);
}

bool mtq_initialised = false;
uint16_t pwm_arr = DEFAULT_PWM_ARR;
bool axis_in_coast[3] = {true, true, true};
float axis_max_dipole_am2[3] = {0.2f, 0.2f, 0.2f};

constexpr float AXIS_SIGNS[3] = {
    DRV8210_AXIS_X_SIGN,
    DRV8210_AXIS_Y_SIGN,
    DRV8210_AXIS_Z_SIGN
};

void configure_pwm_gpio(uint32_t port, uint32_t pin, uint32_t af)
{
    rcc_regs()->ahb1enr |= (1UL << port);
    (void) rcc_regs()->ahb1enr;

    stm32f4_gpio_regs_t *const gpio = gpio_regs(port);
    const uint32_t shift2 = pin * 2U;

    /* Push-pull output type (bit = 0). */
    gpio->otyper &= ~(1UL << pin);
    /* Medium output speed (01b) reduces EMI on 20 kHz PWM edges. */
    gpio->ospeedr = (gpio->ospeedr & ~(0x3UL << shift2)) | (0x1UL << shift2);
    /* No internal pull (DRV8210 IN1/IN2 have internal 100 kOhm pulldowns, p. 6). */
    gpio->pupdr &= ~(0x3UL << shift2);

    const uint32_t afr_idx = pin >> 3U;
    const uint32_t afr_shift = (pin & 0x7U) * 4U;
    gpio->afr[afr_idx] =
        (gpio->afr[afr_idx] & ~(0xFUL << afr_shift)) |
        ((af & 0xFUL) << afr_shift);

    /* Alternate function mode (10b). */
    gpio->moder = (gpio->moder & ~(0x3UL << shift2)) | (0x2UL << shift2);
}

uint32_t apb1_timer_clock_hz()
{
    const uint32_t pclk1 = static_cast<uint32_t>(STM32F4_PCLK1);
    const uint32_t ppre1 = (rcc_regs()->cfgr >> RCC_CFGR_PPRE1_SHIFT) & 0x07U;
    /* RM0090 Section 7.2: APB1 timer clock = 2 * PCLK1 when APB1 prescaler != 1. */
    return (ppre1 & RCC_CFGR_PPRE1_DIV_BIT) != 0U ? (2U * pclk1) : pclk1;
}

void compute_timer_psc_arr(uint32_t tim_clk_hz, uint32_t freq_hz, uint16_t *psc_out, uint16_t *arr_out)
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
    stm32f4_tim_regs_t *tim,
    uint16_t psc,
    uint16_t arr,
    bool enable_ch3_ch4)
{
    tim->cr1 = 0U;
    tim->psc = psc;
    tim->arr = arr;

    /* Start in fail-safe Coast (IN1 = IN2 = 0 -> 0% duty on all channels). */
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

} // namespace

extern "C" void __attribute__((weak))
drv8210_hw_write_axis_ccr(uint8_t axis, uint16_t ccr_in1, uint16_t ccr_in2)
{
    switch (axis) {
        case 0U: /* X axis (U5): TIM3 CH1 / CH2 */
            tim3_regs()->ccr1 = ccr_in1;
            tim3_regs()->ccr2 = ccr_in2;
            break;

        case 1U: /* Y axis (U7): TIM3 CH3 / CH4 */
            tim3_regs()->ccr3 = ccr_in1;
            tim3_regs()->ccr4 = ccr_in2;
            break;

        case 2U: /* Z axis (U6): TIM4 CH1 / CH2 */
            tim4_regs()->ccr1 = ccr_in1;
            tim4_regs()->ccr2 = ccr_in2;
            break;

        default:
            break;
    }
}

extern "C" void __attribute__((weak))
drv8210_hw_delay_wake_us(void)
{
    /*
     * SLVSFY8B Section 7.5 & 8.4.1: tWAKE = 100 us max from autosleep to
     * active mode.  Sleep 1 RTEMS tick (1 ms >= 100 us) so the RTOS scheduler
     * stays responsive and the charge pump is guaranteed awake.
     */
    (void) rtems_task_wake_after(1U);
}

extern "C" float drv8210_compute_max_dipole_am2(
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

    const float total_resistance = coil_resistance_ohms + DRV8210_RDS_ON_TOTAL_OHMS;
    if (total_resistance <= 0.0f) {
        return 0.0f;
    }

    float max_current = vm_volts / total_resistance;
    if (max_current > DRV8210_MAX_COIL_CURRENT_AMPS) {
        max_current = DRV8210_MAX_COIL_CURRENT_AMPS;
    }

    const float max_dipole = turns * area_m2 * max_current;
    return std::isfinite(max_dipole) && max_dipole > 0.0f ? max_dipole : 0.0f;
}

extern "C" void drv8210_compute_axis_ccr(
    float dipole_am2,
    float max_dipole_am2,
    float axis_sign,
    uint16_t arr,
    uint16_t *ccr_in1_out,
    uint16_t *ccr_in2_out)
{
    if (!ccr_in1_out || !ccr_in2_out) {
        return;
    }

    /* Fail-safe Coast (IN1 = 0, IN2 = 0) on any invalid/non-finite parameter. */
    if (!std::isfinite(dipole_am2) || !std::isfinite(max_dipole_am2) ||
        !std::isfinite(axis_sign) || max_dipole_am2 <= 0.0f || arr == 0U) {
        *ccr_in1_out = 0U;
        *ccr_in2_out = 0U;
        return;
    }

    float signed_duty = (dipole_am2 / max_dipole_am2) * (axis_sign >= 0.0f ? 1.0f : -1.0f);
    if (!std::isfinite(signed_duty)) {
        *ccr_in1_out = 0U;
        *ccr_in2_out = 0U;
        return;
    }

    if (signed_duty > 1.0f) {
        signed_duty = 1.0f;
    } else if (signed_duty < -1.0f) {
        signed_duty = -1.0f;
    }

    const float magnitude = std::fabs(signed_duty);
    if (magnitude < DRV8210_MIN_ACTIVE_DUTY) {
        /* Coast / Hi-Z -> enters DRV8210 autosleep (< 82 nA) after 0.9..2.6 ms. */
        *ccr_in1_out = 0U;
        *ccr_in2_out = 0U;
        return;
    }

    /*
     * Drive / Brake (slow decay) modulation per SLVSFY8B Table 8-3:
     *   One input is held constant HIGH (CCR = ARR + 1) while the opposite
     *   input receives inverted PWM (1 - duty).  When the PWM pin is LOW the
     *   bridge drives Forward/Reverse; when HIGH both inputs are 1 (Brake).
     *   Because IN1 and IN2 are never both 0 during active actuation, low
     *   duty cycles cannot accidentally trigger DRV8210 autosleep.
     */
    const uint32_t full_high = static_cast<uint32_t>(arr) + 1U;
    const float brake_fraction = 1.0f - magnitude;
    uint32_t pwm_ccr = static_cast<uint32_t>(
        std::lround(brake_fraction * static_cast<float>(full_high)));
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
}

extern "C" bool __attribute__((weak))
drv8210_hw_init(uint16_t *arr_out)
{
    configure_pwm_gpio(DRV8210_X_IN1_GPIO_PORT, DRV8210_X_IN1_GPIO_PIN, DRV8210_TIM_GPIO_AF);
    configure_pwm_gpio(DRV8210_X_IN2_GPIO_PORT, DRV8210_X_IN2_GPIO_PIN, DRV8210_TIM_GPIO_AF);
    configure_pwm_gpio(DRV8210_Y_IN1_GPIO_PORT, DRV8210_Y_IN1_GPIO_PIN, DRV8210_TIM_GPIO_AF);
    configure_pwm_gpio(DRV8210_Y_IN2_GPIO_PORT, DRV8210_Y_IN2_GPIO_PIN, DRV8210_TIM_GPIO_AF);
    configure_pwm_gpio(DRV8210_Z_IN1_GPIO_PORT, DRV8210_Z_IN1_GPIO_PIN, DRV8210_TIM_GPIO_AF);
    configure_pwm_gpio(DRV8210_Z_IN2_GPIO_PORT, DRV8210_Z_IN2_GPIO_PIN, DRV8210_TIM_GPIO_AF);

    stm32f4_rcc_regs_t *const rcc = rcc_regs();
    rcc->apb1enr |= RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN;
    (void) rcc->apb1enr;

    uint16_t psc = 0U;
    uint16_t arr = DEFAULT_PWM_ARR;
    compute_timer_psc_arr(apb1_timer_clock_hz(), DRV8210_PWM_FREQ_HZ, &psc, &arr);

    configure_timer_pwm(tim3_regs(), psc, arr, true);
    configure_timer_pwm(tim4_regs(), psc, arr, false);

    if (arr_out) {
        *arr_out = arr;
    }
    return true;
}

extern "C" bool drv8210_mtq_init(void)
{
    axis_max_dipole_am2[0] = drv8210_compute_max_dipole_am2(
        DRV8210_COIL_X_TURNS,
        DRV8210_COIL_X_AREA_M2,
        DRV8210_COIL_X_RESISTANCE_OHMS,
        DRV8210_VM_VOLTS);
    axis_max_dipole_am2[1] = drv8210_compute_max_dipole_am2(
        DRV8210_COIL_Y_TURNS,
        DRV8210_COIL_Y_AREA_M2,
        DRV8210_COIL_Y_RESISTANCE_OHMS,
        DRV8210_VM_VOLTS);
    axis_max_dipole_am2[2] = drv8210_compute_max_dipole_am2(
        DRV8210_COIL_Z_TURNS,
        DRV8210_COIL_Z_AREA_M2,
        DRV8210_COIL_Z_RESISTANCE_OHMS,
        DRV8210_VM_VOLTS);

    if (mtq_initialised) {
        drv8210_mtq_coast_all();
        return true;
    }

    uint16_t arr = DEFAULT_PWM_ARR;
    if (!drv8210_hw_init(&arr) || arr == 0U) {
        return false;
    }
    pwm_arr = arr;

    axis_in_coast[0] = true;
    axis_in_coast[1] = true;
    axis_in_coast[2] = true;
    mtq_initialised = true;
    return true;
}

extern "C" bool drv8210_mtq_is_ready(void)
{
    return mtq_initialised;
}

extern "C" void drv8210_mtq_coast_all(void)
{
    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        drv8210_hw_write_axis_ccr(axis, 0U, 0U);
        axis_in_coast[axis] = true;
    }
}

extern "C" void drv8210_mtq_set_dipole_am2(float mx, float my, float mz)
{
    if (!mtq_initialised) {
        return;
    }

    const float dipoles[3] = {mx, my, mz};
    uint16_t target_in1[3] = {0U, 0U, 0U};
    uint16_t target_in2[3] = {0U, 0U, 0U};
    bool need_wake_delay = false;
    const uint16_t brake_high = static_cast<uint16_t>(pwm_arr + 1U);

    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        drv8210_compute_axis_ccr(
            dipoles[axis],
            axis_max_dipole_am2[axis],
            AXIS_SIGNS[axis],
            pwm_arr,
            &target_in1[axis],
            &target_in2[axis]);

        const bool will_be_active =
            (target_in1[axis] != 0U) || (target_in2[axis] != 0U);

        if (will_be_active && axis_in_coast[axis]) {
            /*
             * Assert Brake (IN1 = 1, IN2 = 1 -> zero coil current) to wake the
             * internal charge pump for > tWAKE (100 us) before applying PWM.
             */
            drv8210_hw_write_axis_ccr(axis, brake_high, brake_high);
            need_wake_delay = true;
        }
    }

    if (need_wake_delay) {
        drv8210_hw_delay_wake_us();
    }

    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        drv8210_hw_write_axis_ccr(axis, target_in1[axis], target_in2[axis]);
        axis_in_coast[axis] =
            (target_in1[axis] == 0U) && (target_in2[axis] == 0U);
    }
}

/* Strong override of the weak B-dot board hook in bdot_task.cpp. */
extern "C" void bdot_set_magnetic_dipole_am2(float mx, float my, float mz)
{
    drv8210_mtq_set_dipole_am2(mx, my, mz);
}
