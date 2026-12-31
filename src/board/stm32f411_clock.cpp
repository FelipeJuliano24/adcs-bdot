/*
 * stm32f411_clock.cpp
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
 * \brief STM32F411VCT6 clock configuration (RM0383) and exact 7.68 MHz clock
 *        generation for the two ADS1257 ADCs (TIM1_CH2N PE10 + TIM10_CH1 PB8).
 */

#include "stm32f411_clock.h"

#include "adcs_v2_pinout.h"

namespace {

struct stm32f411_rcc_regs_t {
    volatile uint32_t cr;       /* +0x00 */
    volatile uint32_t pllcfgr;  /* +0x04 */
    volatile uint32_t cfgr;     /* +0x08 */
    volatile uint32_t cir;      /* +0x0C */
    volatile uint32_t ahb1rstr; /* +0x10 */
    volatile uint32_t ahb2rstr; /* +0x14 */
    volatile uint32_t reserved_18[2];
    volatile uint32_t apb1rstr; /* +0x20 */
    volatile uint32_t apb2rstr; /* +0x24 */
    volatile uint32_t reserved_28[2];
    volatile uint32_t ahb1enr;  /* +0x30 */
    volatile uint32_t ahb2enr;  /* +0x34 */
    volatile uint32_t reserved_38[2];
    volatile uint32_t apb1enr;  /* +0x40 */
    volatile uint32_t apb2enr;  /* +0x44 */
};

struct stm32f411_pwr_regs_t {
    volatile uint32_t cr;  /* +0x00 */
    volatile uint32_t csr; /* +0x04 */
};

struct stm32f411_flash_regs_t {
    volatile uint32_t acr; /* +0x00 */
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

/* RM0383 Section 12.4 (TIM1) & Section 14.4 (TIM10) register layouts. */
struct stm32f411_tim1_regs_t {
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
    volatile uint32_t rcr;   /* +0x30 */
    volatile uint32_t ccr1;  /* +0x34 */
    volatile uint32_t ccr2;  /* +0x38 */
    volatile uint32_t ccr3;  /* +0x3C */
    volatile uint32_t ccr4;  /* +0x40 */
    volatile uint32_t bdtr;  /* +0x44 */
};

struct stm32f411_tim10_regs_t {
    volatile uint32_t cr1;   /* +0x00 */
    volatile uint32_t reserved_04[2];
    volatile uint32_t dier;  /* +0x0C */
    volatile uint32_t sr;    /* +0x10 */
    volatile uint32_t egr;   /* +0x14 */
    volatile uint32_t ccmr1; /* +0x18 */
    volatile uint32_t reserved_1c;
    volatile uint32_t ccer;  /* +0x20 */
    volatile uint32_t cnt;   /* +0x24 */
    volatile uint32_t psc;   /* +0x28 */
    volatile uint32_t arr;   /* +0x2C */
    volatile uint32_t reserved_30;
    volatile uint32_t ccr1;  /* +0x34 */
};

/* RM0383 Section 6.3 RCC register bits. */
constexpr uint32_t RCC_CR_HSION = (1UL << 0U);
constexpr uint32_t RCC_CR_HSIRDY = (1UL << 1U);
constexpr uint32_t RCC_CR_HSEON = (1UL << 16U);
constexpr uint32_t RCC_CR_HSERDY = (1UL << 17U);
constexpr uint32_t RCC_CR_HSEBYP = (1UL << 18U);
constexpr uint32_t RCC_CR_PLLON = (1UL << 24U);
constexpr uint32_t RCC_CR_PLLRDY = (1UL << 25U);

constexpr uint32_t RCC_PLLCFGR_PLLSRC_HSE = (1UL << 22U);

constexpr uint32_t RCC_CFGR_SW_MASK = 0x3UL;
constexpr uint32_t RCC_CFGR_SW_HSI = 0x0UL;
constexpr uint32_t RCC_CFGR_SW_PLL = 0x2UL;
constexpr uint32_t RCC_CFGR_SWS_MASK = (0x3UL << 2U);
constexpr uint32_t RCC_CFGR_SWS_HSI = (0x0UL << 2U);
constexpr uint32_t RCC_CFGR_SWS_PLL = (0x2UL << 2U);
constexpr uint32_t RCC_CFGR_HPRE_DIV1 = (0x0UL << 4U);
constexpr uint32_t RCC_CFGR_PPRE1_DIV2 = (0x4UL << 10U); /* /2 -> 38.4 MHz */
constexpr uint32_t RCC_CFGR_PPRE2_DIV1 = (0x0UL << 13U); /* /1 -> 76.8 MHz */

constexpr uint32_t RCC_APB1ENR_PWREN = (1UL << 28U);
constexpr uint32_t RCC_APB2ENR_TIM1EN = (1UL << 0U);
constexpr uint32_t RCC_APB2ENR_TIM10EN = (1UL << 17U);

/* RM0383 Section 5.4.1 PWR_CR: VOS[15:14] = 11b (Scale 1 <= 100 MHz). */
constexpr uint32_t PWR_CR_VOS_SCALE1 = (0x3UL << 14U);

/* RM0383 Section 3.4.1 Table 5: 64 < HCLK <= 90 MHz @ 3.3 V -> 2 WS. */
constexpr uint32_t FLASH_ACR_LATENCY_MASK = 0xFUL;
constexpr uint32_t FLASH_ACR_PRFTEN = (1UL << 8U);
constexpr uint32_t FLASH_ACR_ICEN = (1UL << 9U);
constexpr uint32_t FLASH_ACR_DCEN = (1UL << 10U);

/* Timer control bits (RM0383 Sections 12.4 & 14.4). */
constexpr uint32_t TIM_CR1_CEN = (1UL << 0U);
constexpr uint32_t TIM_CR1_ARPE = (1UL << 7U);
constexpr uint32_t TIM_EGR_UG = (1UL << 0U);
constexpr uint32_t TIM_CCMR1_OC1M_PWM1 = (0x6UL << 4U) | (1UL << 3U);
constexpr uint32_t TIM_CCMR1_OC2M_PWM1 = (0x6UL << 12U) | (1UL << 11U);
constexpr uint32_t TIM_CCER_CC1E = (1UL << 0U);
constexpr uint32_t TIM_CCER_CC2NE = (1UL << 6U); /* Complementary output CH2N */
constexpr uint32_t TIM_BDTR_MOE = (1UL << 15U);  /* Main output enable on TIM1 */

constexpr uint32_t CLOCK_POLL_LIMIT = 500000U;

stm32f411_clock_tree_t active_tree = {
    1600000UL,
    307200000UL,
    ADCS_SYSCLK_HZ,
    ADCS_HCLK_HZ,
    ADCS_PCLK1_HZ,
    ADCS_PCLK2_HZ,
    ADCS_TIM_APB1_HZ,
    ADCS_TIM_APB2_HZ,
    ADCS_ADS1257_CLKIN_HZ,
    2U
};
bool clock_ready = false;

stm32f411_rcc_regs_t *rcc_regs()
{
    return reinterpret_cast<stm32f411_rcc_regs_t *>(STM32F411_RCC_BASE);
}

stm32f411_gpio_regs_t *gpio_regs(uint32_t port)
{
    return reinterpret_cast<stm32f411_gpio_regs_t *>(
        STM32F411_GPIOA_BASE + port * STM32F411_GPIO_STRIDE);
}

void configure_clock_out_pin(uint32_t port, uint32_t pin, uint32_t af)
{
    rcc_regs()->ahb1enr |= (1UL << port);
    (void) rcc_regs()->ahb1enr;

    stm32f411_gpio_regs_t *const gpio = gpio_regs(port);
    const uint32_t shift2 = pin * 2U;

    /* Push-pull, high speed (10b), no pull resistor for clean 7.68 MHz edges. */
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

bool wait_flag_state(volatile uint32_t *reg, uint32_t mask, uint32_t expected)
{
    uint32_t guard = CLOCK_POLL_LIMIT;
    while ((*reg & mask) != expected) {
        if (guard == 0U) {
            return false;
        }
        --guard;
    }
    return true;
}

} // namespace

extern "C" bool stm32f411_clock_compute(
    uint32_t hse_hz,
    uint32_t pllm,
    uint32_t plln,
    uint32_t pllp,
    uint32_t ads_div,
    stm32f411_clock_tree_t *out)
{
    if (!out || hse_hz == 0U || pllm < 2U || pllm > 63U ||
        plln < 50U || plln > 432U ||
        (pllp != 2U && pllp != 4U && pllp != 6U && pllp != 8U) ||
        ads_div == 0U) {
        return false;
    }

    const uint32_t vco_in = hse_hz / pllm;
    /* RM0383 Section 6.3.2: VCO input must stay within 1..2 MHz. */
    if (vco_in < 1000000UL || vco_in > 2000000UL || (hse_hz % pllm) != 0U) {
        return false;
    }

    const uint64_t vco_out_64 = static_cast<uint64_t>(vco_in) * plln;
    /* RM0383 Section 6.3.2: VCO output must stay within 100..432 MHz. */
    if (vco_out_64 < 100000000ULL || vco_out_64 > 432000000ULL) {
        return false;
    }
    const uint32_t vco_out = static_cast<uint32_t>(vco_out_64);
    const uint32_t sysclk = vco_out / pllp;
    /* DS10314 Section 3.1: STM32F411 max SYSCLK is 100 MHz. */
    if (sysclk > 100000000UL || (vco_out % pllp) != 0U) {
        return false;
    }

    const uint32_t hclk = sysclk;
    const uint32_t pclk1 = hclk / 2U; /* APB1 <= 50 MHz */
    const uint32_t pclk2 = hclk;      /* APB2 <= 100 MHz */
    if (pclk1 > 50000000UL || pclk2 > 100000000UL) {
        return false;
    }

    const uint32_t tim_apb1 = pclk1 * 2U; /* RM0383 Section 6.2: 2x when PPRE1 != /1 */
    const uint32_t tim_apb2 = pclk2;      /* 1x when PPRE2 == /1 */
    const uint32_t ads_clkin = tim_apb2 / ads_div;

    /* RM0383 Table 5: Flash wait states at VDD = 2.7..3.6 V. */
    uint8_t ws = 3U;
    if (hclk <= 30000000UL) {
        ws = 0U;
    } else if (hclk <= 64000000UL) {
        ws = 1U;
    } else if (hclk <= 90000000UL) {
        ws = 2U;
    }

    out->vco_in_hz = vco_in;
    out->vco_out_hz = vco_out;
    out->sysclk_hz = sysclk;
    out->hclk_hz = hclk;
    out->pclk1_hz = pclk1;
    out->pclk2_hz = pclk2;
    out->tim_apb1_hz = tim_apb1;
    out->tim_apb2_hz = tim_apb2;
    out->ads1257_clkin_hz = ads_clkin;
    out->flash_wait_states = ws;
    return true;
}

extern "C" bool __attribute__((weak)) stm32f411_hw_init_pll_76m8(void)
{
    stm32f411_rcc_regs_t *const rcc = rcc_regs();
    stm32f411_pwr_regs_t *const pwr =
        reinterpret_cast<stm32f411_pwr_regs_t *>(STM32F411_PWR_BASE);
    stm32f411_flash_regs_t *const flash =
        reinterpret_cast<stm32f411_flash_regs_t *>(STM32F411_FLASH_BASE);

    /* Ensure HSI is active and switch SYSCLK temporarily to HSI before reconfiguring PLL. */
    rcc->cr |= RCC_CR_HSION;
    if (!wait_flag_state(&rcc->cr, RCC_CR_HSIRDY, RCC_CR_HSIRDY)) {
        return false;
    }
    rcc->cfgr = (rcc->cfgr & ~RCC_CFGR_SW_MASK) | RCC_CFGR_SW_HSI;
    if (!wait_flag_state(&rcc->cfgr, RCC_CFGR_SWS_MASK, RCC_CFGR_SWS_HSI)) {
        return false;
    }

    /* Disable PLL before modifying RCC_PLLCFGR (RM0383 Section 6.3.2). */
    rcc->cr &= ~RCC_CR_PLLON;
    if (!wait_flag_state(&rcc->cr, RCC_CR_PLLRDY, 0U)) {
        return false;
    }

    /* Enable PWR clock and select Voltage Regulator Scale 1 (up to 100 MHz). */
    rcc->apb1enr |= RCC_APB1ENR_PWREN;
    (void) rcc->apb1enr;
    pwr->cr |= PWR_CR_VOS_SCALE1;

    /* Enable external active oscillator XTAL1 (8 MHz) in HSE Bypass mode. */
    rcc->cr |= RCC_CR_HSEBYP;
    rcc->cr |= RCC_CR_HSEON;
    if (!wait_flag_state(&rcc->cr, RCC_CR_HSERDY, RCC_CR_HSERDY)) {
        return false;
    }

    /* Configure Flash prefetch, caches and 2 wait states for 76.8 MHz @ 3.3 V. */
    flash->acr = FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN |
        (static_cast<uint32_t>(active_tree.flash_wait_states) & FLASH_ACR_LATENCY_MASK);

    /* Program PLLCFGR: PLLM=5, PLLN=192, PLLP=4 (encoding 01b), PLLSRC=HSE, PLLQ=7. */
    const uint32_t pllp_bits = ((ADCS_PLL_P / 2U) - 1U) & 0x3U;
    rcc->pllcfgr =
        (ADCS_PLL_M & 0x3FU) |
        ((ADCS_PLL_N & 0x1FFU) << 6U) |
        (pllp_bits << 16U) |
        RCC_PLLCFGR_PLLSRC_HSE |
        ((ADCS_PLL_Q & 0xFU) << 24U);

    /* Configure AHB=/1 (76.8 MHz), APB1=/2 (38.4 MHz), APB2=/1 (76.8 MHz). */
    rcc->cfgr =
        (rcc->cfgr & ~(0xFUL << 4U) & ~(0x7UL << 10U) & ~(0x7UL << 13U)) |
        RCC_CFGR_HPRE_DIV1 |
        RCC_CFGR_PPRE1_DIV2 |
        RCC_CFGR_PPRE2_DIV1;

    rcc->cr |= RCC_CR_PLLON;
    if (!wait_flag_state(&rcc->cr, RCC_CR_PLLRDY, RCC_CR_PLLRDY)) {
        return false;
    }

    rcc->cfgr = (rcc->cfgr & ~RCC_CFGR_SW_MASK) | RCC_CFGR_SW_PLL;
    return wait_flag_state(&rcc->cfgr, RCC_CFGR_SWS_MASK, RCC_CFGR_SWS_PLL);
}

extern "C" bool __attribute__((weak)) stm32f411_hw_init_ads1257_clocks(void)
{
    stm32f411_rcc_regs_t *const rcc = rcc_regs();

    /* Configure PE10 (TIM1_CH2N, AF01) and PB8 (TIM10_CH1, AF03) as 7.68 MHz clocks. */
    configure_clock_out_pin(ADCS_MAG_CLK_PORT, ADCS_MAG_CLK_PIN, ADCS_MAG_CLK_AF);
    configure_clock_out_pin(ADCS_SUN_CLK_PORT, ADCS_SUN_CLK_PIN, ADCS_SUN_CLK_AF);

    rcc->apb2enr |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_TIM10EN;
    (void) rcc->apb2enr;

    /* TIM1_CH2N (PE10): 76.8 MHz / (0+1) / (9+1) = 7.680000 MHz, 50% duty. */
    stm32f411_tim1_regs_t *const tim1 =
        reinterpret_cast<stm32f411_tim1_regs_t *>(STM32F411_TIM1_BASE);
    tim1->cr1 = 0U;
    tim1->psc = ADCS_ADS1257_CLK_PSC;
    tim1->arr = ADCS_ADS1257_CLK_ARR;
    tim1->ccr2 = ADCS_ADS1257_CLK_CCR;
    tim1->ccmr1 = TIM_CCMR1_OC2M_PWM1;
    tim1->ccer = TIM_CCER_CC2NE;
    tim1->bdtr = TIM_BDTR_MOE; /* Required on advanced timer TIM1 for output drive. */
    tim1->cr1 = TIM_CR1_ARPE;
    tim1->egr = TIM_EGR_UG;
    tim1->cr1 = TIM_CR1_ARPE | TIM_CR1_CEN;

    /* TIM10_CH1 (PB8): 76.8 MHz / (0+1) / (9+1) = 7.680000 MHz, 50% duty. */
    stm32f411_tim10_regs_t *const tim10 =
        reinterpret_cast<stm32f411_tim10_regs_t *>(STM32F411_TIM10_BASE);
    tim10->cr1 = 0U;
    tim10->psc = ADCS_ADS1257_CLK_PSC;
    tim10->arr = ADCS_ADS1257_CLK_ARR;
    tim10->ccr1 = ADCS_ADS1257_CLK_CCR;
    tim10->ccmr1 = TIM_CCMR1_OC1M_PWM1;
    tim10->ccer = TIM_CCER_CC1E;
    tim10->cr1 = TIM_CR1_ARPE;
    tim10->egr = TIM_EGR_UG;
    tim10->cr1 = TIM_CR1_ARPE | TIM_CR1_CEN;

    return true;
}

extern "C" bool stm32f411_board_clock_init(void)
{
    stm32f411_clock_tree_t tree{};
    if (!stm32f411_clock_compute(
            ADCS_HSE_HZ,
            ADCS_PLL_M,
            ADCS_PLL_N,
            ADCS_PLL_P,
            static_cast<uint32_t>(ADCS_ADS1257_CLK_ARR) + 1U,
            &tree)) {
        clock_ready = false;
        return false;
    }

    active_tree = tree;

    if (!stm32f411_hw_init_pll_76m8()) {
        clock_ready = false;
        return false;
    }

    if (!stm32f411_hw_init_ads1257_clocks()) {
        clock_ready = false;
        return false;
    }

    clock_ready = true;
    return true;
}

extern "C" bool stm32f411_board_clock_is_ready(void)
{
    return clock_ready;
}

extern "C" uint32_t stm32f411_clock_get_sysclk_hz(void)
{
    return active_tree.sysclk_hz;
}

extern "C" uint32_t stm32f411_clock_get_pclk1_hz(void)
{
    return active_tree.pclk1_hz;
}

extern "C" uint32_t stm32f411_clock_get_pclk2_hz(void)
{
    return active_tree.pclk2_hz;
}

extern "C" uint32_t stm32f411_clock_get_ads1257_clkin_hz(void)
{
    return active_tree.ads1257_clkin_hz;
}
