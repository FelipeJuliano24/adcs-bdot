/*
 * adcs_v2_pinout.h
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
 * \brief Centralised STM32F411VCT6 ADCS Rev. 2 board pinout, clock tree,
 *        peripheral base addresses and tunable hardware parameters.
 *
 * Official references:
 *   - STMicroelectronics DS10314 (STM32F411xC/xE, Tables 8 & 9, LQFP100)
 *   - STMicroelectronics RM0383  (STM32F411 Reference Manual)
 *   - ADCS Board Schematic (adcs_board_esquematico_corrigido.pdf + approved Rev. 2 fixes)
 *
 * All board-specific pins and calibration constants can be overridden via -D
 * compiler flags without modifying driver source files.
 */

#ifndef ADCS_V2_PINOUT_H
#define ADCS_V2_PINOUT_H

#include <stdint.h>

/* ========================================================================= */
/* 1. STM32F411VCT6 GPIO Port Indices and Peripheral Base Addresses (RM0383) */
/* ========================================================================= */

#define ADCS_GPIO_PORT_A 0U
#define ADCS_GPIO_PORT_B 1U
#define ADCS_GPIO_PORT_C 2U
#define ADCS_GPIO_PORT_D 3U
#define ADCS_GPIO_PORT_E 4U
#define ADCS_GPIO_PORT_H 7U

#define STM32F411_PERIPH_BASE     0x40000000UL
#define STM32F411_APB1_BASE       0x40000000UL
#define STM32F411_APB2_BASE       0x40010000UL
#define STM32F411_AHB1_BASE       0x40020000UL

#define STM32F411_TIM2_BASE       (STM32F411_APB1_BASE + 0x0000UL)
#define STM32F411_TIM4_BASE       (STM32F411_APB1_BASE + 0x0800UL)
#define STM32F411_IWDG_BASE       (STM32F411_APB1_BASE + 0x3000UL)
#define STM32F411_SPI3_BASE       (STM32F411_APB1_BASE + 0x3C00UL)
#define STM32F411_USART2_BASE     (STM32F411_APB1_BASE + 0x4400UL)
#define STM32F411_I2C1_BASE       (STM32F411_APB1_BASE + 0x5400UL)
#define STM32F411_I2C3_BASE       (STM32F411_APB1_BASE + 0x5C00UL)
#define STM32F411_PWR_BASE        (STM32F411_APB1_BASE + 0x7000UL)

#define STM32F411_TIM1_BASE       (STM32F411_APB2_BASE + 0x0000UL)
#define STM32F411_ADC1_BASE       (STM32F411_APB2_BASE + 0x2000UL)
#define STM32F411_ADC_COMMON_BASE (STM32F411_APB2_BASE + 0x2300UL)
#define STM32F411_SPI1_BASE       (STM32F411_APB2_BASE + 0x3000UL)
#define STM32F411_SPI4_BASE       (STM32F411_APB2_BASE + 0x3400UL)
#define STM32F411_SYSCFG_BASE     (STM32F411_APB2_BASE + 0x3800UL)
#define STM32F411_EXTI_BASE       (STM32F411_APB2_BASE + 0x3C00UL)
#define STM32F411_TIM10_BASE      (STM32F411_APB2_BASE + 0x4400UL)
#define STM32F411_SPI5_BASE       (STM32F411_APB2_BASE + 0x5000UL)

#define STM32F411_GPIOA_BASE      (STM32F411_AHB1_BASE + 0x0000UL)
#define STM32F411_GPIO_STRIDE     0x0400UL
#define STM32F411_RCC_BASE        (STM32F411_AHB1_BASE + 0x3800UL)
#define STM32F411_FLASH_BASE      (STM32F411_AHB1_BASE + 0x3C00UL)

/* RM0383 Table 38 NVIC IRQ numbers. */
#define STM32F411_IRQ_EXTI3       9U

/* ========================================================================= */
/* 2. Clock Tree (XTAL1 = 8.000 MHz HSE Bypass -> 76.8 MHz SYSCLK)           */
/* ========================================================================= */

/*
 * External 8.000 MHz active oscillator (XTAL1, ECS-2520MVLC-080-CN-TR) feeding
 * PH0 (OSC_IN) in HSE Bypass mode.
 *
 * PLL configuration (RM0383 Section 6.3.2):
 *   f_VCO_in  = 8.0 MHz / 5   = 1.6 MHz   (valid: 1..2 MHz)
 *   f_VCO_out = 1.6 MHz * 192 = 307.2 MHz (valid: 100..432 MHz)
 *   SYSCLK    = 307.2 MHz / 4 = 76.8 MHz  (valid: <= 100 MHz, 2 Flash WS @ 3.3 V)
 *   AHB       = 76.8 MHz (/1)
 *   APB1      = 38.4 MHz (/2, <= 50 MHz max; APB1 timers = 76.8 MHz)
 *   APB2      = 76.8 MHz (/1, <= 100 MHz max; APB2 timers = 76.8 MHz)
 *
 * Exact ADS1257 CLKIN generation:
 *   76.8 MHz / 10 (PSC=0, ARR=9, CCR=5) = 7.680000 MHz (50% duty cycle)
 */
#ifndef ADCS_HSE_HZ
#define ADCS_HSE_HZ               8000000UL
#endif

#ifndef ADCS_PLL_M
#define ADCS_PLL_M                5U
#endif

#ifndef ADCS_PLL_N
#define ADCS_PLL_N                192U
#endif

#ifndef ADCS_PLL_P
#define ADCS_PLL_P                4U
#endif

#ifndef ADCS_PLL_Q
#define ADCS_PLL_Q                7U
#endif

#define ADCS_SYSCLK_HZ            76800000UL
#define ADCS_HCLK_HZ              76800000UL
#define ADCS_PCLK1_HZ             38400000UL
#define ADCS_PCLK2_HZ             76800000UL
#define ADCS_TIM_APB1_HZ          76800000UL
#define ADCS_TIM_APB2_HZ          76800000UL

#define ADCS_ADS1257_CLKIN_HZ     7680000UL
#define ADCS_ADS1257_CLK_PSC      0U
#define ADCS_ADS1257_CLK_ARR      9U
#define ADCS_ADS1257_CLK_CCR      5U

/* ========================================================================= */
/* 3. CAN Controller (U1: MCP2515 on SPI4 + U22: SN65HVD230DR)               */
/* ========================================================================= */

#define ADCS_CAN_SPI_SCK_PORT     ADCS_GPIO_PORT_E /* PE2, SPI4_SCK  AF05 */
#define ADCS_CAN_SPI_SCK_PIN      2U
#define ADCS_CAN_SPI_MISO_PORT    ADCS_GPIO_PORT_E /* PE5, SPI4_MISO AF05 */
#define ADCS_CAN_SPI_MISO_PIN     5U
#define ADCS_CAN_SPI_MOSI_PORT    ADCS_GPIO_PORT_E /* PE6, SPI4_MOSI AF05 */
#define ADCS_CAN_SPI_MOSI_PIN     6U
#define ADCS_CAN_SPI_AF           5U

#define ADCS_CAN_CS_PORT          ADCS_GPIO_PORT_E /* PE4, GPIO output CS */
#define ADCS_CAN_CS_PIN           4U
#define ADCS_CAN_INT_PORT         ADCS_GPIO_PORT_E /* PE3, EXTI3 falling-edge INT */
#define ADCS_CAN_INT_PIN          3U
#define ADCS_CAN_INT_IRQ          STM32F411_IRQ_EXTI3
#define ADCS_CAN_RESET_PORT       ADCS_GPIO_PORT_C /* PC13, active-low RESET */
#define ADCS_CAN_RESET_PIN        13U

/* MCP2515 external crystal (Y1 = ABLS-8.000MHZ-B2-T, 8 MHz) and CAN bitrate. */
#ifndef MCP2515_FOSC_HZ
#define MCP2515_FOSC_HZ           8000000UL
#endif

#ifndef MCP2515_CAN_BITRATE_BPS
#define MCP2515_CAN_BITRATE_BPS   500000UL
#endif

/* ========================================================================= */
/* 4. Gyroscope (U19: A3G4250D on I2C3)                                      */
/* ========================================================================= */

#define ADCS_GYRO_I2C_SCL_PORT    ADCS_GPIO_PORT_A /* PA8, I2C3_SCL AF04 */
#define ADCS_GYRO_I2C_SCL_PIN     8U
#define ADCS_GYRO_I2C_SDA_PORT    ADCS_GPIO_PORT_C /* PC9, I2C3_SDA AF04 */
#define ADCS_GYRO_I2C_SDA_PIN     9U
#define ADCS_GYRO_I2C_AF          4U

#ifndef ADCS_GYRO_I2C_SPEED_HZ
#define ADCS_GYRO_I2C_SPEED_HZ    400000UL /* A3G4250D supports up to 400 kHz */
#endif

#define ADCS_GYRO_CS_PORT         ADCS_GPIO_PORT_A /* PA10: HIGH selects I2C mode */
#define ADCS_GYRO_CS_PIN          10U
#define ADCS_GYRO_SA0_PORT        ADCS_GPIO_PORT_A /* PA9:  LOW selects 7-bit addr 0x68 */
#define ADCS_GYRO_SA0_PIN         9U
#define ADCS_GYRO_DRDY_PORT       ADCS_GPIO_PORT_A /* PA11: DRDY/INT2 input */
#define ADCS_GYRO_DRDY_PIN        11U
#define ADCS_GYRO_INT_PORT        ADCS_GPIO_PORT_A /* PA12: INT1 input */
#define ADCS_GYRO_INT_PIN         12U

#ifndef A3G4250D_I2C_ADDR_7BIT
#define A3G4250D_I2C_ADDR_7BIT    0x68U /* SA0 = 0 -> 1101000b */
#endif

/* ========================================================================= */
/* 5. Magnetometer (HMC1002 + HMC1001 + LM324 + U28: ADS1257 on SPI5)        */
/* ========================================================================= */

#define ADCS_MAG_SPI_SCK_PORT     ADCS_GPIO_PORT_E /* PE12, SPI5_SCK  AF06 */
#define ADCS_MAG_SPI_SCK_PIN      12U
#define ADCS_MAG_SPI_MISO_PORT    ADCS_GPIO_PORT_E /* PE13, SPI5_MISO AF06 */
#define ADCS_MAG_SPI_MISO_PIN     13U
#define ADCS_MAG_SPI_MOSI_PORT    ADCS_GPIO_PORT_E /* PE14, SPI5_MOSI AF06 */
#define ADCS_MAG_SPI_MOSI_PIN     14U
#define ADCS_MAG_SPI_AF           6U

#define ADCS_MAG_CS_PORT          ADCS_GPIO_PORT_E /* PE11, GPIO output CS */
#define ADCS_MAG_CS_PIN           11U
#define ADCS_MAG_DRDY_PORT        ADCS_GPIO_PORT_E /* PE9,  active-low DRDY input */
#define ADCS_MAG_DRDY_PIN         9U
#define ADCS_MAG_CLK_PORT         ADCS_GPIO_PORT_E /* PE10, TIM1_CH2N AF01 (7.68 MHz) */
#define ADCS_MAG_CLK_PIN          10U
#define ADCS_MAG_CLK_AF           1U

/* Set/Reset 8 V driver inputs (U32: UCC27524A -> T3/T4 MOSFET bridges). */
#define ADCS_MAG_SR_XY_PORT       ADCS_GPIO_PORT_D /* PD11: SRI_IN  -> HMC1002 (X/Y) */
#define ADCS_MAG_SR_XY_PIN        11U
#define ADCS_MAG_SR_Z_PORT        ADCS_GPIO_PORT_C /* PC6:  SRI_IN2 -> HMC1001 (Z) */
#define ADCS_MAG_SR_Z_PIN         6U

/* ========================================================================= */
/* 6. Magnetorquers (U30/U31: 2x DRV8833RTYR + U2/U3/U4: 3x TMCS1101A3B)     */
/* ========================================================================= */

/*
 * X-axis (U30 Bridge A): moved from non-PWM PB13/PB14 to PA0/PA1 (TIM2_CH1/2,
 * AF01) rather than PB4/PB5 to avoid the JTAG NJTRST default reset state on PB4.
 */
#ifndef ADCS_MTQ_X_IN1_PORT
#define ADCS_MTQ_X_IN1_PORT       ADCS_GPIO_PORT_A /* PA0, TIM2_CH1 AF01 */
#endif
#ifndef ADCS_MTQ_X_IN1_PIN
#define ADCS_MTQ_X_IN1_PIN        0U
#endif
#ifndef ADCS_MTQ_X_IN2_PORT
#define ADCS_MTQ_X_IN2_PORT       ADCS_GPIO_PORT_A /* PA1, TIM2_CH2 AF01 */
#endif
#ifndef ADCS_MTQ_X_IN2_PIN
#define ADCS_MTQ_X_IN2_PIN        1U
#endif
#define ADCS_MTQ_X_TIM_AF         1U /* AF01 = TIM2 */

/* Y-axis (U31 Bridge A): PD14/PD15 (TIM4_CH3/4, AF02). */
#define ADCS_MTQ_Y_IN1_PORT       ADCS_GPIO_PORT_D /* PD14, TIM4_CH3 AF02 (AIN1u8) */
#define ADCS_MTQ_Y_IN1_PIN        14U
#define ADCS_MTQ_Y_IN2_PORT       ADCS_GPIO_PORT_D /* PD15, TIM4_CH4 AF02 (AIN2u8) */
#define ADCS_MTQ_Y_IN2_PIN        15U

/* Z-axis (U31 Bridge B): PD12/PD13 (TIM4_CH1/2, AF02). */
#define ADCS_MTQ_Z_IN1_PORT       ADCS_GPIO_PORT_D /* PD12, TIM4_CH1 AF02 (BIN1u8) */
#define ADCS_MTQ_Z_IN1_PIN        12U
#define ADCS_MTQ_Z_IN2_PORT       ADCS_GPIO_PORT_D /* PD13, TIM4_CH2 AF02 (BIN2u8) */
#define ADCS_MTQ_Z_IN2_PIN        13U
#define ADCS_MTQ_YZ_TIM_AF        2U /* AF02 = TIM4 */

/* DRV8833 control/fault GPIOs (nSLEEP active HIGH, nFAULT active LOW open-drain). */
#define ADCS_MTQ_U30_NSLEEP_PORT  ADCS_GPIO_PORT_B /* PB12: U30 (X)   nSLEEP */
#define ADCS_MTQ_U30_NSLEEP_PIN   12U
#define ADCS_MTQ_U31_NSLEEP_PORT  ADCS_GPIO_PORT_D /* PD10: U31 (Y/Z) nSLEEP */
#define ADCS_MTQ_U31_NSLEEP_PIN   10U
#define ADCS_MTQ_U30_NFAULT_PORT  ADCS_GPIO_PORT_D /* PD8:  U30 (X)   nFAULT */
#define ADCS_MTQ_U30_NFAULT_PIN   8U
#define ADCS_MTQ_U31_NFAULT_PORT  ADCS_GPIO_PORT_D /* PD9:  U31 (Y/Z) nFAULT */
#define ADCS_MTQ_U31_NFAULT_PIN   9U

/* ========================================================================= */
/* 7. ADC1 Current Sensing (4x TMCS1101A3B: 200 mV/A, Vzero = 0.5 * VDDA)    */
/* ========================================================================= */

#define ADCS_ADC_COIL_X_PORT      ADCS_GPIO_PORT_C /* PC5: ADC1_IN15 (currentcoilx, U2) */
#define ADCS_ADC_COIL_X_PIN       5U
#define ADCS_ADC_COIL_X_CH        15U

#define ADCS_ADC_BUS_5V_PORT      ADCS_GPIO_PORT_B /* PB1: ADC1_IN9  (currentin,    U20) */
#define ADCS_ADC_BUS_5V_PIN       1U
#define ADCS_ADC_BUS_5V_CH        9U

#define ADCS_ADC_COIL_Z_PORT      ADCS_GPIO_PORT_C /* PC4: ADC1_IN14 (currentcoilz, U4) */
#define ADCS_ADC_COIL_Z_PIN       4U
#define ADCS_ADC_COIL_Z_CH        14U

#define ADCS_ADC_COIL_Y_PORT      ADCS_GPIO_PORT_B /* PB0: ADC1_IN8  (currentcoily, U3) */
#define ADCS_ADC_COIL_Y_PIN       0U
#define ADCS_ADC_COIL_Y_CH        8U

#ifndef ADCS_ADC_VDDA_VOLTS
#define ADCS_ADC_VDDA_VOLTS       3.3f
#endif

/* ========================================================================= */
/* 8. Coarse Sun Sensor (U23: ADS1257 on SPI3 + U24: REF5025)                */
/* ========================================================================= */

#define ADCS_SUN_SPI_SCK_PORT     ADCS_GPIO_PORT_C /* PC10, SPI3_SCK  AF06 */
#define ADCS_SUN_SPI_SCK_PIN      10U
#define ADCS_SUN_SPI_MISO_PORT    ADCS_GPIO_PORT_C /* PC11, SPI3_MISO AF06 */
#define ADCS_SUN_SPI_MISO_PIN     11U
#define ADCS_SUN_SPI_MOSI_PORT    ADCS_GPIO_PORT_C /* PC12, SPI3_MOSI AF06 */
#define ADCS_SUN_SPI_MOSI_PIN     12U
#define ADCS_SUN_SPI_AF           6U

#define ADCS_SUN_CS_PORT          ADCS_GPIO_PORT_A /* PA15, GPIO output CS */
#define ADCS_SUN_CS_PIN           15U
#define ADCS_SUN_DRDY_PORT        ADCS_GPIO_PORT_D /* PD1,  active-low SS_INT DRDY input */
#define ADCS_SUN_DRDY_PIN         1U
#define ADCS_SUN_CLK_PORT         ADCS_GPIO_PORT_B /* PB8,  TIM10_CH1 AF03 (7.68 MHz) */
#define ADCS_SUN_CLK_PIN          8U
#define ADCS_SUN_CLK_AF           3U

/* ========================================================================= */
/* 9. Reaction Wheels Expansion Interface (I2C1 + RW_EN + RW_FAULT)          */
/* ========================================================================= */

#define ADCS_RW_I2C_SCL_PORT      ADCS_GPIO_PORT_B /* PB6, I2C1_SCL AF04 */
#define ADCS_RW_I2C_SCL_PIN       6U
#define ADCS_RW_I2C_SDA_PORT      ADCS_GPIO_PORT_B /* PB7, I2C1_SDA AF04 */
#define ADCS_RW_I2C_SDA_PIN       7U
#define ADCS_RW_I2C_AF            4U

#ifndef ADCS_RW_I2C_SPEED_HZ
#define ADCS_RW_I2C_SPEED_HZ      400000UL
#endif

#ifndef ADCS_RW_I2C_ADDR_7BIT
#define ADCS_RW_I2C_ADDR_7BIT     0x42U
#endif

#define ADCS_RW_EN_PORT           ADCS_GPIO_PORT_D /* PD2: active-high RW power/enable */
#define ADCS_RW_EN_PIN            2U
#define ADCS_RW_FAULT_PORT        ADCS_GPIO_PORT_D /* PD3: active-low open-drain fault */
#define ADCS_RW_FAULT_PIN         3U

/* ========================================================================= */
/* 10. EHS Interface (J6), Reserved microSD (SPI1) and Optional Debug UART2  */
/* ========================================================================= */

#define ADCS_EHS_ENABLE_PORT      ADCS_GPIO_PORT_C /* PC7: enable_ehs (LOW at boot) */
#define ADCS_EHS_ENABLE_PIN       7U
#define ADCS_EHS_BOOT_PORT        ADCS_GPIO_PORT_C /* PC8: boot_ehs   (LOW at boot) */
#define ADCS_EHS_BOOT_PIN         8U

/* microSD (J1) on SPI1: reserved in hardware, firmware driver intentionally skipped. */
#define ADCS_SD_SPI_CS_PORT       ADCS_GPIO_PORT_A /* PA4 */
#define ADCS_SD_SPI_CS_PIN        4U
#define ADCS_SD_SPI_SCK_PORT      ADCS_GPIO_PORT_A /* PA5, SPI1_SCK  AF05 */
#define ADCS_SD_SPI_SCK_PIN       5U
#define ADCS_SD_SPI_MISO_PORT     ADCS_GPIO_PORT_A /* PA6, SPI1_MISO AF05 */
#define ADCS_SD_SPI_MISO_PIN      6U
#define ADCS_SD_SPI_MOSI_PORT     ADCS_GPIO_PORT_A /* PA7, SPI1_MOSI AF05 */
#define ADCS_SD_SPI_MOSI_PIN      7U
#define ADCS_SD_SPI_AF            5U

/* Optional bench debug console on USART2 (only when ADCS_ENABLE_DEBUG_CONSOLE is defined). */
#define ADCS_DEBUG_UART_TX_PORT   ADCS_GPIO_PORT_D /* PD5, USART2_TX AF07 */
#define ADCS_DEBUG_UART_TX_PIN    5U
#define ADCS_DEBUG_UART_RX_PORT   ADCS_GPIO_PORT_D /* PD6, USART2_RX AF07 */
#define ADCS_DEBUG_UART_RX_PIN    6U
#define ADCS_DEBUG_UART_AF        7U

#endif /* ADCS_V2_PINOUT_H */
