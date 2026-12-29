/*
 * drv8210_mtq.h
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
 * \brief 3-Axis Magnetorquer driver for 3x Texas Instruments DRV8210DSGR
 *        H-bridges on STM32F4 TIM3/TIM4 PWM outputs.
 *
 * Official datasheet references:
 *   - Texas Instruments DRV8210 Datasheet (SLVSFY8B, Rev. B, August 2021):
 *       * MODE = GND (dev_hardware U5/U6/U7): PWM Control Mode (IN1/IN2),
 *         Table 8-2 & Table 8-3 (pp. 13-14).
 *       * fPWM <= 100 kHz (Section 7.3, p. 5); default 20 kHz.
 *       * RDS(on)_HS + RDS(on)_LS = 525 mOhm + 525 mOhm = 1.05 Ohm (DSG, p. 6).
 *       * tWAKE = 100 us max when waking from autosleep (Section 7.5 & 8.4.1).
 *       * tAUTOSLEEP = 0.9..2.6 ms when IN1 = IN2 = 0 (Coast / Hi-Z).
 *       * IOCP = 1.76 A overcurrent protection threshold (Section 7.5, p. 7).
 *   - STMicroelectronics RM0090, Section 18 (General-purpose timers TIM2..TIM5).
 */

#ifndef DRV8210_MTQ_H
#define DRV8210_MTQ_H

#include <stdbool.h>
#include <stdint.h>

/* PWM switching frequency (SLVSFY8B Section 7.3 allows 0..100 kHz). */
#ifndef DRV8210_PWM_FREQ_HZ
#define DRV8210_PWM_FREQ_HZ 20000U
#endif

/*
 * Electrical parameters from dev_hardware (VM = +3V3) and SLVSFY8B Section 7.5
 * (DSG package RDS(on) = 525 mOhm HS + 525 mOhm LS = 1.05 Ohm total).
 */
#ifndef DRV8210_VM_VOLTS
#define DRV8210_VM_VOLTS 3.3f
#endif

#ifndef DRV8210_RDS_ON_TOTAL_OHMS
#define DRV8210_RDS_ON_TOTAL_OHMS 1.05f
#endif

/* Software current cap kept safely below DRV8210 IOCP = 1.76 A (p. 7). */
#ifndef DRV8210_MAX_COIL_CURRENT_AMPS
#define DRV8210_MAX_COIL_CURRENT_AMPS 1.0f
#endif

/*
 * Physical magnetorquer coil constants per axis (override at build time with
 * measured flight coil parameters):
 *   I_max = min(VM / (R_coil + RDS_ON_TOTAL), DRV8210_MAX_COIL_CURRENT_AMPS)
 *   m_max = N_turns * Area_m2 * I_max
 *
 * Defaults yield m_max = 0.2 A*m^2 (matching BDOT_MAX_DIPOLE_AM2 in bdot_task).
 */
#ifndef DRV8210_COIL_X_TURNS
#define DRV8210_COIL_X_TURNS 100.0f
#endif
#ifndef DRV8210_COIL_X_AREA_M2
#define DRV8210_COIL_X_AREA_M2 0.0064f
#endif
#ifndef DRV8210_COIL_X_RESISTANCE_OHMS
#define DRV8210_COIL_X_RESISTANCE_OHMS 9.51f
#endif

#ifndef DRV8210_COIL_Y_TURNS
#define DRV8210_COIL_Y_TURNS 100.0f
#endif
#ifndef DRV8210_COIL_Y_AREA_M2
#define DRV8210_COIL_Y_AREA_M2 0.0064f
#endif
#ifndef DRV8210_COIL_Y_RESISTANCE_OHMS
#define DRV8210_COIL_Y_RESISTANCE_OHMS 9.51f
#endif

#ifndef DRV8210_COIL_Z_TURNS
#define DRV8210_COIL_Z_TURNS 100.0f
#endif
#ifndef DRV8210_COIL_Z_AREA_M2
#define DRV8210_COIL_Z_AREA_M2 0.0064f
#endif
#ifndef DRV8210_COIL_Z_RESISTANCE_OHMS
#define DRV8210_COIL_Z_RESISTANCE_OHMS 9.51f
#endif

/* Optional coil polarity signs (+1.0f or -1.0f) to match body axes. */
#ifndef DRV8210_AXIS_X_SIGN
#define DRV8210_AXIS_X_SIGN 1.0f
#endif
#ifndef DRV8210_AXIS_Y_SIGN
#define DRV8210_AXIS_Y_SIGN 1.0f
#endif
#ifndef DRV8210_AXIS_Z_SIGN
#define DRV8210_AXIS_Z_SIGN 1.0f
#endif

/* Duty cycles below this deadband command Coast/Hi-Z (0, 0). */
#ifndef DRV8210_MIN_ACTIVE_DUTY
#define DRV8210_MIN_ACTIVE_DUTY 0.01f
#endif

/*
 * Default STM32F4 PWM pinout (AF2 on TIM3/TIM4; zero conflict with USART3
 * PD8/PD9, SPI1 PA5/6/7, I2C1 PB6/PB7, or SWD PA13/14).  Override via -D flags
 * to match the final STM32F4 PCB routing.
 *
 *   Port indices: 0=A, 1=B, 2=C, 3=D, 4=E
 *   X axis (U5): TIM3_CH1 (PC6) = IN1, TIM3_CH2 (PC7) = IN2
 *   Y axis (U7): TIM3_CH3 (PC8) = IN1, TIM3_CH4 (PC9) = IN2
 *   Z axis (U6): TIM4_CH1 (PD12) = IN1, TIM4_CH2 (PD13) = IN2
 */
#ifndef DRV8210_X_IN1_GPIO_PORT
#define DRV8210_X_IN1_GPIO_PORT 2U /* GPIOC */
#endif
#ifndef DRV8210_X_IN1_GPIO_PIN
#define DRV8210_X_IN1_GPIO_PIN  6U /* PC6 -> TIM3_CH1 */
#endif
#ifndef DRV8210_X_IN2_GPIO_PORT
#define DRV8210_X_IN2_GPIO_PORT 2U /* GPIOC */
#endif
#ifndef DRV8210_X_IN2_GPIO_PIN
#define DRV8210_X_IN2_GPIO_PIN  7U /* PC7 -> TIM3_CH2 */
#endif

#ifndef DRV8210_Y_IN1_GPIO_PORT
#define DRV8210_Y_IN1_GPIO_PORT 2U /* GPIOC */
#endif
#ifndef DRV8210_Y_IN1_GPIO_PIN
#define DRV8210_Y_IN1_GPIO_PIN  8U /* PC8 -> TIM3_CH3 */
#endif
#ifndef DRV8210_Y_IN2_GPIO_PORT
#define DRV8210_Y_IN2_GPIO_PORT 2U /* GPIOC */
#endif
#ifndef DRV8210_Y_IN2_GPIO_PIN
#define DRV8210_Y_IN2_GPIO_PIN  9U /* PC9 -> TIM3_CH4 */
#endif

#ifndef DRV8210_Z_IN1_GPIO_PORT
#define DRV8210_Z_IN1_GPIO_PORT 3U /* GPIOD */
#endif
#ifndef DRV8210_Z_IN1_GPIO_PIN
#define DRV8210_Z_IN1_GPIO_PIN  12U /* PD12 -> TIM4_CH1 */
#endif
#ifndef DRV8210_Z_IN2_GPIO_PORT
#define DRV8210_Z_IN2_GPIO_PORT 3U /* GPIOD */
#endif
#ifndef DRV8210_Z_IN2_GPIO_PIN
#define DRV8210_Z_IN2_GPIO_PIN  13U /* PD13 -> TIM4_CH2 */
#endif

#ifndef DRV8210_TIM_GPIO_AF
#define DRV8210_TIM_GPIO_AF 2U /* AF2 = TIM3/TIM4 on STM32F4 */
#endif

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Initialises STM32F4 TIM3 and TIM4 PWM channels with all 6 outputs at 0%
 * (IN1 = IN2 = 0 -> DRV8210 Coast / Hi-Z fail-safe).
 */
bool drv8210_mtq_init(void);

/* Returns true if the PWM timers have been initialised. */
bool drv8210_mtq_is_ready(void);

/* Immediately places all 3 H-bridges in Coast / Hi-Z (IN1 = IN2 = 0). */
void drv8210_mtq_coast_all(void);

/* Commands 3-axis magnetic dipole in A*m^2 (also overrides bdot weak hook). */
void drv8210_mtq_set_dipole_am2(float mx, float my, float mz);

/*
 * Pure helper: computes achievable maximum dipole for a coil taking DRV8210
 * DSG RDS(on) (1.05 Ohm) and software current cap into account.
 */
float drv8210_compute_max_dipole_am2(
    float turns,
    float area_m2,
    float coil_resistance_ohms,
    float vm_volts);

/*
 * Pure helper: converts a signed dipole command into STM32 TIM PWM Mode 1
 * CCR values (0 = constant LOW, arr + 1 = constant HIGH) using:
 *   - Coast (0, 0) when |duty| < DRV8210_MIN_ACTIVE_DUTY or input is NaN/Inf
 *   - Drive/Brake (slow decay) during active actuation so IN1 and IN2 are
 *     never simultaneously LOW (preventing unintended DRV8210 autosleep).
 */
void drv8210_compute_axis_ccr(
    float dipole_am2,
    float max_dipole_am2,
    float axis_sign,
    uint16_t arr,
    uint16_t *ccr_in1_out,
    uint16_t *ccr_in2_out);

/* Weak hardware hooks (overridable in host unit tests). */
bool drv8210_hw_init(uint16_t *arr_out);
void drv8210_hw_write_axis_ccr(uint8_t axis, uint16_t ccr_in1, uint16_t ccr_in2);
void drv8210_hw_delay_wake_us(void);

#ifdef __cplusplus
}
#endif

#endif /* DRV8210_MTQ_H */
