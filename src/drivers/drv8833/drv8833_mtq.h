/*
 * drv8833_mtq.h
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
 * \brief 3-Axis Texas Instruments DRV8833RTYR magnetorquer PWM driver with
 *        nSLEEP / nFAULT supervision and TMCS1101A3B current FDIR.
 *
 * Official datasheet references:
 *   - Texas Instruments DRV8833 Datasheet (SLVSAR1E, Rev. E, July 2015):
 *       * Section 6.5 (p. 6): RTY RDS(on) = 200 mOhm (HS) + 160 mOhm (LS) = 360 mOhm @ VM=5 V, 25 C
 *       * Section 6.5 (p. 7): tWAKE = 1 ms max after nSLEEP rises HIGH
 *       * Table 1 & Table 2 (p. 9):
 *           0/0 = Coast (Hi-Z), 1/0 = Forward, 0/1 = Reverse, 1/1 = Brake (slow decay)
 *           Forward slow decay: xIN1 = 1, xIN2 = PWM (inverted duty)
 *           Reverse slow decay: xIN1 = PWM (inverted duty), xIN2 = 1
 *       * Section 7.3.4: nSLEEP LOW puts bridges in Hi-Z (< 2.5 uA) and resets logic
 *       * Section 7.3.5: nFAULT active-low open-drain (OCP / TSD / UVLO)
 *   - Texas Instruments TMCS1101 Datasheet (SBOS915): 200 mV/A via STM32F411 ADC1.
 *
 * ADCS Rev. 2 pinout (src/board/adcs_v2_pinout.h):
 *   - X (U30 Bridge A): PA0/PA1   (TIM2_CH1/2, AF01), nSLEEP PB12, nFAULT PD8
 *   - Y (U31 Bridge A): PD14/PD15 (TIM4_CH3/4, AF02), nSLEEP PD10, nFAULT PD9
 *   - Z (U31 Bridge B): PD12/PD13 (TIM4_CH1/2, AF02), nSLEEP PD10, nFAULT PD9
 */

#ifndef DRV8833_MTQ_H
#define DRV8833_MTQ_H

#include <stdbool.h>
#include <stdint.h>

/* Electrical & PWM parameters (override via -D once final coils are measured). */
#ifndef DRV8833_VM_VOLTS
#define DRV8833_VM_VOLTS               5.0f
#endif

/* SLVSAR1E Section 6.5: HS (200 mOhm) + LS (160 mOhm) typical at VM=5 V, 25 C. */
#ifndef DRV8833_RDS_ON_TOTAL_OHMS
#define DRV8833_RDS_ON_TOTAL_OHMS      0.36f
#endif

#ifndef DRV8833_PWM_FREQ_HZ
#define DRV8833_PWM_FREQ_HZ            20000UL
#endif

#ifndef DRV8833_MAX_COIL_CURRENT_AMPS
#define DRV8833_MAX_COIL_CURRENT_AMPS  0.50f /* Provisional coil current limit */
#endif

#ifndef DRV8833_MIN_ACTIVE_DUTY
#define DRV8833_MIN_ACTIVE_DUTY        0.02f
#endif

/* Provisional magnetorquer coil geometry (override via -D for flight coils). */
#ifndef DRV8833_COIL_X_TURNS
#define DRV8833_COIL_X_TURNS           200.0f
#endif
#ifndef DRV8833_COIL_X_AREA_M2
#define DRV8833_COIL_X_AREA_M2         0.0064f
#endif
#ifndef DRV8833_COIL_X_RESISTANCE_OHMS
#define DRV8833_COIL_X_RESISTANCE_OHMS 30.0f
#endif

#ifndef DRV8833_COIL_Y_TURNS
#define DRV8833_COIL_Y_TURNS           200.0f
#endif
#ifndef DRV8833_COIL_Y_AREA_M2
#define DRV8833_COIL_Y_AREA_M2         0.0064f
#endif
#ifndef DRV8833_COIL_Y_RESISTANCE_OHMS
#define DRV8833_COIL_Y_RESISTANCE_OHMS 30.0f
#endif

#ifndef DRV8833_COIL_Z_TURNS
#define DRV8833_COIL_Z_TURNS           200.0f
#endif
#ifndef DRV8833_COIL_Z_AREA_M2
#define DRV8833_COIL_Z_AREA_M2         0.0064f
#endif
#ifndef DRV8833_COIL_Z_RESISTANCE_OHMS
#define DRV8833_COIL_Z_RESISTANCE_OHMS 30.0f
#endif

#ifndef DRV8833_AXIS_X_SIGN
#define DRV8833_AXIS_X_SIGN            1.0f
#endif
#ifndef DRV8833_AXIS_Y_SIGN
#define DRV8833_AXIS_Y_SIGN            1.0f
#endif
#ifndef DRV8833_AXIS_Z_SIGN
#define DRV8833_AXIS_Z_SIGN            1.0f
#endif

/* Closed-loop TMCS1101 current FDIR thresholds. */
#ifndef DRV8833_SW_OVERCURRENT_AMPS
#define DRV8833_SW_OVERCURRENT_AMPS    1.20f /* Below 1.5 A RTY RMS rating */
#endif

#ifndef DRV8833_OPEN_COIL_MIN_DUTY
#define DRV8833_OPEN_COIL_MIN_DUTY     0.30f
#endif

#ifndef DRV8833_OPEN_COIL_MIN_AMPS
#define DRV8833_OPEN_COIL_MIN_AMPS     0.02f
#endif

#ifndef DRV8833_OPEN_COIL_COUNT_LIMIT
#define DRV8833_OPEN_COIL_COUNT_LIMIT  5U
#endif

/* Fault bitmask reported by drv8833_mtq_get_fault_mask(). */
#define DRV8833_FAULT_NONE             0x00U
#define DRV8833_FAULT_U30_HW_NFAULT    (1U << 0U) /* U30 (X)   nFAULT LOW */
#define DRV8833_FAULT_U31_HW_NFAULT    (1U << 1U) /* U31 (Y/Z) nFAULT LOW */
#define DRV8833_FAULT_OVERCURRENT_X    (1U << 2U)
#define DRV8833_FAULT_OVERCURRENT_Y    (1U << 3U)
#define DRV8833_FAULT_OVERCURRENT_Z    (1U << 4U)
#define DRV8833_FAULT_OPEN_COIL_X      (1U << 5U)
#define DRV8833_FAULT_OPEN_COIL_Y      (1U << 6U)
#define DRV8833_FAULT_OPEN_COIL_Z      (1U << 7U)

#ifdef __cplusplus
extern "C" {
#endif

/* Initialises TIM2/TIM4 (20 kHz, 0% duty), nSLEEP LOW (safe sleep), and nFAULT inputs. */
bool drv8833_mtq_init(void);
bool drv8833_mtq_is_ready(void);

/* Places all 3 axes in Coast (0% PWM) and asserts nSLEEP LOW on both DRV8833 ICs. */
void drv8833_mtq_coast_all(void);

/* Commands 3-axis magnetic dipoles in A*m^2; checks nFAULT before actuating. */
void drv8833_mtq_set_dipole_am2(float mx, float my, float mz);

/*
 * Samples nFAULT pins and all 3 TMCS1101 coil currents via ADC1, updates cache,
 * detects overcurrent / open-coil faults, and shuts down bridges on overcurrent/nFAULT.
 * Returns true if no critical fault (nFAULT or overcurrent) is active.
 */
bool drv8833_mtq_monitor_fdir(void);

/* Thread-safe telemetry accessors for housekeeping_task. */
void drv8833_mtq_get_last_currents_amps(float currents_out[3]);
uint8_t drv8833_mtq_get_fault_mask(void);
bool drv8833_mtq_has_fault(void);
void drv8833_mtq_clear_faults(void);

/* Pure math helpers exposed for host unit tests. */
float drv8833_compute_max_dipole_am2(
    float turns,
    float area_m2,
    float coil_resistance_ohms,
    float vm_volts);

void drv8833_compute_axis_ccr(
    float dipole_am2,
    float max_dipole_am2,
    float axis_sign,
    uint16_t arr,
    uint16_t *ccr_in1_out,
    uint16_t *ccr_in2_out,
    float *duty_out);

/* Weak hardware hooks (overridable in host unit tests). */
bool drv8833_hw_init(uint16_t *arr_out);
void drv8833_hw_write_axis_ccr(uint8_t axis, uint16_t ccr_in1, uint16_t ccr_in2);
void drv8833_hw_set_sleep(bool u30_awake, bool u31_awake);
void drv8833_hw_read_nfault(bool *u30_fault_low, bool *u31_fault_low);
void drv8833_hw_delay_wake_ms(void);

#ifdef __cplusplus
}
#endif

#endif /* DRV8833_MTQ_H */
