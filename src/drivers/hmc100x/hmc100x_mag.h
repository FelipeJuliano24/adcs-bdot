/*
 * hmc100x_mag.h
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
 * \brief 3-Axis Honeywell HMC1002 (X/Y) + HMC1001 (Z) AMR Magnetometer driver
 *        with LM324 differential front-end, TI ADS1257 (SPI5) readout, and
 *        8 V Set/Reset chopping (U32: UCC27524A -> T3/T4).
 *
 * Official datasheet & schematic references:
 *   - Honeywell HMC1001/HMC1002 Datasheet & AN-201:
 *       * Linear field range: +/-6 gauss (+/-0.6 mT = +/-600 uT)
 *       * Bridge sensitivity: 3.2 mV/V/gauss typical at Vbridge = 5.0 V
 *       * Set/Reset chopping: V_sig = (V_SET - V_RESET) / 2 cancels bridge
 *         offset, op-amp offset, and thermal drift.
 *   - ADCS Board Schematic:
 *       * U26 (LM324) differential gain G = 360 kOhm / 4.99 kOhm = 72.1443
 *       * U26 RC settling time tau = 360 kOhm * 1 nF = 360 us (wait >= 2 ms)
 *       * U28 (ADS1257): AIN0=X, AIN1=Y, AIN2=Z measured against AIN3=vref (2.5 V)
 *       * Set/Reset control: PD11 (SRI_IN -> HMC1002), PC6 (SRI_IN2 -> HMC1001)
 */

#ifndef HMC100X_MAG_H
#define HMC100X_MAG_H

#include <stdbool.h>
#include <stdint.h>

/* Schematic analog front-end parameters (override via -D after bench calibration). */
#ifndef HMC100X_VBRIDGE_VOLTS
#define HMC100X_VBRIDGE_VOLTS          5.0f
#endif

#ifndef HMC100X_SENSITIVITY_V_V_GAUSS
#define HMC100X_SENSITIVITY_V_V_GAUSS  0.0032f /* 3.2 mV/V/gauss */
#endif

#ifndef HMC100X_AMP_GAIN
#define HMC100X_AMP_GAIN               (360000.0f / 4990.0f) /* 72.144289 */
#endif

/* Per-axis calibration multipliers (sign + scale) for body-frame alignment. */
#ifndef HMC100X_AXIS_X_SCALE
#define HMC100X_AXIS_X_SCALE           1.0f
#endif
#ifndef HMC100X_AXIS_Y_SCALE
#define HMC100X_AXIS_Y_SCALE           1.0f
#endif
#ifndef HMC100X_AXIS_Z_SCALE
#define HMC100X_AXIS_Z_SCALE           1.0f
#endif

/* Official HMC1001/1002 linear measurement range (+/-6 gauss = +/-0.6 mT). */
#ifndef HMC100X_MAX_FIELD_TESLA
#define HMC100X_MAX_FIELD_TESLA        6.0e-4f
#endif

/* Settling delay after Set or Reset pulse (>= 5.5 * tau_LM324 = 2 ms). */
#ifndef HMC100X_SR_SETTLE_MS
#define HMC100X_SR_SETTLE_MS           2U
#endif

/* FDIR recovery backoff in 10 Hz control-loop cycles (10 = 1.0 s). */
#ifndef HMC100X_REINIT_BACKOFF_CALLS
#define HMC100X_REINIT_BACKOFF_CALLS   10U
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Initialises Set/Reset GPIOs (PD11/PC6) and U28 ADS1257 on SPI5. */
int hmc100x_mag_init(void);

/*
 * Performs one complete Set/Reset chopped 3-axis measurement:
 *   1. Pulse SET (PD11=1, PC6=1), settle 2 ms, read AIN0/1/2 - AIN3
 *   2. Pulse RESET (PD11=0, PC6=0), settle 2 ms, read AIN0/1/2 - AIN3
 *   3. Compute V_sig = (V_SET - V_RESET) / 2 and convert to tesla
 * Validates saturation & range (+/-0.6 mT) and updates the thread-safe cache.
 */
bool hmc100x_mag_read_tesla(float *bx, float *by, float *bz);

/* Returns the latest valid magnetic field vector from cache without bus I/O. */
bool hmc100x_mag_get_last_tesla(float *bx, float *by, float *bz);

/* Returns true if the last initialisation/reading passed FDIR checks. */
bool hmc100x_mag_is_healthy(void);

/* Pure Set/Reset chopping conversion helper exposed for host unit tests. */
bool hmc100x_convert_chopped_volts_to_tesla(
    const float v_set[3],
    const float v_reset[3],
    float b_tesla_out[3]);

/* Weak hardware hooks (overridable in host unit tests). */
void hmc100x_hw_sr_pins_init(void);
void hmc100x_hw_sr_set_polarity(bool set_high);
void hmc100x_hw_delay_ms(uint32_t ms);

#ifdef __cplusplus
}
#endif

#endif /* HMC100X_MAG_H */
