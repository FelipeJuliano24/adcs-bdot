/*
 * rw_i2c.h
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
 * \brief Reaction Wheels I2C1 master driver with RW_EN (PD2), RW_FAULT (PD3),
 *        CRC-8 frame validation and graceful offline degradation.
 */

#ifndef RW_I2C_H
#define RW_I2C_H

#include <stdbool.h>
#include <stdint.h>

#include "rw_i2c_protocol.h"

/* Provisional mechanical/electrical RW limits (override via -D once RW hardware exists). */
#ifndef RW_MAX_TORQUE_MNM
#define RW_MAX_TORQUE_MNM         1.0f    /* +/-1.0 mN*m typical CubeSat wheel */
#endif

#ifndef RW_MAX_RPM
#define RW_MAX_RPM                6000.0f /* +/-6000 RPM saturation ceiling */
#endif

#ifndef RW_WHEEL_INERTIA_KGM2
#define RW_WHEEL_INERTIA_KGM2     1.5e-5f /* Provisional rotor inertia (kg*m^2) */
#endif

#ifndef RW_DESAT_START_RPM
#define RW_DESAT_START_RPM        4000.0f /* Start magnetic desaturation above 4000 RPM */
#endif

#ifndef RW_DESAT_STOP_RPM
#define RW_DESAT_STOP_RPM         1000.0f /* Stop magnetic desaturation below 1000 RPM */
#endif

#ifndef RW_POWER_UP_DELAY_MS
#define RW_POWER_UP_DELAY_MS      10U
#endif

#ifndef RW_POWER_CYCLE_OFF_MS
#define RW_POWER_CYCLE_OFF_MS     50U
#endif

#ifndef RW_MAX_CONSECUTIVE_ERRORS
#define RW_MAX_CONSECUTIVE_ERRORS 5U
#endif

#ifndef RW_REPROBE_BACKOFF_CALLS
#define RW_REPROBE_BACKOFF_CALLS  20U /* 2.0 s at 10 Hz when board is absent */
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool online;
    bool hw_fault_pin;
    uint8_t status;
    uint8_t fault_mask;
    uint8_t seq_ack;
    int8_t temp_c;
    float rpm[3];
    int16_t curr_mA[3];
} rw_telemetry_t;

/*
 * Initialises RW_EN (PD2), RW_FAULT (PD3), I2C1, and probes RW_REG_ID_STATUS.
 * Returns 0 if the RW board answered with WHO_AM_I=0x52, -1 if offline
 * (graceful degradation: ADCS keeps operating normally without RW board).
 */
int rw_init(void);

/* Sends a CRC-8 protected 3-axis command frame to RW_REG_COMMAND (0x10). */
bool rw_send_command(uint8_t mode, const float target[3]);

/* Commands all 3 wheels to Coast (zero torque, motors disabled). */
bool rw_coast_all(void);

/* Polls RW_REG_TELEMETRY (0x20) + RW_FAULT pin and updates thread-safe cache. */
bool rw_poll_telemetry(void);

/* Power-cycles RW_EN (PD2) LOW -> HIGH and re-probes the RW controller. */
bool rw_power_cycle_recovery(void);

/* Thread-safe telemetry & FDIR accessors for control_task and housekeeping_task. */
bool rw_get_last_telemetry(rw_telemetry_t *out);
bool rw_is_online(void);
bool rw_has_fault(void);
bool rw_get_last_temp_c(int8_t *temp_c_out);

/* Pure frame pack/unpack helpers exposed for host unit tests. */
bool rw_pack_command_frame(
    uint8_t mode,
    uint8_t seq,
    const float target[3],
    uint8_t frame_out[RW_COMMAND_FRAME_SIZE]);

bool rw_unpack_telemetry_frame(
    const uint8_t frame[RW_TELEMETRY_FRAME_SIZE],
    rw_telemetry_t *out);

/* Weak hardware hooks (overridable in host unit tests). */
void rw_hw_gpio_init(void);
void rw_hw_set_en(bool enable_high);
bool rw_hw_read_fault_low(void);
void rw_hw_delay_ms(uint32_t ms);

#ifdef __cplusplus
}
#endif

#endif /* RW_I2C_H */
