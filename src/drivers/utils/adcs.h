/*
 * adcs.h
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

#ifndef ADCS_H
#define ADCS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ADCS operating modes selectable via CSP ADCS_CMD_SET_MODE (0x01):
 *   0 (SAFE):              Torquers Coast/Sleep, Reaction Wheels Coast.
 *   1 (DETUMBLING):        B-dot magnetic detumbling, RWs Coast (boot default);
 *                          auto-transitions to pointing once detumbled if enabled.
 *   2 (RW_CONTROL):        3-axis RW angular-rate damping + magnetic desaturation.
 *   3 (RW_MANUAL_TEST):    Manual RW target from ADCS_CMD_SET_RW_CMD, torquers Coast.
 *   4 (POINTING_INERTIAL): 3-axis RW quaternion pointing to target q_B2I + desaturation.
 *   5 (POINTING_NADIR):    3-axis RW LVLH/Nadir pointing (+Z -> Earth center) + desaturation.
 *   6 (POINTING_SUN):      3-axis RW Sun pointing (+Z panel -> Sun ECI) + desaturation.
 */
typedef enum {
    ADCS_MODE_SAFE              = 0U,
    ADCS_MODE_DETUMBLING        = 1U,
    ADCS_MODE_RW_CONTROL        = 2U,
    ADCS_MODE_RW_MANUAL_TEST    = 3U,
    ADCS_MODE_POINTING_INERTIAL = 4U,
    ADCS_MODE_POINTING_NADIR    = 5U,
    ADCS_MODE_POINTING_SUN      = 6U,
    ADCS_MODE_MAX               = 6U
} adcs_mode_t;

/* Sets ADCS operating mode (0..ADCS_MODE_MAX). Returns false if out of range. */
bool adcs_set_mode(uint8_t mode);
uint8_t adcs_get_mode(void);

/* Sets B-dot gain (A*m^2*s/T). Returns true if finite and within [0, BDOT_MAX_GAIN]. */
bool adcs_set_bdot_gain(float gain);

/* Backward-compatible B-dot enable: 0 -> ADCS_MODE_SAFE, non-zero -> ADCS_MODE_DETUMBLING. */
void adcs_set_bdot_enabled(uint8_t enabled);

/* Stores manual RW command used in ADCS_MODE_RW_MANUAL_TEST (mode 0..2, finite 3-axis target). */
bool adcs_set_rw_manual_cmd(uint8_t rw_mode, const float target[3]);

/* Sets/gets inertial pointing target quaternion q_B2I [w, x, y, z] (auto-normalized). */
bool adcs_set_target_quaternion(const float q_target[4]);
void adcs_get_target_quaternion(float q_target_out[4]);

/* Sets/gets 3-axis pointing PD gains: kp (N*m) and kd (N*m*s). */
bool adcs_set_pointing_gains(float kp_nm, float kd_nms);
void adcs_get_pointing_gains(float *kp_nm_out, float *kd_nms_out);

/*
 * Configures automatic transition after B-dot detumbling completes.
 * Allowed target_mode values: RW_CONTROL (2), POINTING_INERTIAL (4),
 * POINTING_NADIR (5), or POINTING_SUN (6).
 */
bool adcs_set_post_detumble_config(bool auto_transition, uint8_t target_mode);
void adcs_get_post_detumble_config(bool *auto_transition_out, uint8_t *target_mode_out);

#ifdef __cplusplus
}
#endif

#endif /* ADCS_H */
