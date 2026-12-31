/*
 * attitude_math.h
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
 * \brief Pure quaternion kinematics, TRIAD coarse attitude determination,
 *        LVLH/Sun target generation, and 3-axis nonlinear Reaction-Wheel
 *        attitude pointing control law.
 *
 * Quaternion convention throughout the ADCS firmware:
 *   - Hamilton scalar-first: q = [qw, qx, qy, qz], ||q|| = 1
 *   - Represents Body-to-ECI rotation (q_B2I):
 *       v_eci  = R(q)   * v_body   (q * [0, v_body] * q*)
 *       v_body = R(q)^T * v_eci    (q* * [0, v_eci] * q)
 *   - Kinematics with body angular rate omega_b (rad/s):
 *       dq/dt = 0.5 * q (*) [0, omega_b]
 */

#ifndef ADCS_ATTITUDE_MATH_H
#define ADCS_ATTITUDE_MATH_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Basic 3D vector helpers. */
bool adcs_vec3_is_finite(const float v[3]);
float adcs_vec3_dot(const float a[3], const float b[3]);
float adcs_vec3_norm(const float v[3]);
bool adcs_vec3_normalize(const float v[3], float out[3]);
void adcs_vec3_cross(const float a[3], const float b[3], float out[3]);

/* Hamilton quaternion helpers (scalar-first [w, x, y, z], Body -> ECI). */
void adcs_quat_identity(float q[4]);
bool adcs_quat_is_finite(const float q[4]);
bool adcs_quat_normalize(const float q[4], float q_out[4]);
void adcs_quat_conjugate(const float q[4], float q_conj[4]);
void adcs_quat_multiply(const float a[4], const float b[4], float out[4]);

/* Rotates vectors between Body and ECI frames using q = q_B2I. */
void adcs_quat_rotate_b2i(const float q[4], const float v_body[3], float v_eci[3]);
void adcs_quat_rotate_i2b(const float q[4], const float v_eci[3], float v_body[3]);

/* Converts between unit quaternion q_B2I and row-major 3x3 DCM R_B2I. */
void adcs_quat_to_dcm_b2i(const float q[4], float r_b2i[9]);
bool adcs_dcm_b2i_to_quat(const float r_b2i[9], float q_out[4]);

/* Exact closed-form propagation: q_next = q (*) exp(0.5 * omega_b * dt). */
bool adcs_quat_propagate(
    const float q_in[4],
    const float omega_body_rad_s[3],
    float dt_s,
    float q_out[4]);

/* Shortest-path rotation error angle in degrees between q_current and q_target. */
float adcs_quat_error_angle_deg(const float q_current[4], const float q_target[4]);

/*
 * TRIAD coarse attitude determination from two non-collinear vector pairs:
 *   - primary (anchor): usually Earth magnetic field (b_body, b_eci)
 *   - secondary:        usually Sun vector (s_body, s_eci)
 * Returns false if either vector is degenerate or collinear (|dot| > cos(10 deg)).
 */
bool adcs_triad_estimate(
    const float primary_body[3],
    const float primary_eci[3],
    const float secondary_body[3],
    const float secondary_eci[3],
    float q_b2i_out[4]);

/*
 * Computes the LVLH / Nadir-pointing target quaternion q_T2I and target angular
 * velocity omega_T (rad/s, expressed in target LVLH frame):
 *   +Z_target = -r_hat          (points straight to Nadir / Earth center)
 *   +Y_target = -(r x v)_hat    (orbit anti-normal)
 *   +X_target = +Y_target x +Z_target (along orbital velocity)
 *   omega_T   = [0, -omega_orb, 0]^T where omega_orb = ||r x v|| / ||r||^2.
 */
bool adcs_compute_lvlh_target(
    const float r_eci_km[3],
    const float v_eci_km_s[3],
    float q_target_out[4],
    float omega_target_rad_s_out[3]);

/*
 * Computes a minimum-angle Sun-pointing target quaternion q_T2I that aligns
 * body_sun_axis (unit vector in body frame, e.g. [0, 0, 1] for +Z solar face)
 * with sun_eci_unit from the current attitude q_current (zero unnecessary roll).
 */
bool adcs_compute_sun_target(
    const float sun_eci_unit[3],
    const float q_current[4],
    const float body_sun_axis[3],
    float q_target_out[4]);

/*
 * 3-axis nonlinear quaternion feedback + gyroscopic feedforward RW controller:
 *
 *   q_e = q_target* (*) q_current, canonicalised with q_ew >= 0 (shortest path)
 *   omega_err = omega_body - R(q_e)^T * omega_target_in_target
 *   h_w = I_w * (2*pi/60) * wheel_rpm
 *   tau_w [N*m] = Kp * q_ev + Kd * omega_err - omega_body x (J*omega_body + h_w)
 *
 * Positive tau_w accelerates the wheel motor in +axis, imparting -tau_w
 * reaction torque onto the spacecraft body (consistent with J*dw/dt = -tau_w).
 * Outputs clamped wheel torque commands in mN*m and shortest-path pointing
 * error angle in degrees.
 */
bool adcs_compute_rw_attitude_pointing_mnm(
    const float q_current[4],
    const float q_target[4],
    const float omega_body_rad_s[3],
    const float omega_target_in_target_rad_s[3],
    const float wheel_rpm[3],
    const float spacecraft_inertia_kgm2[3],
    float wheel_inertia_kgm2,
    float kp_nm,
    float kd_nms,
    float max_torque_mnm,
    float torque_mnm_out[3],
    float *pointing_error_deg_out);

#ifdef __cplusplus
}
#endif

#endif /* ADCS_ATTITUDE_MATH_H */
