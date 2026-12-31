/*
 * attitude_math.cpp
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

#include <attitude_determination/attitude_math.h>

#include <cmath>

namespace {

constexpr float MIN_NORM_EPS = 1.0e-9f;
constexpr float RAD_TO_DEG = 57.29577951308232f;
constexpr float RPM_TO_RAD_S = 0.10471975511965977f; /* 2*pi / 60 */
constexpr float NM_TO_MNM = 1000.0f;

/* cos(10 deg) = 0.98480775 -> reject nearly collinear vector pairs in TRIAD. */
constexpr float TRIAD_MAX_ABS_DOT = 0.9848f;

float clamp_sym(float value, float limit)
{
    if (!std::isfinite(value) || !std::isfinite(limit) || limit < 0.0f) {
        return 0.0f;
    }
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

} // namespace

extern "C" bool adcs_vec3_is_finite(const float v[3])
{
    return v && std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

extern "C" float adcs_vec3_dot(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

extern "C" float adcs_vec3_norm(const float v[3])
{
    return std::sqrt(adcs_vec3_dot(v, v));
}

extern "C" bool adcs_vec3_normalize(const float v[3], float out[3])
{
    if (!adcs_vec3_is_finite(v) || !out) {
        return false;
    }
    const float n = adcs_vec3_norm(v);
    if (!std::isfinite(n) || n < MIN_NORM_EPS) {
        return false;
    }
    const float inv_n = 1.0f / n;
    out[0] = v[0] * inv_n;
    out[1] = v[1] * inv_n;
    out[2] = v[2] * inv_n;
    return adcs_vec3_is_finite(out);
}

extern "C" void adcs_vec3_cross(const float a[3], const float b[3], float out[3])
{
    const float x = a[1] * b[2] - a[2] * b[1];
    const float y = a[2] * b[0] - a[0] * b[2];
    const float z = a[0] * b[1] - a[1] * b[0];
    out[0] = x;
    out[1] = y;
    out[2] = z;
}

extern "C" void adcs_quat_identity(float q[4])
{
    if (!q) {
        return;
    }
    q[0] = 1.0f;
    q[1] = 0.0f;
    q[2] = 0.0f;
    q[3] = 0.0f;
}

extern "C" bool adcs_quat_is_finite(const float q[4])
{
    return q &&
        std::isfinite(q[0]) &&
        std::isfinite(q[1]) &&
        std::isfinite(q[2]) &&
        std::isfinite(q[3]);
}

extern "C" bool adcs_quat_normalize(const float q[4], float q_out[4])
{
    if (!adcs_quat_is_finite(q) || !q_out) {
        return false;
    }
    const float n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    const float n = std::sqrt(n2);
    if (!std::isfinite(n) || n < MIN_NORM_EPS) {
        return false;
    }
    const float sign = (q[0] < 0.0f) ? -1.0f : 1.0f;
    const float inv_n = sign / n;
    q_out[0] = q[0] * inv_n;
    q_out[1] = q[1] * inv_n;
    q_out[2] = q[2] * inv_n;
    q_out[3] = q[3] * inv_n;
    return adcs_quat_is_finite(q_out);
}

extern "C" void adcs_quat_conjugate(const float q[4], float q_conj[4])
{
    if (!q || !q_conj) {
        return;
    }
    const float w = q[0];
    const float x = -q[1];
    const float y = -q[2];
    const float z = -q[3];
    q_conj[0] = w;
    q_conj[1] = x;
    q_conj[2] = y;
    q_conj[3] = z;
}

extern "C" void adcs_quat_multiply(const float a[4], const float b[4], float out[4])
{
    const float w = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
    const float x = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
    const float y = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
    const float z = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
    out[0] = w;
    out[1] = x;
    out[2] = y;
    out[3] = z;
}

extern "C" void adcs_quat_to_dcm_b2i(const float q[4], float r_b2i[9])
{
    const float w = q[0];
    const float x = q[1];
    const float y = q[2];
    const float z = q[3];

    const float xx = x * x;
    const float yy = y * y;
    const float zz = z * z;
    const float xy = x * y;
    const float xz = x * z;
    const float yz = y * z;
    const float wx = w * x;
    const float wy = w * y;
    const float wz = w * z;

    r_b2i[0] = 1.0f - 2.0f * (yy + zz);
    r_b2i[1] = 2.0f * (xy - wz);
    r_b2i[2] = 2.0f * (xz + wy);

    r_b2i[3] = 2.0f * (xy + wz);
    r_b2i[4] = 1.0f - 2.0f * (xx + zz);
    r_b2i[5] = 2.0f * (yz - wx);

    r_b2i[6] = 2.0f * (xz - wy);
    r_b2i[7] = 2.0f * (yz + wx);
    r_b2i[8] = 1.0f - 2.0f * (xx + yy);
}

extern "C" void adcs_quat_rotate_b2i(const float q[4], const float v_body[3], float v_eci[3])
{
    float r[9];
    adcs_quat_to_dcm_b2i(q, r);
    const float vx = v_body[0];
    const float vy = v_body[1];
    const float vz = v_body[2];
    v_eci[0] = r[0] * vx + r[1] * vy + r[2] * vz;
    v_eci[1] = r[3] * vx + r[4] * vy + r[5] * vz;
    v_eci[2] = r[6] * vx + r[7] * vy + r[8] * vz;
}

extern "C" void adcs_quat_rotate_i2b(const float q[4], const float v_eci[3], float v_body[3])
{
    float r[9];
    adcs_quat_to_dcm_b2i(q, r);
    const float vx = v_eci[0];
    const float vy = v_eci[1];
    const float vz = v_eci[2];
    /* R_I2B = R_B2I^T */
    v_body[0] = r[0] * vx + r[3] * vy + r[6] * vz;
    v_body[1] = r[1] * vx + r[4] * vy + r[7] * vz;
    v_body[2] = r[2] * vx + r[5] * vy + r[8] * vz;
}

extern "C" bool adcs_dcm_b2i_to_quat(const float r[9], float q_out[4])
{
    if (!r || !q_out) {
        return false;
    }
    for (uint8_t i = 0U; i < 9U; ++i) {
        if (!std::isfinite(r[i])) {
            return false;
        }
    }

    /* Shepperd's method: singularity-free extraction from row-major R_B2I. */
    const float trace = r[0] + r[4] + r[8];
    float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};

    if (trace > 0.0f) {
        const float s = 2.0f * std::sqrt(trace + 1.0f);
        q[0] = 0.25f * s;
        q[1] = (r[7] - r[5]) / s;
        q[2] = (r[2] - r[6]) / s;
        q[3] = (r[3] - r[1]) / s;
    } else if (r[0] > r[4] && r[0] > r[8]) {
        const float s = 2.0f * std::sqrt(1.0f + r[0] - r[4] - r[8]);
        q[0] = (r[7] - r[5]) / s;
        q[1] = 0.25f * s;
        q[2] = (r[1] + r[3]) / s;
        q[3] = (r[2] + r[6]) / s;
    } else if (r[4] > r[8]) {
        const float s = 2.0f * std::sqrt(1.0f + r[4] - r[0] - r[8]);
        q[0] = (r[2] - r[6]) / s;
        q[1] = (r[1] + r[3]) / s;
        q[2] = 0.25f * s;
        q[3] = (r[5] + r[7]) / s;
    } else {
        const float s = 2.0f * std::sqrt(1.0f + r[8] - r[0] - r[4]);
        q[0] = (r[3] - r[1]) / s;
        q[1] = (r[2] + r[6]) / s;
        q[2] = (r[5] + r[7]) / s;
        q[3] = 0.25f * s;
    }

    return adcs_quat_normalize(q, q_out);
}

extern "C" bool adcs_quat_propagate(
    const float q_in[4],
    const float omega_body_rad_s[3],
    float dt_s,
    float q_out[4])
{
    if (!adcs_quat_is_finite(q_in) || !adcs_vec3_is_finite(omega_body_rad_s) ||
        !std::isfinite(dt_s) || dt_s < 0.0f || !q_out) {
        return false;
    }

    const float w_norm = adcs_vec3_norm(omega_body_rad_s);
    const float half_theta = 0.5f * w_norm * dt_s;
    float dq[4];

    if (half_theta > 1.0e-6f) {
        const float scale = std::sin(half_theta) / w_norm;
        dq[0] = std::cos(half_theta);
        dq[1] = omega_body_rad_s[0] * scale;
        dq[2] = omega_body_rad_s[1] * scale;
        dq[3] = omega_body_rad_s[2] * scale;
    } else {
        /* Second-order Taylor expansion avoids 0/0 near zero angular rate. */
        const float half_dt = 0.5f * dt_s;
        dq[0] = 1.0f - 0.5f * half_theta * half_theta;
        dq[1] = omega_body_rad_s[0] * half_dt;
        dq[2] = omega_body_rad_s[1] * half_dt;
        dq[3] = omega_body_rad_s[2] * half_dt;
    }

    float q_next[4];
    adcs_quat_multiply(q_in, dq, q_next);
    return adcs_quat_normalize(q_next, q_out);
}

extern "C" float adcs_quat_error_angle_deg(const float q_current[4], const float q_target[4])
{
    if (!adcs_quat_is_finite(q_current) || !adcs_quat_is_finite(q_target)) {
        return 180.0f;
    }
    float q_cur[4], q_tgt[4], q_tgt_conj[4], q_err[4];
    if (!adcs_quat_normalize(q_current, q_cur) ||
        !adcs_quat_normalize(q_target, q_tgt)) {
        return 180.0f;
    }
    adcs_quat_conjugate(q_tgt, q_tgt_conj);
    adcs_quat_multiply(q_tgt_conj, q_cur, q_err);
    const float v_norm = adcs_vec3_norm(&q_err[1]);
    return 2.0f * std::atan2(v_norm, std::fabs(q_err[0])) * RAD_TO_DEG;
}

extern "C" bool adcs_triad_estimate(
    const float primary_body[3],
    const float primary_eci[3],
    const float secondary_body[3],
    const float secondary_eci[3],
    float q_b2i_out[4])
{
    if (!q_b2i_out) {
        return false;
    }

    float b1[3], i1[3], b_sec[3], i_sec[3];
    if (!adcs_vec3_normalize(primary_body, b1) ||
        !adcs_vec3_normalize(primary_eci, i1) ||
        !adcs_vec3_normalize(secondary_body, b_sec) ||
        !adcs_vec3_normalize(secondary_eci, i_sec)) {
        return false;
    }

    /* Reject collinear or near-collinear measurements (< 10 deg separation). */
    if (std::fabs(adcs_vec3_dot(b1, b_sec)) > TRIAD_MAX_ABS_DOT ||
        std::fabs(adcs_vec3_dot(i1, i_sec)) > TRIAD_MAX_ABS_DOT) {
        return false;
    }

    float b2_raw[3], i2_raw[3], b2[3], i2[3], b3[3], i3[3];
    adcs_vec3_cross(b1, b_sec, b2_raw);
    adcs_vec3_cross(i1, i_sec, i2_raw);
    if (!adcs_vec3_normalize(b2_raw, b2) || !adcs_vec3_normalize(i2_raw, i2)) {
        return false;
    }

    adcs_vec3_cross(b1, b2, b3);
    adcs_vec3_cross(i1, i2, i3);

    /*
     * R_B2I = M_eci * M_body^T where columns of M_eci are [i1, i2, i3]
     * and columns of M_body are [b1, b2, b3].
     */
    float r_b2i[9];
    for (uint8_t row = 0U; row < 3U; ++row) {
        for (uint8_t col = 0U; col < 3U; ++col) {
            r_b2i[row * 3U + col] =
                i1[row] * b1[col] +
                i2[row] * b2[col] +
                i3[row] * b3[col];
        }
    }

    return adcs_dcm_b2i_to_quat(r_b2i, q_b2i_out);
}

extern "C" bool adcs_compute_lvlh_target(
    const float r_eci_km[3],
    const float v_eci_km_s[3],
    float q_target_out[4],
    float omega_target_rad_s_out[3])
{
    if (!adcs_vec3_is_finite(r_eci_km) || !adcs_vec3_is_finite(v_eci_km_s) ||
        !q_target_out || !omega_target_rad_s_out) {
        return false;
    }

    const float r_norm = adcs_vec3_norm(r_eci_km);
    if (r_norm < 1000.0f) { /* Reject invalid / zero position (< 1000 km). */
        return false;
    }

    /* +Z_LVLH = -r_hat (Nadir: straight toward Earth center). */
    const float z_lvlh[3] = {
        -r_eci_km[0] / r_norm,
        -r_eci_km[1] / r_norm,
        -r_eci_km[2] / r_norm
    };

    /* Specific angular momentum h = r x v (km^2/s). +Y_LVLH = -h_hat. */
    float h_vec[3];
    adcs_vec3_cross(r_eci_km, v_eci_km_s, h_vec);
    const float h_norm = adcs_vec3_norm(h_vec);
    if (!std::isfinite(h_norm) || h_norm < 1.0e-3f) {
        return false;
    }

    const float y_lvlh[3] = {
        -h_vec[0] / h_norm,
        -h_vec[1] / h_norm,
        -h_vec[2] / h_norm
    };

    /* +X_LVLH = +Y_LVLH x +Z_LVLH (right-handed, aligned with orbital velocity). */
    float x_lvlh_raw[3], x_lvlh[3];
    adcs_vec3_cross(y_lvlh, z_lvlh, x_lvlh_raw);
    if (!adcs_vec3_normalize(x_lvlh_raw, x_lvlh)) {
        return false;
    }

    /* Columns of R_T2I are the LVLH basis vectors expressed in ECI. */
    const float r_t2i[9] = {
        x_lvlh[0], y_lvlh[0], z_lvlh[0],
        x_lvlh[1], y_lvlh[1], z_lvlh[1],
        x_lvlh[2], y_lvlh[2], z_lvlh[2]
    };

    if (!adcs_dcm_b2i_to_quat(r_t2i, q_target_out)) {
        return false;
    }

    /*
     * Instantaneous orbital angular rate about +h_hat = -Y_LVLH:
     *   omega_orb = ||r x v|| / ||r||^2 (rad/s)
     *   omega_T   = [0, -omega_orb, 0]^T in the LVLH frame.
     */
    const float omega_orb = h_norm / (r_norm * r_norm);
    omega_target_rad_s_out[0] = 0.0f;
    omega_target_rad_s_out[1] = -omega_orb;
    omega_target_rad_s_out[2] = 0.0f;
    return adcs_vec3_is_finite(omega_target_rad_s_out);
}

extern "C" bool adcs_compute_sun_target(
    const float sun_eci_unit[3],
    const float q_current[4],
    const float body_sun_axis[3],
    float q_target_out[4])
{
    if (!q_target_out || !adcs_quat_is_finite(q_current)) {
        return false;
    }

    float s_eci[3], b_axis[3], q_cur[4];
    if (!adcs_vec3_normalize(sun_eci_unit, s_eci) ||
        !adcs_vec3_normalize(body_sun_axis, b_axis) ||
        !adcs_quat_normalize(q_current, q_cur)) {
        return false;
    }

    /* Current pointing direction of body_sun_axis in ECI. */
    float cur_axis_eci[3];
    adcs_quat_rotate_b2i(q_cur, b_axis, cur_axis_eci);

    const float dot = clamp_sym(adcs_vec3_dot(cur_axis_eci, s_eci), 1.0f);
    float dq_eci[4];

    if (dot > 0.999999f) {
        /* Already aligned with Sun. */
        adcs_quat_identity(dq_eci);
    } else if (dot < -0.999999f) {
        /* 180 deg opposite: rotate 180 deg about an orthogonal ECI axis. */
        float ortho_seed[3] = {1.0f, 0.0f, 0.0f};
        if (std::fabs(cur_axis_eci[0]) > 0.9f) {
            ortho_seed[0] = 0.0f;
            ortho_seed[1] = 1.0f;
        }
        float rot_axis[3];
        adcs_vec3_cross(cur_axis_eci, ortho_seed, rot_axis);
        if (!adcs_vec3_normalize(rot_axis, rot_axis)) {
            return false;
        }
        dq_eci[0] = 0.0f;
        dq_eci[1] = rot_axis[0];
        dq_eci[2] = rot_axis[1];
        dq_eci[3] = rot_axis[2];
    } else {
        /* Minimum-angle quaternion rotating cur_axis_eci -> s_eci in ECI. */
        float cross[3];
        adcs_vec3_cross(cur_axis_eci, s_eci, cross);
        dq_eci[0] = 1.0f + dot;
        dq_eci[1] = cross[0];
        dq_eci[2] = cross[1];
        dq_eci[3] = cross[2];
        if (!adcs_quat_normalize(dq_eci, dq_eci)) {
            return false;
        }
    }

    /* Left-multiply in ECI: R_target = R(dq_eci) * R(q_cur). */
    float q_tgt[4];
    adcs_quat_multiply(dq_eci, q_cur, q_tgt);
    return adcs_quat_normalize(q_tgt, q_target_out);
}

extern "C" bool adcs_compute_rw_attitude_pointing_mnm(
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
    float *pointing_error_deg_out)
{
    if (!torque_mnm_out) {
        return false;
    }
    torque_mnm_out[0] = 0.0f;
    torque_mnm_out[1] = 0.0f;
    torque_mnm_out[2] = 0.0f;
    if (pointing_error_deg_out) {
        *pointing_error_deg_out = 180.0f;
    }

    if (!adcs_quat_is_finite(q_current) || !adcs_quat_is_finite(q_target) ||
        !adcs_vec3_is_finite(omega_body_rad_s) ||
        !adcs_vec3_is_finite(omega_target_in_target_rad_s) ||
        !adcs_vec3_is_finite(wheel_rpm) ||
        !adcs_vec3_is_finite(spacecraft_inertia_kgm2) ||
        !std::isfinite(wheel_inertia_kgm2) || wheel_inertia_kgm2 < 0.0f ||
        !std::isfinite(kp_nm) || kp_nm < 0.0f ||
        !std::isfinite(kd_nms) || kd_nms < 0.0f ||
        !std::isfinite(max_torque_mnm) || max_torque_mnm <= 0.0f) {
        return false;
    }

    float q_cur[4], q_tgt[4], q_tgt_conj[4], q_err[4];
    if (!adcs_quat_normalize(q_current, q_cur) ||
        !adcs_quat_normalize(q_target, q_tgt)) {
        return false;
    }

    /*
     * Attitude error quaternion: q_err = q_target* (*) q_current.
     * adcs_quat_normalize() canonicalises q_err[0] >= 0 (shortest rotation path,
     * preventing unwinding across 180 deg).
     */
    adcs_quat_conjugate(q_tgt, q_tgt_conj);
    adcs_quat_multiply(q_tgt_conj, q_cur, q_err);
    if (!adcs_quat_normalize(q_err, q_err)) {
        return false;
    }

    /* Express target frame rate omega_target in the current body frame. */
    float omega_tgt_body[3];
    adcs_quat_rotate_i2b(q_err, omega_target_in_target_rad_s, omega_tgt_body);

    const float omega_err[3] = {
        omega_body_rad_s[0] - omega_tgt_body[0],
        omega_body_rad_s[1] - omega_tgt_body[1],
        omega_body_rad_s[2] - omega_tgt_body[2]
    };

    /* Total internal angular momentum H_tot = J * omega_b + I_w * Omega_w. */
    const float hw_scale = wheel_inertia_kgm2 * RPM_TO_RAD_S;
    const float h_tot[3] = {
        spacecraft_inertia_kgm2[0] * omega_body_rad_s[0] + hw_scale * wheel_rpm[0],
        spacecraft_inertia_kgm2[1] * omega_body_rad_s[1] + hw_scale * wheel_rpm[1],
        spacecraft_inertia_kgm2[2] * omega_body_rad_s[2] + hw_scale * wheel_rpm[2]
    };

    float gyro_ff[3];
    adcs_vec3_cross(omega_body_rad_s, h_tot, gyro_ff);

    /*
     * Reaction-wheel motor torque (N*m):
     *   tau_w = Kp * q_ev + Kd * omega_err - omega_b x (J * omega_b + h_w)
     * Convert to mN*m and clamp symmetrically to +/-max_torque_mnm.
     */
    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        const float tau_nm =
            kp_nm * q_err[1U + axis] +
            kd_nms * omega_err[axis] -
            gyro_ff[axis];
        if (!std::isfinite(tau_nm)) {
            torque_mnm_out[0] = 0.0f;
            torque_mnm_out[1] = 0.0f;
            torque_mnm_out[2] = 0.0f;
            return false;
        }
        torque_mnm_out[axis] = clamp_sym(tau_nm * NM_TO_MNM, max_torque_mnm);
    }

    if (pointing_error_deg_out) {
        const float v_norm = adcs_vec3_norm(&q_err[1]);
        *pointing_error_deg_out = 2.0f * std::atan2(v_norm, std::fabs(q_err[0])) * RAD_TO_DEG;
    }

    return true;
}
