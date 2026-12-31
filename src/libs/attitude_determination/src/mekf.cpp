/*
 * mekf.cpp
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

#include <attitude_determination/mekf.h>

#include <cmath>
#include <cstring>

#include <attitude_determination/attitude_math.h>

namespace {

constexpr float RAD_TO_DEG = 57.29577951308232f;
constexpr float MIN_COVARIANCE_ATT = 1.0e-8f;   /* (~0.006 deg)^2 floor */
constexpr float MAX_COVARIANCE_ATT = 4.0f;      /* (~114 deg)^2 ceiling */
constexpr float MIN_COVARIANCE_BIAS = 1.0e-12f; /* floor */
constexpr float MAX_COVARIANCE_BIAS = 0.25f;    /* (~28 dps)^2 ceiling */

/* 5-sigma Mahalanobis gate (5^2 = 25) applied once filter has initial lock. */
constexpr float INNOVATION_GATE_CHI2 = 25.0f;
constexpr float COARSE_GATE_ATT_VAR = 0.04f;    /* (11.5 deg)^2: relax gate during cold convergence */
constexpr float MAX_STEP_CORRECTION_RAD = 0.5f; /* Limit single-update angle step (~28.6 deg) */

float clamp_sym(float value, float limit)
{
    if (!std::isfinite(value)) {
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

bool covariance_is_healthy(const float p[6][6])
{
    for (uint8_t i = 0U; i < 6U; ++i) {
        for (uint8_t j = 0U; j < 6U; ++j) {
            if (!std::isfinite(p[i][j])) {
                return false;
            }
        }
        const float max_diag = (i < 3U) ? MAX_COVARIANCE_ATT : MAX_COVARIANCE_BIAS;
        if (p[i][i] < 0.0f || p[i][i] > max_diag * 4.0f) {
            return false;
        }
    }
    return true;
}

void enforce_covariance_symmetry_and_bounds(float p[6][6])
{
    for (uint8_t i = 0U; i < 6U; ++i) {
        for (uint8_t j = static_cast<uint8_t>(i + 1U); j < 6U; ++j) {
            const float avg = 0.5f * (p[i][j] + p[j][i]);
            p[i][j] = avg;
            p[j][i] = avg;
        }
        const float min_d = (i < 3U) ? MIN_COVARIANCE_ATT : MIN_COVARIANCE_BIAS;
        const float max_d = (i < 3U) ? MAX_COVARIANCE_ATT : MAX_COVARIANCE_BIAS;
        if (p[i][i] < min_d) {
            p[i][i] = min_d;
        } else if (p[i][i] > max_d) {
            p[i][i] = max_d;
        }
    }
}

void inject_error_state(adcs_mekf_t *kf, const float dx[6])
{
    /* Clamp attitude step to protect linearised approximation from outliers. */
    const float dtheta[3] = {
        clamp_sym(dx[0], MAX_STEP_CORRECTION_RAD),
        clamp_sym(dx[1], MAX_STEP_CORRECTION_RAD),
        clamp_sym(dx[2], MAX_STEP_CORRECTION_RAD)
    };

    const float dq[4] = {
        1.0f,
        0.5f * dtheta[0],
        0.5f * dtheta[1],
        0.5f * dtheta[2]
    };

    float q_updated[4];
    adcs_quat_multiply(kf->q, dq, q_updated);
    if (adcs_quat_normalize(q_updated, q_updated)) {
        for (uint8_t i = 0U; i < 4U; ++i) {
            kf->q[i] = q_updated[i];
        }
    }

    for (uint8_t i = 0U; i < 3U; ++i) {
        kf->gyro_bias_rad_s[i] = clamp_sym(
            kf->gyro_bias_rad_s[i] + dx[3U + i],
            MEKF_MAX_GYRO_BIAS_RAD_S);
    }
}

/*
 * Performs one exact scalar Joseph-form Kalman update:
 *   S = H * P * H^T + R
 *   K = P * H^T / S
 *   dx = K * residual
 *   P <- (I - K*H) * P * (I - K*H)^T + K * R * K^T
 */
bool scalar_joseph_update(
    adcs_mekf_t *kf,
    const float h[6],
    float residual,
    float r_var)
{
    if (!kf || !std::isfinite(residual) || !std::isfinite(r_var) || r_var <= 0.0f) {
        return false;
    }

    float ph[6] = {};
    float s = r_var;
    for (uint8_t i = 0U; i < 6U; ++i) {
        float acc = 0.0f;
        for (uint8_t j = 0U; j < 6U; ++j) {
            acc += kf->p[i][j] * h[j];
        }
        ph[i] = acc;
        s += h[i] * acc;
    }

    if (!std::isfinite(s) || s <= 1.0e-12f) {
        return false;
    }

    /* Apply Mahalanobis outlier gate once initial coarse uncertainty has shrunk. */
    const float att_var_avg = (kf->p[0][0] + kf->p[1][1] + kf->p[2][2]) / 3.0f;
    if (kf->triad_initialized && att_var_avg < COARSE_GATE_ATT_VAR) {
        const float chi2 = (residual * residual) / s;
        if (chi2 > INNOVATION_GATE_CHI2) {
            return false;
        }
    }

    float k[6];
    float dx[6];
    const float inv_s = 1.0f / s;
    for (uint8_t i = 0U; i < 6U; ++i) {
        k[i] = ph[i] * inv_s;
        dx[i] = k[i] * residual;
    }

    /* Joseph form: P_new = (I - K*H)*P*(I - K*H)^T + R * K * K^T. */
    float ikh[6][6];
    for (uint8_t i = 0U; i < 6U; ++i) {
        for (uint8_t j = 0U; j < 6U; ++j) {
            ikh[i][j] = ((i == j) ? 1.0f : 0.0f) - k[i] * h[j];
        }
    }

    float tmp[6][6];
    for (uint8_t i = 0U; i < 6U; ++i) {
        for (uint8_t j = 0U; j < 6U; ++j) {
            float acc = 0.0f;
            for (uint8_t m = 0U; m < 6U; ++m) {
                acc += ikh[i][m] * kf->p[m][j];
            }
            tmp[i][j] = acc;
        }
    }

    float p_new[6][6];
    for (uint8_t i = 0U; i < 6U; ++i) {
        for (uint8_t j = 0U; j < 6U; ++j) {
            float acc = r_var * k[i] * k[j];
            for (uint8_t m = 0U; m < 6U; ++m) {
                acc += tmp[i][m] * ikh[j][m];
            }
            p_new[i][j] = acc;
        }
    }

    if (!covariance_is_healthy(p_new)) {
        adcs_mekf_init(kf);
        return false;
    }

    std::memcpy(kf->p, p_new, sizeof(kf->p));
    enforce_covariance_symmetry_and_bounds(kf->p);
    inject_error_state(kf, dx);
    return true;
}

} // namespace

extern "C" void adcs_mekf_init(adcs_mekf_t *kf)
{
    if (!kf) {
        return;
    }

    std::memset(kf, 0, sizeof(*kf));
    adcs_quat_identity(kf->q);

    const float p_att0 = MEKF_INIT_ATT_SIGMA_RAD * MEKF_INIT_ATT_SIGMA_RAD;
    const float p_bias0 = MEKF_INIT_BIAS_SIGMA_RAD_S * MEKF_INIT_BIAS_SIGMA_RAD_S;
    for (uint8_t i = 0U; i < 3U; ++i) {
        kf->p[i][i] = p_att0;
        kf->p[3U + i][3U + i] = p_bias0;
    }
}

extern "C" bool adcs_mekf_set_coarse_attitude(adcs_mekf_t *kf, const float q_b2i[4])
{
    if (!kf || !adcs_quat_is_finite(q_b2i)) {
        return false;
    }
    float q_norm[4];
    if (!adcs_quat_normalize(q_b2i, q_norm)) {
        return false;
    }

    std::memset(kf->p, 0, sizeof(kf->p));
    for (uint8_t i = 0U; i < 4U; ++i) {
        kf->q[i] = q_norm[i];
    }
    const float p_att = MEKF_TRIAD_ATT_SIGMA_RAD * MEKF_TRIAD_ATT_SIGMA_RAD;
    const float p_bias = MEKF_INIT_BIAS_SIGMA_RAD_S * MEKF_INIT_BIAS_SIGMA_RAD_S;
    for (uint8_t i = 0U; i < 3U; ++i) {
        kf->p[i][i] = p_att;
        kf->p[3U + i][3U + i] = p_bias;
    }
    kf->triad_initialized = true;
    kf->update_count = 1U;
    return true;
}

extern "C" bool adcs_mekf_predict(
    adcs_mekf_t *kf,
    const float omega_meas_rad_s[3],
    float dt_s,
    float omega_corr_out[3])
{
    if (!kf || !adcs_vec3_is_finite(omega_meas_rad_s) ||
        !std::isfinite(dt_s) || dt_s <= 0.0f || dt_s > 2.0f) {
        return false;
    }

    const float w[3] = {
        omega_meas_rad_s[0] - kf->gyro_bias_rad_s[0],
        omega_meas_rad_s[1] - kf->gyro_bias_rad_s[1],
        omega_meas_rad_s[2] - kf->gyro_bias_rad_s[2]
    };

    if (omega_corr_out) {
        omega_corr_out[0] = w[0];
        omega_corr_out[1] = w[1];
        omega_corr_out[2] = w[2];
    }

    /* 1. Exact exponential quaternion propagation. */
    float q_next[4];
    if (!adcs_quat_propagate(kf->q, w, dt_s, q_next)) {
        adcs_mekf_init(kf);
        return false;
    }
    for (uint8_t i = 0U; i < 4U; ++i) {
        kf->q[i] = q_next[i];
    }

    /*
     * 2. Discrete error-state transition matrix Phi (2nd-order expansion):
     *   F = [ -[w]_x   -I_3 ]
     *       [   0       0   ]
     *   Phi = I + F*dt + 0.5*F^2*dt^2
     *       = [ I - [w]_x*dt + 0.5*[w]_x^2*dt^2 ,  -I*dt + 0.5*[w]_x*dt^2 ]
     *         [               0                 ,             I           ]
     */
    const float wx = w[0];
    const float wy = w[1];
    const float wz = w[2];
    const float skew[3][3] = {
        { 0.0f,  -wz,   wy },
        {   wz, 0.0f,  -wx },
        {  -wy,   wx, 0.0f }
    };

    float phi[6][6] = {};
    const float half_dt2 = 0.5f * dt_s * dt_s;
    for (uint8_t i = 0U; i < 3U; ++i) {
        phi[3U + i][3U + i] = 1.0f;
        for (uint8_t j = 0U; j < 3U; ++j) {
            float skew2_ij = 0.0f;
            for (uint8_t m = 0U; m < 3U; ++m) {
                skew2_ij += skew[i][m] * skew[m][j];
            }
            const float eye = (i == j) ? 1.0f : 0.0f;
            phi[i][j] = eye - skew[i][j] * dt_s + skew2_ij * half_dt2;
            phi[i][3U + j] = -eye * dt_s + skew[i][j] * half_dt2;
        }
    }

    /* P_pred = Phi * P * Phi^T + Q_d */
    float tmp[6][6];
    for (uint8_t i = 0U; i < 6U; ++i) {
        for (uint8_t j = 0U; j < 6U; ++j) {
            float acc = 0.0f;
            for (uint8_t m = 0U; m < 6U; ++m) {
                acc += phi[i][m] * kf->p[m][j];
            }
            tmp[i][j] = acc;
        }
    }

    float p_pred[6][6];
    for (uint8_t i = 0U; i < 6U; ++i) {
        for (uint8_t j = 0U; j < 6U; ++j) {
            float acc = 0.0f;
            for (uint8_t m = 0U; m < 6U; ++m) {
                acc += tmp[i][m] * phi[j][m];
            }
            p_pred[i][j] = acc;
        }
    }

    /* Discrete process noise Q_d (Markley & Crassidis Eq. 7.36). */
    const float sigma_v2 = MEKF_GYRO_NOISE_RAD_S_SQRT_HZ * MEKF_GYRO_NOISE_RAD_S_SQRT_HZ;
    const float sigma_u2 = MEKF_GYRO_BIAS_RW_RAD_S2_SQRT_HZ * MEKF_GYRO_BIAS_RW_RAD_S2_SQRT_HZ;
    const float q_tt = sigma_v2 * dt_s + (sigma_u2 * dt_s * dt_s * dt_s) / 3.0f;
    const float q_tb = -0.5f * sigma_u2 * dt_s * dt_s;
    const float q_bb = sigma_u2 * dt_s;

    for (uint8_t i = 0U; i < 3U; ++i) {
        p_pred[i][i] += q_tt;
        p_pred[i][3U + i] += q_tb;
        p_pred[3U + i][i] += q_tb;
        p_pred[3U + i][3U + i] += q_bb;
    }

    if (!covariance_is_healthy(p_pred)) {
        adcs_mekf_init(kf);
        return false;
    }

    std::memcpy(kf->p, p_pred, sizeof(kf->p));
    enforce_covariance_symmetry_and_bounds(kf->p);
    return true;
}

extern "C" bool adcs_mekf_update_vector(
    adcs_mekf_t *kf,
    const float meas_body[3],
    const float ref_eci[3],
    float sigma_dir)
{
    if (!kf || !std::isfinite(sigma_dir) || sigma_dir <= 0.0f) {
        return false;
    }

    float z_body[3], r_eci[3];
    if (!adcs_vec3_normalize(meas_body, z_body) ||
        !adcs_vec3_normalize(ref_eci, r_eci)) {
        return false;
    }

    const float r_var = sigma_dir * sigma_dir;
    bool any_accepted = false;

    /*
     * Apply 3 sequential scalar updates, recomputing predicted body direction
     * v_pred = R(q)^T * r_eci after each scalar step for optimal nonlinearity.
     *
     * Jacobian for v_meas = v_pred + [v_pred]_x * delta_theta:
     *   row 0: [   0,   -vz,   vy, 0, 0, 0 ]
     *   row 1: [  vz,     0,  -vx, 0, 0, 0 ]
     *   row 2: [ -vy,    vx,    0, 0, 0, 0 ]
     */
    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        float v_pred[3];
        adcs_quat_rotate_i2b(kf->q, r_eci, v_pred);

        float h[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
        if (axis == 0U) {
            h[1] = -v_pred[2];
            h[2] =  v_pred[1];
        } else if (axis == 1U) {
            h[0] =  v_pred[2];
            h[2] = -v_pred[0];
        } else {
            h[0] = -v_pred[1];
            h[1] =  v_pred[0];
        }

        const float residual = z_body[axis] - v_pred[axis];
        if (scalar_joseph_update(kf, h, residual, r_var)) {
            any_accepted = true;
        }
    }

    if (any_accepted) {
        kf->triad_initialized = true;
        if (kf->update_count < UINT32_MAX) {
            ++kf->update_count;
        }
    }

    return any_accepted;
}

extern "C" bool adcs_mekf_update_sun_cosine(
    adcs_mekf_t *kf,
    const float sun_eci_unit[3],
    const float normal_body_unit[3],
    float measured_cosine,
    float sigma_cosine)
{
    if (!kf || !std::isfinite(measured_cosine) ||
        !std::isfinite(sigma_cosine) || sigma_cosine <= 0.0f ||
        measured_cosine < 0.0f || measured_cosine > 1.05f) {
        return false;
    }

    float s_eci[3], n_body[3];
    if (!adcs_vec3_normalize(sun_eci_unit, s_eci) ||
        !adcs_vec3_normalize(normal_body_unit, n_body)) {
        return false;
    }

    float s_pred[3];
    adcs_quat_rotate_i2b(kf->q, s_eci, s_pred);

    const float y_meas = (measured_cosine > 1.0f) ? 1.0f : measured_cosine;
    const float y_pred = adcs_vec3_dot(n_body, s_pred);

    /*
     * Scalar measurement model: y = n^T * (s_pred + [s_pred]_x * delta_theta)
     * Since n^T * (s_pred x dtheta) = (n x s_pred)^T * dtheta:
     *   H = [ (n x s_pred)^T,  0, 0, 0 ].
     */
    float n_cross_s[3];
    adcs_vec3_cross(n_body, s_pred, n_cross_s);
    const float h[6] = {
        n_cross_s[0], n_cross_s[1], n_cross_s[2],
        0.0f, 0.0f, 0.0f
    };

    const float residual = y_meas - y_pred;
    const bool accepted = scalar_joseph_update(
        kf, h, residual, sigma_cosine * sigma_cosine);

    if (accepted) {
        kf->triad_initialized = true;
        if (kf->update_count < UINT32_MAX) {
            ++kf->update_count;
        }
    }

    return accepted;
}

extern "C" bool adcs_css_reconstruct_sun_body_2ch(
    float cos0,
    float cos1,
    const float normal0[3],
    const float normal1[3],
    const float b_body_unit[3],
    const float b_eci_unit[3],
    const float s_eci_unit[3],
    float s_body_out[3])
{
    if (!s_body_out || !std::isfinite(cos0) || !std::isfinite(cos1) ||
        cos0 < 0.0f || cos1 < 0.0f) {
        return false;
    }

    float n0[3], n1[3], b_b[3], b_i[3], s_i[3];
    if (!adcs_vec3_normalize(normal0, n0) ||
        !adcs_vec3_normalize(normal1, n1) ||
        !adcs_vec3_normalize(b_body_unit, b_b) ||
        !adcs_vec3_normalize(b_eci_unit, b_i) ||
        !adcs_vec3_normalize(s_eci_unit, s_i)) {
        return false;
    }

    const float d = adcs_vec3_dot(n0, n1);
    const float denom = 1.0f - d * d;
    if (denom < 0.04f) { /* Normals nearly parallel. */
        return false;
    }

    const float c0 = (cos0 > 1.0f) ? 1.0f : cos0;
    const float c1 = (cos1 > 1.0f) ? 1.0f : cos1;
    const float alpha = (c0 - d * c1) / denom;
    const float beta = (c1 - d * c0) / denom;

    const float s_par[3] = {
        alpha * n0[0] + beta * n1[0],
        alpha * n0[1] + beta * n1[1],
        alpha * n0[2] + beta * n1[2]
    };
    const float s_par_norm2 = adcs_vec3_dot(s_par, s_par);
    if (!std::isfinite(s_par_norm2) || s_par_norm2 > 1.08f) {
        /* Physically inconsistent photodiode pair (noise or reflection). */
        return false;
    }

    const float gamma = (s_par_norm2 < 1.0f) ? std::sqrt(1.0f - s_par_norm2) : 0.0f;

    float u_perp_raw[3], u_perp[3];
    adcs_vec3_cross(n0, n1, u_perp_raw);
    if (!adcs_vec3_normalize(u_perp_raw, u_perp)) {
        return false;
    }

    const float s_pos[3] = {
        s_par[0] + gamma * u_perp[0],
        s_par[1] + gamma * u_perp[1],
        s_par[2] + gamma * u_perp[2]
    };
    const float s_neg[3] = {
        s_par[0] - gamma * u_perp[0],
        s_par[1] - gamma * u_perp[1],
        s_par[2] - gamma * u_perp[2]
    };

    const float target_dot = adcs_vec3_dot(b_i, s_i);
    const float err_pos = std::fabs(adcs_vec3_dot(b_b, s_pos) - target_dot);
    const float err_neg = std::fabs(adcs_vec3_dot(b_b, s_neg) - target_dot);

    const float best_err = (err_pos <= err_neg) ? err_pos : err_neg;
    const float margin = std::fabs(err_pos - err_neg);

    /* Require geometric consistency with B . S and clear disambiguation when gamma > 0.05. */
    if (best_err > 0.15f || (gamma > 0.05f && margin < 0.05f)) {
        return false;
    }

    const float *const chosen = (err_pos <= err_neg) ? s_pos : s_neg;
    return adcs_vec3_normalize(chosen, s_body_out);
}

extern "C" float adcs_mekf_attitude_sigma_deg(const adcs_mekf_t *kf)
{
    if (!kf) {
        return 180.0f;
    }
    const float avg_var = (kf->p[0][0] + kf->p[1][1] + kf->p[2][2]) / 3.0f;
    if (!std::isfinite(avg_var) || avg_var < 0.0f) {
        return 180.0f;
    }
    return std::sqrt(avg_var) * RAD_TO_DEG;
}

extern "C" bool adcs_mekf_is_converged(const adcs_mekf_t *kf)
{
    if (!kf || !kf->triad_initialized || kf->update_count == 0U) {
        return false;
    }
    return adcs_mekf_attitude_sigma_deg(kf) <= MEKF_CONVERGED_RMS_DEG;
}
