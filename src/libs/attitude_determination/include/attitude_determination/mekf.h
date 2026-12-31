/*
 * mekf.h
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
 * \brief 6-State Multiplicative Extended Kalman Filter (MEKF) for CubeSat
 *        3-axis attitude and gyroscope bias estimation.
 *
 * State:
 *   - Nominal quaternion: q_B2I = [qw, qx, qy, qz] (Hamilton scalar-first)
 *   - Gyroscope bias:     b_g   = [bx, by, bz] (rad/s)
 *   - Error covariance:   P[6][6] over [delta_theta (rad), delta_b_g (rad/s)]
 *
 * Sensor fusion:
 *   1. Prediction (10 Hz): ST A3G4250D 3-axis gyro (bias-corrected, exact exp map)
 *   2. Vector update:      HMC100x 3-axis magnetometer vs IGRF-14 ECI reference
 *   3. Scalar updates:     2-channel Coarse Sun Sensor (U23 ADS1257) cosines
 *                          vs libpredict ECI Sun direction (when not eclipsed)
 *
 * All measurement updates use sequential scalar Joseph-form covariance updates
 * with Mahalanobis innovation gating (zero dynamic memory, no 3x3 inversion).
 */

#ifndef ADCS_MEKF_H
#define ADCS_MEKF_H

#include <stdbool.h>
#include <stdint.h>

/* Provisional MEKF tuning parameters (override via -D after bench calibration). */
#ifndef MEKF_GYRO_NOISE_RAD_S_SQRT_HZ
#define MEKF_GYRO_NOISE_RAD_S_SQRT_HZ      1.5e-3f  /* ~0.086 deg/s/sqrt(Hz) conservative A3G4250D */
#endif

#ifndef MEKF_GYRO_BIAS_RW_RAD_S2_SQRT_HZ
#define MEKF_GYRO_BIAS_RW_RAD_S2_SQRT_HZ   2.0e-5f  /* rad/s^2/sqrt(Hz) bias drift */
#endif

#ifndef MEKF_MAG_DIR_SIGMA
#define MEKF_MAG_DIR_SIGMA                 0.035f   /* ~2.0 deg unit-vector 1-sigma */
#endif

#ifndef MEKF_CSS_COSINE_SIGMA
#define MEKF_CSS_COSINE_SIGMA              0.050f   /* ~2.9 deg cosine 1-sigma */
#endif

#ifndef MEKF_INIT_ATT_SIGMA_RAD
#define MEKF_INIT_ATT_SIGMA_RAD            1.05f    /* ~60 deg initial attitude uncertainty */
#endif

#ifndef MEKF_TRIAD_ATT_SIGMA_RAD
#define MEKF_TRIAD_ATT_SIGMA_RAD           0.18f    /* ~10 deg post-TRIAD attitude uncertainty */
#endif

#ifndef MEKF_INIT_BIAS_SIGMA_RAD_S
#define MEKF_INIT_BIAS_SIGMA_RAD_S         0.0873f  /* 5.0 dps initial bias uncertainty */
#endif

#ifndef MEKF_MAX_GYRO_BIAS_RAD_S
#define MEKF_MAX_GYRO_BIAS_RAD_S           0.3491f  /* +/-20 dps clamp (A3G4250D zero-rate max) */
#endif

#ifndef MEKF_CONVERGED_RMS_DEG
#define MEKF_CONVERGED_RMS_DEG             8.0f     /* 1-sigma RMS threshold for converged lock */
#endif

/* Provisional 2-channel Coarse Sun Sensor calibration (override via -D). */
#ifndef ADCS_CSS_VMAX_VOLTS
#define ADCS_CSS_VMAX_VOLTS                3.30f    /* Peak full-sun voltage (V) */
#endif

#ifndef ADCS_CSS_DARK_VOLTS
#define ADCS_CSS_DARK_VOLTS                0.15f    /* Minimum illuminated voltage (V) */
#endif

/*
 * Provisional unit mounting normals of the 2 CSS photodiodes on J5 (AIN0/AIN1).
 * Default: tilted 45 deg pyramid pair (+X/+Z and +Y/+Z) so both channels see
 * sunlight simultaneously across the +Z hemisphere.
 */
#ifndef ADCS_CSS_NORMAL_0_X
#define ADCS_CSS_NORMAL_0_X                0.70710678f
#define ADCS_CSS_NORMAL_0_Y                0.0f
#define ADCS_CSS_NORMAL_0_Z                0.70710678f
#endif

#ifndef ADCS_CSS_NORMAL_1_X
#define ADCS_CSS_NORMAL_1_X                0.0f
#define ADCS_CSS_NORMAL_1_Y                0.70710678f
#define ADCS_CSS_NORMAL_1_Z                0.70710678f
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float q[4];                 /* Estimated attitude quaternion q_B2I [w, x, y, z] */
    float gyro_bias_rad_s[3];   /* Estimated gyroscope bias (rad/s) */
    float p[6][6];              /* Symmetric 6x6 error covariance */
    uint32_t update_count;      /* Accepted measurement updates since last reset */
    bool triad_initialized;     /* True once coarse TRIAD or first update succeeded */
} adcs_mekf_t;

/* Resets MEKF to identity quaternion, zero gyro bias, and initial covariance. */
void adcs_mekf_init(adcs_mekf_t *kf);

/* Initializes quaternion directly from TRIAD and sets post-TRIAD covariance. */
bool adcs_mekf_set_coarse_attitude(adcs_mekf_t *kf, const float q_b2i[4]);

/*
 * Propagates nominal quaternion and 6x6 error covariance using raw gyro rate
 * omega_meas_rad_s[3] (rad/s) over time step dt_s (seconds).
 * Writes bias-corrected angular rate to omega_corr_out (if non-null).
 */
bool adcs_mekf_predict(
    adcs_mekf_t *kf,
    const float omega_meas_rad_s[3],
    float dt_s,
    float omega_corr_out[3]);

/*
 * Applies a 3-axis unit-vector measurement update (e.g. magnetometer b_body vs
 * IGRF b_eci) using 3 sequential scalar Joseph-form updates with innovation gating.
 * Returns true if at least one component update was accepted.
 */
bool adcs_mekf_update_vector(
    adcs_mekf_t *kf,
    const float meas_body[3],
    const float ref_eci[3],
    float sigma_dir);

/*
 * Applies a single scalar photodiode cosine update:
 *   y_meas = clamp(v_ch / V_max, 0, 1)  vs  y_pred = normal_body . (R(q)^T * s_eci).
 * Returns true if the measurement was accepted.
 */
bool adcs_mekf_update_sun_cosine(
    adcs_mekf_t *kf,
    const float sun_eci_unit[3],
    const float normal_body_unit[3],
    float measured_cosine,
    float sigma_cosine);

/*
 * Reconstructs a 3D unit Sun vector in the body frame from 2 illuminated CSS
 * channels (c0, c1) with known unit normals (n0, n1), using the magnetometer
 * dot-product invariant (b_body . s_body == b_eci . s_eci) to resolve the +/-
 * sign ambiguity across the (n0, n1) plane for TRIAD cold-start initialization.
 */
bool adcs_css_reconstruct_sun_body_2ch(
    float cos0,
    float cos1,
    const float normal0[3],
    const float normal1[3],
    const float b_body_unit[3],
    const float b_eci_unit[3],
    const float s_eci_unit[3],
    float s_body_out[3]);

/* Computes 1-sigma RMS attitude uncertainty in degrees from tr(P_theta)/3. */
float adcs_mekf_attitude_sigma_deg(const adcs_mekf_t *kf);

/* Returns true if MEKF has valid updates and 1-sigma RMS <= MEKF_CONVERGED_RMS_DEG. */
bool adcs_mekf_is_converged(const adcs_mekf_t *kf);

#ifdef __cplusplus
}
#endif

#endif /* ADCS_MEKF_H */
