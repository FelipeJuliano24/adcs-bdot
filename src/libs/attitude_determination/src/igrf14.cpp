/*
 * igrf14.cpp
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

#include <attitude_determination/igrf14.h>

#include <cmath>
#include <cstdint>

namespace {

constexpr double NT_TO_TESLA = 1.0e-9;
constexpr double MIN_RADIUS_KM = 6000.0;
constexpr double MAX_RADIUS_KM = 100000.0;
constexpr double MIN_SIN_THETA = 1.0e-6;
constexpr double MIN_DT_YEARS = -5.0;
constexpr double MAX_DT_YEARS = 10.0;

struct igrf_coeff_t {
    float g;   /* 2025.0 main field g_n^m (nT) */
    float h;   /* 2025.0 main field h_n^m (nT) */
    float dg;  /* 2025-2030 secular variation dg_n^m/dt (nT/yr) */
    float dh;  /* 2025-2030 secular variation dh_n^m/dt (nT/yr) */
};

/*
 * Official IAGA IGRF-14 Gauss coefficients (epoch 2025.0 + SV 2025-2030),
 * degrees n = 1..8, order m = 0..n, packed in triangular order:
 *   index(n, m) = (n * (n + 1)) / 2 - 1 + m   (for n >= 1, 0 <= m <= n).
 * Total entries for N=8: (8 * 9) / 2 + 8 = 44 entries (704 bytes in Flash).
 */
constexpr igrf_coeff_t IGRF14_COEFFS[] = {
    /* n = 1 (m = 0..1) */
    { -29350.0f,     0.0f,  12.6f,   0.0f }, /* (1,0) */
    {  -1410.3f,  4545.5f,  10.0f, -21.5f }, /* (1,1) */

    /* n = 2 (m = 0..2) */
    {  -2556.2f,     0.0f, -11.2f,   0.0f }, /* (2,0) */
    {   2950.9f, -3133.6f,  -5.3f, -27.3f }, /* (2,1) */
    {   1648.7f,  -814.2f,  -8.3f, -11.1f }, /* (2,2) */

    /* n = 3 (m = 0..3) */
    {   1360.9f,     0.0f,  -1.5f,   0.0f }, /* (3,0) */
    {  -2404.2f,   -56.9f,  -4.4f,   3.8f }, /* (3,1) */
    {   1243.8f,   237.6f,   0.4f,  -0.2f }, /* (3,2) */
    {    453.4f,  -549.6f, -15.6f,  -3.9f }, /* (3,3) */

    /* n = 4 (m = 0..4) */
    {    894.7f,     0.0f,  -1.7f,   0.0f }, /* (4,0) */
    {    799.6f,   278.6f,  -2.3f,  -1.3f }, /* (4,1) */
    {     55.8f,  -134.0f,  -5.8f,   4.1f }, /* (4,2) */
    {   -281.1f,   212.0f,   5.4f,   1.6f }, /* (4,3) */
    {     12.0f,  -375.4f,  -6.8f,  -4.1f }, /* (4,4) */

    /* n = 5 (m = 0..5) */
    {   -232.9f,     0.0f,   0.6f,   0.0f }, /* (5,0) */
    {    369.0f,    45.3f,   1.3f,  -0.5f }, /* (5,1) */
    {    187.2f,   220.0f,   0.0f,   2.1f }, /* (5,2) */
    {   -138.7f,  -122.9f,   0.7f,   0.5f }, /* (5,3) */
    {   -141.9f,    42.9f,   2.3f,   1.7f }, /* (5,4) */
    {     20.9f,   106.2f,   1.0f,   1.9f }, /* (5,5) */

    /* n = 6 (m = 0..6) */
    {     64.3f,     0.0f,  -0.2f,   0.0f }, /* (6,0) */
    {     63.8f,   -18.4f,  -0.3f,   0.3f }, /* (6,1) */
    {     76.7f,    16.8f,   0.8f,  -1.6f }, /* (6,2) */
    {   -115.7f,    48.9f,   1.2f,  -0.4f }, /* (6,3) */
    {    -40.9f,   -59.8f,  -0.8f,   0.8f }, /* (6,4) */
    {     14.9f,    10.9f,   0.4f,   0.7f }, /* (6,5) */
    {    -60.8f,    72.8f,   0.9f,   0.9f }, /* (6,6) */

    /* n = 7 (m = 0..7) */
    {     79.6f,     0.0f,  -0.1f,   0.0f }, /* (7,0) */
    {    -76.9f,   -48.9f,  -0.1f,   0.6f }, /* (7,1) */
    {     -8.8f,   -14.4f,  -0.1f,   0.5f }, /* (7,2) */
    {     59.3f,    -1.0f,   0.5f,  -0.7f }, /* (7,3) */
    {     15.8f,    23.5f,  -0.1f,   0.0f }, /* (7,4) */
    {      2.5f,    -7.4f,  -0.8f,  -0.9f }, /* (7,5) */
    {    -11.2f,   -25.1f,  -0.8f,   0.5f }, /* (7,6) */
    {     14.3f,    -2.2f,   0.9f,  -0.3f }, /* (7,7) */

    /* n = 8 (m = 0..8) */
    {     23.1f,     0.0f,  -0.1f,   0.0f }, /* (8,0) */
    {     10.9f,     7.2f,   0.2f,  -0.3f }, /* (8,1) */
    {    -17.5f,   -12.6f,   0.0f,   0.4f }, /* (8,2) */
    {      2.0f,    11.5f,   0.4f,  -0.3f }, /* (8,3) */
    {    -21.8f,    -9.7f,  -0.1f,   0.4f }, /* (8,4) */
    {     16.9f,    12.7f,   0.3f,  -0.5f }, /* (8,5) */
    {     14.9f,     0.7f,   0.1f,  -0.6f }, /* (8,6) */
    {    -16.8f,    -5.2f,   0.0f,   0.3f }, /* (8,7) */
    {      1.0f,     3.9f,   0.3f,   0.2f }  /* (8,8) */
};

static_assert(
    sizeof(IGRF14_COEFFS) / sizeof(IGRF14_COEFFS[0]) ==
        ((IGRF14_MAX_DEGREE + 1U) * (IGRF14_MAX_DEGREE + 2U)) / 2U - 1U,
    "IGRF-14 table size must match triangular degree N=8");

inline uint32_t coeff_index(uint32_t n, uint32_t m)
{
    return (n * (n + 1U)) / 2U - 1U + m;
}

} // namespace

extern "C" bool igrf14_compute_ecef_tesla(
    const double r_ecef_km[3],
    double decimal_year,
    float b_ecef_tesla_out[3])
{
    if (!r_ecef_km || !b_ecef_tesla_out ||
        !std::isfinite(r_ecef_km[0]) ||
        !std::isfinite(r_ecef_km[1]) ||
        !std::isfinite(r_ecef_km[2]) ||
        !std::isfinite(decimal_year)) {
        return false;
    }

    const double x = r_ecef_km[0];
    const double y = r_ecef_km[1];
    const double z = r_ecef_km[2];
    const double r = std::sqrt(x * x + y * y + z * z);

    if (!std::isfinite(r) || r < MIN_RADIUS_KM || r > MAX_RADIUS_KM) {
        return false;
    }

    /* Clamp secular variation horizon to stay numerically well-behaved. */
    double dt_years = decimal_year - IGRF14_EPOCH_YEAR;
    if (dt_years < MIN_DT_YEARS) {
        dt_years = MIN_DT_YEARS;
    } else if (dt_years > MAX_DT_YEARS) {
        dt_years = MAX_DT_YEARS;
    }

    const double cos_theta = z / r;
    const double rho = std::sqrt(x * x + y * y);
    double sin_theta = rho / r;
    if (sin_theta < MIN_SIN_THETA) {
        sin_theta = MIN_SIN_THETA;
    }

    const double phi = (rho > 1.0e-9) ? std::atan2(y, x) : 0.0;
    const double cos_phi = std::cos(phi);
    const double sin_phi = std::sin(phi);

    /* Precompute cos(m*phi) and sin(m*phi) via angle-addition recurrence. */
    double cos_mphi[IGRF14_MAX_DEGREE + 1U];
    double sin_mphi[IGRF14_MAX_DEGREE + 1U];
    cos_mphi[0] = 1.0;
    sin_mphi[0] = 0.0;
    for (uint32_t m = 1U; m <= IGRF14_MAX_DEGREE; ++m) {
        cos_mphi[m] = cos_mphi[m - 1U] * cos_phi - sin_mphi[m - 1U] * sin_phi;
        sin_mphi[m] = sin_mphi[m - 1U] * cos_phi + cos_mphi[m - 1U] * sin_phi;
    }

    /*
     * Schmidt quasi-normalized associated Legendre functions P_n^m(cos theta)
     * and derivatives dP_n^m / d(theta).
     */
    double p[IGRF14_MAX_DEGREE + 1U][IGRF14_MAX_DEGREE + 1U] = {};
    double dp[IGRF14_MAX_DEGREE + 1U][IGRF14_MAX_DEGREE + 1U] = {};
    p[0][0] = 1.0;
    dp[0][0] = 0.0;

    const double a_over_r = IGRF14_REF_RADIUS_KM / r;
    double ar_pow = a_over_r * a_over_r; /* Starts at (a/r)^2; multiplied per n -> (a/r)^(n+2). */

    double br_nt = 0.0;
    double btheta_nt = 0.0;
    double bphi_nt = 0.0;

    for (uint32_t n = 1U; n <= IGRF14_MAX_DEGREE; ++n) {
        ar_pow *= a_over_r; /* Now equals (a/r)^(n+2). */

        /* Diagonal term m = n. */
        const double diag_scale = (n == 1U)
            ? 1.0
            : std::sqrt(static_cast<double>(2U * n - 1U) / static_cast<double>(2U * n));
        p[n][n] = diag_scale * sin_theta * p[n - 1U][n - 1U];
        dp[n][n] = diag_scale *
            (sin_theta * dp[n - 1U][n - 1U] + cos_theta * p[n - 1U][n - 1U]);

        /* Off-diagonal terms m = 0 .. n-1. */
        for (uint32_t m = 0U; m < n; ++m) {
            const double denom = std::sqrt(static_cast<double>(n * n - m * m));
            const double k1 = static_cast<double>(2U * n - 1U) / denom;
            double p_val = k1 * cos_theta * p[n - 1U][m];
            double dp_val = k1 * (cos_theta * dp[n - 1U][m] - sin_theta * p[n - 1U][m]);

            if (n >= 2U && m <= n - 2U) {
                const double k2 =
                    std::sqrt(static_cast<double>((n - 1U) * (n - 1U) - m * m)) / denom;
                p_val -= k2 * p[n - 2U][m];
                dp_val -= k2 * dp[n - 2U][m];
            }

            p[n][m] = p_val;
            dp[n][m] = dp_val;
        }

        double sum_r = 0.0;
        double sum_theta = 0.0;
        double sum_phi = 0.0;

        for (uint32_t m = 0U; m <= n; ++m) {
            const igrf_coeff_t &c = IGRF14_COEFFS[coeff_index(n, m)];
            const double gnm = static_cast<double>(c.g) + static_cast<double>(c.dg) * dt_years;
            const double hnm = static_cast<double>(c.h) + static_cast<double>(c.dh) * dt_years;

            const double term = gnm * cos_mphi[m] + hnm * sin_mphi[m];
            sum_r += term * p[n][m];
            sum_theta += term * dp[n][m];

            if (m > 0U) {
                const double dterm_dphi = gnm * sin_mphi[m] - hnm * cos_mphi[m];
                sum_phi += static_cast<double>(m) * dterm_dphi * p[n][m];
            }
        }

        br_nt += static_cast<double>(n + 1U) * ar_pow * sum_r;
        btheta_nt -= ar_pow * sum_theta;
        bphi_nt += (ar_pow / sin_theta) * sum_phi;
    }

    /* Spherical (Br, Btheta, Bphi) -> ECEF Cartesian (Tesla). */
    const double bx_nt =
        br_nt * sin_theta * cos_phi +
        btheta_nt * cos_theta * cos_phi -
        bphi_nt * sin_phi;
    const double by_nt =
        br_nt * sin_theta * sin_phi +
        btheta_nt * cos_theta * sin_phi +
        bphi_nt * cos_phi;
    const double bz_nt =
        br_nt * cos_theta -
        btheta_nt * sin_theta;

    const float bx = static_cast<float>(bx_nt * NT_TO_TESLA);
    const float by = static_cast<float>(by_nt * NT_TO_TESLA);
    const float bz = static_cast<float>(bz_nt * NT_TO_TESLA);

    if (!std::isfinite(bx) || !std::isfinite(by) || !std::isfinite(bz)) {
        return false;
    }

    b_ecef_tesla_out[0] = bx;
    b_ecef_tesla_out[1] = by;
    b_ecef_tesla_out[2] = bz;
    return true;
}

extern "C" bool igrf14_compute_eci_tesla(
    const double r_eci_km[3],
    double gmst_rad,
    double decimal_year,
    float b_eci_tesla_out[3])
{
    if (!r_eci_km || !b_eci_tesla_out ||
        !std::isfinite(r_eci_km[0]) ||
        !std::isfinite(r_eci_km[1]) ||
        !std::isfinite(r_eci_km[2]) ||
        !std::isfinite(gmst_rad) ||
        !std::isfinite(decimal_year)) {
        return false;
    }

    const double cg = std::cos(gmst_rad);
    const double sg = std::sin(gmst_rad);

    /* ECI -> ECEF: R_z(+gmst). */
    const double r_ecef_km[3] = {
         r_eci_km[0] * cg + r_eci_km[1] * sg,
        -r_eci_km[0] * sg + r_eci_km[1] * cg,
         r_eci_km[2]
    };

    float b_ecef[3] = {0.0f, 0.0f, 0.0f};
    if (!igrf14_compute_ecef_tesla(r_ecef_km, decimal_year, b_ecef)) {
        return false;
    }

    /* ECEF -> ECI: R_z(-gmst). */
    const float bx_eci = static_cast<float>(
        static_cast<double>(b_ecef[0]) * cg - static_cast<double>(b_ecef[1]) * sg);
    const float by_eci = static_cast<float>(
        static_cast<double>(b_ecef[0]) * sg + static_cast<double>(b_ecef[1]) * cg);
    const float bz_eci = b_ecef[2];

    if (!std::isfinite(bx_eci) || !std::isfinite(by_eci) || !std::isfinite(bz_eci)) {
        return false;
    }

    b_eci_tesla_out[0] = bx_eci;
    b_eci_tesla_out[1] = by_eci;
    b_eci_tesla_out[2] = bz_eci;
    return true;
}
