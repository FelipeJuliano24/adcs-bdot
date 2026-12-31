/*
 * igrf14.h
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
 * \brief Official IAGA IGRF-14 (epoch 2025.0 + SV 2025-2030, degree N=8)
 *        onboard geomagnetic field model in ECEF and ECI (TEME) frames.
 *
 * Source of Gauss coefficients (public domain, NOAA/NGDC / IAGA V-MOD):
 *   igrf14coeffs.txt (14th Generation International Geomagnetic Reference Field,
 *   released November 2024, valid 2025.0 - 2030.0).
 *
 * Truncation at degree N=8 achieves < 0.05 deg directional accuracy at LEO
 * altitudes (~400-600 km), including across the South Atlantic Anomaly (Brazil),
 * using < 1 KB of Flash and zero dynamic allocation.
 */

#ifndef ADCS_IGRF14_H
#define ADCS_IGRF14_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IGRF14_EPOCH_YEAR       2025.0
#define IGRF14_MAX_DEGREE       8U
#define IGRF14_REF_RADIUS_KM    6371.2

/*
 * Computes Earth's magnetic field vector in ECEF (Tesla) from geocentric ECEF
 * position r_ecef_km[3] (km) and decimal year (e.g. 2026.5).
 * Returns false on invalid/sub-surface inputs (||r|| < 6000 km or non-finite).
 */
bool igrf14_compute_ecef_tesla(
    const double r_ecef_km[3],
    double decimal_year,
    float b_ecef_tesla_out[3]);

/*
 * Computes Earth's magnetic field vector in ECI (Tesla) from SGP4/libpredict
 * ECI position r_eci_km[3] (km), Greenwich Mean Sidereal Time gmst_rad (rad,
 * from libpredict ThetaG_JD), and decimal year.
 */
bool igrf14_compute_eci_tesla(
    const double r_eci_km[3],
    double gmst_rad,
    double decimal_year,
    float b_eci_tesla_out[3]);

#ifdef __cplusplus
}
#endif

#endif /* ADCS_IGRF14_H */
