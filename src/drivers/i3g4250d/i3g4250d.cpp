/*
 * i3g4250d.cpp
 *
 * Copyright (C) 2026, SpaceLab.
 *
 * This file is part of ACS B-DOT.
 *
 * ACS B-DOT is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * ACS B-DOT is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with ACS B-DOT. If not, see <http://www.gnu.org/licenses/>.
 *
 */

/**
 * \brief STMicroelectronics I3G4250D gyroscope driver with FDIR supervision.
 *
 * Official datasheet reference: STMicroelectronics DS10938 - Rev 3 (Oct 2024):
 *   - SPI burst read bit 7 = RW (1), bit 6 = MS (1 auto-increment), pp. 18-19.
 *   - WHO_AM_I (0x0F) = 0xD3 (p. 23).
 *   - CTRL_REG1 (0x20) = 0x0F (ODR 100 Hz, BW 12.5 Hz, PD=1, X/Y/Z enabled).
 *   - CTRL_REG4 (0x23) = 0x00 (bit 7 MUST be 0, +/-245 dps, LE, 4-wire SPI).
 *   - CTRL_REG5 (0x24) = 0x80 (BOOT: reload factory calibration on recovery).
 *   - STATUS_REG (0x27) bit 3 ZYXDA indicates fresh angular rate sample.
 *   - Multi-SPI mode lock sequence (p. 21, Section 5.2.3) selectable via
 *     I3G4250D_MULTI_SPI_LOCK.
 */

#include "i3g4250d.h"

#include <cmath>
#include <rtems.h>

#include "../spi_commons.h"

namespace {

constexpr uint8_t SPI_READ_AUTO_INC_FLAGS = 0x80U | 0x40U;

bool gyro_initialised = false;
bool gyro_healthy = false;
uint32_t reads_since_health_check = 0U;
uint32_t reinit_backoff_counter = 0U;
uint32_t no_drdy_count = 0U;
uint32_t stuck_sample_count = 0U;
bool has_previous_raw = false;
int16_t previous_raw[3] = {0, 0, 0};

float cached_gyro_dps[3] = {0.0f, 0.0f, 0.0f};
bool has_cached_gyro = false;

void update_cached_gyro(float gx, float gy, float gz, bool valid)
{
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    if (valid) {
        cached_gyro_dps[0] = gx;
        cached_gyro_dps[1] = gy;
        cached_gyro_dps[2] = gz;
    }
    has_cached_gyro = valid;
    gyro_healthy = valid;
    rtems_interrupt_enable(level);
}

void reset_fdir_counters()
{
    reads_since_health_check = 0U;
    no_drdy_count = 0U;
    stuck_sample_count = 0U;
    has_previous_raw = false;
}

void mark_sensor_fault(bool immediate_retry)
{
    gyro_initialised = false;
    reset_fdir_counters();
    reinit_backoff_counter = immediate_retry ? 0U : I3G4250D_REINIT_BACKOFF_CALLS;
    update_cached_gyro(0.0f, 0.0f, 0.0f, false);
}

bool check_sensor_registers()
{
    const uint8_t wia = spi_read_register(I3G4250D_WHO_AM_I);
    if (wia != I3G4250D_WHO_AM_I_VALUE) {
        return false;
    }

    const uint8_t ctrl1 = spi_read_register(I3G4250D_CTRL_REG1);
    if (ctrl1 != I3G4250D_CTRL_REG1_NORMAL) {
        return false;
    }

    const uint8_t ctrl4 = spi_read_register(I3G4250D_CTRL_REG4);
    return ctrl4 == I3G4250D_CTRL_REG4_245DPS;
}

int configure_sensor(bool perform_memory_boot)
{
    if (spi_fd < 0) {
        return -1;
    }

#ifdef I3G4250D_MULTI_SPI_LOCK
    /* DS10938 Section 5.2.3 (p. 21): lock SPI mode on shared SPI buses. */
    const uint8_t reg05 = spi_read_register(0x05U);
    spi_write_register(0x05U, static_cast<uint8_t>(reg05 | 0x20U));
#endif

    if (spi_read_register(I3G4250D_WHO_AM_I) != I3G4250D_WHO_AM_I_VALUE) {
        return -1;
    }

    if (perform_memory_boot) {
        /* DS10938 Table 32-33 (p. 27): reboot internal calibration memory. */
        spi_write_register(I3G4250D_CTRL_REG5, I3G4250D_CTRL_REG5_BOOT);
        (void) rtems_task_wake_after(2U);
    }

    /* Configure ODR 100 Hz, Cut-off 12.5 Hz, Normal mode, X/Y/Z enabled. */
    spi_write_register(I3G4250D_CTRL_REG1, I3G4250D_CTRL_REG1_NORMAL);

    /* Configure +/-245 dps, little-endian, 4-wire SPI (bit 7 MUST be 0). */
    spi_write_register(I3G4250D_CTRL_REG4, I3G4250D_CTRL_REG4_245DPS);

    /* Read back configuration to confirm SPI writes took effect. */
    if (!check_sensor_registers()) {
        return -1;
    }

    return 0;
}

} // namespace

extern "C" bool gyro_i3g4250d_parse_raw_dps(
    const uint8_t raw[6],
    float *gx,
    float *gy,
    float *gz)
{
    if (!raw || !gx || !gy || !gz) {
        return false;
    }

    const int16_t raw_x = static_cast<int16_t>(
        (static_cast<uint16_t>(raw[1]) << 8U) | raw[0]);
    const int16_t raw_y = static_cast<int16_t>(
        (static_cast<uint16_t>(raw[3]) << 8U) | raw[2]);
    const int16_t raw_z = static_cast<int16_t>(
        (static_cast<uint16_t>(raw[5]) << 8U) | raw[4]);

    const float fx = static_cast<float>(raw_x) * SENSITIVITY_245DPS;
    const float fy = static_cast<float>(raw_y) * SENSITIVITY_245DPS;
    const float fz = static_cast<float>(raw_z) * SENSITIVITY_245DPS;

    if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(fz)) {
        return false;
    }

    *gx = fx;
    *gy = fy;
    *gz = fz;
    return true;
}

extern "C" int gyro_i3g4250d_init(void)
{
    reset_fdir_counters();
    reinit_backoff_counter = 0U;

    if (configure_sensor(false) != 0) {
        gyro_initialised = false;
        update_cached_gyro(0.0f, 0.0f, 0.0f, false);
        return -1;
    }

    gyro_initialised = true;
    gyro_healthy = true;
    return 0;
}

extern "C" bool gyro_i3g4250d_read_dps(float *gx, float *gy, float *gz)
{
    if (!gx || !gy || !gz) {
        return false;
    }

    if (!gyro_initialised) {
        if (reinit_backoff_counter > 0U) {
            --reinit_backoff_counter;
            return false;
        }
        if (configure_sensor(true) != 0) {
            mark_sensor_fault(false);
            return false;
        }
        gyro_initialised = true;
        gyro_healthy = true;
        reset_fdir_counters();
    }

    /* Periodic register check catches SEU resets back to power-down (PD=0). */
    ++reads_since_health_check;
    if (reads_since_health_check >= I3G4250D_HEALTH_CHECK_INTERVAL) {
        reads_since_health_check = 0U;
        if (!check_sensor_registers()) {
            mark_sensor_fault(true);
            return false;
        }
    }

    /*
     * Single 7-byte SPI burst read: STATUS_REG (0x27) + OUT_X_L..OUT_Z_H (0x28..0x2D).
     * Reading STATUS_REG alongside data detects disconnected MISO (0x00/0xFF)
     * or halted conversions (ZYXDA = 0) before zero readings can trigger a
     * false DETUMBLED state in bdot_task.
     */
    uint8_t burst[7] = {};
    if (spi_read_multiple_registers(
            static_cast<uint8_t>(I3G4250D_STATUS_REG | SPI_READ_AUTO_INC_FLAGS),
            burst,
            sizeof(burst)) != 0) {
        mark_sensor_fault(false);
        return false;
    }

    const uint8_t status_reg = burst[0];
    if (status_reg == 0xFFU || (status_reg & I3G4250D_STATUS_ZYXDA) == 0U) {
        ++no_drdy_count;
        if (no_drdy_count >= I3G4250D_NO_DRDY_LIMIT) {
            mark_sensor_fault(false);
            return false;
        }
        /* Wait for fresh sample if cache exists; otherwise signal error. */
        return gyro_i3g4250d_get_last_dps(gx, gy, gz);
    }
    no_drdy_count = 0U;

    const int16_t raw_x = static_cast<int16_t>(
        (static_cast<uint16_t>(burst[2]) << 8U) | burst[1]);
    const int16_t raw_y = static_cast<int16_t>(
        (static_cast<uint16_t>(burst[4]) << 8U) | burst[3]);
    const int16_t raw_z = static_cast<int16_t>(
        (static_cast<uint16_t>(burst[6]) << 8U) | burst[5]);

    /*
     * Stuck-sensor detector: real MEMS rate noise (0.03 dps/sqrt(Hz)) ensures
     * healthy raw tuples fluctuate.  Repeated identical tuples (especially all
     * zeros or all 0xFF) indicate a frozen ADC or dead SPI MISO line.
     */
    if (has_previous_raw &&
        raw_x == previous_raw[0] &&
        raw_y == previous_raw[1] &&
        raw_z == previous_raw[2]) {
        ++stuck_sample_count;
        if (stuck_sample_count >= I3G4250D_STUCK_SAMPLE_LIMIT) {
            mark_sensor_fault(false);
            return false;
        }
    } else {
        previous_raw[0] = raw_x;
        previous_raw[1] = raw_y;
        previous_raw[2] = raw_z;
        has_previous_raw = true;
        stuck_sample_count = 0U;
    }

    float fx = 0.0f;
    float fy = 0.0f;
    float fz = 0.0f;
    if (!gyro_i3g4250d_parse_raw_dps(&burst[1], &fx, &fy, &fz)) {
        mark_sensor_fault(false);
        return false;
    }

    *gx = fx;
    *gy = fy;
    *gz = fz;
    update_cached_gyro(fx, fy, fz, true);
    return true;
}

extern "C" bool gyro_i3g4250d_get_last_dps(float *gx, float *gy, float *gz)
{
    if (!gx || !gy || !gz) {
        return false;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    const bool valid = has_cached_gyro && gyro_healthy;
    if (valid) {
        *gx = cached_gyro_dps[0];
        *gy = cached_gyro_dps[1];
        *gz = cached_gyro_dps[2];
    } else {
        *gx = 0.0f;
        *gy = 0.0f;
        *gz = 0.0f;
    }
    rtems_interrupt_enable(level);
    return valid;
}

extern "C" bool gyro_i3g4250d_is_healthy(void)
{
    return gyro_healthy;
}