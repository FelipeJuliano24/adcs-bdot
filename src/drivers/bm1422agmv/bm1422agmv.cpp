/*
 * bm1422agmv.cpp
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
 * \brief ROHM BM1422AGMV-ZE2 3-Axis Magnetometer driver implementation.
 *
 * Reference: ROHM BM1422AGMV Datasheet (TSZ02201-0M2M0F916070-1-2, Rev.001):
 *   - Slave address 0x0E when ADDR = GND (p. 10)
 *   - WIA (0x0F) = 0x41 (p. 12)
 *   - Startup / Single Mode sequence (pp. 15, 17):
 *       Step 1: CNTL1 (0x1B) = 0xC2 (PC1=1, OUT_BIT=1 14-bit, RST_LV=0, FS1=1)
 *       Wait > 0.1 ms (p. 15)
 *       CNTL4 (0x5C, 0x5D) = 0x00, 0x00 (sets RSTB_LV=1 to release logic reset)
 *       Step 2: CNTL2 (0x1C) = 0x0C (DREN=1, DRP=1)
 *       AVE_A (0x40) = 0x00 (4x averaging, Tms = 0.5 ms typ)
 *       Step 4: CNTL3 (0x1D) = 0x40 (FORCE=1)
 *       Wait STA1 (0x18) bit 6 RD_DRDY == 1
 *       Step 5: Burst-read DATAX..DATAZ (0x10..0x15), signed 16-bit LE
 *   - Sensitivity: 0.042 uT/LSB (4.2e-8 T/LSB, pp. 1, 6, 8)
 */

#include "bm1422agmv.h"

#include <cmath>
#include <rtems.h>

#include "../i2c_commons.h"
#include "../../rtems/tasks/bdot_task.h"

namespace {

/* Single-mode 14-bit configuration byte (Datasheet p. 17). */
constexpr uint8_t BM1422AGMV_CNTL1_SINGLE_14BIT =
    BM1422AGMV_CNTL1_PC1 | BM1422AGMV_CNTL1_OUT_14B | BM1422AGMV_CNTL1_FS1;

constexpr uint8_t BM1422AGMV_CNTL2_DRDY_HIGH =
    BM1422AGMV_CNTL2_DREN | BM1422AGMV_CNTL2_DRP;

/* 14-bit signed output limits per Datasheet p. 12 (-8192..+8191). */
constexpr int16_t BM1422AGMV_RAW_14B_MIN = -8192;
constexpr int16_t BM1422AGMV_RAW_14B_MAX = 8191;

/* Maximum wait for RD_DRDY (Tms = 0.5 ms typ -> 10 ms timeout gives 20x margin). */
constexpr rtems_interval BM1422AGMV_DRDY_TIMEOUT_TICKS = 10U;

/* Health-check cadence (reads) and throttled re-init backoff (failed reads). */
constexpr uint32_t BM1422AGMV_HEALTH_CHECK_INTERVAL = 50U;
constexpr uint32_t BM1422AGMV_REINIT_BACKOFF_CALLS = 10U;

bool sensor_initialised = false;
bool sensor_healthy = false;
uint32_t reads_since_health_check = 0U;
uint32_t reinit_backoff_counter = 0U;

float cached_bfield_tesla[3] = {0.0f, 0.0f, 0.0f};
bool has_cached_bfield = false;

void update_cached_bfield(float bx, float by, float bz, bool valid)
{
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    if (valid) {
        cached_bfield_tesla[0] = bx;
        cached_bfield_tesla[1] = by;
        cached_bfield_tesla[2] = bz;
    }
    has_cached_bfield = valid;
    sensor_healthy = valid;
    rtems_interrupt_enable(level);
}

bool check_sensor_registers()
{
    uint8_t wia = 0U;
    uint8_t cntl1 = 0U;

    if (!i2c_read_register(BM1422AGMV_I2C_ADDR, BM1422AGMV_REG_WIA, &wia) ||
        wia != BM1422AGMV_WIA_VALUE) {
        return false;
    }

    if (!i2c_read_register(BM1422AGMV_I2C_ADDR, BM1422AGMV_REG_CNTL1, &cntl1)) {
        return false;
    }

    /* Verify active, 14-bit, reset released, and single-mode bits stayed intact. */
    constexpr uint8_t EXPECTED_MASK =
        BM1422AGMV_CNTL1_PC1 |
        BM1422AGMV_CNTL1_OUT_14B |
        BM1422AGMV_CNTL1_RST_LV |
        BM1422AGMV_CNTL1_FS1;
    return (cntl1 & EXPECTED_MASK) == BM1422AGMV_CNTL1_SINGLE_14BIT;
}

bool wait_data_ready()
{
    const rtems_interval start = rtems_clock_get_ticks_since_boot();

    while (true) {
        uint8_t sta1 = 0U;
        if (!i2c_read_register(BM1422AGMV_I2C_ADDR, BM1422AGMV_REG_STA1, &sta1)) {
            return false;
        }
        if ((sta1 & BM1422AGMV_STA1_RD_DRDY) != 0U) {
            return true;
        }
        if ((rtems_clock_get_ticks_since_boot() - start) >=
            BM1422AGMV_DRDY_TIMEOUT_TICKS) {
            return false;
        }
        (void) rtems_task_wake_after(1U);
    }
}

} // namespace

extern "C" bool bm1422agmv_parse_raw_tesla(
    const uint8_t raw[6],
    float *bx,
    float *by,
    float *bz)
{
    if (!raw || !bx || !by || !bz) {
        return false;
    }

    const int16_t raw_x = static_cast<int16_t>(
        (static_cast<uint16_t>(raw[1]) << 8U) | raw[0]);
    const int16_t raw_y = static_cast<int16_t>(
        (static_cast<uint16_t>(raw[3]) << 8U) | raw[2]);
    const int16_t raw_z = static_cast<int16_t>(
        (static_cast<uint16_t>(raw[5]) << 8U) | raw[4]);

    if (raw_x < BM1422AGMV_RAW_14B_MIN || raw_x > BM1422AGMV_RAW_14B_MAX ||
        raw_y < BM1422AGMV_RAW_14B_MIN || raw_y > BM1422AGMV_RAW_14B_MAX ||
        raw_z < BM1422AGMV_RAW_14B_MIN || raw_z > BM1422AGMV_RAW_14B_MAX) {
        return false;
    }

    const float fx = static_cast<float>(raw_x) *
        BM1422AGMV_SENSITIVITY_TESLA_PER_LSB * BM1422AGMV_AXIS_X_SIGN;
    const float fy = static_cast<float>(raw_y) *
        BM1422AGMV_SENSITIVITY_TESLA_PER_LSB * BM1422AGMV_AXIS_Y_SIGN;
    const float fz = static_cast<float>(raw_z) *
        BM1422AGMV_SENSITIVITY_TESLA_PER_LSB * BM1422AGMV_AXIS_Z_SIGN;

    if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(fz)) {
        return false;
    }

    *bx = fx;
    *by = fy;
    *bz = fz;
    return true;
}

extern "C" int bm1422agmv_init(void)
{
    if (!sensor_i2c_is_ready()) {
        sensor_initialised = false;
        sensor_healthy = false;
        return -1;
    }

    /* Power-up settling margin (> 1 ms per Datasheet p. 15). */
    (void) rtems_task_wake_after(2U);

    uint8_t wia = 0U;
    if (!i2c_read_register(BM1422AGMV_I2C_ADDR, BM1422AGMV_REG_WIA, &wia) ||
        wia != BM1422AGMV_WIA_VALUE) {
        sensor_initialised = false;
        sensor_healthy = false;
        return -1;
    }

    /* Step 1 (Datasheet p. 17): CNTL1 = 0xC2 (Active, 14-bit, Single Mode). */
    if (!i2c_write_register(
            BM1422AGMV_I2C_ADDR,
            BM1422AGMV_REG_CNTL1,
            BM1422AGMV_CNTL1_SINGLE_14BIT)) {
        sensor_initialised = false;
        sensor_healthy = false;
        return -1;
    }

    /* Datasheet p. 15 requires > 0.1 ms between CNTL1 PC1=1 and CNTL4 write. */
    (void) rtems_task_wake_after(1U);

    /* Release internal logic reset by writing CNTL4 (0x5C, 0x5D) = 0x00, 0x00. */
    const uint8_t cntl4_release[2] = {0x00U, 0x00U};
    if (!i2c_write_registers(
            BM1422AGMV_I2C_ADDR,
            BM1422AGMV_REG_CNTL4_LSB,
            cntl4_release,
            sizeof(cntl4_release))) {
        sensor_initialised = false;
        sensor_healthy = false;
        return -1;
    }

    /* Step 2 (Datasheet p. 17): CNTL2 = 0x0C (DRDY enabled, active high). */
    if (!i2c_write_register(
            BM1422AGMV_I2C_ADDR,
            BM1422AGMV_REG_CNTL2,
            BM1422AGMV_CNTL2_DRDY_HIGH)) {
        sensor_initialised = false;
        sensor_healthy = false;
        return -1;
    }

    /* Configure 4x internal averaging (Tms = 0.5 ms typ, Datasheet pp. 6, 13). */
    if (!i2c_write_register(
            BM1422AGMV_I2C_ADDR,
            BM1422AGMV_REG_AVE_A,
            BM1422AGMV_AVE_A_4X)) {
        sensor_initialised = false;
        sensor_healthy = false;
        return -1;
    }

    sensor_initialised = true;
    sensor_healthy = true;
    reads_since_health_check = 0U;
    reinit_backoff_counter = 0U;
    return 0;
}

extern "C" bool bm1422agmv_read_tesla(float *bx, float *by, float *bz)
{
    if (!bx || !by || !bz) {
        return false;
    }

    if (!sensor_initialised) {
        if (reinit_backoff_counter > 0U) {
            --reinit_backoff_counter;
            return false;
        }
        if (bm1422agmv_init() != 0) {
            reinit_backoff_counter = BM1422AGMV_REINIT_BACKOFF_CALLS;
            update_cached_bfield(0.0f, 0.0f, 0.0f, false);
            return false;
        }
    }

    /* Periodic register sanity check to detect brown-out or SEU resets. */
    ++reads_since_health_check;
    if (reads_since_health_check >= BM1422AGMV_HEALTH_CHECK_INTERVAL) {
        reads_since_health_check = 0U;
        if (!check_sensor_registers()) {
            sensor_initialised = false;
            reinit_backoff_counter = 0U;
            update_cached_bfield(0.0f, 0.0f, 0.0f, false);
            return false;
        }
    }

    /* Step 4 (Datasheet p. 17): trigger Single Mode capture (FORCE = 1). */
    if (!i2c_write_register(
            BM1422AGMV_I2C_ADDR,
            BM1422AGMV_REG_CNTL3,
            BM1422AGMV_CNTL3_FORCE)) {
        sensor_initialised = false;
        reinit_backoff_counter = BM1422AGMV_REINIT_BACKOFF_CALLS;
        update_cached_bfield(0.0f, 0.0f, 0.0f, false);
        return false;
    }

    if (!wait_data_ready()) {
        sensor_initialised = false;
        reinit_backoff_counter = BM1422AGMV_REINIT_BACKOFF_CALLS;
        update_cached_bfield(0.0f, 0.0f, 0.0f, false);
        return false;
    }

    /* Step 5 (Datasheet p. 17): burst-read 6 bytes from DATAX_LSB (0x10). */
    uint8_t raw[6] = {};
    if (!i2c_read_registers(
            BM1422AGMV_I2C_ADDR,
            BM1422AGMV_REG_DATAX_LSB,
            raw,
            sizeof(raw))) {
        sensor_initialised = false;
        reinit_backoff_counter = BM1422AGMV_REINIT_BACKOFF_CALLS;
        update_cached_bfield(0.0f, 0.0f, 0.0f, false);
        return false;
    }

    float fx = 0.0f;
    float fy = 0.0f;
    float fz = 0.0f;
    if (!bm1422agmv_parse_raw_tesla(raw, &fx, &fy, &fz)) {
        update_cached_bfield(0.0f, 0.0f, 0.0f, false);
        return false;
    }

    *bx = fx;
    *by = fy;
    *bz = fz;
    update_cached_bfield(fx, fy, fz, true);
    return true;
}

extern "C" bool bm1422agmv_get_last_tesla(float *bx, float *by, float *bz)
{
    if (!bx || !by || !bz) {
        return false;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    const bool valid = has_cached_bfield;
    if (valid) {
        *bx = cached_bfield_tesla[0];
        *by = cached_bfield_tesla[1];
        *bz = cached_bfield_tesla[2];
    } else {
        *bx = 0.0f;
        *by = 0.0f;
        *bz = 0.0f;
    }
    rtems_interrupt_enable(level);
    return valid;
}

extern "C" bool bm1422agmv_is_healthy(void)
{
    return sensor_healthy;
}

/* Strong override of the weak B-dot board hook in bdot_task.cpp. */
extern "C" bool bdot_read_magnetic_field_tesla(float *bx, float *by, float *bz)
{
    return bm1422agmv_read_tesla(bx, by, bz);
}
