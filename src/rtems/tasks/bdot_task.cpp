#include "bdot_task.h"

#include <cmath>

#include "watchdogtask.h"
#include "../../drivers/utils/adcs.h"
#include "../../drivers/telemetry/adcs_telemetry.h"
#include "../../drivers/utils/HK_ADCS_STATUS.h"
#include "../../drivers/i3g4250d/i3g4250d.h"

/*
 * Quiet window (in RTEMS ticks; 1 tick = 1 ms) with torquers in Coast/Hi-Z
 * before triggering a BM1422AGMV magnetometer sample, allowing inductive coil
 * current to decay so self-generated magnetic fields do not corrupt dB/dt.
 * Override at build time if coil L/R requires a different settling window.
 */
#ifndef BDOT_MAG_SETTLE_TICKS
#define BDOT_MAG_SETTLE_TICKS 5U
#endif

namespace {

/* The control loop runs at 10 Hz. */
constexpr float BDOT_PERIOD_SECONDS = 0.1f;

/*
 * m = -K * dB/dt
 *
 * With a 50 uT field changing by roughly 50 uT/s, the default gain commands
 * 0.2 A*m^2.  Tune this value for the satellite inertia and torquer hardware.
 */
constexpr float BDOT_DEFAULT_GAIN_AM2_S_PER_TESLA = 4000.0f;
constexpr float BDOT_MAX_GAIN_AM2_S_PER_TESLA = 1000000.0f;
constexpr float BDOT_MAX_DIPOLE_AM2 = 0.2f;

/*
 * BM1422AGMV official Measurable Range is +/-1200 uT (+/-1.2 mT).
 * Reject samples outside this range or non-finite values as sensor faults.
 */
constexpr float BDOT_MAX_VALID_FIELD_TESLA = 1.2e-3f;

struct bdot_controller_t {
    float previous_bx;
    float previous_by;
    float previous_bz;
    bool has_previous_sample;
};

/* Updated by the CSP command handler through adcs_set_bdot_gain(). */
volatile float bdot_gain_am2_s_per_tesla = BDOT_DEFAULT_GAIN_AM2_S_PER_TESLA;
volatile uint8_t bdot_enabled = 1U;
volatile uint8_t bdot_latest_status = ADCS_BDOT_STATUS_NO_FIELD;

bdot_telemetry_snapshot_t latest_snapshot = {
    ADCS_BDOT_STATUS_NO_FIELD,
    ADCS_GYRO_STATUS_ERROR,
    {0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f},
    BDOT_DEFAULT_GAIN_AM2_S_PER_TESLA
};

bool is_finite_vec3(float x, float y, float z)
{
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

bool is_valid_magnetic_field(float bx, float by, float bz)
{
    if (!is_finite_vec3(bx, by, bz)) {
        return false;
    }

    return std::fabs(bx) <= BDOT_MAX_VALID_FIELD_TESLA &&
        std::fabs(by) <= BDOT_MAX_VALID_FIELD_TESLA &&
        std::fabs(bz) <= BDOT_MAX_VALID_FIELD_TESLA;
}

float clamp(float value, float limit)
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

void bdot_reset(bdot_controller_t *controller)
{
    controller->previous_bx = 0.0f;
    controller->previous_by = 0.0f;
    controller->previous_bz = 0.0f;
    controller->has_previous_sample = false;
}

/*
 * Returns true only after two valid samples are available.  The first sample
 * establishes the reference, so commanding zero avoids a start-up pulse.
 * Any non-finite input or intermediate result resets the controller to fail-safe.
 */
bool bdot_update(
    bdot_controller_t *controller,
    float bx,
    float by,
    float bz,
    float period_seconds,
    float gain,
    float *bdot_x_out,
    float *bdot_y_out,
    float *bdot_z_out,
    float *mx,
    float *my,
    float *mz)
{
    if (!controller || !bdot_x_out || !bdot_y_out || !bdot_z_out ||
        !mx || !my || !mz ||
        !is_valid_magnetic_field(bx, by, bz) ||
        !std::isfinite(period_seconds) || period_seconds <= 0.0f ||
        !std::isfinite(gain) || gain < 0.0f) {
        if (controller) {
            bdot_reset(controller);
        }
        return false;
    }

    if (!controller->has_previous_sample) {
        controller->previous_bx = bx;
        controller->previous_by = by;
        controller->previous_bz = bz;
        controller->has_previous_sample = true;
        return false;
    }

    const float bdot_x = (bx - controller->previous_bx) / period_seconds;
    const float bdot_y = (by - controller->previous_by) / period_seconds;
    const float bdot_z = (bz - controller->previous_bz) / period_seconds;

    if (!is_finite_vec3(bdot_x, bdot_y, bdot_z)) {
        bdot_reset(controller);
        return false;
    }

    const float cmd_mx = clamp(-gain * bdot_x, BDOT_MAX_DIPOLE_AM2);
    const float cmd_my = clamp(-gain * bdot_y, BDOT_MAX_DIPOLE_AM2);
    const float cmd_mz = clamp(-gain * bdot_z, BDOT_MAX_DIPOLE_AM2);

    if (!is_finite_vec3(cmd_mx, cmd_my, cmd_mz)) {
        bdot_reset(controller);
        return false;
    }

    controller->previous_bx = bx;
    controller->previous_by = by;
    controller->previous_bz = bz;

    *bdot_x_out = bdot_x;
    *bdot_y_out = bdot_y;
    *bdot_z_out = bdot_z;
    *mx = cmd_mx;
    *my = cmd_my;
    *mz = cmd_mz;
    return true;
}

} // namespace

/*
 * Default board hooks.  They make this task safe to link before the hardware
 * drivers exist: no magnetic-field sample means no torquer command.  A board
 * driver can override either weak symbol with its real implementation.
 */
extern "C" bool __attribute__((weak))
bdot_read_magnetic_field_tesla(float *bx, float *by, float *bz)
{
    (void) bx;
    (void) by;
    (void) bz;
    return false;
}

extern "C" void __attribute__((weak))
bdot_set_magnetic_dipole_am2(float mx, float my, float mz)
{
    (void) mx;
    (void) my;
    (void) mz;
}

extern "C" bool bdot_set_gain(float gain_am2_s_per_tesla)
{
    if (!std::isfinite(gain_am2_s_per_tesla) ||
        gain_am2_s_per_tesla < 0.0f ||
        gain_am2_s_per_tesla > BDOT_MAX_GAIN_AM2_S_PER_TESLA) {
        return false;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    bdot_gain_am2_s_per_tesla = gain_am2_s_per_tesla;
    rtems_interrupt_enable(level);
    return true;
}

extern "C" float bdot_get_gain(void)
{
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    const float gain = bdot_gain_am2_s_per_tesla;
    rtems_interrupt_enable(level);
    return gain;
}

extern "C" void bdot_set_enabled(uint8_t enabled)
{
    bdot_enabled = enabled != 0U ? 1U : 0U;
}

extern "C" uint8_t bdot_get_enabled(void)
{
    return bdot_enabled;
}

extern "C" uint8_t bdot_get_status(void)
{
    return bdot_latest_status;
}

extern "C" void bdot_get_telemetry_snapshot(bdot_telemetry_snapshot_t *out)
{
    if (!out) {
        return;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    *out = latest_snapshot;
    rtems_interrupt_enable(level);
}

/* Interface used by the CSP ADCS_CMD_SET_BDOT_GAIN command. */
extern "C" bool adcs_set_bdot_gain(float gain)
{
    return bdot_set_gain(gain);
}

extern "C" void adcs_set_bdot_enabled(uint8_t enabled)
{
    bdot_set_enabled(enabled);
}

/* ADCS_CMD_SET_MODE command: mode zero disables B-dot, any other mode enables it. */
extern "C" void adcs_set_mode(uint8_t mode)
{
    bdot_set_enabled(mode);
}

extern "C" rtems_task bdot_task(rtems_task_argument argument)
{
    (void) argument;

    bdot_controller_t controller{};
    bdot_reset(&controller);

    const rtems_interval ticks_per_second = rtems_clock_get_ticks_per_second();
    const rtems_interval period_ticks =
        (ticks_per_second >= 10U) ? ticks_per_second / 10U : 1U;
    const rtems_interval settle_ticks =
        (BDOT_MAG_SETTLE_TICKS < period_ticks) ? BDOT_MAG_SETTLE_TICKS : 0U;

    float magnetic_field_tesla[3] = {0.0f, 0.0f, 0.0f};
    float magnetic_field_rate_tesla_per_second[3] = {0.0f, 0.0f, 0.0f};
    float magnetic_dipole_am2[3] = {0.0f, 0.0f, 0.0f};
    float gyro_dps[3] = {0.0f, 0.0f, 0.0f};
    uint8_t bdot_status = ADCS_BDOT_STATUS_NO_FIELD;
    uint8_t gyro_status = ADCS_GYRO_STATUS_ERROR;

    /* Keep the torquers off until the first complete B-dot estimate exists. */
    bdot_set_magnetic_dipole_am2(0.0f, 0.0f, 0.0f);

    while (true) {
        const rtems_interval cycle_start_tick = rtems_clock_get_ticks_since_boot();
        watchdog_register_heartbeat(WDOG_TASK_BDOT);
        const float current_gain = bdot_get_gain();
        float bx = 0.0f;
        float by = 0.0f;
        float bz = 0.0f;

        const bool gyro_read_ok = gyro_i3g4250d_read_dps(
            &gyro_dps[0],
            &gyro_dps[1],
            &gyro_dps[2]);
        const bool gyro_is_valid =
            gyro_read_ok && is_finite_vec3(gyro_dps[0], gyro_dps[1], gyro_dps[2]);
        const float detumble_threshold_squared =
            (float) ROTATION_THRESHOLD_DPS * ROTATION_THRESHOLD_DPS;

        gyro_status = gyro_is_valid ? ADCS_GYRO_STATUS_VALID : ADCS_GYRO_STATUS_ERROR;
        if (!gyro_is_valid) {
            gyro_dps[0] = 0.0f;
            gyro_dps[1] = 0.0f;
            gyro_dps[2] = 0.0f;
        }

        const float gyro_magnitude_squared =
            gyro_dps[0] * gyro_dps[0] +
            gyro_dps[1] * gyro_dps[1] +
            gyro_dps[2] * gyro_dps[2];

        if (bdot_enabled == 0U) {
            /* A telecommand disabled detumbling: clear history and torquers. */
            bdot_reset(&controller);
            bdot_set_magnetic_dipole_am2(0.0f, 0.0f, 0.0f);
            magnetic_field_tesla[0] = 0.0f;
            magnetic_field_tesla[1] = 0.0f;
            magnetic_field_tesla[2] = 0.0f;
            magnetic_field_rate_tesla_per_second[0] = 0.0f;
            magnetic_field_rate_tesla_per_second[1] = 0.0f;
            magnetic_field_rate_tesla_per_second[2] = 0.0f;
            magnetic_dipole_am2[0] = 0.0f;
            magnetic_dipole_am2[1] = 0.0f;
            magnetic_dipole_am2[2] = 0.0f;
            bdot_status = ADCS_BDOT_STATUS_DISABLED;
        } else {
            /*
             * Place torquers in Coast/Hi-Z and wait for inductive current decay
             * before sampling the magnetometer, avoiding coil self-interference.
             */
            if (magnetic_dipole_am2[0] != 0.0f ||
                magnetic_dipole_am2[1] != 0.0f ||
                magnetic_dipole_am2[2] != 0.0f) {
                bdot_set_magnetic_dipole_am2(0.0f, 0.0f, 0.0f);
                if (settle_ticks > 0U) {
                    (void) rtems_task_wake_after(settle_ticks);
                }
            }

            const bool field_read_ok = bdot_read_magnetic_field_tesla(&bx, &by, &bz);
            const bool field_is_valid =
                field_read_ok && is_valid_magnetic_field(bx, by, bz);

            if (!field_is_valid) {
                /* A gap or invalid reading must not produce a stale/NaN torque command. */
                bdot_reset(&controller);
                bdot_set_magnetic_dipole_am2(0.0f, 0.0f, 0.0f);
                magnetic_field_tesla[0] = 0.0f;
                magnetic_field_tesla[1] = 0.0f;
                magnetic_field_tesla[2] = 0.0f;
                magnetic_field_rate_tesla_per_second[0] = 0.0f;
                magnetic_field_rate_tesla_per_second[1] = 0.0f;
                magnetic_field_rate_tesla_per_second[2] = 0.0f;
                magnetic_dipole_am2[0] = 0.0f;
                magnetic_dipole_am2[1] = 0.0f;
                magnetic_dipole_am2[2] = 0.0f;
                bdot_status = ADCS_BDOT_STATUS_NO_FIELD;
            } else {
                float mx = 0.0f;
                float my = 0.0f;
                float mz = 0.0f;

                if (bdot_update(
                        &controller,
                        bx,
                        by,
                        bz,
                        BDOT_PERIOD_SECONDS,
                        current_gain,
                        &magnetic_field_rate_tesla_per_second[0],
                        &magnetic_field_rate_tesla_per_second[1],
                        &magnetic_field_rate_tesla_per_second[2],
                        &mx,
                        &my,
                        &mz)) {
                    if (gyro_is_valid &&
                        std::isfinite(gyro_magnitude_squared) &&
                        gyro_magnitude_squared < detumble_threshold_squared) {
                        /* Gyro confirms detumbling: prevent noise-driven torquer pulses. */
                        magnetic_dipole_am2[0] = 0.0f;
                        magnetic_dipole_am2[1] = 0.0f;
                        magnetic_dipole_am2[2] = 0.0f;
                        bdot_status = ADCS_BDOT_STATUS_DETUMBLED;
                        bdot_set_magnetic_dipole_am2(0.0f, 0.0f, 0.0f);
                    } else {
                        magnetic_dipole_am2[0] = mx;
                        magnetic_dipole_am2[1] = my;
                        magnetic_dipole_am2[2] = mz;
                        bdot_status = gyro_is_valid
                            ? ADCS_BDOT_STATUS_ACTIVE
                            : ADCS_BDOT_STATUS_GYRO_ERROR;
                        bdot_set_magnetic_dipole_am2(mx, my, mz);
                    }
                } else {
                    magnetic_field_rate_tesla_per_second[0] = 0.0f;
                    magnetic_field_rate_tesla_per_second[1] = 0.0f;
                    magnetic_field_rate_tesla_per_second[2] = 0.0f;
                    magnetic_dipole_am2[0] = 0.0f;
                    magnetic_dipole_am2[1] = 0.0f;
                    magnetic_dipole_am2[2] = 0.0f;
                    bdot_status = ADCS_BDOT_STATUS_INITIALIZING;
                    bdot_set_magnetic_dipole_am2(0.0f, 0.0f, 0.0f);
                }

                magnetic_field_tesla[0] = bx;
                magnetic_field_tesla[1] = by;
                magnetic_field_tesla[2] = bz;
            }
        }

        bdot_latest_status = bdot_status;

        {
            bdot_telemetry_snapshot_t snap;
            snap.status = bdot_status;
            snap.gyro_status = gyro_status;
            for (uint8_t axis = 0U; axis < 3U; ++axis) {
                snap.gyro_dps[axis] = gyro_dps[axis];
                snap.magnetic_field_tesla[axis] = magnetic_field_tesla[axis];
                snap.magnetic_field_rate_tesla_per_second[axis] =
                    magnetic_field_rate_tesla_per_second[axis];
                snap.magnetic_dipole_am2[axis] = magnetic_dipole_am2[axis];
            }
            snap.gain_am2_s_per_tesla = current_gain;

            rtems_interrupt_level level;
            rtems_interrupt_disable(level);
            latest_snapshot = snap;
            rtems_interrupt_enable(level);
        }

        const rtems_interval elapsed_ticks =
            rtems_clock_get_ticks_since_boot() - cycle_start_tick;
        const rtems_interval sleep_ticks =
            (elapsed_ticks < period_ticks) ? (period_ticks - elapsed_ticks) : 1U;
        (void) rtems_task_wake_after(sleep_ticks);
    }
}
