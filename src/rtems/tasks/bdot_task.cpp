#include "bdot_task.h"

#include <cmath>

#include "watchdogtask.h"
#include "../../drivers/utils/adcs.h"
#include "../../drivers/telemetry/adcs_telemetry.h"
#include "../../drivers/utils/HK_ADCS_STATUS.h"
#include "../../drivers/a3g4250d/a3g4250d.h"
#include "../../drivers/hmc100x/hmc100x_mag.h"
#include "../../drivers/drv8833/drv8833_mtq.h"
#include "../../drivers/reaction_wheels/rw_i2c.h"

/*
 * Quiet window (in RTEMS ticks; 1 tick = 1 ms) with torquers in Coast/Sleep
 * before triggering an HMC100x/ADS1257 magnetometer sample, allowing inductive
 * coil current to decay so self-generated magnetic fields do not corrupt dB/dt.
 * Override at build time if flight coil L/R requires a different settling window.
 */
#ifndef BDOT_MAG_SETTLE_TICKS
#define BDOT_MAG_SETTLE_TICKS 5U
#endif

/* Provisional Reaction-Wheel rate-damping & magnetic desaturation parameters. */
#ifndef ADCS_RW_RATE_DAMP_GAIN_MNM_PER_DPS
#define ADCS_RW_RATE_DAMP_GAIN_MNM_PER_DPS 0.05f /* 1.0 mN*m at 20 dps */
#endif

#ifndef ADCS_RW_DESAT_GAIN_PER_S
#define ADCS_RW_DESAT_GAIN_PER_S           0.50f /* Provisional k_d (1/s) */
#endif

#ifndef ADCS_RW_DESAT_MIN_BFIELD_TESLA
#define ADCS_RW_DESAT_MIN_BFIELD_TESLA     5.0e-6f /* 5 uT min ||B|| guard */
#endif

namespace {

/* The control loop runs at 10 Hz. */
constexpr float BDOT_PERIOD_SECONDS = 0.1f;

/*
 * m = -K * dB/dt
 *
 * With a 50 uT field changing by roughly 50 uT/s, the default gain commands
 * 0.2 A*m^2. Tune this value for the satellite inertia and torquer hardware.
 */
constexpr float BDOT_DEFAULT_GAIN_AM2_S_PER_TESLA = 4000.0f;
constexpr float BDOT_MAX_GAIN_AM2_S_PER_TESLA = 1000000.0f;
constexpr float BDOT_MAX_DIPOLE_AM2 = 0.2f;

/*
 * Honeywell HMC1001/HMC1002 official linear range is +/-6 gauss (+/-0.6 mT).
 * Reject samples outside this range or non-finite values as sensor faults.
 */
constexpr float BDOT_MAX_VALID_FIELD_TESLA = HMC100X_MAX_FIELD_TESLA;

constexpr float RPM_TO_RAD_PER_SEC = 0.104719755f; /* 2*pi / 60 */

struct bdot_controller_t {
    float previous_bx;
    float previous_by;
    float previous_bz;
    bool has_previous_sample;
};

/* Updated by CSP command handlers through adcs_set_*(). */
volatile float bdot_gain_am2_s_per_tesla = BDOT_DEFAULT_GAIN_AM2_S_PER_TESLA;
volatile uint8_t active_adcs_mode = ADCS_MODE_DETUMBLING;
volatile uint8_t bdot_latest_status = ADCS_BDOT_STATUS_NO_FIELD;

uint8_t manual_rw_mode = RW_CMD_MODE_COAST;
float manual_rw_target[3] = {0.0f, 0.0f, 0.0f};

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

void zero_vec3(float v[3])
{
    v[0] = 0.0f;
    v[1] = 0.0f;
    v[2] = 0.0f;
}

void quiet_torquers_if_active(const float dipole_am2[3], rtems_interval settle_ticks)
{
    if (dipole_am2[0] != 0.0f || dipole_am2[1] != 0.0f || dipole_am2[2] != 0.0f) {
        bdot_set_magnetic_dipole_am2(0.0f, 0.0f, 0.0f);
        if (settle_ticks > 0U) {
            (void) rtems_task_wake_after(settle_ticks);
        }
    }
}

} // namespace

/*
 * Default board hooks.  They make this task safe to link in host tests without
 * board drivers; hmc100x_mag.cpp and drv8833_mtq.cpp supply strong overrides.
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

extern "C" void adcs_compute_rw_rate_damping_mnm(
    const float gyro_dps[3],
    float gain_mnm_per_dps,
    float max_torque_mnm,
    float torque_mnm_out[3])
{
    if (!torque_mnm_out) {
        return;
    }

    if (!gyro_dps || !std::isfinite(gain_mnm_per_dps) || gain_mnm_per_dps < 0.0f ||
        !std::isfinite(max_torque_mnm) || max_torque_mnm < 0.0f ||
        !is_finite_vec3(gyro_dps[0], gyro_dps[1], gyro_dps[2])) {
        zero_vec3(torque_mnm_out);
        return;
    }

    /*
     * Spacecraft dynamics: J * d(omega)/dt = -tau_w + tau_ext.
     * Commanding wheel motor torque tau_w = +K_w * omega accelerates the wheel
     * to absorb spacecraft angular momentum, producing reaction torque -K_w * omega.
     */
    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        torque_mnm_out[axis] = clamp(gain_mnm_per_dps * gyro_dps[axis], max_torque_mnm);
    }
}

extern "C" bool adcs_compute_momentum_dump_dipole(
    const float b_tesla[3],
    const float wheel_rpm[3],
    float wheel_inertia_kgm2,
    float desat_gain_per_s,
    float max_dipole_am2,
    float dipole_out[3])
{
    if (!dipole_out) {
        return false;
    }
    zero_vec3(dipole_out);

    if (!b_tesla || !wheel_rpm ||
        !is_finite_vec3(b_tesla[0], b_tesla[1], b_tesla[2]) ||
        !is_finite_vec3(wheel_rpm[0], wheel_rpm[1], wheel_rpm[2]) ||
        !std::isfinite(wheel_inertia_kgm2) || wheel_inertia_kgm2 <= 0.0f ||
        !std::isfinite(desat_gain_per_s) || desat_gain_per_s <= 0.0f ||
        !std::isfinite(max_dipole_am2) || max_dipole_am2 <= 0.0f) {
        return false;
    }

    const float b_norm_sq =
        b_tesla[0] * b_tesla[0] +
        b_tesla[1] * b_tesla[1] +
        b_tesla[2] * b_tesla[2];
    const float min_b_sq =
        ADCS_RW_DESAT_MIN_BFIELD_TESLA * ADCS_RW_DESAT_MIN_BFIELD_TESLA;

    if (!std::isfinite(b_norm_sq) || b_norm_sq < min_b_sq) {
        return false;
    }

    /* Excess wheel angular momentum dh = I_w * (2*pi/60) * RPM (N*m*s). */
    const float scale_h = wheel_inertia_kgm2 * RPM_TO_RAD_PER_SEC;
    const float dh[3] = {
        scale_h * wheel_rpm[0],
        scale_h * wheel_rpm[1],
        scale_h * wheel_rpm[2]
    };

    /*
     * m = (k_d / ||B||^2) * (dh x B)
     * External magnetic torque tau_mag = m x B = -k_d * dh_perp, strictly
     * reducing the wheel momentum component orthogonal to B.
     */
    const float cross_x = dh[1] * b_tesla[2] - dh[2] * b_tesla[1];
    const float cross_y = dh[2] * b_tesla[0] - dh[0] * b_tesla[2];
    const float cross_z = dh[0] * b_tesla[1] - dh[1] * b_tesla[0];
    const float gain_over_b2 = desat_gain_per_s / b_norm_sq;

    const float mx = clamp(gain_over_b2 * cross_x, max_dipole_am2);
    const float my = clamp(gain_over_b2 * cross_y, max_dipole_am2);
    const float mz = clamp(gain_over_b2 * cross_z, max_dipole_am2);

    if (!is_finite_vec3(mx, my, mz)) {
        return false;
    }

    dipole_out[0] = mx;
    dipole_out[1] = my;
    dipole_out[2] = mz;
    return true;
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

extern "C" bool adcs_set_mode(uint8_t mode)
{
    if (mode > static_cast<uint8_t>(ADCS_MODE_MAX)) {
        return false;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    active_adcs_mode = mode;
    rtems_interrupt_enable(level);
    return true;
}

extern "C" uint8_t adcs_get_mode(void)
{
    return active_adcs_mode;
}

extern "C" bool adcs_set_rw_manual_cmd(uint8_t rw_mode, const float target[3])
{
    if (!target || rw_mode > RW_CMD_MODE_SPEED_RPM ||
        !is_finite_vec3(target[0], target[1], target[2])) {
        return false;
    }

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    manual_rw_mode = rw_mode;
    manual_rw_target[0] = target[0];
    manual_rw_target[1] = target[1];
    manual_rw_target[2] = target[2];
    rtems_interrupt_enable(level);
    return true;
}

extern "C" void bdot_set_enabled(uint8_t enabled)
{
    (void) adcs_set_mode(enabled != 0U
        ? static_cast<uint8_t>(ADCS_MODE_DETUMBLING)
        : static_cast<uint8_t>(ADCS_MODE_SAFE));
}

extern "C" uint8_t bdot_get_enabled(void)
{
    return (active_adcs_mode == static_cast<uint8_t>(ADCS_MODE_DETUMBLING)) ? 1U : 0U;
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

/* Interfaces used by CSP telecommands in csp_node.cpp. */
extern "C" bool adcs_set_bdot_gain(float gain)
{
    return bdot_set_gain(gain);
}

extern "C" void adcs_set_bdot_enabled(uint8_t enabled)
{
    bdot_set_enabled(enabled);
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
    bool rw_desat_active = false;

    /* Keep actuators safe until the first valid control cycle runs. */
    bdot_set_magnetic_dipole_am2(0.0f, 0.0f, 0.0f);
    (void) rw_coast_all();

    while (true) {
        const rtems_interval cycle_start_tick = rtems_clock_get_ticks_since_boot();
        watchdog_register_heartbeat(WDOG_TASK_BDOT);

        /*
         * Check DRV8833 nFAULT and TMCS1101 coil currents while coils from the
         * previous cycle are still energised, before cutting to Coast for mag read.
         */
        (void) drv8833_mtq_monitor_fdir();

        const float current_gain = bdot_get_gain();
        const uint8_t mode = adcs_get_mode();

        const bool gyro_read_ok = gyro_a3g4250d_read_dps(
            &gyro_dps[0],
            &gyro_dps[1],
            &gyro_dps[2]);
        const bool gyro_is_valid =
            gyro_read_ok && is_finite_vec3(gyro_dps[0], gyro_dps[1], gyro_dps[2]);
        const float detumble_threshold_squared =
            static_cast<float>(ROTATION_THRESHOLD_DPS) * ROTATION_THRESHOLD_DPS;

        gyro_status = gyro_is_valid ? ADCS_GYRO_STATUS_VALID : ADCS_GYRO_STATUS_ERROR;
        if (!gyro_is_valid) {
            zero_vec3(gyro_dps);
        }

        /* Poll Reaction Wheels over I2C1 (uses 2 s backoff when offline). */
        (void) rw_poll_telemetry();
        rw_telemetry_t rw_tm{};
        const bool rw_online = rw_get_last_telemetry(&rw_tm);

        const float gyro_magnitude_squared =
            gyro_dps[0] * gyro_dps[0] +
            gyro_dps[1] * gyro_dps[1] +
            gyro_dps[2] * gyro_dps[2];

        switch (mode) {

            case ADCS_MODE_SAFE:
                bdot_reset(&controller);
                rw_desat_active = false;
                bdot_set_magnetic_dipole_am2(0.0f, 0.0f, 0.0f);
                (void) rw_coast_all();
                zero_vec3(magnetic_field_tesla);
                zero_vec3(magnetic_field_rate_tesla_per_second);
                zero_vec3(magnetic_dipole_am2);
                bdot_status = ADCS_BDOT_STATUS_DISABLED;
                break;

            case ADCS_MODE_DETUMBLING:
            {
                rw_desat_active = false;
                (void) rw_coast_all();

                quiet_torquers_if_active(magnetic_dipole_am2, settle_ticks);

                float bx = 0.0f;
                float by = 0.0f;
                float bz = 0.0f;
                const bool field_read_ok = bdot_read_magnetic_field_tesla(&bx, &by, &bz);
                const bool field_is_valid =
                    field_read_ok && is_valid_magnetic_field(bx, by, bz);

                if (!field_is_valid) {
                    bdot_reset(&controller);
                    bdot_set_magnetic_dipole_am2(0.0f, 0.0f, 0.0f);
                    zero_vec3(magnetic_field_tesla);
                    zero_vec3(magnetic_field_rate_tesla_per_second);
                    zero_vec3(magnetic_dipole_am2);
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
                            zero_vec3(magnetic_dipole_am2);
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
                        zero_vec3(magnetic_field_rate_tesla_per_second);
                        zero_vec3(magnetic_dipole_am2);
                        bdot_status = ADCS_BDOT_STATUS_INITIALIZING;
                        bdot_set_magnetic_dipole_am2(0.0f, 0.0f, 0.0f);
                    }

                    magnetic_field_tesla[0] = bx;
                    magnetic_field_tesla[1] = by;
                    magnetic_field_tesla[2] = bz;
                }
                break;
            }

            case ADCS_MODE_RW_CONTROL:
            {
                bdot_reset(&controller);
                zero_vec3(magnetic_field_rate_tesla_per_second);

                quiet_torquers_if_active(magnetic_dipole_am2, settle_ticks);

                float bx = 0.0f;
                float by = 0.0f;
                float bz = 0.0f;
                const bool field_is_valid =
                    bdot_read_magnetic_field_tesla(&bx, &by, &bz) &&
                    is_valid_magnetic_field(bx, by, bz);

                if (field_is_valid) {
                    magnetic_field_tesla[0] = bx;
                    magnetic_field_tesla[1] = by;
                    magnetic_field_tesla[2] = bz;
                } else {
                    zero_vec3(magnetic_field_tesla);
                }

                if (!rw_online || rw_has_fault() || !gyro_is_valid) {
                    /* Graceful degradation: safe coast if RW offline/faulted or gyro invalid. */
                    rw_desat_active = false;
                    (void) rw_coast_all();
                    bdot_set_magnetic_dipole_am2(0.0f, 0.0f, 0.0f);
                    zero_vec3(magnetic_dipole_am2);
                    bdot_status = ADCS_BDOT_STATUS_RW_FAULT;
                } else {
                    float tau_mnm[3] = {0.0f, 0.0f, 0.0f};
                    adcs_compute_rw_rate_damping_mnm(
                        gyro_dps,
                        ADCS_RW_RATE_DAMP_GAIN_MNM_PER_DPS,
                        RW_MAX_TORQUE_MNM,
                        tau_mnm);
                    (void) rw_send_command(RW_CMD_MODE_TORQUE_MNM, tau_mnm);

                    /* Hysteresis check on peak wheel speed for magnetic momentum dumping. */
                    float max_abs_rpm = 0.0f;
                    for (uint8_t axis = 0U; axis < 3U; ++axis) {
                        const float abs_rpm = std::fabs(rw_tm.rpm[axis]);
                        if (abs_rpm > max_abs_rpm) {
                            max_abs_rpm = abs_rpm;
                        }
                    }

                    if (!rw_desat_active && max_abs_rpm >= RW_DESAT_START_RPM) {
                        rw_desat_active = true;
                    } else if (rw_desat_active && max_abs_rpm <= RW_DESAT_STOP_RPM) {
                        rw_desat_active = false;
                    }

                    if (rw_desat_active && field_is_valid &&
                        adcs_compute_momentum_dump_dipole(
                            magnetic_field_tesla,
                            rw_tm.rpm,
                            RW_WHEEL_INERTIA_KGM2,
                            ADCS_RW_DESAT_GAIN_PER_S,
                            BDOT_MAX_DIPOLE_AM2,
                            magnetic_dipole_am2)) {
                        bdot_set_magnetic_dipole_am2(
                            magnetic_dipole_am2[0],
                            magnetic_dipole_am2[1],
                            magnetic_dipole_am2[2]);
                        bdot_status = ADCS_BDOT_STATUS_RW_DESAT;
                    } else {
                        zero_vec3(magnetic_dipole_am2);
                        bdot_set_magnetic_dipole_am2(0.0f, 0.0f, 0.0f);
                        bdot_status = ADCS_BDOT_STATUS_RW_ACTIVE;
                    }
                }
                break;
            }

            case ADCS_MODE_RW_MANUAL_TEST:
            {
                bdot_reset(&controller);
                rw_desat_active = false;
                zero_vec3(magnetic_field_rate_tesla_per_second);
                zero_vec3(magnetic_dipole_am2);
                bdot_set_magnetic_dipole_am2(0.0f, 0.0f, 0.0f);

                float bx = 0.0f;
                float by = 0.0f;
                float bz = 0.0f;
                if (bdot_read_magnetic_field_tesla(&bx, &by, &bz) &&
                    is_valid_magnetic_field(bx, by, bz)) {
                    magnetic_field_tesla[0] = bx;
                    magnetic_field_tesla[1] = by;
                    magnetic_field_tesla[2] = bz;
                }

                uint8_t cmd_mode = RW_CMD_MODE_COAST;
                float cmd_target[3] = {0.0f, 0.0f, 0.0f};
                {
                    rtems_interrupt_level level;
                    rtems_interrupt_disable(level);
                    cmd_mode = manual_rw_mode;
                    cmd_target[0] = manual_rw_target[0];
                    cmd_target[1] = manual_rw_target[1];
                    cmd_target[2] = manual_rw_target[2];
                    rtems_interrupt_enable(level);
                }

                if (!rw_online || rw_has_fault()) {
                    (void) rw_coast_all();
                    bdot_status = ADCS_BDOT_STATUS_RW_FAULT;
                } else {
                    (void) rw_send_command(cmd_mode, cmd_target);
                    bdot_status = ADCS_BDOT_STATUS_RW_MANUAL;
                }
                break;
            }

            default:
                bdot_reset(&controller);
                rw_desat_active = false;
                bdot_set_magnetic_dipole_am2(0.0f, 0.0f, 0.0f);
                (void) rw_coast_all();
                zero_vec3(magnetic_dipole_am2);
                bdot_status = ADCS_BDOT_STATUS_DISABLED;
                break;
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
