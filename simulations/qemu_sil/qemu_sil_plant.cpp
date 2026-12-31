/*
 * qemu_sil_plant.cpp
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
 * \brief QEMU STM32F4 / RTEMS 6 Software-in-the-Loop (SIL) virtual hardware
 *        and 6-DOF CubeSat rotational plant (-DADCS_QEMU_SIM=ON).
 *
 * Overrides ONLY the existing __attribute__((weak)) hardware boundary hooks so
 * that 100% of the flight firmware executes unmodified inside RTEMS 6 on the
 * emulated ARM Cortex-M4 CPU (qemu-system-arm -M netduinoplus2):
 *   - All 6 RTEMS tasks: CTRL, ADET, ORBT, HKEP, TMTC, WDOG
 *   - All real drivers: A3G4250D (I2C3), HMC100x Set/Reset + ADS1257 (SPI5),
 *     Coarse Sun Sensor ADS1257 (SPI3), DRV8833 PWM + ADC1 TMCS1101,
 *     Reaction Wheels CRC-8 slave (I2C1), MCP2515 CAN + CSP/CFP (SPI4), EHS
 *   - Real 1 Hz SGP4 + libpredict Sun + IGRF-14 + TRIAD + 6-state MEKF + PD/B-dot
 *
 * Live 1 Hz telemetry is emitted directly to USART2 (0x40004400, QEMU serial1)
 * using a zero-heap, fixed-point formatter (< 64 B stack) and accepts single-key
 * interactive commands over USART2 RX.
 */

#include <cmath>
#include <cstdint>
#include <cstring>

#include <rtems.h>

#if defined(__arm__) || defined(__thumb__)
#include <bsp/irq-generic.h>
#endif

#include "../../src/board/adcs_v2_pinout.h"
#include "../../src/board/stm32f411_clock.h"
#include "../../src/drivers/i2c_commons.h"
#include "../../src/drivers/stm32f411_adc.h"
#include "../../src/drivers/stm32f411_spi.h"
#include "../../src/drivers/a3g4250d/a3g4250d.h"
#include "../../src/drivers/ads1257/ads1257.h"
#include "../../src/drivers/can/mcp2515.h"
#include "../../src/drivers/drv8833/drv8833_mtq.h"
#include "../../src/drivers/ehs/ehs_ctrl.h"
#include "../../src/drivers/hmc100x/hmc100x_mag.h"
#include "../../src/drivers/reaction_wheels/rw_i2c.h"
#include "../../src/drivers/sun_sensor/coarse_sun_sensor.h"
#include "../../src/drivers/telemetry/adcs_telemetry.h"
#include "../../src/drivers/uart/debug_uart2.h"
#include "../../src/drivers/utils/adcs.h"
#include "../../src/libs/attitude_determination/include/attitude_determination/attitude_math.h"
#include "../../src/libs/attitude_determination/include/attitude_determination/mekf.h"
#include "../../src/rtems/tasks/attitude_determination_task.h"
#include "../../src/rtems/tasks/control_task.h"
#include "../../src/rtems/tasks/orbit_prediction_task.h"
#include "../../src/rtems/tasks/watchdogtask.h"

/* ========================================================================= */
/* Configurable Initial Simulation Scenario (override via -D in run_qemu.sh) */
/* ========================================================================= */

/*
 * Default scenario ("full"): starts tumbling just above the 5.0 dps detumble
 * threshold with tilted initial attitude and a realistic A3G4250D gyro bias so
 * the full flight sequence (TRIAD+MEKF lock -> B-dot detumble -> 5 s dwell ->
 * autonomous Nadir pointing slew & lock) completes within ~60 s of wall time.
 */
#ifndef ADCS_QEMU_INIT_WX_DPS
#define ADCS_QEMU_INIT_WX_DPS 0.20f
#endif
#ifndef ADCS_QEMU_INIT_WY_DPS
#define ADCS_QEMU_INIT_WY_DPS -0.20f
#endif
#ifndef ADCS_QEMU_INIT_WZ_DPS
#define ADCS_QEMU_INIT_WZ_DPS 4.86f
#endif

#ifndef ADCS_QEMU_INIT_RW_X_RPM
#define ADCS_QEMU_INIT_RW_X_RPM 0.0f
#endif
#ifndef ADCS_QEMU_INIT_RW_Y_RPM
#define ADCS_QEMU_INIT_RW_Y_RPM 0.0f
#endif
#ifndef ADCS_QEMU_INIT_RW_Z_RPM
#define ADCS_QEMU_INIT_RW_Z_RPM 0.0f
#endif

#ifndef ADCS_QEMU_GYRO_BIAS_X_DPS
#define ADCS_QEMU_GYRO_BIAS_X_DPS 0.45f
#endif
#ifndef ADCS_QEMU_GYRO_BIAS_Y_DPS
#define ADCS_QEMU_GYRO_BIAS_Y_DPS -0.35f
#endif
#ifndef ADCS_QEMU_GYRO_BIAS_Z_DPS
#define ADCS_QEMU_GYRO_BIAS_Z_DPS 0.25f
#endif

/* Default sunlit UTC epoch: 2026-06-15T12:00:00Z (matches TLE epoch 26166.5). */
#ifndef ADCS_QEMU_START_UNIX_TIME
#define ADCS_QEMU_START_UNIX_TIME 1781524800UL
#endif

/* Valid 51.6 deg LEO TLE with verified NORAD modulo-10 checksums. */
#ifndef ADCS_QEMU_DEFAULT_TLE_1
#define ADCS_QEMU_DEFAULT_TLE_1 \
    "1 25544U 98067A   26166.50000000  .00016717  00000-0  10270-3 0  9003"
#endif
#ifndef ADCS_QEMU_DEFAULT_TLE_2
#define ADCS_QEMU_DEFAULT_TLE_2 \
    "2 25544  51.6416 247.4627 0006703 130.5360 325.0288 15.72125391563537"
#endif

namespace {

constexpr float DEG_TO_RAD = 0.017453292519943295f;
constexpr float RAD_TO_DEG = 57.29577951308232f;
constexpr float RPM_TO_RAD_S = 0.10471975511965977f;
constexpr float RAD_S_TO_RPM = 9.549296585513721f;

/* Match provisional 3U CubeSat inertia & actuator parameters in control_task.cpp. */
constexpr float PLANT_INERTIA_KGM2[3] = {
    0.035f,
    0.035f,
    0.008f
};

constexpr float CSS_NORMALS[CSS_CHANNEL_COUNT][3] = {
    { ADCS_CSS_NORMAL_0_X, ADCS_CSS_NORMAL_0_Y, ADCS_CSS_NORMAL_0_Z },
    { ADCS_CSS_NORMAL_1_X, ADCS_CSS_NORMAL_1_Y, ADCS_CSS_NORMAL_1_Z }
};

constexpr uint16_t SIM_PWM_ARR = 3839U; /* 76.8 MHz / 20 kHz - 1 */
constexpr float HMC_BRIDGE_OFFSET_V = 0.045f; /* Cancelled by AN-201 Set/Reset chopping */

/* Minimal USART2 register view for non-blocking interactive RX on Cortex-M4. */
struct qemu_usart_regs_t {
    volatile uint32_t sr;
    volatile uint32_t dr;
    volatile uint32_t brr;
    volatile uint32_t cr1;
};

constexpr uint32_t QEMU_USART_SR_RXNE = (1UL << 5U);
constexpr uint32_t QEMU_USART_CR1_RE  = (1UL << 2U);

/* ========================================================================= */
/* Virtual 6-DOF Spacecraft & Peripheral State                               */
/* ========================================================================= */

struct ads1257_virt_t {
    bool cs_active;
    uint8_t regs[5];      /* STATUS, MUX, ADCON, DRATE, IO */
    uint8_t pending_op;   /* 0=none, 1=RREG, 2=RDATA */
    uint8_t pending_reg;
};

struct mcp2515_virt_t {
    uint8_t regs[128];
    uint8_t txb[3][13];
    uint32_t tx_frames;
    uint32_t tx_csp_packets;
};

struct sim_plant_t {
    bool initialized;
    bool tle_seeded;
    bool banner_printed;
    uint32_t last_phys_tick;
    uint32_t wdog_refresh_count;
    uint32_t prng_state;

    /* True rigid-body attitude (q_B2I Hamilton scalar-first) & body rate (rad/s). */
    float q_b2i[4];
    float omega_rad_s[3];
    float gyro_bias_dps[3];

    /* Virtual Reaction Wheels (I2C1 0x42). */
    bool rw_en_high;
    uint8_t rw_cmd_mode;
    uint8_t rw_seq_ack;
    float rw_cmd_target[3];
    float rw_rpm[3];
    float rw_applied_torque_nm[3];

    /* Virtual DRV8833 magnetorquers + TMCS1101 currents. */
    bool mtq_u30_awake;
    bool mtq_u31_awake;
    uint16_t mtq_ccr1[3];
    uint16_t mtq_ccr2[3];
    float mtq_max_dipole[3];
    float mtq_max_current[3];
    float mtq_dipole_am2[3];
    float mtq_current_a[3];

    /* Virtual A3G4250D (I2C3 0x68) shadow registers. */
    uint8_t gyro_ctrl1;
    uint8_t gyro_ctrl4;
    uint8_t gyro_ctrl5;

    /* Virtual HMC100x Set/Reset polarity & two ADS1257 ADCs. */
    bool hmc_sr_set_high;
    ads1257_virt_t ads[ADS1257_DEV_COUNT];

    /* Virtual MCP2515 (SPI4). */
    mcp2515_virt_t mcp;

    /* Cached last ECI environment for telemetry diagnostics. */
    float last_b_eci_tesla[3];
    float last_sun_eci_unit[3];
    bool last_eclipsed;
};

sim_plant_t g_sim = {};
char g_log_line[256] = {};

/* Fast deterministic xorshift32 PRNG returning uniform float in [-1, +1]. */
float next_noise_unit()
{
    uint32_t x = g_sim.prng_state;
    if (x == 0U) {
        x = 0xA5C35A17UL;
    }
    x ^= (x << 13U);
    x ^= (x >> 17U);
    x ^= (x << 5U);
    g_sim.prng_state = x;
    const int32_t s = static_cast<int32_t>(x & 0xFFFFU) - 32768;
    return static_cast<float>(s) / 32768.0f;
}

void init_plant_if_needed()
{
    if (g_sim.initialized) {
        return;
    }

    std::memset(&g_sim, 0, sizeof(g_sim));
    g_sim.initialized = true;
    g_sim.prng_state = 0x13579BDFUL;
    g_sim.last_phys_tick = static_cast<uint32_t>(rtems_clock_get_ticks_since_boot());

    /*
     * Start with +Z facing Sun (both CSS channels illuminated at ~2.3 V for
     * immediate TRIAD + MEKF lock) and ~106 deg away from Nadir so the post-
     * detumble RW slew is clearly visible, with B_body nearly in the XY plane.
     */
    const float q0[4] = {0.8354f, -0.5465f, 0.0582f, 0.0000f};
    (void) adcs_quat_normalize(q0, g_sim.q_b2i);

    g_sim.omega_rad_s[0] = ADCS_QEMU_INIT_WX_DPS * DEG_TO_RAD;
    g_sim.omega_rad_s[1] = ADCS_QEMU_INIT_WY_DPS * DEG_TO_RAD;
    g_sim.omega_rad_s[2] = ADCS_QEMU_INIT_WZ_DPS * DEG_TO_RAD;

    g_sim.gyro_bias_dps[0] = ADCS_QEMU_GYRO_BIAS_X_DPS;
    g_sim.gyro_bias_dps[1] = ADCS_QEMU_GYRO_BIAS_Y_DPS;
    g_sim.gyro_bias_dps[2] = ADCS_QEMU_GYRO_BIAS_Z_DPS;

    g_sim.rw_rpm[0] = ADCS_QEMU_INIT_RW_X_RPM;
    g_sim.rw_rpm[1] = ADCS_QEMU_INIT_RW_Y_RPM;
    g_sim.rw_rpm[2] = ADCS_QEMU_INIT_RW_Z_RPM;
    g_sim.rw_cmd_mode = RW_CMD_MODE_COAST;

    const float turns[3] = {DRV8833_COIL_X_TURNS, DRV8833_COIL_Y_TURNS, DRV8833_COIL_Z_TURNS};
    const float areas[3] = {DRV8833_COIL_X_AREA_M2, DRV8833_COIL_Y_AREA_M2, DRV8833_COIL_Z_AREA_M2};
    const float res[3]   = {DRV8833_COIL_X_RESISTANCE_OHMS, DRV8833_COIL_Y_RESISTANCE_OHMS, DRV8833_COIL_Z_RESISTANCE_OHMS};
    for (uint8_t i = 0U; i < 3U; ++i) {
        g_sim.mtq_max_dipole[i] = drv8833_compute_max_dipole_am2(
            turns[i], areas[i], res[i], DRV8833_VM_VOLTS);
        float i_max = DRV8833_VM_VOLTS / (res[i] + DRV8833_RDS_ON_TOTAL_OHMS);
        if (i_max > DRV8833_MAX_COIL_CURRENT_AMPS) {
            i_max = DRV8833_MAX_COIL_CURRENT_AMPS;
        }
        g_sim.mtq_max_current[i] = i_max;
    }

    /* Default LEO fallback vectors until ORBT publishes its first SGP4+IGRF-14 frame. */
    g_sim.last_b_eci_tesla[0] = 2.0e-5f;
    g_sim.last_b_eci_tesla[1] = -1.5e-5f;
    g_sim.last_b_eci_tesla[2] = 3.0e-5f;
    g_sim.last_sun_eci_unit[0] = 0.70f;
    g_sim.last_sun_eci_unit[1] = 0.50f;
    g_sim.last_sun_eci_unit[2] = 0.50990195f;
    g_sim.last_eclipsed = false;

    /* MCP2515 powers up in Configuration mode (OPMOD = 100b -> 0x80). */
    g_sim.mcp.regs[0x0EU] = 0x80U;
    g_sim.mcp.regs[0x0FU] = 0x80U;
}

void update_mtq_physical_outputs()
{
    const float signs[3] = {DRV8833_AXIS_X_SIGN, DRV8833_AXIS_Y_SIGN, DRV8833_AXIS_Z_SIGN};
    const float full_high = static_cast<float>(static_cast<uint32_t>(SIM_PWM_ARR) + 1U);

    for (uint8_t axis = 0U; axis < 3U; ++axis) {
        const bool awake = (axis == 0U) ? g_sim.mtq_u30_awake : g_sim.mtq_u31_awake;
        if (!awake || (g_sim.mtq_ccr1[axis] == 0U && g_sim.mtq_ccr2[axis] == 0U)) {
            g_sim.mtq_dipole_am2[axis] = 0.0f;
            g_sim.mtq_current_a[axis] = 0.0f;
            continue;
        }
        const float signed_duty =
            (static_cast<float>(g_sim.mtq_ccr1[axis]) - static_cast<float>(g_sim.mtq_ccr2[axis])) /
            full_high;
        const float sign = (signs[axis] >= 0.0f) ? 1.0f : -1.0f;
        g_sim.mtq_current_a[axis] = signed_duty * g_sim.mtq_max_current[axis];
        g_sim.mtq_dipole_am2[axis] = signed_duty * sign * g_sim.mtq_max_dipole[axis];
    }
}

void fetch_current_environment(float b_eci[3], float sun_eci[3], bool *eclipsed_out)
{
    orbit_reference_t ref{};
    if (orbit_prediction_get_reference(&ref) && ref.valid) {
        for (uint8_t i = 0U; i < 3U; ++i) {
            g_sim.last_b_eci_tesla[i] = ref.b_eci_tesla[i];
            g_sim.last_sun_eci_unit[i] = ref.sun_eci_unit[i];
        }
        g_sim.last_eclipsed = ref.eclipsed;
    }

    for (uint8_t i = 0U; i < 3U; ++i) {
        b_eci[i] = g_sim.last_b_eci_tesla[i];
        sun_eci[i] = g_sim.last_sun_eci_unit[i];
    }
    if (eclipsed_out) {
        *eclipsed_out = g_sim.last_eclipsed;
    }
}

void step_dynamics_substep(float dt_s, const float b_eci[3])
{
    float b_body[3] = {};
    adcs_quat_rotate_i2b(g_sim.q_b2i, b_eci, b_body);

    /* Magnetic torque: tau_mag = m_coil x B_body (N*m). */
    float tau_mag[3] = {};
    adcs_vec3_cross(g_sim.mtq_dipole_am2, b_body, tau_mag);

    /* Reaction wheel rotor torque & speed saturation (N*m). */
    float tau_rw[3] = {0.0f, 0.0f, 0.0f};
    const float max_tau_nm = RW_MAX_TORQUE_MNM * 1.0e-3f;
    for (uint8_t i = 0U; i < 3U; ++i) {
        float cmd_nm = 0.0f;
        if (g_sim.rw_en_high) {
            if (g_sim.rw_cmd_mode == RW_CMD_MODE_TORQUE_MNM) {
                cmd_nm = g_sim.rw_cmd_target[i] * 1.0e-3f;
            } else if (g_sim.rw_cmd_mode == RW_CMD_MODE_SPEED_RPM) {
                const float err_rad_s = (g_sim.rw_cmd_target[i] - g_sim.rw_rpm[i]) * RPM_TO_RAD_S;
                cmd_nm = RW_WHEEL_INERTIA_KGM2 * err_rad_s * 4.0f;
            }
        }

        if (cmd_nm > max_tau_nm) {
            cmd_nm = max_tau_nm;
        } else if (cmd_nm < -max_tau_nm) {
            cmd_nm = -max_tau_nm;
        }

        /* Enforce +/-RW_MAX_RPM saturation ceiling physically. */
        const float next_rpm =
            g_sim.rw_rpm[i] + (cmd_nm / RW_WHEEL_INERTIA_KGM2) * dt_s * RAD_S_TO_RPM;
        if ((next_rpm > RW_MAX_RPM && cmd_nm > 0.0f) ||
            (next_rpm < -RW_MAX_RPM && cmd_nm < 0.0f)) {
            cmd_nm = 0.0f;
        }

        tau_rw[i] = cmd_nm;
        g_sim.rw_applied_torque_nm[i] = cmd_nm;
    }

    /* Total angular momentum H_tot = I*omega + h_rw. */
    float h_tot[3] = {};
    for (uint8_t i = 0U; i < 3U; ++i) {
        const float h_rw_i = RW_WHEEL_INERTIA_KGM2 * g_sim.rw_rpm[i] * RPM_TO_RAD_S;
        h_tot[i] = PLANT_INERTIA_KGM2[i] * g_sim.omega_rad_s[i] + h_rw_i;
    }

    float wxH[3] = {};
    adcs_vec3_cross(g_sim.omega_rad_s, h_tot, wxH);

    /* Rigid-body Euler equation: I*omega_dot = tau_mag - tau_rw - omega x (I*omega + h_rw). */
    float omega_mid[3] = {};
    for (uint8_t i = 0U; i < 3U; ++i) {
        const float w_dot = (tau_mag[i] - tau_rw[i] - wxH[i]) / PLANT_INERTIA_KGM2[i];
        omega_mid[i] = g_sim.omega_rad_s[i] + 0.5f * w_dot * dt_s;
        g_sim.omega_rad_s[i] += w_dot * dt_s;

        /* Advance wheel speed. */
        g_sim.rw_rpm[i] += (tau_rw[i] / RW_WHEEL_INERTIA_KGM2) * dt_s * RAD_S_TO_RPM;
        if (g_sim.rw_rpm[i] > RW_MAX_RPM) {
            g_sim.rw_rpm[i] = RW_MAX_RPM;
        } else if (g_sim.rw_rpm[i] < -RW_MAX_RPM) {
            g_sim.rw_rpm[i] = -RW_MAX_RPM;
        }
    }

    /* Exact exponential quaternion integration using midpoint angular rate. */
    float q_next[4] = {};
    if (adcs_quat_propagate(g_sim.q_b2i, omega_mid, dt_s, q_next)) {
        for (uint8_t i = 0U; i < 4U; ++i) {
            g_sim.q_b2i[i] = q_next[i];
        }
    }
}

void advance_physics_to_now()
{
    init_plant_if_needed();

    const uint32_t now_tick = static_cast<uint32_t>(rtems_clock_get_ticks_since_boot());
    const uint32_t delta_ticks = now_tick - g_sim.last_phys_tick;
    if (delta_ticks == 0U) {
        return;
    }

    const uint32_t tps = static_cast<uint32_t>(rtems_clock_get_ticks_per_second());
    float dt_s = (tps > 0U)
        ? (static_cast<float>(delta_ticks) / static_cast<float>(tps))
        : (static_cast<float>(delta_ticks) * 0.001f);

    /* Guard against huge jumps when paused in GDB. */
    if (dt_s > 0.25f) {
        dt_s = 0.10f;
    }

    g_sim.last_phys_tick = now_tick;

    float b_eci[3] = {};
    float sun_eci[3] = {};
    fetch_current_environment(b_eci, sun_eci, nullptr);

    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    uint32_t steps = static_cast<uint32_t>(dt_s / 0.01f);
    if (steps < 1U) {
        steps = 1U;
    }
    const float sub_dt = dt_s / static_cast<float>(steps);
    for (uint32_t s = 0U; s < steps; ++s) {
        step_dynamics_substep(sub_dt, b_eci);
    }
    rtems_interrupt_enable(level);
}

/* ========================================================================= */
/* Minimal Fixed-Point Formatter (0 heap, < 64 B stack)                      */
/* ========================================================================= */

struct line_builder_t {
    char *buf;
    size_t cap;
    size_t len;
};

void lb_putc(line_builder_t *lb, char c)
{
    if (lb->len + 1U < lb->cap) {
        lb->buf[lb->len++] = c;
        lb->buf[lb->len] = '\0';
    }
}

void lb_puts(line_builder_t *lb, const char *s)
{
    while (s && *s != '\0') {
        lb_putc(lb, *s++);
    }
}

void lb_put_u32(line_builder_t *lb, uint32_t val, uint8_t min_digits)
{
    char tmp[12];
    uint8_t n = 0U;
    do {
        tmp[n++] = static_cast<char>('0' + (val % 10U));
        val /= 10U;
    } while (val > 0U && n < sizeof(tmp));

    while (n < min_digits && n < sizeof(tmp)) {
        tmp[n++] = '0';
    }
    while (n > 0U) {
        lb_putc(lb, tmp[--n]);
    }
}

void lb_put_i32(line_builder_t *lb, int32_t val)
{
    if (val < 0) {
        lb_putc(lb, '-');
        const uint32_t mag = static_cast<uint32_t>(-(val + 1)) + 1U;
        lb_put_u32(lb, mag, 1U);
    } else {
        lb_put_u32(lb, static_cast<uint32_t>(val), 1U);
    }
}

void lb_put_fixed(line_builder_t *lb, float val, uint8_t decimals)
{
    if (!std::isfinite(val)) {
        lb_puts(lb, "NaN");
        return;
    }
    if (val < 0.0f) {
        lb_putc(lb, '-');
        val = -val;
    }
    uint32_t scale = 1U;
    for (uint8_t i = 0U; i < decimals; ++i) {
        scale *= 10U;
    }
    const uint32_t scaled = static_cast<uint32_t>(val * static_cast<float>(scale) + 0.5f);
    lb_put_u32(lb, scaled / scale, 1U);
    if (decimals > 0U) {
        lb_putc(lb, '.');
        lb_put_u32(lb, scaled % scale, decimals);
    }
}

const char *mode_name(uint8_t mode)
{
    switch (mode) {
        case ADCS_MODE_SAFE:              return "SAFE";
        case ADCS_MODE_DETUMBLING:        return "DETUMB";
        case ADCS_MODE_RW_CONTROL:        return "RW_DMP";
        case ADCS_MODE_RW_MANUAL_TEST:    return "RW_MAN";
        case ADCS_MODE_POINTING_INERTIAL: return "PT_INR";
        case ADCS_MODE_POINTING_NADIR:    return "PT_NAD";
        case ADCS_MODE_POINTING_SUN:      return "PT_SUN";
        default:                          return "UNK";
    }
}

const char *status_name(uint8_t status)
{
    switch (status) {
        case ADCS_BDOT_STATUS_NO_FIELD:          return "NO_B";
        case ADCS_BDOT_STATUS_ACTIVE:            return "BDOT";
        case ADCS_BDOT_STATUS_INITIALIZING:      return "INIT";
        case ADCS_BDOT_STATUS_DETUMBLED:         return "DWELL";
        case ADCS_BDOT_STATUS_GYRO_ERROR:        return "GYR_E";
        case ADCS_BDOT_STATUS_DISABLED:          return "OFF";
        case ADCS_BDOT_STATUS_RW_ACTIVE:         return "RW_ON";
        case ADCS_BDOT_STATUS_RW_DESAT:          return "DESAT";
        case ADCS_BDOT_STATUS_RW_MANUAL:         return "MAN";
        case ADCS_BDOT_STATUS_RW_FAULT:          return "RW_F";
        case ADCS_BDOT_STATUS_POINTING_SLEW:     return "SLEW";
        case ADCS_BDOT_STATUS_POINTING_LOCKED:   return "LOCK";
        case ADCS_BDOT_STATUS_POINTING_DESAT:    return "P_DSAT";
        case ADCS_BDOT_STATUS_POINTING_WAIT_ATT: return "W_ATT";
        default:                                 return "?";
    }
}

void print_help_banner()
{
    debug_uart2_write(
        "\r\n========================================================================\r\n"
        " ADCS Rev. 2 / RTEMS 6 QEMU 6-DOF SIL Simulation (STM32F4 Cortex-M4)\r\n"
        " Tasks: CTRL(10Hz) ADET(10Hz) ORBT(1Hz) HKEP(10Hz) TMTC(CAN) WDOG(2Hz)\r\n"
        " Keys : [1]Detumble [2]RW_Damp [4]Inertial [5]Nadir [6]Sun [0]Safe\r\n"
        "        [t]Inject +32dps tumble  [d]Spin RWs 4800rpm  [h]Help  Ctrl-A x=Quit\r\n"
        "========================================================================\r\n");
}

void poll_interactive_uart2_keys()
{
#if defined(__arm__) || defined(__thumb__)
    auto *const usart = reinterpret_cast<qemu_usart_regs_t *>(STM32F411_USART2_BASE);
    if ((usart->cr1 & QEMU_USART_CR1_RE) == 0U) {
        usart->cr1 |= QEMU_USART_CR1_RE;
    }

    while ((usart->sr & QEMU_USART_SR_RXNE) != 0U) {
        const char ch = static_cast<char>(usart->dr & 0xFFU);
        switch (ch) {
            case '0':
                (void) adcs_set_mode(ADCS_MODE_SAFE);
                debug_uart2_write("[CMD] Mode -> SAFE\r\n");
                break;
            case '1':
                (void) adcs_set_mode(ADCS_MODE_DETUMBLING);
                debug_uart2_write("[CMD] Mode -> DETUMBLING\r\n");
                break;
            case '2':
                (void) adcs_set_mode(ADCS_MODE_RW_CONTROL);
                debug_uart2_write("[CMD] Mode -> RW_CONTROL\r\n");
                break;
            case '4':
                (void) adcs_set_mode(ADCS_MODE_POINTING_INERTIAL);
                debug_uart2_write("[CMD] Mode -> POINTING_INERTIAL\r\n");
                break;
            case '5':
                (void) adcs_set_mode(ADCS_MODE_POINTING_NADIR);
                debug_uart2_write("[CMD] Mode -> POINTING_NADIR\r\n");
                break;
            case '6':
                (void) adcs_set_mode(ADCS_MODE_POINTING_SUN);
                debug_uart2_write("[CMD] Mode -> POINTING_SUN\r\n");
                break;
            case 't':
            case 'T': {
                rtems_interrupt_level level;
                rtems_interrupt_disable(level);
                g_sim.omega_rad_s[0] += 22.0f * DEG_TO_RAD;
                g_sim.omega_rad_s[1] -= 18.0f * DEG_TO_RAD;
                g_sim.omega_rad_s[2] += 15.0f * DEG_TO_RAD;
                rtems_interrupt_enable(level);
                debug_uart2_write("[SIM] Injected tumble kick (+32 dps) -> watch FDIR!\r\n");
                break;
            }
            case 'd':
            case 'D': {
                rtems_interrupt_level level;
                rtems_interrupt_disable(level);
                g_sim.rw_rpm[0] = 4800.0f;
                g_sim.rw_rpm[1] = -4500.0f;
                g_sim.rw_rpm[2] = 4200.0f;
                rtems_interrupt_enable(level);
                debug_uart2_write("[SIM] Set RW speeds to [4800, -4500, 4200] RPM -> watch desat!\r\n");
                break;
            }
            case 'h':
            case 'H':
            case '?':
                print_help_banner();
                break;
            default:
                break;
        }
    }
#endif
}

void emit_live_telemetry_line()
{
    const uint32_t ticks = static_cast<uint32_t>(rtems_clock_get_ticks_since_boot());
    const uint32_t tps = static_cast<uint32_t>(rtems_clock_get_ticks_per_second());
    const uint32_t sim_s = (tps > 0U) ? (ticks / tps) : (ticks / 1000U);

    float q_true[4] = {};
    float w_true_rad[3] = {};
    uint32_t can_pkts = 0U;
    rtems_interrupt_level level;
    rtems_interrupt_disable(level);
    for (uint8_t i = 0U; i < 4U; ++i) {
        q_true[i] = g_sim.q_b2i[i];
    }
    for (uint8_t i = 0U; i < 3U; ++i) {
        w_true_rad[i] = g_sim.omega_rad_s[i];
    }
    can_pkts = g_sim.mcp.tx_csp_packets;
    rtems_interrupt_enable(level);

    bdot_telemetry_snapshot_t bdot_snap{};
    bdot_get_telemetry_snapshot(&bdot_snap);

    adcs_pointing_snapshot_t pt_snap{};
    adcs_get_pointing_snapshot(&pt_snap);

    attitude_estimate_t att{};
    (void) attitude_determination_get_estimate(&att);

    orbit_reference_t orb{};
    (void) orbit_prediction_get_reference(&orb);

    rw_telemetry_t rw_tm{};
    (void) rw_get_last_telemetry(&rw_tm);

    const float w_norm_dps = adcs_vec3_norm(w_true_rad) * RAD_TO_DEG;
    const float mekf_err_deg = adcs_quat_error_angle_deg(q_true, att.q_b2i);
    const float b_ut = orb.valid ? (adcs_vec3_norm(orb.b_eci_tesla) * 1.0e6f) : 0.0f;

    line_builder_t lb = {g_log_line, sizeof(g_log_line), 0U};
    g_log_line[0] = '\0';

    lb_puts(&lb, "[T+");
    lb_put_u32(&lb, sim_s, 4U);
    lb_puts(&lb, "s] ");
    lb_puts(&lb, mode_name(pt_snap.mode));
    lb_putc(&lb, '/');
    lb_puts(&lb, status_name(pt_snap.status));

    lb_puts(&lb, " | w=");
    lb_put_fixed(&lb, w_norm_dps, 2U);
    lb_puts(&lb, "dps");

    lb_puts(&lb, " | MEKF=");
    lb_puts(&lb, att.converged ? "OK(" : "INIT(");
    lb_put_fixed(&lb, mekf_err_deg, 2U);
    lb_puts(&lb, "d)");

    lb_puts(&lb, " ptErr=");
    if (pt_snap.mode >= ADCS_MODE_POINTING_INERTIAL) {
        lb_put_fixed(&lb, pt_snap.pointing_error_deg, 2U);
        lb_putc(&lb, 'd');
    } else {
        lb_puts(&lb, "--");
    }

    lb_puts(&lb, " | RW=[");
    lb_put_i32(&lb, static_cast<int32_t>(rw_tm.rpm[0]));
    lb_putc(&lb, ',');
    lb_put_i32(&lb, static_cast<int32_t>(rw_tm.rpm[1]));
    lb_putc(&lb, ',');
    lb_put_i32(&lb, static_cast<int32_t>(rw_tm.rpm[2]));
    lb_puts(&lb, "]");

    lb_puts(&lb, " | B=");
    lb_put_fixed(&lb, b_ut, 1U);
    lb_puts(&lb, "uT ");
    lb_puts(&lb, orb.valid ? (orb.eclipsed ? "ECL" : "SUN") : "NO_ORB");

    lb_puts(&lb, " | CAN_TM=");
    lb_put_u32(&lb, can_pkts, 1U);
    lb_puts(&lb, " WDOG=");
    lb_puts(&lb, (watchdog_get_expired_mask() == 0U) ? "OK" : "EXP");
    lb_puts(&lb, "\r\n");

    debug_uart2_write(g_log_line);
}

/* Encode differential voltage to 24-bit signed ADS1257 big-endian bytes. */
void encode_ads1257_volts(float volts, uint8_t pga_code, uint8_t out[3])
{
    const float gain = static_cast<float>(1U << (pga_code & 0x07U));
    const float full_scale = (2.0f * ADS1257_VREF_VOLTS) / gain;
    float norm = (full_scale > 0.0f) ? (volts / full_scale) : 0.0f;
    if (norm > 0.9999f) {
        norm = 0.9999f;
    } else if (norm < -0.9999f) {
        norm = -0.9999f;
    }
    const int32_t code = static_cast<int32_t>(norm * 8388607.0f);
    const uint32_t u = static_cast<uint32_t>(code) & 0x00FFFFFFUL;
    out[0] = static_cast<uint8_t>((u >> 16U) & 0xFFU);
    out[1] = static_cast<uint8_t>((u >> 8U) & 0xFFU);
    out[2] = static_cast<uint8_t>(u & 0xFFU);
}

bool handle_virtual_ads1257_transfer(
    ads1257_dev_t dev,
    const uint8_t *tx,
    uint8_t *rx,
    size_t length)
{
    ads1257_virt_t &adc = g_sim.ads[dev];

    if (tx && length > 0U) {
        const uint8_t cmd = tx[0];
        if (cmd == ADS1257_CMD_RESET) {
            std::memset(adc.regs, 0, sizeof(adc.regs));
            adc.pending_op = 0U;
        } else if ((cmd & 0xF0U) == ADS1257_CMD_WREG && length >= 3U) {
            const uint8_t reg = cmd & 0x0FU;
            const uint8_t count = static_cast<uint8_t>((tx[1] & 0x0FU) + 1U);
            for (uint8_t i = 0U; i < count && (2U + i) < length; ++i) {
                if ((reg + i) < sizeof(adc.regs)) {
                    adc.regs[reg + i] = tx[2U + i];
                }
            }
            adc.pending_op = 0U;
        } else if ((cmd & 0xF0U) == ADS1257_CMD_RREG && length >= 2U) {
            adc.pending_op = 1U;
            adc.pending_reg = cmd & 0x0FU;
        } else if (cmd == ADS1257_CMD_RDATA) {
            adc.pending_op = 2U;
        }
        return true;
    }

    if (rx && length > 0U) {
        if (adc.pending_op == 1U) {
            for (size_t i = 0U; i < length; ++i) {
                const uint8_t idx = static_cast<uint8_t>(adc.pending_reg + i);
                rx[i] = (idx < sizeof(adc.regs)) ? adc.regs[idx] : 0U;
            }
            adc.pending_op = 0U;
            return true;
        }

        if (adc.pending_op == 2U && length >= 3U) {
            const uint8_t pos_ain = static_cast<uint8_t>((adc.regs[ADS1257_REG_MUX] >> 4U) & 0x0FU);
            const uint8_t pga = adc.regs[ADS1257_REG_ADCON] & 0x07U;

            float b_eci[3] = {};
            float sun_eci[3] = {};
            bool eclipsed = false;
            fetch_current_environment(b_eci, sun_eci, &eclipsed);

            float q_true[4] = {};
            rtems_interrupt_level level;
            rtems_interrupt_disable(level);
            for (uint8_t i = 0U; i < 4U; ++i) {
                q_true[i] = g_sim.q_b2i[i];
            }
            rtems_interrupt_enable(level);

            float v_diff = 0.0f;
            if (dev == ADS1257_DEV_MAG) {
                float b_body[3] = {};
                adcs_quat_rotate_i2b(q_true, b_eci, b_body);
                const float axis_scales[3] = {
                    HMC100X_AXIS_X_SCALE, HMC100X_AXIS_Y_SCALE, HMC100X_AXIS_Z_SCALE
                };
                if (pos_ain < 3U) {
                    const float b_gauss = (b_body[pos_ain] / axis_scales[pos_ain]) * 1.0e4f;
                    const float v_sig =
                        b_gauss * HMC100X_AMP_GAIN * HMC100X_SENSITIVITY_V_V_GAUSS * HMC100X_VBRIDGE_VOLTS;
                    const float polarity = g_sim.hmc_sr_set_high ? 1.0f : -1.0f;
                    /* Add bridge DC offset (removed by Set/Reset chopping) + ~0.12 uT noise. */
                    v_diff = HMC_BRIDGE_OFFSET_V + polarity * v_sig + next_noise_unit() * 1.5e-4f;
                }
            } else {
                /* ADS1257_DEV_SUN: 2-channel Coarse Sun Sensor. */
                if (!eclipsed && pos_ain < CSS_CHANNEL_COUNT) {
                    float s_body[3] = {};
                    adcs_quat_rotate_i2b(q_true, sun_eci, s_body);
                    const float cos_i = adcs_vec3_dot(s_body, CSS_NORMALS[pos_ain]);
                    if (cos_i > 0.0f) {
                        v_diff = cos_i * ADCS_CSS_VMAX_VOLTS + next_noise_unit() * 0.008f;
                        if (v_diff < 0.0f) {
                            v_diff = 0.0f;
                        } else if (v_diff > ADCS_CSS_VMAX_VOLTS) {
                            v_diff = ADCS_CSS_VMAX_VOLTS;
                        }
                    } else {
                        v_diff = 0.005f;
                    }
                } else {
                    v_diff = 0.005f;
                }
            }

            encode_ads1257_volts(v_diff, pga, rx);
            adc.pending_op = 0U;
            return true;
        }
    }

    return true;
}

bool handle_virtual_mcp2515_transfer(const uint8_t *tx, uint8_t *rx, size_t length)
{
    if (!tx || length == 0U) {
        return true;
    }

    mcp2515_virt_t &m = g_sim.mcp;
    const uint8_t cmd = tx[0];

    switch (cmd) {
        case 0xC0U: /* RESET */
            std::memset(m.regs, 0, sizeof(m.regs));
            m.regs[0x0EU] = 0x80U; /* CANSTAT = Config mode */
            m.regs[0x0FU] = 0x80U; /* CANCTRL = Config mode */
            break;

        case 0x03U: /* READ */
            if (rx && length >= 3U) {
                const uint8_t addr = tx[1];
                for (size_t i = 2U; i < length; ++i) {
                    const uint8_t idx = static_cast<uint8_t>((addr + (i - 2U)) & 0x7FU);
                    rx[i] = m.regs[idx];
                }
            }
            break;

        case 0x02U: /* WRITE */
            if (length >= 3U) {
                const uint8_t addr = tx[1];
                for (size_t i = 2U; i < length; ++i) {
                    const uint8_t idx = static_cast<uint8_t>((addr + (i - 2U)) & 0x7FU);
                    m.regs[idx] = tx[i];
                    if (idx == 0x0FU) {
                        m.regs[0x0EU] = static_cast<uint8_t>((m.regs[0x0EU] & 0x1FU) | (tx[i] & 0xE0U));
                    }
                }
            }
            break;

        case 0x05U: /* BIT MODIFY */
            if (length >= 4U) {
                const uint8_t idx = tx[1] & 0x7FU;
                const uint8_t mask = tx[2];
                const uint8_t val = tx[3];
                m.regs[idx] = static_cast<uint8_t>((m.regs[idx] & ~mask) | (val & mask));
                if (idx == 0x0FU) {
                    m.regs[0x0EU] = static_cast<uint8_t>((m.regs[0x0EU] & 0x1FU) | (m.regs[0x0FU] & 0xE0U));
                }
            }
            break;

        case 0xA0U: /* READ STATUS (all TX buffers free, no RX pending) */
            if (rx && length >= 2U) {
                rx[1] = 0x00U;
            }
            break;

        case 0x40U: /* LOAD TXB0 */
        case 0x42U: /* LOAD TXB1 */
        case 0x44U: /* LOAD TXB2 */ {
            const uint8_t slot = static_cast<uint8_t>((cmd - 0x40U) >> 1U);
            if (slot < 3U) {
                const size_t n = (length - 1U < 13U) ? (length - 1U) : 13U;
                std::memcpy(m.txb[slot], &tx[1], n);
            }
            break;
        }

        default:
            if ((cmd & 0xF8U) == 0x80U) {
                /* RTS TXB0..2 */
                for (uint8_t slot = 0U; slot < 3U; ++slot) {
                    if ((cmd & (1U << slot)) != 0U) {
                        ++m.tx_frames;
                        bool is_ext = false;
                        const uint32_t ext_id = mcp2515_decode_ext_id(m.txb[slot], &is_ext);
                        /* CFP bit 18 = TYPE (0 = BEGIN of a new CSP packet, 1 = MORE). */
                        if (is_ext && ((ext_id >> 18U) & 0x1UL) == 0UL) {
                            ++m.tx_csp_packets;
                        }
                    }
                }
            }
            break;
    }

    return true;
}

} // namespace

/* ========================================================================= */
/* QEMU STM32F4 BSP Startup Wrapper (ARMv7-M only)                           */
/* ========================================================================= */

#if defined(__arm__) || defined(__thumb__)
extern "C" void __wrap_bsp_start(void)
{
    /*
     * Skip RTEMS stm32f4 init_main_osc() RCC spin-wait so QEMU < 9.2 boots
     * directly into RTEMS Init() with SysTick & NVIC operational.
     */
    bsp_interrupt_initialize();
}
#endif

/* ========================================================================= */
/* Strong Overrides of ADCS Weak Hardware Boundary Hooks                     */
/* ========================================================================= */

extern "C" bool stm32f411_hw_init_pll_76m8(void)
{
    init_plant_if_needed();
    return true;
}

extern "C" bool stm32f411_hw_init_ads1257_clocks(void)
{
    return true;
}

extern "C" void ehs_hw_init(void)
{
}

extern "C" void ehs_hw_write_pins(bool enable, bool boot)
{
    (void) enable;
    (void) boot;
}

extern "C" uint32_t watchdog_hw_read_and_clear_reset_flags(void)
{
    init_plant_if_needed();
    return 0U;
}

extern "C" void watchdog_hw_iwdg_start(uint32_t prescaler_code, uint32_t reload_value)
{
    (void) prescaler_code;
    (void) reload_value;
    init_plant_if_needed();

    /* Seed RTEMS wall clock early so orbit_prediction_task has valid UTC at boot. */
    (void) orbit_prediction_set_unix_time(static_cast<uint32_t>(ADCS_QEMU_START_UNIX_TIME));
}

extern "C" void watchdog_hw_iwdg_refresh(void)
{
    init_plant_if_needed();

    /* Install default LEO TLE once if no compile-time TLE was provided. */
    if (!g_sim.tle_seeded) {
        float lat = 0.0f;
        float lon = 0.0f;
        uint8_t orb_status = ORBIT_PREDICTION_STATUS_UNAVAILABLE;
        (void) orbit_prediction_get_latest(&lat, &lon, &orb_status);
        if (orb_status == ORBIT_PREDICTION_STATUS_UNAVAILABLE ||
            orb_status == ORBIT_PREDICTION_STATUS_INVALID_TLE) {
            (void) orbit_prediction_set_tle(ADCS_QEMU_DEFAULT_TLE_1, ADCS_QEMU_DEFAULT_TLE_2);
        }
        g_sim.tle_seeded = true;
    }

    if (!g_sim.banner_printed) {
        g_sim.banner_printed = true;
        print_help_banner();
    }

    poll_interactive_uart2_keys();

    ++g_sim.wdog_refresh_count;
    /* watchdog_task calls refresh at 2 Hz -> emit live status row at 1.0 Hz. */
    if ((g_sim.wdog_refresh_count & 1U) == 1U) {
        emit_live_telemetry_line();
    }
}

extern "C" bool drv8833_hw_init(uint16_t *arr_out)
{
    init_plant_if_needed();
    if (arr_out) {
        *arr_out = SIM_PWM_ARR;
    }
    return true;
}

extern "C" void drv8833_hw_write_axis_ccr(uint8_t axis, uint16_t ccr_in1, uint16_t ccr_in2)
{
    if (axis < 3U) {
        g_sim.mtq_ccr1[axis] = ccr_in1;
        g_sim.mtq_ccr2[axis] = ccr_in2;
        update_mtq_physical_outputs();
    }
}

extern "C" void drv8833_hw_set_sleep(bool u30_awake, bool u31_awake)
{
    g_sim.mtq_u30_awake = u30_awake;
    g_sim.mtq_u31_awake = u31_awake;
    update_mtq_physical_outputs();
}

extern "C" void drv8833_hw_read_nfault(bool *u30_fault_low, bool *u31_fault_low)
{
    if (u30_fault_low) {
        *u30_fault_low = false;
    }
    if (u31_fault_low) {
        *u31_fault_low = false;
    }
}

extern "C" void drv8833_hw_delay_wake_ms(void)
{
}

extern "C" bool stm32f411_adc_hw_init(void)
{
    init_plant_if_needed();
    return true;
}

extern "C" bool stm32f411_adc_hw_sample_raw(uint8_t adc_channel, uint16_t *raw12_out)
{
    if (!raw12_out) {
        return false;
    }

    float amps = 0.0f;
    if (adc_channel == ADCS_ADC_COIL_X_CH) {
        amps = g_sim.mtq_current_a[0];
    } else if (adc_channel == ADCS_ADC_COIL_Y_CH) {
        amps = g_sim.mtq_current_a[1];
    } else if (adc_channel == ADCS_ADC_COIL_Z_CH) {
        amps = g_sim.mtq_current_a[2];
    } else if (adc_channel == ADCS_ADC_BUS_5V_CH) {
        amps = 0.14f +
            std::fabs(g_sim.mtq_current_a[0]) +
            std::fabs(g_sim.mtq_current_a[1]) +
            std::fabs(g_sim.mtq_current_a[2]);
    }

    float volts = 0.5f * ADCS_ADC_VDDA_VOLTS + TMCS1101A3B_SENSITIVITY_V_PER_A * amps;
    if (volts < 0.0f) {
        volts = 0.0f;
    } else if (volts > ADCS_ADC_VDDA_VOLTS) {
        volts = ADCS_ADC_VDDA_VOLTS;
    }
    *raw12_out = static_cast<uint16_t>((volts / ADCS_ADC_VDDA_VOLTS) * 4095.0f + 0.5f);
    return true;
}

extern "C" void a3g4250d_hw_configure_pins(void)
{
}

extern "C" void hmc100x_hw_sr_pins_init(void)
{
}

extern "C" void hmc100x_hw_sr_set_polarity(bool set_high)
{
    g_sim.hmc_sr_set_high = set_high;
}

extern "C" void hmc100x_hw_delay_ms(uint32_t ms)
{
    (void) ms;
}

extern "C" void ads1257_hw_configure_drdy_pin(ads1257_dev_t dev)
{
    (void) dev;
}

extern "C" bool ads1257_hw_drdy_is_low(ads1257_dev_t dev)
{
    (void) dev;
    return true;
}

extern "C" void ads1257_hw_delay_us(uint32_t us)
{
    (void) us;
}

extern "C" void rw_hw_gpio_init(void)
{
}

extern "C" void rw_hw_set_en(bool enable_high)
{
    g_sim.rw_en_high = enable_high;
}

extern "C" bool rw_hw_read_fault_low(void)
{
    return false;
}

extern "C" void rw_hw_delay_ms(uint32_t ms)
{
    (void) ms;
}

extern "C" bool mcp2515_hw_gpio_irq_init(void (*isr_fn)(void *))
{
    (void) isr_fn;
    return true;
}

extern "C" void mcp2515_hw_set_reset_pin(bool assert_low)
{
    if (assert_low) {
        std::memset(g_sim.mcp.regs, 0, sizeof(g_sim.mcp.regs));
        g_sim.mcp.regs[0x0EU] = 0x80U;
        g_sim.mcp.regs[0x0FU] = 0x80U;
    }
}

extern "C" void mcp2515_hw_delay_ms(uint32_t ms)
{
    (void) ms;
}

extern "C" bool stm32f411_spi_hw_init(
    stm32f411_spi_bus_t bus,
    stm32f411_spi_mode_t mode,
    stm32f411_spi_br_t prescaler)
{
    (void) bus;
    (void) mode;
    (void) prescaler;
    init_plant_if_needed();
    return true;
}

extern "C" void stm32f411_spi_hw_cs_set(stm32f411_spi_bus_t bus, bool active_low)
{
    if (bus == SPI_BUS_MAG) {
        g_sim.ads[ADS1257_DEV_MAG].cs_active = active_low;
    } else if (bus == SPI_BUS_SUN) {
        g_sim.ads[ADS1257_DEV_SUN].cs_active = active_low;
    }
}

extern "C" bool stm32f411_spi_hw_transfer_raw(
    stm32f411_spi_bus_t bus,
    const uint8_t *tx,
    uint8_t *rx,
    size_t length)
{
    init_plant_if_needed();

    if (bus == SPI_BUS_MAG) {
        return handle_virtual_ads1257_transfer(ADS1257_DEV_MAG, tx, rx, length);
    }
    if (bus == SPI_BUS_SUN) {
        return handle_virtual_ads1257_transfer(ADS1257_DEV_SUN, tx, rx, length);
    }
    if (bus == SPI_BUS_CAN) {
        return handle_virtual_mcp2515_transfer(tx, rx, length);
    }
    return false;
}

extern "C" bool i2c_hw_init_bus(i2c_bus_id_t bus)
{
    (void) bus;
    init_plant_if_needed();
    return true;
}

extern "C" bool i2c_hw_write_registers(
    i2c_bus_id_t bus,
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    const uint8_t *data,
    size_t length)
{
    init_plant_if_needed();

    if (bus == I2C_BUS_GYRO && slave_addr_7bit == A3G4250D_I2C_ADDR_7BIT && data && length >= 1U) {
        const uint8_t reg = reg_addr & 0x7FU;
        if (reg == A3G4250D_CTRL_REG1) {
            g_sim.gyro_ctrl1 = data[0];
        } else if (reg == A3G4250D_CTRL_REG4) {
            g_sim.gyro_ctrl4 = data[0];
        } else if (reg == A3G4250D_CTRL_REG5) {
            g_sim.gyro_ctrl5 = data[0];
        }
        return true;
    }

    if (bus == I2C_BUS_RW && slave_addr_7bit == ADCS_RW_I2C_ADDR_7BIT &&
        reg_addr == RW_REG_COMMAND && data && length == RW_COMMAND_FRAME_SIZE) {
        if (rw_crc8_smbus(data, RW_COMMAND_FRAME_SIZE - 1U) != data[RW_COMMAND_FRAME_SIZE - 1U]) {
            return false;
        }
        float cmd[3] = {0.0f, 0.0f, 0.0f};
        std::memcpy(&cmd[0], &data[2], sizeof(float));
        std::memcpy(&cmd[1], &data[6], sizeof(float));
        std::memcpy(&cmd[2], &data[10], sizeof(float));

        rtems_interrupt_level level;
        rtems_interrupt_disable(level);
        g_sim.rw_cmd_mode = data[0];
        g_sim.rw_seq_ack = data[1];
        for (uint8_t i = 0U; i < 3U; ++i) {
            g_sim.rw_cmd_target[i] = cmd[i];
        }
        rtems_interrupt_enable(level);
        return true;
    }

    return false;
}

extern "C" bool i2c_hw_read_registers(
    i2c_bus_id_t bus,
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    uint8_t *buffer,
    size_t length)
{
    init_plant_if_needed();
    if (!buffer || length == 0U) {
        return false;
    }

    if (bus == I2C_BUS_GYRO && slave_addr_7bit == A3G4250D_I2C_ADDR_7BIT) {
        const uint8_t reg = reg_addr & 0x7FU;
        if (reg == A3G4250D_WHO_AM_I && length == 1U) {
            buffer[0] = A3G4250D_WHO_AM_I_VALUE;
            return true;
        }
        if (reg == A3G4250D_CTRL_REG1 && length == 1U) {
            buffer[0] = g_sim.gyro_ctrl1;
            return true;
        }
        if (reg == A3G4250D_CTRL_REG4 && length == 1U) {
            buffer[0] = g_sim.gyro_ctrl4;
            return true;
        }
        if (reg == A3G4250D_OUT_TEMP && length == 8U) {
            /* Advance 6-DOF spacecraft physics synchronously at start of each 10 Hz CTRL cycle. */
            advance_physics_to_now();

            /* Die temperature = 25 deg C -> OUT_TEMP = A3G4250D_TEMP_OFFSET_C - 25. */
            buffer[0] = static_cast<uint8_t>(static_cast<int8_t>(A3G4250D_TEMP_OFFSET_C - 25));
            buffer[1] = A3G4250D_STATUS_ZYXDA;

            for (uint8_t axis = 0U; axis < 3U; ++axis) {
                /* True rate + simulated bias + ~0.015 dps MEMS noise (prevents stuck-FDIR trip). */
                const float meas_dps =
                    g_sim.omega_rad_s[axis] * RAD_TO_DEG +
                    g_sim.gyro_bias_dps[axis] +
                    next_noise_unit() * 0.015f;
                float raw_f = meas_dps / A3G4250D_SENSITIVITY_DPS;
                if (raw_f > 32767.0f) {
                    raw_f = 32767.0f;
                } else if (raw_f < -32768.0f) {
                    raw_f = -32768.0f;
                }
                const int16_t raw = static_cast<int16_t>(std::lround(raw_f));
                buffer[2U + axis * 2U] = static_cast<uint8_t>(raw & 0xFF);
                buffer[3U + axis * 2U] = static_cast<uint8_t>((raw >> 8) & 0xFF);
            }
            return true;
        }
        return false;
    }

    if (bus == I2C_BUS_RW && slave_addr_7bit == ADCS_RW_I2C_ADDR_7BIT) {
        uint8_t status = RW_STATUS_IDLE_COAST;
        if (g_sim.rw_cmd_mode == RW_CMD_MODE_TORQUE_MNM) {
            status = RW_STATUS_ACTIVE_TORQUE;
        } else if (g_sim.rw_cmd_mode == RW_CMD_MODE_SPEED_RPM) {
            status = RW_STATUS_ACTIVE_SPEED;
        }

        if (reg_addr == RW_REG_ID_STATUS && length == RW_ID_STATUS_FRAME_SIZE) {
            buffer[0] = RW_WHO_AM_I_VALUE;
            buffer[1] = RW_PROTOCOL_VERSION;
            buffer[2] = status;
            buffer[3] = RW_FAULT_NONE;
            return true;
        }

        if (reg_addr == RW_REG_TELEMETRY && length == RW_TELEMETRY_FRAME_SIZE) {
            float rpm[3] = {};
            float tau_nm[3] = {};
            uint8_t seq_ack = 0U;

            rtems_interrupt_level level;
            rtems_interrupt_disable(level);
            for (uint8_t i = 0U; i < 3U; ++i) {
                rpm[i] = g_sim.rw_rpm[i];
                tau_nm[i] = g_sim.rw_applied_torque_nm[i];
            }
            seq_ack = g_sim.rw_seq_ack;
            rtems_interrupt_enable(level);

            std::memcpy(&buffer[0], &rpm[0], sizeof(float));
            std::memcpy(&buffer[4], &rpm[1], sizeof(float));
            std::memcpy(&buffer[8], &rpm[2], sizeof(float));

            for (uint8_t i = 0U; i < 3U; ++i) {
                const int16_t ma = static_cast<int16_t>(25.0f + std::fabs(tau_nm[i]) * 180000.0f);
                buffer[12U + i * 2U] = static_cast<uint8_t>(ma & 0xFF);
                buffer[13U + i * 2U] = static_cast<uint8_t>((ma >> 8) & 0xFF);
            }

            buffer[18] = static_cast<uint8_t>(static_cast<int8_t>(28)); /* 28 deg C */
            buffer[19] = status;
            buffer[20] = RW_FAULT_NONE;
            buffer[21] = seq_ack;
            buffer[22] = 0x00U;
            buffer[23] = rw_crc8_smbus(buffer, RW_TELEMETRY_FRAME_SIZE - 1U);
            return true;
        }
        return false;
    }

    return false;
}
