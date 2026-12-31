/*
 * adcs_telemetry.cpp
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

#include <cmath>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <rtems.h>

#include "adcs_telemetry.h"
#include "../../csp/csp_packet.h"
#include "../../csp/adcs_csp.h"
#include "../utils/adcs.h"
#include "../utils/HK_ADCS_STATUS.h"
#include "../a3g4250d/a3g4250d.h"
#include "../hmc100x/hmc100x_mag.h"
#include "../drv8833/drv8833_mtq.h"
#include "../can/mcp2515.h"
#include "../stm32f411_adc.h"
#include "../sun_sensor/coarse_sun_sensor.h"
#include "../reaction_wheels/rw_i2c.h"
#include "../../rtems/queues/queues.h"
#include "../../rtems/tasks/attitude_determination_task.h"
#include "../../rtems/tasks/control_task.h"
#include "../../rtems/tasks/orbit_prediction_task.h"
#include "../../rtems/tasks/watchdogtask.h"

namespace {

/*
 * Clears pkt, addresses it from ADCS:source_port to OBDH:destination_port
 * and writes the message ID.  Returns the payload area (after the ID).
 */
uint8_t *initialise_message(
    csp_packet_t *pkt,
    uint8_t priority,
    uint8_t source_port,
    uint8_t destination_port,
    uint8_t id,
    uint16_t payload_length)
{
    memset(pkt, 0, sizeof(*pkt));
    pkt->priority = priority;
    pkt->source = ADCS_CSP_ADDRESS;
    pkt->destination = ADCS_CSP_OBDH_ADDRESS;
    pkt->source_port = source_port;
    pkt->destination_port = destination_port;
    pkt->data[0] = id;
    pkt->length = (uint16_t) (ADCS_MSG_ID_SIZE + payload_length);
    return &pkt->data[ADCS_MSG_ID_SIZE];
}

uint8_t *initialise_hk(csp_packet_t *pkt, uint8_t id, uint16_t payload_length)
{
    return initialise_message(pkt, CSP_PRIO_NORM, ADCS_CSP_PORT_HK,
                              ADCS_CSP_OBDH_HK_PORT, id, payload_length);
}

uint8_t *initialise_tm(csp_packet_t *pkt, uint8_t id, uint16_t payload_length)
{
    return initialise_message(pkt, CSP_PRIO_NORM, ADCS_CSP_PORT_TM,
                              ADCS_CSP_OBDH_TM_PORT, id, payload_length);
}

uint8_t *initialise_event(csp_packet_t *pkt, uint8_t id, uint16_t payload_length)
{
    return initialise_message(pkt, CSP_PRIO_HIGH, ADCS_CSP_PORT_EVENT,
                              ADCS_CSP_OBDH_EVENT_PORT, id, payload_length);
}

void put_float(uint8_t *destination, float value)
{
    memcpy(destination, &value, sizeof(value));
}

void put_u32_be(uint8_t *destination, uint32_t value)
{
    destination[0] = (uint8_t) (value >> 24U);
    destination[1] = (uint8_t) (value >> 16U);
    destination[2] = (uint8_t) (value >> 8U);
    destination[3] = (uint8_t) value;
}

void put_i16_be(uint8_t *destination, int16_t value)
{
    const uint16_t raw = static_cast<uint16_t>(value);
    destination[0] = static_cast<uint8_t>(raw >> 8U);
    destination[1] = static_cast<uint8_t>(raw & 0xFFU);
}

void put_i16_le(uint8_t *destination, int16_t value)
{
    const uint16_t raw = static_cast<uint16_t>(value);
    destination[0] = static_cast<uint8_t>(raw & 0xFFU);
    destination[1] = static_cast<uint8_t>(raw >> 8U);
}

int16_t amps_to_clamped_ma(float amps)
{
    if (!std::isfinite(amps)) {
        return 0;
    }
    const float ma = amps * 1000.0f;
    if (ma >= 32767.0f) {
        return 32767;
    }
    if (ma <= -32767.0f) {
        return -32767;
    }
    return static_cast<int16_t>(std::lround(ma));
}

/* base_length is the HK payload size before the orbit record (ID excluded). */
void append_orbit_location(csp_packet_t *pkt, uint16_t base_length)
{
    float latitude_degrees = 0.0f;
    float longitude_degrees = 0.0f;
    uint8_t status = ORBIT_PREDICTION_STATUS_UNAVAILABLE;
    uint8_t *payload = &pkt->data[ADCS_MSG_ID_SIZE];

    (void) orbit_prediction_get_latest(
        &latitude_degrees,
        &longitude_degrees,
        &status);
    payload[base_length] = status;
    put_float(&payload[base_length + 1U], latitude_degrees);
    put_float(&payload[base_length + 5U], longitude_degrees);
    pkt->length = (uint16_t) (ADCS_MSG_ID_SIZE + base_length +
                              ADCS_HK_ORBIT_LOCATION_PAYLOAD_SIZE);
}

} // namespace

void adcs_build_bdot_telemetry(
    csp_packet_t *pkt,
    uint8_t status,
    uint8_t gyro_status,
    const float gyro_dps[3],
    const float magnetic_field_tesla[3],
    const float magnetic_field_rate_tesla_per_second[3],
    const float magnetic_dipole_am2[3],
    float gain_am2_s_per_tesla)
{
    if (!pkt || !gyro_dps || !magnetic_field_tesla ||
        !magnetic_field_rate_tesla_per_second || !magnetic_dipole_am2) {
        return;
    }

    uint8_t *payload = initialise_tm(pkt, ADCS_TM_BDOT, ADCS_TM_BDOT_PAYLOAD_SIZE);
    payload[0] = status;
    payload[1] = gyro_status;

    for (uint8_t axis = 0; axis < 3U; ++axis) {
        put_float(&payload[2U + axis * sizeof(float)], gyro_dps[axis]);
        put_float(&payload[14U + axis * sizeof(float)], magnetic_field_tesla[axis]);
        put_float(&payload[26U + axis * sizeof(float)],
                  magnetic_field_rate_tesla_per_second[axis]);
        put_float(&payload[38U + axis * sizeof(float)], magnetic_dipole_am2[axis]);
    }

    put_float(&payload[50U], gain_am2_s_per_tesla);
}

void adcs_build_gyro_telemetry(
    csp_packet_t *pkt,
    uint8_t gyro_status,
    const float gyro_dps[3])
{
    if (!pkt || !gyro_dps) {
        return;
    }

    uint8_t *payload = initialise_tm(pkt, ADCS_TM_GYRO, ADCS_TM_GYRO_PAYLOAD_SIZE);
    payload[0] = gyro_status;

    for (uint8_t axis = 0; axis < 3U; ++axis) {
        put_float(&payload[1U + axis * sizeof(float)], gyro_dps[axis]);
    }
}

void adcs_build_parser_error_telemetry(
    csp_packet_t *pkt,
    int parser_status,
    uint16_t received_size)
{
    if (!pkt) {
        return;
    }

    uint8_t *payload = initialise_event(
        pkt,
        ADCS_TM_PARSER_ERROR,
        ADCS_TM_PARSER_ERROR_PAYLOAD_SIZE);
    payload[0] = (uint8_t) parser_status;
    payload[1] = (uint8_t) (received_size >> 8);
    payload[2] = (uint8_t) received_size;
}

void adcs_build_uart_link_error_telemetry(
    csp_packet_t *pkt,
    uint32_t error_flags,
    uint32_t dropped_bytes)
{
    if (!pkt) {
        return;
    }

    uint8_t *payload = initialise_event(
        pkt,
        ADCS_TM_LINK_ERROR,
        ADCS_TM_LINK_ERROR_PAYLOAD_SIZE);
    put_u32_be(&payload[0], error_flags);
    put_u32_be(&payload[4], dropped_bytes);
}

bool adcs_send_telemetry(const csp_packet_t *pkt)
{
    if (!pkt || queue_tx == RTEMS_ID_NONE) {
        return false;
    }

    return rtems_message_queue_send(queue_tx, pkt, sizeof(*pkt)) == RTEMS_SUCCESSFUL;
}

extern "C" int check_telemetry(csp_packet_t *pkt, bool hk, uint8_t id) {

    if (!pkt) return -1;

    /* initialise_*() clears the packet: never transmit stale stack bytes. */

    if (hk) {

        switch (id) {

            case HK_ADCS_STATUS:
            {
                const uint8_t adcs_status = get_status();
                uint8_t *payload = initialise_hk(pkt, HK_ADCS_STATUS, 2U);

                payload[0] = adcs_status;
                payload[1] = adcs_status == 0xff
                    ? ADCS_GYRO_STATUS_ERROR
                    : ADCS_GYRO_STATUS_VALID;
                append_orbit_location(pkt, 2U);
                break;
            }

            case HK_ADCS_POWER:
            {
                uint8_t *payload = initialise_hk(
                    pkt,
                    HK_ADCS_POWER,
                    ADCS_HK_POWER_BASE_PAYLOAD_SIZE);
                uint8_t valid_mask = 0x00U;
                float bus_5v_amps = 0.0f;
                float coil_amps[3] = {0.0f, 0.0f, 0.0f};
                int32_t rw_total_ma = 0;

                if (stm32f411_adc_read_current_amps(ADCS_ADC_CH_BUS_5V, &bus_5v_amps)) {
                    valid_mask |= 0x01U;
                }
                if (stm32f411_adc_is_ready()) {
                    valid_mask |= 0x02U;
                    drv8833_mtq_get_last_currents_amps(coil_amps);
                }

                rw_telemetry_t rw_tm{};
                if (rw_get_last_telemetry(&rw_tm)) {
                    valid_mask |= 0x04U;
                    rw_total_ma = static_cast<int32_t>(rw_tm.curr_mA[0]) +
                        static_cast<int32_t>(rw_tm.curr_mA[1]) +
                        static_cast<int32_t>(rw_tm.curr_mA[2]);
                    if (rw_total_ma > 32767) {
                        rw_total_ma = 32767;
                    } else if (rw_total_ma < -32767) {
                        rw_total_ma = -32767;
                    }
                }

                payload[0] = valid_mask;
                put_i16_be(&payload[1], amps_to_clamped_ma(bus_5v_amps));
                put_i16_be(&payload[3], amps_to_clamped_ma(coil_amps[0]));
                put_i16_be(&payload[5], amps_to_clamped_ma(coil_amps[1]));
                put_i16_be(&payload[7], amps_to_clamped_ma(coil_amps[2]));
                put_i16_be(&payload[9], static_cast<int16_t>(rw_total_ma));
                append_orbit_location(pkt, ADCS_HK_POWER_BASE_PAYLOAD_SIZE);
                break;
            }

            case HK_ADCS_TEMPERATURE:
            {
                uint8_t *payload = initialise_hk(
                    pkt,
                    HK_ADCS_TEMPERATURE,
                    ADCS_HK_TEMP_BASE_PAYLOAD_SIZE);
                uint8_t valid_mask = 0x00U;
                int8_t gyro_temp_c = 0;
                int8_t rw_temp_c = 0;

                if (gyro_a3g4250d_get_last_temp_c(&gyro_temp_c)) {
                    valid_mask |= 0x01U;
                }
                if (rw_get_last_temp_c(&rw_temp_c)) {
                    valid_mask |= 0x02U;
                }

                payload[0] = valid_mask;
                payload[1] = static_cast<uint8_t>(gyro_temp_c);
                payload[2] = static_cast<uint8_t>(rw_temp_c);
                append_orbit_location(pkt, ADCS_HK_TEMP_BASE_PAYLOAD_SIZE);
                break;
            }

            case HK_ADCS_FAULTS:
            {
                const uint8_t adcs_status = get_status();
                uint8_t *payload = initialise_hk(pkt, HK_ADCS_FAULTS, 1U);
                uint8_t fault_bits = 0x00U;

                if (adcs_status == 0xffU || !gyro_a3g4250d_is_healthy()) {
                    fault_bits |= ADCS_FAULT_BIT_GYRO;
                }
                if (!hmc100x_mag_is_healthy()) {
                    fault_bits |= ADCS_FAULT_BIT_MAG;
                }
                if (watchdog_was_iwdg_reset()) {
                    fault_bits |= ADCS_FAULT_BIT_IWDG;
                }
                if (drv8833_mtq_has_fault()) {
                    fault_bits |= ADCS_FAULT_BIT_MTQ;
                }
                if (!mcp2515_is_healthy()) {
                    fault_bits |= ADCS_FAULT_BIT_CAN;
                }
                if (!css_is_healthy()) {
                    fault_bits |= ADCS_FAULT_BIT_CSS;
                }
                if (rw_has_fault()) {
                    fault_bits |= ADCS_FAULT_BIT_RW;
                }
                if (!stm32f411_adc_is_ready()) {
                    fault_bits |= ADCS_FAULT_BIT_ADC;
                }

                payload[0] = fault_bits;
                append_orbit_location(pkt, 1U);
                break;
            }

            default:
                return -2;
        }

    } else {

        switch (id) {

            case ADCS_TM_QUATERNION:
            {
                attitude_estimate_t est = {};
                uint8_t *payload = initialise_tm(
                    pkt,
                    ADCS_TM_QUATERNION,
                    ADCS_TM_QUATERNION_PAYLOAD_SIZE);
                (void) attitude_determination_get_estimate(&est);
                for (uint8_t i = 0U; i < 4U; ++i) {
                    put_float(&payload[i * sizeof(float)], est.q_b2i[i]);
                }
                break;
            }

            case ADCS_TM_GYRO:
            {
                float gyro_dps[3] = {0.0f, 0.0f, 0.0f};
                const uint8_t gyro_status = gyro_a3g4250d_get_last_dps(
                    &gyro_dps[0],
                    &gyro_dps[1],
                    &gyro_dps[2])
                    ? ADCS_GYRO_STATUS_VALID
                    : ADCS_GYRO_STATUS_ERROR;

                adcs_build_gyro_telemetry(pkt, gyro_status, gyro_dps);
                break;
            }

            case ADCS_TM_BFIELD:
            {
                float bfield[3] = {0.0f, 0.0f, 0.0f};
                uint8_t *payload = initialise_tm(pkt, ADCS_TM_BFIELD, 12U);
                if (hmc100x_mag_get_last_tesla(&bfield[0], &bfield[1], &bfield[2])) {
                    for (uint8_t axis = 0U; axis < 3U; ++axis) {
                        put_float(&payload[axis * sizeof(float)], bfield[axis]);
                    }
                }
                break;
            }

            case ADCS_TM_CONTROL_MODE:
            {
                uint8_t *payload = initialise_tm(
                    pkt,
                    ADCS_TM_CONTROL_MODE,
                    ADCS_TM_CONTROL_MODE_PAYLOAD_SIZE);
                payload[0] = bdot_get_status();
                payload[1] = adcs_get_mode();
                break;
            }

            case ADCS_TM_BDOT:
            {
                bdot_telemetry_snapshot_t snap;
                bdot_get_telemetry_snapshot(&snap);
                adcs_build_bdot_telemetry(
                    pkt,
                    snap.status,
                    snap.gyro_status,
                    snap.gyro_dps,
                    snap.magnetic_field_tesla,
                    snap.magnetic_field_rate_tesla_per_second,
                    snap.magnetic_dipole_am2,
                    snap.gain_am2_s_per_tesla);
                break;
            }

            case ADCS_TM_SUN:
            {
                css_sample_t css{};
                uint8_t *payload = initialise_tm(pkt, ADCS_TM_SUN, ADCS_TM_SUN_PAYLOAD_SIZE);
                if (css_get_last(&css)) {
                    payload[0] = css.status;
                    put_float(&payload[1], css.volts[0]);
                    put_float(&payload[5], css.volts[1]);
                } else {
                    payload[0] = CSS_STATUS_ERROR;
                }
                break;
            }

            case ADCS_TM_RW:
            {
                rw_telemetry_t rw{};
                uint8_t *payload = initialise_tm(pkt, ADCS_TM_RW, ADCS_TM_RW_PAYLOAD_SIZE);
                (void) rw_get_last_telemetry(&rw);
                payload[0] = rw.status;
                payload[1] = rw.fault_mask;
                for (uint8_t axis = 0U; axis < 3U; ++axis) {
                    put_float(&payload[2U + axis * sizeof(float)], rw.rpm[axis]);
                    put_i16_le(&payload[14U + axis * 2U], rw.curr_mA[axis]);
                }
                payload[20] = static_cast<uint8_t>(rw.temp_c);
                break;
            }

            case ADCS_TM_ATTITUDE:
            {
                attitude_estimate_t est = {};
                adcs_pointing_snapshot_t pt = {};
                (void) attitude_determination_get_estimate(&est);
                adcs_get_pointing_snapshot(&pt);

                uint8_t *payload = initialise_tm(
                    pkt,
                    ADCS_TM_ATTITUDE,
                    ADCS_TM_ATTITUDE_PAYLOAD_SIZE);
                payload[0] = est.status;
                payload[1] = est.flags;
                for (uint8_t i = 0U; i < 4U; ++i) {
                    put_float(&payload[2U + i * sizeof(float)], est.q_b2i[i]);
                    put_float(&payload[18U + i * sizeof(float)], pt.q_target[i]);
                }
                for (uint8_t axis = 0U; axis < 3U; ++axis) {
                    put_float(&payload[34U + axis * sizeof(float)], est.gyro_bias_dps[axis]);
                    put_float(&payload[54U + axis * sizeof(float)], pt.rw_torque_cmd_mnm[axis]);
                }
                put_float(&payload[46U], pt.pointing_error_deg);
                put_float(&payload[50U], est.att_sigma_deg);
                break;
            }

            default:
                return -3;
        }
    }

    return 0;
}
