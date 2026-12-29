#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <rtems.h>
#include "adcs_telemetry.h"
#include "../../csp/csp_packet.h"
#include "../../csp/adcs_csp.h"
#include "../utils/HK_ADCS_STATUS.h"
#include "../i3g4250d/i3g4250d.h"
#include "../bm1422agmv/bm1422agmv.h"
#include "../../rtems/queues/queues.h"
#include "../../rtems/tasks/bdot_task.h"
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
        ADCS_TM_UART_LINK_ERROR,
        ADCS_TM_UART_LINK_ERROR_PAYLOAD_SIZE);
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
                uint8_t *payload = initialise_hk(pkt, HK_ADCS_POWER, 2U);

                /* Power-monitor driver is not available yet. */
                payload[0] = 0xff;
                payload[1] = 0xff;
                append_orbit_location(pkt, 2U);
                break;
            }

            case HK_ADCS_TEMPERATURE:
            {
                uint8_t *payload = initialise_hk(pkt, HK_ADCS_TEMPERATURE, 2U);

                /* Temperature driver is not available yet. */
                payload[0] = 0xff;
                payload[1] = 0xff;
                append_orbit_location(pkt, 2U);
                break;
            }

            case HK_ADCS_FAULTS:
            {
                const uint8_t adcs_status = get_status();
                uint8_t *payload = initialise_hk(pkt, HK_ADCS_FAULTS, 1U);
                uint8_t fault_bits = 0x00U;

                /*
                 * Fault bitmask:
                 *   Bit 0 (0x01): I3G4250D/SPI communication unavailable
                 *   Bit 1 (0x02): BM1422AGMV/I2C magnetometer unavailable
                 *   Bit 2 (0x04): Previous boot caused by IWDG watchdog reset
                 */
                if (adcs_status == 0xffU) {
                    fault_bits |= 0x01U;
                }
                if (!bm1422agmv_is_healthy()) {
                    fault_bits |= 0x02U;
                }
                if (watchdog_was_iwdg_reset()) {
                    fault_bits |= 0x04U;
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
                /* Attitude estimator not available yet: zero-filled. */
                (void) initialise_tm(pkt, ADCS_TM_QUATERNION, 16U);
                break;

            case ADCS_TM_GYRO:
            {
                float gyro_dps[3] = {0.0f, 0.0f, 0.0f};
                const uint8_t gyro_status = gyro_i3g4250d_get_last_dps(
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
                if (bm1422agmv_get_last_tesla(&bfield[0], &bfield[1], &bfield[2])) {
                    for (uint8_t axis = 0U; axis < 3U; ++axis) {
                        put_float(&payload[axis * sizeof(float)], bfield[axis]);
                    }
                }
                break;
            }

            case ADCS_TM_CONTROL_MODE:
            {
                uint8_t *payload = initialise_tm(pkt, ADCS_TM_CONTROL_MODE, 1U);
                payload[0] = bdot_get_status();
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

            default:
                return -3;
        }
    }

    return 0;
}
