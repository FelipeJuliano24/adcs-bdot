/*
 * csp_node.cpp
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
 * \brief ADCS CSP node: port routing, CSP services and ADCS telecommands.
 *
 * \author Felipe Costa Juliano <felipecostajuliano@live.com>
 *
 * \version 0.2
 *
 * \date 17/12/2026
 */

#include <stdint.h>
#include <string.h>

#include <rtems.h>

#include "csp_node.h"
#include "adcs_csp.h"
#include "csp_codec.h"
#include "csp_packet.h"
#include "../drivers/drv8833/drv8833_mtq.h"
#include "../drivers/ehs/ehs_ctrl.h"
#include "../drivers/reaction_wheels/rw_i2c.h"
#include "../drivers/utils/adcs.h"
#include "../drivers/telemetry/adcs_telemetry.h"
#include "../rtems/tasks/orbit_prediction_task.h"

namespace {

/* ARMv7-M / ST PM0214 Section 4.4.4 SCB->AIRCR system reset definitions. */
constexpr uintptr_t SCB_AIRCR_ADDRESS = 0xE000ED0CU;
constexpr uint32_t SCB_AIRCR_VECTKEY = 0x05FA0000U;
constexpr uint32_t SCB_AIRCR_PRIGROUP_MASK = 0x00000700U;
constexpr uint32_t SCB_AIRCR_SYSRESETREQ = (1UL << 2U);

uint32_t get_u32_be(const uint8_t *source)
{
    return (static_cast<uint32_t>(source[0]) << 24U) |
           (static_cast<uint32_t>(source[1]) << 16U) |
           (static_cast<uint32_t>(source[2]) << 8U) |
           static_cast<uint32_t>(source[3]);
}

/* Address a response to the requester, from the port that was requested. */
void address_reply(const csp_packet_t *request, csp_packet_t *reply)
{
    reply->priority = request->priority;
    reply->source = ADCS_CSP_ADDRESS;
    reply->destination = request->source;
    reply->source_port = request->destination_port;
    reply->destination_port = request->source_port;
    reply->flags = 0U;
}

void init_reply(const csp_packet_t *request, csp_packet_t *reply)
{
    memset(reply, 0, sizeof(*reply));
    address_reply(request, reply);
}

void send_command_reply(const csp_packet_t *request, uint8_t command, uint8_t result)
{
    csp_packet_t reply;

    init_reply(request, &reply);
    reply.length = 2U;
    reply.data[0] = command;
    reply.data[1] = result;
    (void) adcs_send_telemetry(&reply);
}

/* CSP_PORT_PING: echo the request payload back to the sender. */
void handle_ping(const csp_packet_t *request)
{
    csp_packet_t reply;

    init_reply(request, &reply);
    reply.length = request->length;
    memcpy(reply.data, request->data, request->length);
    (void) adcs_send_telemetry(&reply);
}

/* CSP_PORT_UPTIME: seconds since boot as uint32 big-endian. */
void handle_uptime(const csp_packet_t *request)
{
    csp_packet_t reply;
    const uint32_t uptime = (uint32_t) rtems_clock_get_uptime_seconds();

    init_reply(request, &reply);
    reply.length = 4U;
    reply.data[0] = (uint8_t) (uptime >> 24U);
    reply.data[1] = (uint8_t) (uptime >> 16U);
    reply.data[2] = (uint8_t) (uptime >> 8U);
    reply.data[3] = (uint8_t) uptime;
    (void) adcs_send_telemetry(&reply);
}

/*
 * ADCS_CSP_PORT_HK / ADCS_CSP_PORT_TM: [message ID] requests one report.
 * An empty HK request returns HK_ADCS_STATUS.
 */
void send_report_nack(const csp_packet_t *request, uint8_t id)
{
    csp_packet_t nack;

    init_reply(request, &nack);
    nack.length = 2U;
    nack.data[0] = ADCS_MSG_ID_NACK;
    nack.data[1] = id;
    (void) adcs_send_telemetry(&nack);
}

void handle_report_request(const csp_packet_t *request, bool hk)
{
    if (request->length > 1U || (request->length == 0U && !hk)) {
        send_report_nack(request, request->length > 0U ? request->data[0] : 0U);
        return;
    }

    const uint8_t id = request->length == 1U ? request->data[0] : HK_ADCS_STATUS;
    csp_packet_t reply;

    if (check_telemetry(&reply, hk, id) != 0) {
        send_report_nack(request, id);
        return;
    }

    /* check_telemetry() fills the unsolicited addressing; answer the requester. */
    address_reply(request, &reply);
    (void) adcs_send_telemetry(&reply);
}

uint8_t execute_command(uint8_t command, const uint8_t *args, uint16_t length)
{
    switch (command) {

        case ADCS_CMD_SET_MODE:
            if (length != 1U) {
                return ADCS_CMD_RESULT_INVALID_LENGTH;
            }
            return adcs_set_mode(args[0])
                ? ADCS_CMD_RESULT_OK
                : ADCS_CMD_RESULT_INVALID_ARGUMENT;

        case ADCS_CMD_SET_BDOT_GAIN:
        {
            float gain;

            if (length != sizeof(gain)) {
                return ADCS_CMD_RESULT_INVALID_LENGTH;
            }
            memcpy(&gain, args, sizeof(gain));
            return adcs_set_bdot_gain(gain)
                ? ADCS_CMD_RESULT_OK
                : ADCS_CMD_RESULT_INVALID_ARGUMENT;
        }

        case ADCS_CMD_SET_BDOT_ENABLED:
            if (length != 1U) {
                return ADCS_CMD_RESULT_INVALID_LENGTH;
            }
            if (args[0] > 1U) {
                return ADCS_CMD_RESULT_INVALID_ARGUMENT;
            }
            adcs_set_bdot_enabled(args[0]);
            return ADCS_CMD_RESULT_OK;

        case ADCS_CMD_SET_TIME:
        {
            if (length != ADCS_CMD_SET_TIME_ARGS_SIZE) {
                return ADCS_CMD_RESULT_INVALID_LENGTH;
            }
            const uint32_t unix_seconds = get_u32_be(args);
            return orbit_prediction_set_unix_time(unix_seconds)
                ? ADCS_CMD_RESULT_OK
                : ADCS_CMD_RESULT_INVALID_ARGUMENT;
        }

        case ADCS_CMD_SET_TLE:
        {
            if (length != ADCS_CMD_SET_TLE_ARGS_SIZE) {
                return ADCS_CMD_RESULT_INVALID_LENGTH;
            }
            const char *const line_1 = reinterpret_cast<const char *>(args);
            const char *const line_2 =
                reinterpret_cast<const char *>(args + ADCS_CMD_SET_TLE_LINE_SIZE);
            return orbit_prediction_set_tle(line_1, line_2)
                ? ADCS_CMD_RESULT_OK
                : ADCS_CMD_RESULT_INVALID_ARGUMENT;
        }

        case ADCS_CMD_SET_RW_CMD:
        {
            if (length != ADCS_CMD_SET_RW_CMD_ARGS_SIZE) {
                return ADCS_CMD_RESULT_INVALID_LENGTH;
            }
            const uint8_t rw_mode = args[0];
            float target[3] = {0.0f, 0.0f, 0.0f};
            memcpy(&target[0], &args[1], sizeof(float));
            memcpy(&target[1], &args[5], sizeof(float));
            memcpy(&target[2], &args[9], sizeof(float));
            return adcs_set_rw_manual_cmd(rw_mode, target)
                ? ADCS_CMD_RESULT_OK
                : ADCS_CMD_RESULT_INVALID_ARGUMENT;
        }

        case ADCS_CMD_SET_EHS:
        {
            if (length != ADCS_CMD_SET_EHS_ARGS_SIZE) {
                return ADCS_CMD_RESULT_INVALID_LENGTH;
            }
            if (args[0] > 1U || args[1] > 1U) {
                return ADCS_CMD_RESULT_INVALID_ARGUMENT;
            }
            ehs_set_state(args[0] != 0U, args[1] != 0U);
            return ADCS_CMD_RESULT_OK;
        }

        case ADCS_CMD_CLEAR_MTQ_FAULTS:
            if (length != ADCS_CMD_CLEAR_MTQ_FAULTS_ARGS_SIZE) {
                return ADCS_CMD_RESULT_INVALID_LENGTH;
            }
            drv8833_mtq_clear_faults();
            return ADCS_CMD_RESULT_OK;

        case ADCS_CMD_SET_TARGET_QUAT:
        {
            if (length != ADCS_CMD_SET_TARGET_QUAT_ARGS_SIZE) {
                return ADCS_CMD_RESULT_INVALID_LENGTH;
            }
            float q_target[4] = {1.0f, 0.0f, 0.0f, 0.0f};
            for (uint8_t i = 0U; i < 4U; ++i) {
                memcpy(&q_target[i], &args[i * sizeof(float)], sizeof(float));
            }
            return adcs_set_target_quaternion(q_target)
                ? ADCS_CMD_RESULT_OK
                : ADCS_CMD_RESULT_INVALID_ARGUMENT;
        }

        case ADCS_CMD_SET_POINTING_GAINS:
        {
            if (length != ADCS_CMD_SET_POINTING_GAINS_ARGS_SIZE) {
                return ADCS_CMD_RESULT_INVALID_LENGTH;
            }
            float kp_nm = 0.0f;
            float kd_nms = 0.0f;
            memcpy(&kp_nm, &args[0], sizeof(kp_nm));
            memcpy(&kd_nms, &args[4], sizeof(kd_nms));
            return adcs_set_pointing_gains(kp_nm, kd_nms)
                ? ADCS_CMD_RESULT_OK
                : ADCS_CMD_RESULT_INVALID_ARGUMENT;
        }

        case ADCS_CMD_SET_AUTO_POINTING:
        {
            if (length != ADCS_CMD_SET_AUTO_POINTING_ARGS_SIZE) {
                return ADCS_CMD_RESULT_INVALID_LENGTH;
            }
            if (args[0] > 1U) {
                return ADCS_CMD_RESULT_INVALID_ARGUMENT;
            }
            return adcs_set_post_detumble_config(args[0] != 0U, args[1])
                ? ADCS_CMD_RESULT_OK
                : ADCS_CMD_RESULT_INVALID_ARGUMENT;
        }

        default:
            return ADCS_CMD_RESULT_UNKNOWN_COMMAND;
    }
}

/* ADCS_CSP_PORT_CMD: [command ID][arguments], replied with [command ID][result]. */
void handle_command(const csp_packet_t *request)
{
    if (request->length < ADCS_MSG_ID_SIZE) {
        send_command_reply(request, 0U, ADCS_CMD_RESULT_INVALID_LENGTH);
        return;
    }

    const uint8_t command = request->data[0];
    const uint8_t result = execute_command(
        command,
        &request->data[ADCS_MSG_ID_SIZE],
        (uint16_t) (request->length - ADCS_MSG_ID_SIZE));

    send_command_reply(request, command, result);
}

void report_parser_error(int status, uint16_t size)
{
    csp_packet_t event;

    adcs_build_parser_error_telemetry(&event, status, size);
    (void) adcs_send_telemetry(&event);
}

/*
 * CSP_PORT_REBOOT: standard libcsp 1.x reboot service.
 * Requires exact 4-byte big-endian CSP_REBOOT_MAGIC (0x80078007).
 * Places magnetorquers and reaction wheels in safe Coast before MCU reset.
 */
void handle_reboot(const csp_packet_t *request)
{
    if (request->length != 4U || get_u32_be(request->data) != CSP_REBOOT_MAGIC) {
        report_parser_error(CSP_PARSE_ERROR_INVALID_ARGUMENT, request->length);
        return;
    }

    (void) adcs_set_mode(ADCS_MODE_SAFE);
    drv8833_mtq_coast_all();
    (void) rw_coast_all();
    (void) rtems_task_wake_after(2U);
    adcs_hw_system_reset();
}

} // namespace

extern "C" void __attribute__((weak)) adcs_hw_system_reset(void)
{
    volatile uint32_t *const aircr =
        reinterpret_cast<volatile uint32_t *>(SCB_AIRCR_ADDRESS);

#if defined(__arm__) || defined(__thumb__)
    __asm__ volatile("dsb" ::: "memory");
#else
    __sync_synchronize();
#endif

    *aircr = SCB_AIRCR_VECTKEY |
        (*aircr & SCB_AIRCR_PRIGROUP_MASK) |
        SCB_AIRCR_SYSRESETREQ;

#if defined(__arm__) || defined(__thumb__)
    __asm__ volatile("dsb" ::: "memory");
#else
    __sync_synchronize();
#endif

    while (true) {
    }
}

extern "C" void csp_node_handle_packet(const csp_packet_t *request)
{
    if (!request) {
        return;
    }

    /* Traffic for other nodes on a shared link is not an error. */
    if (request->destination != ADCS_CSP_ADDRESS &&
        request->destination != CSP_BROADCAST_ADDRESS) {
        return;
    }

    switch (request->destination_port) {

        case CSP_PORT_PING:
            handle_ping(request);
            break;

        case CSP_PORT_REBOOT:
            handle_reboot(request);
            break;

        case CSP_PORT_UPTIME:
            handle_uptime(request);
            break;

        case ADCS_CSP_PORT_HK:
            handle_report_request(request, true);
            break;

        case ADCS_CSP_PORT_TM:
            handle_report_request(request, false);
            break;

        case ADCS_CSP_PORT_CMD:
            handle_command(request);
            break;

        default:
            /* Unbound port: CSP drops it; report it for ground diagnosis. */
            report_parser_error(CSP_PARSE_ERROR_PORT, request->length);
            break;
    }
}

extern "C" void csp_node_handle_frame(const uint8_t *frame, uint16_t size)
{
    csp_packet_t request;

    const int status = csp_decode(frame, size, &request);
    if (status != CSP_PARSE_OK) {
        report_parser_error(status, size);
        return;
    }

    csp_node_handle_packet(&request);
}
