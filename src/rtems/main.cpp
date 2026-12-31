/*
 * main.cpp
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

#include <rtems.h>
#include <bsp.h>

#ifdef ADCS_ENABLE_DEBUG_CONSOLE
#include <rtems/bspIo.h>
#define ADCS_LOG(...) printk(__VA_ARGS__)
#else
#define ADCS_LOG(...) do { } while (0)
#endif

/* Board clock tree, queues, and STM32F411VCT6 ADCS Rev. 2 drivers. */
#include "queues/queues.h"
#include "../board/stm32f411_clock.h"
#include "../drivers/stm32f411_adc.h"
#include "../drivers/ehs/ehs_ctrl.h"
#include "../drivers/uart/debug_uart2.h"
#include "../drivers/drv8833/drv8833_mtq.h"
#include "../drivers/a3g4250d/a3g4250d.h"
#include "../drivers/hmc100x/hmc100x_mag.h"
#include "../drivers/sun_sensor/coarse_sun_sensor.h"
#include "../drivers/reaction_wheels/rw_i2c.h"

/* ========================================================= */
/* Declarações de Tarefas                                    */
/* ========================================================= */

#include "tasks/attitude_determination_task.h"
#include "tasks/control_task.h"
#include "tasks/housekeeping_task.h"
#include "tasks/orbit_prediction_task.h"
#include "tasks/tm_tc_task.h"
#include "tasks/watchdogtask.h"


/* ========================================================= */
/* Tarefa Init - Ponto de Entrada da Aplicação RTEMS         */
/* ========================================================= */

extern "C" rtems_task Init(rtems_task_argument argument) {
    (void) argument;

    rtems_id control_task_id;
    rtems_id attitude_task_id;
    rtems_id housekeeping_task_id;
    rtems_id orbit_prediction_task_id;
    rtems_id tm_tc_task_id;
    rtems_id watchdog_task_id;
    rtems_name control_task_name = rtems_build_name('C', 'T', 'R', 'L');
    rtems_name attitude_task_name = rtems_build_name('A', 'D', 'E', 'T');
    rtems_name housekeeping_task_name = rtems_build_name('H', 'K', 'E', 'P');
    rtems_name orbit_prediction_task_name = rtems_build_name('O', 'R', 'B', 'T');
    rtems_name tm_tc_task_name = rtems_build_name('T', 'M', 'T', 'C');
    rtems_name watchdog_task_name = rtems_build_name('W', 'D', 'O', 'G');
    rtems_status_code status;

    /* 1. Arm hardware IWDG early so even startup hangs trigger clean recovery. */
    watchdog_init();

    /* 2. Configure 76.8 MHz PLL (8 MHz HSE Bypass) + 7.68 MHz ADS1257 clocks. */
    if (!stm32f411_board_clock_init()) {
        ADCS_LOG("Aviso: Falha ao configurar clock 76.8 MHz / clocks ADS1257.\n");
    }

    debug_uart2_init();
    ADCS_LOG("\n--- Iniciando ADCS Rev. 2 (STM32F411VCT6 / RTEMS 6) ---\n");
    if (watchdog_was_iwdg_reset()) {
        ADCS_LOG("Aviso: Reset anterior causado por Watchdog (IWDG).\n");
    }

    /* 3. Safe boot outputs (EHS LOW) and message queue before tasks/actuators. */
    (void) ehs_init();
    queues_init();

    /* 4. Keep DRV8833 magnetorquers in Sleep/Coast BEFORE sensors & zero-cal. */
    if (!drv8833_mtq_init()) {
        ADCS_LOG("Aviso: Falha ao inicializar driver PWM DRV8833.\n");
    }

    /* 5. Initialise ADC1 and calibrate zero-current offsets while coils sleep. */
    if (!stm32f411_adc_init()) {
        ADCS_LOG("Aviso: Falha ao inicializar ADC1 (TMCS1101A3B).\n");
    } else if (!stm32f411_adc_calibrate_coil_zeros()) {
        ADCS_LOG("Aviso: Calibracao de zero dos TMCS1101 usou fallback nominal.\n");
    }

    /* 6. Initialise board sensors and Reaction Wheels I2C1 interface. */
    if (gyro_a3g4250d_init() != 0) {
        ADCS_LOG("Aviso: A3G4250D (I2C3) indisponivel; HK indicara falha de gyro.\n");
    }

    if (hmc100x_mag_init() != 0) {
        ADCS_LOG("Aviso: HMC100x/ADS1257 (SPI5) indisponivel; controle aguardara recuperacao.\n");
    }

    if (css_init() != 0) {
        ADCS_LOG("Aviso: Coarse Sun Sensor ADS1257 (SPI3) indisponivel.\n");
    }

    if (rw_init() != 0) {
        ADCS_LOG("Info: Placa de Rodas de Reacao (I2C1 0x42) ausente; operacao degradada.\n");
    }

    /* 7a. Criação da tarefa de determinação de atitude 10 Hz (TRIAD + MEKF). */
    status = rtems_task_create(
        attitude_task_name,
        11,                                 /* Logo abaixo do loop de controle (10) */
        RTEMS_MINIMUM_STACK_SIZE * 3,       /* Margem p/ covariância 6x6 MEKF */
        RTEMS_DEFAULT_MODES,
        RTEMS_DEFAULT_ATTRIBUTES,
        &attitude_task_id
    );

    if (status == RTEMS_SUCCESSFUL) {
        attitude_determination_set_task_id(attitude_task_id);
        status = rtems_task_start(attitude_task_id, attitude_determination_task, 0);
    }
    if (status != RTEMS_SUCCESSFUL) {
        ADCS_LOG("Erro: Falha ao iniciar a tarefa de determinacao de atitude (%s)\n",
                 rtems_status_text(status));
    }

    /* 7b. Criação da tarefa do loop de controle ADCS 10 Hz (Detumbling / Apontamento). */
    status = rtems_task_create(
        control_task_name,
        10,                                 /* Prioridade (1 = mais alta) */
        RTEMS_MINIMUM_STACK_SIZE * 2,       /* Tamanho da pilha em RAM */
        RTEMS_DEFAULT_MODES,                /* Preempção habilitada por padrão */
        RTEMS_DEFAULT_ATTRIBUTES,           /* Tarefa local clássica */
        &control_task_id
    );

    if (status != RTEMS_SUCCESSFUL) {
        ADCS_LOG("Erro Crítico: Falha ao criar a tarefa de controle ADCS (%s)\n",
                 rtems_status_text(status));
        rtems_task_delete(RTEMS_SELF);
    }

    status = rtems_task_start(control_task_id, control_task, 0);
    if (status != RTEMS_SUCCESSFUL) {
        ADCS_LOG("Erro Crítico: Falha ao iniciar a tarefa de controle ADCS (%s)\n",
                 rtems_status_text(status));
    }

    /* 8. Criação da task de propagação orbital para o estado de housekeeping. */
    status = orbit_prediction_init();
    if (status == RTEMS_SUCCESSFUL) {
        status = rtems_task_create(
            orbit_prediction_task_name,
            18,
            RTEMS_MINIMUM_STACK_SIZE * 3,
            RTEMS_DEFAULT_MODES,
            RTEMS_DEFAULT_ATTRIBUTES,
            &orbit_prediction_task_id
        );
    }
    if (status == RTEMS_SUCCESSFUL) {
        status = rtems_task_start(orbit_prediction_task_id, orbit_prediction_task, 0);
    }
    if (status != RTEMS_SUCCESSFUL) {
        ADCS_LOG("Erro: Falha ao iniciar a tarefa de predicao orbital (%s)\n",
                 rtems_status_text(status));
    }

    /* 9. Criação e início da task única produtora de HK e telemetria periódica. */
    status = rtems_task_create(
        housekeeping_task_name,
        20,
        RTEMS_MINIMUM_STACK_SIZE * 2,
        RTEMS_DEFAULT_MODES,
        RTEMS_DEFAULT_ATTRIBUTES,
        &housekeeping_task_id
    );

    if (status == RTEMS_SUCCESSFUL) {
        status = rtems_task_start(housekeeping_task_id, housekeeping_task, 0);
    }
    if (status != RTEMS_SUCCESSFUL) {
        ADCS_LOG("Erro: Falha ao iniciar a tarefa housekeeping (%s)\n", rtems_status_text(status));
    }

    /* 10. Criação e início da task de comunicação TM/TC (CSP/CFP via MCP2515 SPI4). */
    status = rtems_task_create(
        tm_tc_task_name,
        15,
        RTEMS_MINIMUM_STACK_SIZE * 2,
        RTEMS_DEFAULT_MODES,
        RTEMS_DEFAULT_ATTRIBUTES,
        &tm_tc_task_id
    );

    if (status == RTEMS_SUCCESSFUL) {
        status = rtems_task_start(tm_tc_task_id, tm_tc_task, 0);
    }
    if (status != RTEMS_SUCCESSFUL) {
        ADCS_LOG("Erro: Falha ao iniciar a tarefa TM/TC (%s)\n", rtems_status_text(status));
    }

    /* 11. Criação e início da task supervisora de Watchdog (menor prioridade: 25). */
    status = rtems_task_create(
        watchdog_task_name,
        25,
        RTEMS_MINIMUM_STACK_SIZE,
        RTEMS_DEFAULT_MODES,
        RTEMS_DEFAULT_ATTRIBUTES,
        &watchdog_task_id
    );

    if (status == RTEMS_SUCCESSFUL) {
        status = rtems_task_start(watchdog_task_id, watchdog_task, 0);
    }
    if (status != RTEMS_SUCCESSFUL) {
        ADCS_LOG("Erro Crítico: Falha ao iniciar a tarefa watchdog (%s)\n",
                 rtems_status_text(status));
    }

    /* 12. Limpeza: a tarefa Init concluiu o setup inicial. */
    ADCS_LOG("Setup concluído. Deletando tarefa Init.\n");
    rtems_task_delete(RTEMS_SELF);
}


#include "rtems_config.h"
