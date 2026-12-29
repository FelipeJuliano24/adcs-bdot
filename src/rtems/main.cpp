#include <rtems.h>
#include <bsp.h>

#ifdef ADCS_ENABLE_DEBUG_CONSOLE
#include <rtems/bspIo.h>
#define ADCS_LOG(...) printk(__VA_ARGS__)
#else
#define ADCS_LOG(...) do { } while (0)
#endif

/* Fila global de telemetria e inicialização de drivers. */
#include "queues/queues.h"
#include "../drivers/spi_commons.h"
#include "../drivers/i2c_commons.h"
#include "../drivers/i3g4250d/i3g4250d.h"
#include "../drivers/bm1422agmv/bm1422agmv.h"
#include "../drivers/drv8210/drv8210_mtq.h"

/* ========================================================= */
/* Declarações de Tarefas                                    */
/* ========================================================= */

/* Protótipo da tarefa do algoritmo B-dot de detumbling. */
#include "tasks/bdot_task.h"
#include "tasks/housekeeping_task.h"
#include "tasks/orbit_prediction_task.h"
#include "tasks/sendreports_task.h"
#include "tasks/watchdogtask.h"


/* ========================================================= */
/* Tarefa Init - Ponto de Entrada da Aplicação RTEMS         */
/* ========================================================= */

extern "C" rtems_task Init(rtems_task_argument argument) {
    (void) argument;

    rtems_id bdot_task_id;
    rtems_id housekeeping_task_id;
    rtems_id orbit_prediction_task_id;
    rtems_id send_reports_task_id;
    rtems_id watchdog_task_id;
    rtems_name bdot_task_name = rtems_build_name('B', 'D', 'O', 'T');
    rtems_name housekeeping_task_name = rtems_build_name('H', 'K', 'E', 'P');
    rtems_name orbit_prediction_task_name = rtems_build_name('O', 'R', 'B', 'T');
    rtems_name send_reports_task_name = rtems_build_name('T', 'M', 'T', 'X');
    rtems_name watchdog_task_name = rtems_build_name('W', 'D', 'O', 'G');
    rtems_status_code status;

    ADCS_LOG("\n--- Iniciando Computador de Bordo (STM32F4) ---\n");

    /* Arm hardware IWDG early so even startup hangs trigger clean recovery. */
    watchdog_init();
    if (watchdog_was_iwdg_reset()) {
        ADCS_LOG("Aviso: Reset anterior causado por Watchdog (IWDG).\n");
    }

    queues_init();

    /* Keep magnetorquers in Coast/Hi-Z before initialising sensors or tasks. */
    if (!drv8210_mtq_init()) {
        ADCS_LOG("Aviso: Falha ao inicializar driver PWM DRV8210.\n");
    }

    init_sensor_spi();
    if (gyro_i3g4250d_init() != 0) {
        ADCS_LOG("Aviso: I3G4250D indisponível; telemetria e estado B-dot indicarão erro.\n");
    }

    if (!init_sensor_i2c() || bm1422agmv_init() != 0) {
        ADCS_LOG("Aviso: BM1422AGMV indisponível; B-dot permanecerá em NO_FIELD até recuperação.\n");
    }
    
    /* 1. Criação da tarefa do loop de controle B-dot */
    status = rtems_task_create(
        bdot_task_name,
        10,                                 /* Prioridade (ex: 10, sendo 1 a mais alta) */
        RTEMS_MINIMUM_STACK_SIZE * 2,       /* Tamanho da pilha em RAM */
        RTEMS_DEFAULT_MODES,                /* Preempção habilitada por padrão */
        RTEMS_DEFAULT_ATTRIBUTES,           /* Tarefa local clássica */
        &bdot_task_id
    );

    if (status != RTEMS_SUCCESSFUL) {
        ADCS_LOG("Erro Crítico: Falha ao criar a tarefa B-dot (%s)\n", rtems_status_text(status));
        rtems_task_delete(RTEMS_SELF);
    }

    /* 2. Inicialização da tarefa */
    status = rtems_task_start(bdot_task_id, bdot_task, 0);

    if (status != RTEMS_SUCCESSFUL) {
        ADCS_LOG("Erro Crítico: Falha ao iniciar a tarefa B-dot (%s)\n", rtems_status_text(status));
    }

    /* 3. Criação da task de propagação orbital para o estado de housekeeping. */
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

    /* 4. Criação e início da task que gera housekeepings periódicos. */
    status = rtems_task_create(
        housekeeping_task_name,
        20,
        RTEMS_MINIMUM_STACK_SIZE,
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

    /* 5. Criação e início da task do enlace UART de telemetria/telecomando. */
    status = rtems_task_create(
        send_reports_task_name,
        15,
        RTEMS_MINIMUM_STACK_SIZE * 2,
        RTEMS_DEFAULT_MODES,
        RTEMS_DEFAULT_ATTRIBUTES,
        &send_reports_task_id
    );

    if (status == RTEMS_SUCCESSFUL) {
        status = rtems_task_start(send_reports_task_id, send_reports_task, 0);
    }
    if (status != RTEMS_SUCCESSFUL) {
        ADCS_LOG("Erro: Falha ao iniciar a tarefa de telemetria (%s)\n", rtems_status_text(status));
    }

    /* 6. Criação e início da task supervisora de Watchdog (menor prioridade: 25). */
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

    /* 7. Limpeza: A tarefa Init finalizou o escalonamento inicial,
          podemos deletá-la para liberar recursos do sistema. */
    ADCS_LOG("Setup concluído. Deletando tarefa Init.\n");
    rtems_task_delete(RTEMS_SELF);
}


#include "rtems_config.h"
