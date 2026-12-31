#include <rtems.h>

/* ========================================================= */
/* 1. Drivers Básicos da Placa (BSP)                         */
/* ========================================================= */
#define CONFIGURE_APPLICATION_NEEDS_CLOCK_DRIVER

// O enlace OBDH usa CAN (MCP2515 em SPI4); não ative o console BSP sem
// configurar USART2 (PD5/PD6) exclusivamente para debug de bancada.
//#define CONFIGURE_APPLICATION_NEEDS_CONSOLE_DRIVER

/* ========================================================= */
/* 2. Configuração de Tempo                                  */
/* ========================================================= */
#define CONFIGURE_MICROSECONDS_PER_TICK 1000 /* 1 ms por tick */

/* ========================================================= */
/* 3. Limites de Recursos do Sistema Operacional             */
/* ========================================================= */
#define CONFIGURE_MAXIMUM_TASKS 7        /* Init + B-dot/Pointing + ADET + orbit + HK + TM/TC CAN + watchdog */
#define CONFIGURE_MAXIMUM_SEMAPHORES 12  /* SPI3/4/5 + I2C1/3 + ADC1 + ORBL + BSP/newlib headroom */
#define CONFIGURE_MAXIMUM_TIMERS 2

#include "../csp/csp_packet.h"

// ADICIONADO: O RTEMS precisa alocar memória para suas Message Queues (vistas no queue.cpp)
#define CONFIGURE_MAXIMUM_MESSAGE_QUEUES 1
#define CONFIGURE_MESSAGE_BUFFER_MEMORY \
    CONFIGURE_MESSAGE_BUFFERS_FOR_QUEUE(10, sizeof(csp_packet_t))

/* ========================================================= */
/* 4. Configuração de Memória                                */
/* ========================================================= */
/* Extra stacks: bdot (+1), adet (+2), orbit (+2), hk (+1), tm_tc (+1), headroom (+1). */
#define CONFIGURE_EXTRA_TASK_STACKS (8 * RTEMS_MINIMUM_STACK_SIZE)

/* ========================================================= */
/* 5. Tarefa de Inicialização                                */
/* ========================================================= */
// ADICIONADO: Isso instrui o linker a iniciar o sistema através da task 'Init'
#define CONFIGURE_RTEMS_INIT_TASKS_TABLE 

/* ========================================================= */
/* Geração das Estruturas do RTEMS (Obrigatório no final)    */
/* ========================================================= */
/* A macro CONFIGURE_INIT diz ao RTEMS para instanciar os objetos de configuração aqui. */
#define CONFIGURE_INIT
#include <rtems/confdefs.h>
