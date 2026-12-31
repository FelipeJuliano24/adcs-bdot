cmake_minimum_required(VERSION 3.15)

# 1. TOOLCHAIN RTEMS 6 (sem caminhos fixos da máquina)
# O prefixo do RTEMS vem de -DRTEMS_PREFIX, da variável de ambiente
# RTEMS_PREFIX ou do arm-rtems6-gcc encontrado no PATH.
# Veja cmake/arm-rtems6-toolchain.cmake.
if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE
        "${CMAKE_CURRENT_SOURCE_DIR}/cmake/arm-rtems6-toolchain.cmake"
        CACHE FILEPATH "CMake toolchain file")
endif()

project(adcs C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

set(ORBIT_PREDICTION_TLE_LINE_1 "" CACHE STRING
    "Mission TLE line 1 used by the orbit-prediction task")
set(ORBIT_PREDICTION_TLE_LINE_2 "" CACHE STRING
    "Mission TLE line 2 used by the orbit-prediction task")

option(ADCS_ENABLE_DEBUG_CONSOLE
    "Enable optional bench/QEMU debug console on USART2 and ADCS_LOG" OFF)
option(ADCS_QEMU_SIM
    "Build RTEMS firmware with QEMU 6-DOF Software-in-the-Loop virtual hardware" OFF)
option(ADCS_QEMU_BARE
    "Build untouched flight firmware with minimal QEMU RCC bsp_start shim" OFF)
set(ADCS_QEMU_EXTRA_DEFS "" CACHE STRING
    "Optional semicolon-separated compile definitions for QEMU SIL scenarios")

if(ADCS_QEMU_SIM AND ADCS_QEMU_BARE)
    message(FATAL_ERROR "ADCS_QEMU_SIM and ADCS_QEMU_BARE are mutually exclusive")
endif()

# config: BSP RTEMS via pkg-config (arm-rtems6-stm32f4.pc)
set(RTEMS_BSP "stm32f4" CACHE STRING "RTEMS BSP name")
set(RTEMS_BSP_PKG_CONFIG_DIR "" CACHE PATH
    "Directory with ${RTEMS_TARGET}-${RTEMS_BSP}.pc (default: <RTEMS_PREFIX>/lib/pkgconfig)")

if(RTEMS_BSP_PKG_CONFIG_DIR)
    set(_rtems_pc_dir "${RTEMS_BSP_PKG_CONFIG_DIR}")
elseif(DEFINED ENV{RTEMS_BSP_PKG_CONFIG_DIR} AND NOT "$ENV{RTEMS_BSP_PKG_CONFIG_DIR}" STREQUAL "")
    set(_rtems_pc_dir "$ENV{RTEMS_BSP_PKG_CONFIG_DIR}")
else()
    set(_rtems_pc_dir "${RTEMS_PREFIX}/lib/pkgconfig")
endif()

if(DEFINED ENV{PKG_CONFIG_PATH} AND NOT "$ENV{PKG_CONFIG_PATH}" STREQUAL "")
    set(ENV{PKG_CONFIG_PATH} "${_rtems_pc_dir}:$ENV{PKG_CONFIG_PATH}")
else()
    set(ENV{PKG_CONFIG_PATH} "${_rtems_pc_dir}")
endif()

find_package(PkgConfig REQUIRED)
pkg_check_modules(RTEMS_PC REQUIRED ${RTEMS_TARGET}-${RTEMS_BSP})

# binutils do mesmo toolchain (objcopy/size)
find_program(RTEMS_OBJCOPY ${RTEMS_TARGET}-objcopy HINTS "${RTEMS_PREFIX}/bin")
find_program(RTEMS_SIZE ${RTEMS_TARGET}-size HINTS "${RTEMS_PREFIX}/bin")
if(NOT RTEMS_OBJCOPY OR NOT RTEMS_SIZE)
    message(FATAL_ERROR "${RTEMS_TARGET}-objcopy/-size not found in ${RTEMS_PREFIX}/bin")
endif()

# incluir lib rtems
include_directories(${RTEMS_PC_INCLUDE_DIRS})
link_directories(${RTEMS_PC_LIBRARY_DIRS})

# app (STM32F411VCT6 ADCS Rev. 2)
add_executable(app
# --- BOARD ---
    ${CMAKE_CURRENT_SOURCE_DIR}/src/board/stm32f411_clock.cpp
# --- DRIVERS ---
    ${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/i2c_commons.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/stm32f411_adc.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/stm32f411_spi.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/a3g4250d/a3g4250d.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/ads1257/ads1257.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/can/mcp2515.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/drv8833/drv8833_mtq.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/ehs/ehs_ctrl.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/hmc100x/hmc100x_mag.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/reaction_wheels/rw_i2c.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/sun_sensor/coarse_sun_sensor.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/telemetry/adcs_telemetry.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/uart/debug_uart2.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/drivers/utils/HK_ADCS_STATUS.cpp
# --- LIBS ---
    ${CMAKE_CURRENT_SOURCE_DIR}/src/libs/libpredict/src/julian_date.c
    ${CMAKE_CURRENT_SOURCE_DIR}/src/libs/libpredict/src/moon.c
    ${CMAKE_CURRENT_SOURCE_DIR}/src/libs/libpredict/src/observer.c
    ${CMAKE_CURRENT_SOURCE_DIR}/src/libs/libpredict/src/orbit.c
    ${CMAKE_CURRENT_SOURCE_DIR}/src/libs/libpredict/src/refraction.c
    ${CMAKE_CURRENT_SOURCE_DIR}/src/libs/libpredict/src/sdp4.c
    ${CMAKE_CURRENT_SOURCE_DIR}/src/libs/libpredict/src/sgp4.c
    ${CMAKE_CURRENT_SOURCE_DIR}/src/libs/libpredict/src/sun.c
    ${CMAKE_CURRENT_SOURCE_DIR}/src/libs/libpredict/src/unsorted.c
    ${CMAKE_CURRENT_SOURCE_DIR}/src/libs/attitude_determination/src/attitude_math.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/libs/attitude_determination/src/igrf14.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/libs/attitude_determination/src/mekf.cpp
# --- CSP (CubeSat Space Protocol v1 over CAN/CFP) ---
    ${CMAKE_CURRENT_SOURCE_DIR}/src/csp/csp_cfp.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/csp/csp_codec.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/csp/csp_crc32.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/csp/csp_node.cpp
# --- RTEMS ---
    ${CMAKE_CURRENT_SOURCE_DIR}/src/rtems/main.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/rtems/queues/queue.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/rtems/tasks/attitude_determination_task.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/rtems/tasks/control_task.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/rtems/tasks/housekeeping_task.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/rtems/tasks/orbit_prediction_task.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/rtems/tasks/tm_tc_task.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/rtems/tasks/watchdogtask.cpp
)

target_include_directories(app PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/libs/libpredict/include
    ${CMAKE_CURRENT_SOURCE_DIR}/src/libs/attitude_determination/include
)

if(ORBIT_PREDICTION_TLE_LINE_1 AND ORBIT_PREDICTION_TLE_LINE_2)
    target_compile_definitions(app PRIVATE
        ORBIT_PREDICTION_TLE_LINE_1="${ORBIT_PREDICTION_TLE_LINE_1}"
        ORBIT_PREDICTION_TLE_LINE_2="${ORBIT_PREDICTION_TLE_LINE_2}"
    )
endif()

if(ADCS_ENABLE_DEBUG_CONSOLE OR ADCS_QEMU_SIM OR ADCS_QEMU_BARE)
    target_compile_definitions(app PRIVATE ADCS_ENABLE_DEBUG_CONSOLE=1)
endif()

if(ADCS_QEMU_SIM)
    target_sources(app PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/simulations/qemu_sil/qemu_sil_plant.cpp
    )
    target_compile_definitions(app PRIVATE ADCS_QEMU_SIM=1)
    if(ADCS_QEMU_EXTRA_DEFS)
        target_compile_definitions(app PRIVATE ${ADCS_QEMU_EXTRA_DEFS})
    endif()
elseif(ADCS_QEMU_BARE)
    target_sources(app PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/simulations/qemu_sil/qemu_bare_shim.cpp
    )
endif()

# --- OTIMIZACAO EXTREMA DE TAMANHO PARA O .ELF ---
# -Os: Reduz o código ao máximo
# -ffunction-sections -fdata-sections: Prepara o terreno para o lixeiro
# -fno-exceptions -fno-rtti: Arranca o peso morto de tratamento de erros do C++
# -flto: Link Time Optimization (comprime o binário cruzando os arquivos)
if(ADCS_QEMU_SIM OR ADCS_QEMU_BARE)
    # Emulacao QEMU: mantem simbolos (-g, sem --strip-all) para GDB e desativa
    # -flto para garantir resolucao deterministica de hooks weak e --wrap.
    target_compile_options(app PRIVATE ${RTEMS_PC_CFLAGS}
        -Os
        -g
        -ffunction-sections
        -fdata-sections
    )
else()
    target_compile_options(app PRIVATE ${RTEMS_PC_CFLAGS}
        -Os
        -ffunction-sections
        -fdata-sections
        -flto
    )
endif()

target_compile_options(app PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>
    $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>
)

# -Wl,--gc-sections: Remove código declarado e não usado
# -Wl,--strip-all: DELETA TODO O LIXO DE DEBUG. É isso que faz o .elf despencar de Megabytes para Kilobytes.
if(ADCS_QEMU_SIM OR ADCS_QEMU_BARE)
    target_link_options(app PRIVATE ${RTEMS_PC_LDFLAGS}
        -Wl,--gc-sections
        -Wl,--wrap=bsp_start
    )
else()
    target_link_options(app PRIVATE ${RTEMS_PC_LDFLAGS}
        -Wl,--gc-sections
        -Wl,--strip-all
        -flto
    )
endif()

target_link_libraries(app PRIVATE ${RTEMS_PC_LIBRARIES} m)

# post build e relatorio de memoria
add_custom_command(
    TARGET app POST_BUILD
    
    # 1. Gera o .bin
    COMMAND ${RTEMS_OBJCOPY}
    -O binary $<TARGET_FILE:app> ${CMAKE_BINARY_DIR}/app.bin

    # 2. Copia o .elf original
    COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:app>
    ${CMAKE_BINARY_DIR}/app.elf
    
    # 3. Imprime o relatorio de tamanho real no terminal
    COMMAND ${CMAKE_COMMAND} -E echo ""
    COMMAND ${CMAKE_COMMAND} -E echo "=== TAMANHO REAL NA MEMORIA DO SATELITE ==="
    COMMAND ${RTEMS_SIZE} $<TARGET_FILE:app>
    COMMAND ${CMAKE_COMMAND} -E echo "==========================================="
    
    COMMENT "Finalizando build e gerando relatorio de memoria..."
)
