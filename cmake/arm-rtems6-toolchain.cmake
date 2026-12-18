# Toolchain file for RTEMS 6 / ARM (STM32F4).
#
# No machine-specific path is hard-coded.  The RTEMS install prefix (the
# directory that contains bin/arm-rtems6-gcc) is resolved in this order:
#
#   1. cmake -DRTEMS_PREFIX=<dir> ...
#   2. environment variable RTEMS_PREFIX
#   3. location of arm-rtems6-gcc found in PATH

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

# Do not try to link/run test executables on the host.
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

if(NOT RTEMS_TARGET)
    set(RTEMS_TARGET "arm-rtems6")
endif()

if(NOT RTEMS_PREFIX AND DEFINED ENV{RTEMS_PREFIX} AND NOT "$ENV{RTEMS_PREFIX}" STREQUAL "")
    set(RTEMS_PREFIX "$ENV{RTEMS_PREFIX}")
endif()

if(NOT RTEMS_PREFIX)
    find_program(RTEMS_GCC_IN_PATH "${RTEMS_TARGET}-gcc")
    if(RTEMS_GCC_IN_PATH)
        get_filename_component(_rtems_bin_dir "${RTEMS_GCC_IN_PATH}" DIRECTORY)
        get_filename_component(RTEMS_PREFIX "${_rtems_bin_dir}" DIRECTORY)
    endif()
endif()

if(NOT RTEMS_PREFIX)
    message(FATAL_ERROR
        "RTEMS toolchain not found. Use one of:\n"
        "  cmake -S . -B out -DRTEMS_PREFIX=<RTEMS 6 install prefix>\n"
        "  export RTEMS_PREFIX=<RTEMS 6 install prefix>\n"
        "  add <prefix>/bin (containing ${RTEMS_TARGET}-gcc) to PATH")
endif()

file(TO_CMAKE_PATH "${RTEMS_PREFIX}" RTEMS_PREFIX)
set(RTEMS_PREFIX "${RTEMS_PREFIX}" CACHE PATH
    "RTEMS 6 install prefix (contains bin/${RTEMS_TARGET}-gcc)")
set(RTEMS_TARGET "${RTEMS_TARGET}" CACHE STRING "RTEMS target triplet")

# Propagate the resolved values into CMake's internal try_compile projects.
list(APPEND CMAKE_TRY_COMPILE_PLATFORM_VARIABLES RTEMS_PREFIX RTEMS_TARGET)

set(CMAKE_C_COMPILER   "${RTEMS_PREFIX}/bin/${RTEMS_TARGET}-gcc")
set(CMAKE_CXX_COMPILER "${RTEMS_PREFIX}/bin/${RTEMS_TARGET}-g++")
set(CMAKE_ASM_COMPILER "${RTEMS_PREFIX}/bin/${RTEMS_TARGET}-gcc")

# Host tools (pkg-config) are searched on the host; libs/headers via RTEMS flags.
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
