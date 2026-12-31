#!/usr/bin/env bash
#
# run_qemu.sh - Build and run ADCS Rev. 2 (RTEMS 6 / STM32F4) in QEMU.
#
# Usage:
#   ./simulations/run_qemu.sh [options]
#
# Modes:
#   --sil                Build & run full 6-DOF Software-in-the-Loop (default)
#   --bare               Build & run untouched flight firmware (RCC shim only)
#   --elf <path>         Run an already-built app.elf directly without building
#
# Scenarios (for --sil):
#   --scenario full        Detumble -> 5s dwell -> auto Nadir pointing (~60 s) [default]
#   --scenario pointing    Low rate -> immediate RW Nadir pointing lock (~20 s)
#   --scenario desat       Nadir pointing + high RW RPM -> magnetic momentum dumping
#   --scenario high-tumble High initial tumble (18/-14/12 dps) B-dot test
#
# Options:
#   --gdb [PORT]         Start QEMU halted with GDB stub on TCP PORT (default: 1234)
#   --build-only         Configure and build app.elf, do not launch QEMU
#   --clean              Remove build directory before configuring
#   --rtems-prefix <dir> Override RTEMS 6 install prefix (-DRTEMS_PREFIX)
#   --bsp-pc-dir <dir>   Override pkg-config dir for arm-rtems6-stm32f4.pc
#   --tle1 <line>        Optional custom TLE line 1 (69 chars)
#   --tle2 <line>        Optional custom TLE line 2 (69 chars)
#   --log <file>         Save QEMU serial console output to <file>
#   --timeout <sec>      Automatically stop QEMU after <sec> seconds
#   -h, --help           Show this help message
#
# Inside QEMU:
#   Ctrl-A then x        Quit QEMU immediately
#   Ctrl-A then c        Toggle QEMU monitor console
#   Keys (SIL mode):     [1]Detumble [2]RW_Damp [4]Inertial [5]Nadir [6]Sun [0]Safe
#                        [t]Inject +32dps tumble  [d]Spin RWs 4800rpm  [h]Help

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

MODE="sil"
SCENARIO="full"
ELF_OVERRIDE=""
GDB_ENABLED=0
GDB_PORT="1234"
BUILD_ONLY=0
CLEAN_BUILD=0
RTEMS_PREFIX_ARG="${RTEMS_PREFIX:-}"
BSP_PC_DIR_ARG="${RTEMS_BSP_PKG_CONFIG_DIR:-}"
TLE1_ARG=""
TLE2_ARG=""
LOG_FILE=""
TIMEOUT_SEC=""

usage() {
    sed -n '3,36p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

die() {
    echo "Erro: $*" >&2
    exit 1
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --sil)
            MODE="sil"
            shift
            ;;
        --bare)
            MODE="bare"
            shift
            ;;
        --elf)
            [[ $# -ge 2 ]] || die "--elf requer o caminho do arquivo .elf"
            ELF_OVERRIDE="$2"
            shift 2
            ;;
        --scenario)
            [[ $# -ge 2 ]] || die "--scenario requer um nome (full|pointing|desat|high-tumble)"
            SCENARIO="$2"
            shift 2
            ;;
        --gdb)
            GDB_ENABLED=1
            if [[ $# -ge 2 && "$2" =~ ^[0-9]+$ ]]; then
                GDB_PORT="$2"
                shift 2
            else
                shift
            fi
            ;;
        --build-only)
            BUILD_ONLY=1
            shift
            ;;
        --clean)
            CLEAN_BUILD=1
            shift
            ;;
        --rtems-prefix)
            [[ $# -ge 2 ]] || die "--rtems-prefix requer um diretorio"
            RTEMS_PREFIX_ARG="$2"
            shift 2
            ;;
        --bsp-pc-dir)
            [[ $# -ge 2 ]] || die "--bsp-pc-dir requer um diretorio"
            BSP_PC_DIR_ARG="$2"
            shift 2
            ;;
        --tle1)
            [[ $# -ge 2 ]] || die "--tle1 requer a linha 1 do TLE"
            TLE1_ARG="$2"
            shift 2
            ;;
        --tle2)
            [[ $# -ge 2 ]] || die "--tle2 requer a linha 2 do TLE"
            TLE2_ARG="$2"
            shift 2
            ;;
        --log)
            [[ $# -ge 2 ]] || die "--log requer um caminho de arquivo"
            LOG_FILE="$2"
            shift 2
            ;;
        --timeout)
            [[ $# -ge 2 && "$2" =~ ^[0-9]+$ ]] || die "--timeout requer um numero inteiro de segundos"
            TIMEOUT_SEC="$2"
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            die "Opcao desconhecida: $1 (use --help para ver as opcoes)"
            ;;
    esac
done

EXTRA_DEFS=""
if [[ "${MODE}" == "sil" ]]; then
    case "${SCENARIO}" in
        full)
            EXTRA_DEFS="ADCS_QEMU_INIT_WX_DPS=0.20f;ADCS_QEMU_INIT_WY_DPS=-0.20f;ADCS_QEMU_INIT_WZ_DPS=4.86f"
            ;;
        pointing)
            EXTRA_DEFS="ADCS_QEMU_INIT_WX_DPS=0.4f;ADCS_QEMU_INIT_WY_DPS=-0.4f;ADCS_QEMU_INIT_WZ_DPS=0.5f"
            ;;
        desat)
            EXTRA_DEFS="ADCS_QEMU_INIT_WX_DPS=0.4f;ADCS_QEMU_INIT_WY_DPS=-0.4f;ADCS_QEMU_INIT_WZ_DPS=0.5f;ADCS_QEMU_INIT_RW_X_RPM=4600.0f;ADCS_QEMU_INIT_RW_Y_RPM=-4300.0f;ADCS_QEMU_INIT_RW_Z_RPM=4100.0f"
            ;;
        high-tumble)
            EXTRA_DEFS="ADCS_QEMU_INIT_WX_DPS=18.0f;ADCS_QEMU_INIT_WY_DPS=-14.0f;ADCS_QEMU_INIT_WZ_DPS=12.0f"
            ;;
        *)
            die "Cenario desconhecido: '${SCENARIO}' (use: full, pointing, desat ou high-tumble)"
            ;;
    esac
fi

if [[ -n "${ELF_OVERRIDE}" ]]; then
    ELF_PATH="${ELF_OVERRIDE}"
    [[ -f "${ELF_PATH}" ]] || die "Arquivo ELF nao encontrado: ${ELF_PATH}"
else
    command -v cmake >/dev/null 2>&1 || die "cmake nao encontrado no PATH."

    if [[ -z "${RTEMS_PREFIX_ARG}" ]] && ! command -v arm-rtems6-gcc >/dev/null 2>&1; then
        die "Toolchain RTEMS 6 nao encontrado. Exporte RTEMS_PREFIX=<dir>, adicione arm-rtems6-gcc ao PATH ou passe --rtems-prefix <dir>."
    fi

    if [[ "${MODE}" == "sil" ]]; then
        BUILD_DIR="${REPO_ROOT}/out/qemu-sil-${SCENARIO}"
    else
        BUILD_DIR="${REPO_ROOT}/out/qemu-bare"
    fi

    if [[ ${CLEAN_BUILD} -eq 1 && -d "${BUILD_DIR}" ]]; then
        echo "[QEMU] Limpando ${BUILD_DIR}..."
        rm -rf "${BUILD_DIR}"
    fi

    CMAKE_ARGS=(
        -S "${REPO_ROOT}"
        -B "${BUILD_DIR}"
        -DADCS_ENABLE_DEBUG_CONSOLE=ON
    )

    if [[ "${MODE}" == "sil" ]]; then
        CMAKE_ARGS+=(-DADCS_QEMU_SIM=ON -DADCS_QEMU_BARE=OFF)
        if [[ -n "${EXTRA_DEFS}" ]]; then
            CMAKE_ARGS+=("-DADCS_QEMU_EXTRA_DEFS=${EXTRA_DEFS}")
        fi
    else
        CMAKE_ARGS+=(-DADCS_QEMU_SIM=OFF -DADCS_QEMU_BARE=ON)
    fi

    if [[ -n "${RTEMS_PREFIX_ARG}" ]]; then
        CMAKE_ARGS+=("-DRTEMS_PREFIX=${RTEMS_PREFIX_ARG}")
    fi
    if [[ -n "${BSP_PC_DIR_ARG}" ]]; then
        CMAKE_ARGS+=("-DRTEMS_BSP_PKG_CONFIG_DIR=${BSP_PC_DIR_ARG}")
    fi
    if [[ -n "${TLE1_ARG}" && -n "${TLE2_ARG}" ]]; then
        CMAKE_ARGS+=(
            "-DORBIT_PREDICTION_TLE_LINE_1=${TLE1_ARG}"
            "-DORBIT_PREDICTION_TLE_LINE_2=${TLE2_ARG}"
        )
    fi

    echo "[QEMU] Configurando build (${MODE}${MODE:+ / ${SCENARIO}}) em ${BUILD_DIR}..."
    cmake "${CMAKE_ARGS[@]}"

    JOBS="$(nproc 2>/dev/null || getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4)"
    echo "[QEMU] Compilando firmware RTEMS 6 (-j${JOBS})..."
    cmake --build "${BUILD_DIR}" -j "${JOBS}"

    ELF_PATH="${BUILD_DIR}/app.elf"
    [[ -f "${ELF_PATH}" ]] || die "Build concluiu mas ${ELF_PATH} nao foi gerado."
fi

if [[ ${BUILD_ONLY} -eq 1 ]]; then
    echo "[QEMU] Build concluido: ${ELF_PATH}"
    exit 0
fi

if ! command -v qemu-system-arm >/dev/null 2>&1; then
    cat >&2 <<'EOF'
Erro: qemu-system-arm nao encontrado no PATH.
Instale no Linux com:
  Ubuntu/Debian: sudo apt-get install qemu-system-arm
  Fedora:        sudo dnf install qemu-system-arm
  Arch Linux:    sudo pacman -S qemu-system-arm
EOF
    exit 1
fi

CHARDEV_SPEC="stdio,id=adcs_con,mux=on,signal=off"
if [[ -n "${LOG_FILE}" ]]; then
    mkdir -p "$(dirname "${LOG_FILE}")"
    CHARDEV_SPEC="${CHARDEV_SPEC},logfile=${LOG_FILE}"
fi

# STM32F405 SoC (netduinoplus2) USART mapping in QEMU:
#   serial0 = USART1 (0x40011000) -> null
#   serial1 = USART2 (0x40004400) -> adcs_con (ADCS debug_uart2 TX/RX + SIL telemetry)
#   serial2 = USART3 (0x40004800) -> adcs_con (RTEMS 6 stm32f4 default printk)
#   monitor                       -> adcs_con (Ctrl-A c monitor, Ctrl-A x quit)
QEMU_CMD=(
    qemu-system-arm
    -M netduinoplus2
    -nographic
    -chardev "${CHARDEV_SPEC}"
    -serial null
    -serial chardev:adcs_con
    -serial chardev:adcs_con
    -mon chardev=adcs_con,mode=readline
    -kernel "${ELF_PATH}"
)

if [[ ${GDB_ENABLED} -eq 1 ]]; then
    QEMU_CMD+=(-S -gdb "tcp::${GDB_PORT}")
    echo "========================================================================"
    echo " QEMU aguardando GDB na porta TCP ${GDB_PORT}"
    echo " Em outro terminal, conecte com:"
    echo "   arm-rtems6-gdb ${ELF_PATH}"
    echo "   (gdb) target remote localhost:${GDB_PORT}"
    echo "   (gdb) break Init"
    echo "   (gdb) break control_task"
    echo "   (gdb) continue"
    echo "========================================================================"
fi

echo "[QEMU] Iniciando ${ELF_PATH} em netduinoplus2 (Cortex-M4)..."
echo "[QEMU] Para encerrar: pressione Ctrl-A e depois x"

if [[ -n "${TIMEOUT_SEC}" ]]; then
    if command -v timeout >/dev/null 2>&1; then
        set +e
        timeout --foreground "${TIMEOUT_SEC}" "${QEMU_CMD[@]}"
        RC=$?
        set -e
        if [[ ${RC} -eq 124 ]]; then
            echo ""
            echo "[QEMU] Encerrado apos timeout de ${TIMEOUT_SEC}s."
            exit 0
        fi
        exit ${RC}
    else
        echo "Aviso: comando 'timeout' nao encontrado; rodando sem limite de tempo." >&2
    fi
fi

exec "${QEMU_CMD[@]}"
