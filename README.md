<h1 align="center">
    ADCS FIRMWARE PROJECT
    <br>
</h1>

<h4 align="center">RTEMS 6 ADCS Firmware for STM32F411VCT6 (Rev. 2 Hardware).</h4>

<p align="center">
    <a href="#overview">Overview</a> •
    <a href="#dependencies">Dependencies</a> •
    <a href="#compiling-and-building">Compiling and building</a> •
    <a href="#flashing">Flashing</a>
</p>

## Overview

This firmware targets the **STM32F411VCT6 ADCS Rev. 2** board running **RTEMS 6**:

- **Clock tree (`src/board/stm32f411_clock.cpp`):** `8.000 MHz` HSE Bypass (`PH0`) → PLL `76.8 MHz` SYSCLK (`PCLK1 = 38.4 MHz`, `PCLK2 = 76.8 MHz`) with exact `7.68 MHz` (50% duty) timer clocks for both `ADS1257` ADCs (`PE10` `TIM1_CH2N` and `PB8` `TIM10_CH1`).
- **OBDH link (`src/drivers/can/mcp2515.cpp`, `src/csp/csp_cfp.cpp`):** CAN 2.0B via `MCP2515` (`SPI4`: `PE2/PE5/PE6`, `PE4` CS, `PE3` `EXTI3` INT, `PC13` RESET, `Y1 = 8 MHz` crystal) + `SN65HVD230DR`, default **500 kbps** (`-DMCP2515_CAN_BITRATE_BPS=500000UL`; presets `125k / 250k / 500k` @ `8 MHz`, plus `1M` @ `16 MHz`).
- **Gyroscope (`src/drivers/a3g4250d/a3g4250d.cpp`):** `A3G4250D` on `I2C3` (`PA8/PC9`, `400 kHz`, addr `0x68`, `PA10` CS=HIGH, `PA9` SA0=LOW), with embedded die-temperature readout and FDIR.
- **Magnetometer (`src/drivers/hmc100x/hmc100x_mag.cpp`, `src/drivers/ads1257/ads1257.cpp`):** `HMC1002` (X/Y) + `HMC1001` (Z) + `LM324` + `U28 ADS1257` (`SPI5`: `PE12/13/14`, `PE11` CS, `PE9` DRDY, `BUFEN=0`) with 8 V Set/Reset chopping (`PD11` / `PC6`).
- **Magnetorquers (`src/drivers/drv8833/drv8833_mtq.cpp`, `src/drivers/stm32f411_adc.cpp`):** `2× DRV8833RTYR` (`20 kHz` slow-decay PWM: X on `U30` `PA0/PA1` `TIM2_CH1/2`, Y on `U31` `PD14/15` `TIM4_CH3/4`, Z on `U31` `PD12/13` `TIM4_CH1/2`; `PB12/PD10` `nSLEEP`, `PD8/PD9` `nFAULT`) with closed-loop `TMCS1101A3B` current supervision via `ADC1` (`PC5` X, `PB0` Y, `PC4` Z, `PB1` +5 V).
- **Coarse Sun Sensor (`src/drivers/sun_sensor/coarse_sun_sensor.cpp`):** `U23 ADS1257` on `SPI3` (`PC10/11/12`, `PA15` CS, `PD1` `SS_INT` DRDY, `BUFEN=0`), sampled at 10 Hz by `attitude_determination_task`.
- **Reaction Wheels (`src/drivers/reaction_wheels/rw_i2c.cpp`, `rw_i2c_protocol.h`):** `J9` `I2C1` (`PB6/PB7`, `400 kHz`, addr `0x42`, `PD2` `RW_EN`, `PD3` `RW_FAULT`), CRC-8/SMBUS protected protocol, rate-damping & 3-axis quaternion pointing control, magnetic momentum dumping, and graceful degradation when absent.
- **Attitude Determination (`src/libs/attitude_determination/`, `src/rtems/tasks/attitude_determination_task.cpp`):** Dedicated 10 Hz `ADET` task running TRIAD cold-start initialization + 6-state MEKF (attitude quaternion `q_B2I` + 3-axis gyro bias) fusing `A3G4250D`, `HMC100x` vs official **IGRF-14 (2025.0, N=8)**, and 2-channel CSS vs ECI Sun direction (`libpredict`), with seamless eclipse continuity.
- **Attitude Control (`src/rtems/tasks/control_task.cpp`):** 10 Hz `CTRL` task supporting B-dot detumbling with automatic post-detumble handover, 3-axis RW rate damping, Inertial / Nadir (LVLH) / Sun pointing with gyroscopic feedforward + simultaneous magnetic momentum unloading, and automatic tumble-recovery FDIR (`>= 25 dps` fallback to B-dot).
- **EHS Control (`src/drivers/ehs/ehs_ctrl.cpp`):** `PC7` (`enable_ehs`) and `PC8` (`boot_ehs`), initialised LOW at boot.
- **Optional Bench Debug UART (`src/drivers/uart/debug_uart2.cpp`):** `J10` `USART2` (`PD5/PD6` + `NRST`), compiled as no-op unless `-DADCS_ENABLE_DEBUG_CONSOLE` is defined.
- **microSD (`SPI1` `PA4..7`):** Reserved in hardware (`src/board/adcs_v2_pinout.h`), driver omitted by design.

### CAN telemetry and telecommands (CSP v1 over CFP)

The ADCS is a **CSP v1** node (`src/csp/`) wire-compatible with `libcsp 1.x` CAN Fragmentation Protocol (CFP, 29-bit extended CAN ID: `SRC[28:24] | DST[23:19] | TYPE[18] | REMAIN[17:10] | ID[9:0]`).

| Item | Default | Override |
| --- | --- | --- |
| ADCS address | `4` | `ADCS_CSP_ADDRESS` |
| OBDH address | `1` | `ADCS_CSP_OBDH_ADDRESS` |
| CAN bitrate | `500000 bps` | `MCP2515_CAN_BITRATE_BPS` |
| MCP2515 crystal | `8000000 Hz` | `MCP2515_FOSC_HZ` |

| Port | Service | Request → reply |
| --- | --- | --- |
| `1` | CSP ping | any data → same data |
| `4` | CSP reboot | `uint32` magic `0x80078007` (BE) → Coast torquers & RW + MCU reset |
| `6` | CSP uptime | empty → `uint32` seconds (BE) |
| `10` | Housekeeping | `[HK id]` (empty = `HK_ADCS_STATUS`) → `[HK id][payload + 9B orbit]` |
| `11` | Attitude telemetry | `[TM id]` (`0x10` QUAT, `0x11` GYRO, `0x12` BFIELD, `0x13` MODE, `0x14` BDOT, `0x17` SUN, `0x18` RW, `0x19` ATTITUDE) → `[TM id][payload]` |
| `12` | Telecommands | `[cmd id][args]` → `[cmd id][result]` |
| `13` | Events (TX only) | `ADCS_TM_PARSER_ERROR (0x15)`, `ADCS_TM_LINK_ERROR (0x16)` |

Application payloads always start with a 1-byte message ID (`HK_ADCS_*`,
`ADCS_TM_*`, `ADCS_CMD_*`, see `src/csp/adcs_csp.h` and
`src/drivers/telemetry/adcs_telemetry.h`). Replies go to the requester's
address/port; an unknown HK/TM ID is answered with `[0xFF][requested id]`.
`housekeeping_task` is the sole periodic producer of HK and TM packets,
staggered across 100 ms slots, while `tm_tc_task` is the sole owner of the CAN
OBDH link.

Telecommands (port `12`):

| ID | Command | Arguments |
| --- | --- | --- |
| `0x01` | `ADCS_CMD_SET_MODE` | `u8`: `0` SAFE, `1` DETUMBLING, `2` RW_CONTROL, `3` RW_MANUAL_TEST, `4` POINTING_INERTIAL, `5` POINTING_NADIR, `6` POINTING_SUN |
| `0x02` | `ADCS_CMD_SET_BDOT_GAIN` | `float32`, native IEEE-754 (little-endian), finite and `0..1e6` |
| `0x03` | `ADCS_CMD_SET_BDOT_ENABLED` | `u8`: `0` SAFE, `1` DETUMBLING |
| `0x04` | `ADCS_CMD_SET_TIME` | `uint32` (BE): Unix UTC epoch seconds (`>= 2020-01-01T00:00:00Z`) |
| `0x05` | `ADCS_CMD_SET_TLE` | `138 B` ASCII: NORAD TLE line 1 (`69 B`) + line 2 (`69 B`) |
| `0x06` | `ADCS_CMD_SET_RW_CMD` | `u8 rw_mode (0..2)` + `3× float32 LE` target (`13 B`) |
| `0x07` | `ADCS_CMD_SET_EHS` | `u8 enable (0\|1)` + `u8 boot (0\|1)` (`2 B`) |
| `0x08` | `ADCS_CMD_CLEAR_MTQ_FAULTS` | empty (`0 B`): clears latched DRV8833 SW/HW fault flags |
| `0x09` | `ADCS_CMD_SET_TARGET_QUAT` | `4× float32 LE` (`16 B`): target inertial quaternion `q_B2I [w, x, y, z]` |
| `0x0A` | `ADCS_CMD_SET_POINTING_GAINS` | `2× float32 LE` (`8 B`): `Kp` (N·m) and `Kd` (N·m·s) |
| `0x0B` | `ADCS_CMD_SET_AUTO_POINTING` | `u8 enable (0\|1)` + `u8 target_mode (2\|4\|5\|6)` (`2 B`) |

Command results: `0x00` OK, `0x01` unknown command, `0x02` invalid length,
`0x03` invalid argument.

RX is interrupt-driven: the `EXTI3` (`PE3`) ISR signals `tm_tc_task` with
`OBDH_CAN_RX_EVENT` without performing SPI transfers in ISR context.
`tm_tc_task` drains `MCP2515` `RXB0/RXB1` over `SPI4`, handles Bus-Off
recovery, reassembles CFP fragments, and dispatches packets through
`csp_node_handle_packet()`.

```text
rtems_project/
├── patches/            # Custom .patch files for the kernel
├── rtems-source/       # Original source code cloned from RTEMS
└── build_dir/          # Output directory for the compiled firmware
```

Compiling this RTEMS-based firmware requires applying patches to the base kernel to add support for specific hardware (BSPs) or to modify real-time behaviors before building.

## Dependencies

* RTEMS Project Toolchain
* st-link tools

### Installation on Ubuntu

```bash
sudo apt install gcc-arm-none-eabi stlink-tools
```

### Installation on Fedora

```bash
sudo dnf install gcc-arm-linux-gnu stlink
```

## Compiling and building

The build process uses strictly relative paths. Follow the sequence below to download the source, apply patches, and compile:

**1. Download the RTEMS Source Code**
```bash
git clone git://git.rtems.org/rtems.git rtems-source
```

**2. Navigate to the Source Tree**
```bash
cd rtems-source
```

**3. Apply the Patch to the Kernel**
Apply the patch fetching the file from the sibling directory:
```bash
patch -p1 < ../patches/custom_bsp_fix.patch
```

**4. Configure the Build Environment**
Initialize the build context using the Waf build system targeting the STM32F4 BSP.
`RTEMS_PREFIX` is wherever *your* RTEMS 6 tools are installed (any path):
```bash
export RTEMS_PREFIX="$HOME/rtems/6"   # example, adjust to your machine
./waf configure --prefix="$RTEMS_PREFIX" --rtems-bsp=arm/stm32f4 --rtems-tools="$RTEMS_PREFIX"
```

**5. Compile and Install**
Build the modified kernel and install the final artifacts into the output directory:
```bash
./waf build
./waf install
```

**6. Build the application**

The CMake project contains no machine-specific paths. The RTEMS prefix (the
directory containing `bin/arm-rtems6-gcc`) is resolved in this order:

1. `cmake -DRTEMS_PREFIX=<dir>`
2. environment variable `RTEMS_PREFIX`
3. `arm-rtems6-gcc` found in `PATH`

The BSP is located with pkg-config (`arm-rtems6-stm32f4.pc`), by default in
`$RTEMS_PREFIX/lib/pkgconfig` (where `./waf install` puts it). If your `.pc`
file is elsewhere (e.g. the Waf build directory), pass
`-DRTEMS_BSP_PKG_CONFIG_DIR=<dir>` or export `RTEMS_BSP_PKG_CONFIG_DIR`.
Host `cmake` and `pkg-config` are required.

```bash
export RTEMS_PREFIX="$HOME/rtems/6"   # example, adjust to your machine
cmake -S . -B out
cmake --build out
```

The build writes `out/app.elf` and `out/app.bin`. The VS Code build task
(`Ctrl+Shift+B`) runs the same commands and uses `RTEMS_PREFIX` from the
environment, or `arm-rtems6-gcc` from `PATH`.

## Flashing

```bash
make flash
```

## Orbit prediction

`libpredict` and the official **IAGA IGRF-14 (2025.0, degree 8)** geomagnetic model
are compiled into the RTEMS application. The `orbit_prediction_task` propagates
the configured TLE at **1 Hz**, publishes sub-satellite latitude/longitude plus
full ECI position/velocity, Sun direction, IGRF-14 magnetic field, and eclipse
flags for `attitude_determination_task` and `control_task`, and sends the
unconsumed `RTEMS_EVENT_1` event once on each entry into the Brazil geofence.

Configure the mission TLE during CMake configuration; do not use an unrelated
example TLE for flight:

```bash
cmake -S . -B out \
  -DORBIT_PREDICTION_TLE_LINE_1='<mission TLE line 1>' \
  -DORBIT_PREDICTION_TLE_LINE_2='<mission TLE line 2>'
```

The RTEMS clock must first be set to valid UTC (for example, by GPS or via
`ADCS_CMD_SET_TIME`) or the prediction reports `INVALID_TIME`. If no valid TLE
is configured, it reports `INVALID_TLE` and publishes zero coordinates instead
of a fictitious position.

Every housekeeping payload ends with a 9-byte orbit record: prediction status
(1 byte), latitude in degrees (IEEE-754 `float`, 4 bytes), and longitude in
degrees (IEEE-754 `float`, 4 bytes).

## QEMU Simulation (STM32F4 / RTEMS 6)

To build and run the RTEMS 6 firmware on an emulated Cortex-M4 CPU (`qemu-system-arm -M netduinoplus2`) with either the full 6-DOF virtual hardware plant (`--sil`) or untouched flight firmware (`--bare`), use:

```bash
./simulations/run_qemu.sh          # Full 6-DOF SIL + live 1 Hz USART2 telemetry
./simulations/run_qemu.sh --bare   # Untouched flight firmware (RCC shim only)
./simulations/run_qemu.sh --gdb    # Start halted for arm-rtems6-gdb on port 1234
```

See [`simulations/README.md`](simulations/README.md) for scenarios, interactive terminal keys, and GDB instructions. Default flight builds remain completely unchanged.

