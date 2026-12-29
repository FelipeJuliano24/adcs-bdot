<h1 align="center">
    ADCS Bdot FIRMWARE PROJECT
    <br>
</h1>

<h4 align="center">Firmware project of the ADCS `Bdot Version` module.</h4>

<p align="center">
    <a href="#overview">Overview</a> •
    <a href="#dependencies">Dependencies</a> •
    <a href="#compiling-and-building">Compiling and building</a> •
    <a href="#flashing">Flashing</a>
</p>

## Overview

The product tree of the firmware can be seen below:

### UART telemetry and telecommands

The OBDH link uses the STM32F4 USART3 at **115200 bit/s, 8N1**, on
`PD8/TX` and `PD9/RX`. This UART is reserved exclusively for the CSP link: do
not send `printk`, shell, or debug-console output through it after the link is
started. Use a separate physical debug interface in the flight harness.

Cross-connect `PD8` to the OBDH RX and `PD9` to the OBDH TX, share ground, and
verify compatible logic levels before integration. The defaults can be changed
at build time with `OBDH_UART_BAUD_RATE`, `OBDH_UART_TX_GPIO_PORT/PIN`, and
`OBDH_UART_RX_GPIO_PORT/PIN`; alternate pins must still be valid USART3 AF7
pins on the selected STM32F4 package.

#### Protocol: CubeSat Space Protocol (CSP v1) over KISS

The ADCS is a CSP node (`src/csp/`), wire-compatible with a libcsp 1.x node
using the KISS interface on the OBDH side.

Each packet is a CSP v1 frame, `header (4 bytes, big-endian) | data | CRC32`,
wrapped in KISS framing: `0xC0 | 0x00 | escaped frame | 0xC0`. Inside the
frame `0xC0` is sent as `0xDB 0xDC` and `0xDB` as `0xDB 0xDD`. The CRC is
CRC-32C (Castagnoli), big-endian, over the data field (set
`-DCSP_CRC32_INCLUDE_HEADER=1` if the OBDH includes the header). HMAC, XTEA
and RDP flags are rejected; an end-to-end `CRC32` flag is verified and removed.

| Item | Default | Override |
| --- | --- | --- |
| ADCS address | `4` | `ADCS_CSP_ADDRESS` |
| OBDH address | `1` | `ADCS_CSP_OBDH_ADDRESS` |

| Port | Service | Request → reply |
| --- | --- | --- |
| `1` | CSP ping | any data → same data |
| `4` | CSP reboot | `uint32` magic `0x80078007` (BE) → Coast torquers + MCU reset |
| `6` | CSP uptime | empty → `uint32` seconds (BE) |
| `10` | Housekeeping | `[HK id]` (empty = `HK_ADCS_STATUS`) → `[HK id][payload]` |
| `11` | Attitude telemetry | `[TM id]` → `[TM id][payload]` |
| `12` | Telecommands | `[cmd id][args]` → `[cmd id][result]` |
| `13` | Events (TX only) | `ADCS_TM_PARSER_ERROR`, `ADCS_TM_UART_LINK_ERROR` |

Application payloads always start with a 1-byte message ID (`HK_ADCS_*`,
`ADCS_TM_*`, `ADCS_CMD_*`, see `src/csp/adcs_csp.h` and
`src/drivers/telemetry/adcs_telemetry.h`). Replies go to the requester's
address/port; an unknown HK/TM ID is answered with `[0xFF][requested id]`.
Periodic HK, gyro and B-dot telemetry and events are sent unsolicited to the
OBDH address, from ports `10`, `11` and `13` to the same port numbers
(`ADCS_CSP_OBDH_HK_PORT`, `ADCS_CSP_OBDH_TM_PORT`, `ADCS_CSP_OBDH_EVENT_PORT`).

Telecommands (port `12`):

| ID | Command | Arguments |
| --- | --- | --- |
| `0x01` | `ADCS_CMD_SET_MODE` | `u8`: `0` disables B-dot, otherwise enables |
| `0x02` | `ADCS_CMD_SET_BDOT_GAIN` | `float32`, native IEEE-754 (little-endian), finite and `0..1e6` |
| `0x03` | `ADCS_CMD_SET_BDOT_ENABLED` | `u8`: `0` disable (torquer zeroed), `1` enable |
| `0x04` | `ADCS_CMD_SET_TIME` | `uint32` (BE): Unix UTC epoch seconds (`>= 2020-01-01T00:00:00Z`) |
| `0x05` | `ADCS_CMD_SET_TLE` | `138 B` ASCII: NORAD TLE line 1 (`69 B`) + line 2 (`69 B`) |

Command results: `0x00` OK, `0x01` unknown command, `0x02` invalid length,
`0x03` invalid argument.

RX is interrupt-driven: the USART ISR only moves bytes into a 2048-byte
single-producer/single-consumer ring and signals the reports task with an
RTEMS event. KISS decoding, CRC validation, CSP routing, and command replies
run in task context; the application never polls the UART receive register.
Hardware line errors and ring overflow are emitted as
`ADCS_TM_UART_LINK_ERROR` events. Malformed KISS input is reported as
`ADCS_TM_PARSER_ERROR` with `CSP_PARSE_ERROR_TRANSPORT`; CRC, length, flag and
unbound-port errors use the other `CSP_PARSE_ERROR_*` codes. Packets addressed
to another CSP node are silently ignored.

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

`libpredict` is compiled into the RTEMS application. The `orbit_prediction_task`
propagates the configured TLE every 30 seconds, stores the sub-satellite
latitude and longitude, and sends the unconsumed `RTEMS_EVENT_1` event once on
each entry into the Brazil geofence. It does not command any subsystem.

Configure the mission TLE during CMake configuration; do not use an unrelated
example TLE for flight:

```bash
cmake -S . -B out \
  -DORBIT_PREDICTION_TLE_LINE_1='<mission TLE line 1>' \
  -DORBIT_PREDICTION_TLE_LINE_2='<mission TLE line 2>'
```

The RTEMS clock must first be set to valid UTC (for example, by GPS) or the
prediction reports `INVALID_TIME`. If no valid TLE is configured, it reports
`INVALID_TLE` and publishes zero coordinates instead of a fictitious position.

Every housekeeping payload now ends with a 9-byte orbit record: prediction
status (1 byte), latitude in degrees (IEEE-754 `float`, 4 bytes), and longitude
in degrees (IEEE-754 `float`, 4 bytes).
