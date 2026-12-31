<h1 align="center">AOCS — Flight Firmware</h1>

<p align="center">
  <strong>Attitude and Orbit Control System (AOCS) RTEMS 6 Flight Firmware for STM32F411VCT6 (Rev. 2)</strong><br/>
  Designed and developed by <strong>SpaceLab (UFSC)</strong> &amp; <strong>Felipe Juliano</strong>
</p>

<p align="center">
  <a href="LICENSE"><img alt="License: GPL v3" src="https://img.shields.io/badge/License-GPLv3-blue.svg?style=for-the-badge"></a>
  <img alt="RTOS: RTEMS 6" src="https://img.shields.io/badge/RTOS-RTEMS%206-0A66C2?style=for-the-badge">
  <img alt="MCU: STM32F411VCT6" src="https://img.shields.io/badge/MCU-STM32F411VCT6-03234B?style=for-the-badge">
  <img alt="Comms: CSP v1 / CAN 2.0B" src="https://img.shields.io/badge/OBDH-CSP%20v1%20%2F%20CAN%20500kbps-2E7D32?style=for-the-badge">
  <a href="simulations/README.md"><img alt="SIL: QEMU 6-DOF" src="https://img.shields.io/badge/SIL-QEMU%206--DOF-6A1B9A?style=for-the-badge"></a>
</p>

<p align="center">
  <a href="#system-architecture">Architecture</a> •
  <a href="#operating-modes--fdir">Modes &amp; FDIR</a> •
  <a href="#hardware-specifications--pinout">Specs &amp; Pinout</a> •
  <a href="#csp-v1--can-20b-protocol">CSP / CAN Protocol</a> •
  <a href="#compiling-and-building">Build</a> •
  <a href="#qemu-6-dof-simulation">QEMU SIL</a> •
  <a href="#license">License</a>
</p>

---

## Overview

The **AOCS Flight Firmware** implements full 3-axis CubeSat attitude determination, detumbling, precision pointing, orbit/geomagnetic propagation, FDIR supervision, and OBDH communication on **RTEMS 6** targeting the **STM32F411VCT6 Rev. 2** board (aligned pin-for-pin with the [`dev_hardware`](https://github.com/FelipeJuliano24/aocs/tree/dev_hardware) branch).

### Core Capabilities

| Subsystem | Implementation | Rate / Performance |
| --- | --- | --- |
| **Orbit & Environment** | `libpredict` (SGP4/SDP4 + ECI Sun) + official **IAGA IGRF-14 (2025.0, N=8)** | `1 Hz` (`ORBT` task, < 0.06° LEO drift) |
| **Attitude Determination** | `src/libs/attitude_determination`: **TRIAD** cold-start + **6-state MEKF** (`q_B2I` + 3-axis gyro bias, Joseph-form sequential updates, 5σ χ² gating) | `10 Hz` (`ADET` task, event-driven) |
| **Detumbling** | Magnetic **B-dot** (`m = -K * dB/dt`) with quiet-window coil Coast before Mag sampling | `10 Hz` (`CTRL` task) |
| **3-Axis Pointing** | Nonlinear quaternion PD + gyroscopic feedforward over 3 Reaction Wheels (**Inertial**, **LVLH/Nadir**, **Sun**) | `10 Hz` (`CTRL` task, autonomous post-detumble handover) |
| **Momentum Dumping** | Simultaneous magnetic desaturation (`4000 → 1000 RPM` hysteresis) during pointing | `10 Hz` (`CTRL` task) |
| **OBDH Communication** | **CSP v1** over **CAN 2.0B / CFP** (29-bit ID, `MCP2515` on `SPI4`, `500 kbps`) | Interrupt-driven RX (`EXTI3`) + queued TX (`TMTC`) |
| **Housekeeping & FDIR** | Single periodic TM/HK producer (`HKEP`), sensor health & SEU recovery, TMCS1101 coil current FDIR, 5-task software heartbeat supervisor + hardware **IWDG** (`6 s` nominal) | `10 Hz` staggered slots + `2 Hz` watchdog (`WDOG`) |

---

## System Architecture

### RTEMS 6 Real-Time Tasks & Dataflow

```mermaid
flowchart TB
    subgraph HW["STM32F411VCT6 Peripherals (76.8 MHz SYSCLK)"]
        GYRO["A3G4250D Gyro\nI2C3 400 kHz (0x68)"]
        MAG["HMC100x + ADS1257\nSPI5 + 8V Set/Reset"]
        CSS["2-Ch Coarse Sun Sensor\nADS1257 SPI3"]
        MTQ["2x DRV8833 + 4x TMCS1101\nTIM2/TIM4 20 kHz + ADC1"]
        RW["Reaction Wheels Board\nI2C1 400 kHz (0x42, CRC-8)"]
        CAN["MCP2515 + SN65HVD230\nSPI4 + EXTI3 IRQ"]
        IWDG["STM32 Hardware IWDG\n6 s Timeout (PR=/64, RLR=3000)"]
    end

    subgraph RTOS["RTEMS 6 Real-Time Kernel (1 ms Tick)"]
        CTRL["CTRL (Prio 10, 10 Hz)\nQuiet-Window Mag + B-dot + RW Pointing + Desat"]
        ADET["ADET (Prio 11, 10 Hz)\nTRIAD + 6-State MEKF (q_B2I & Gyro Bias)"]
        TMTC["TMTC (Prio 15, Event/10ms)\nCSP v1 / CFP RX & TX + Bus-Off Recovery"]
        ORBT["ORBT (Prio 18, 1 Hz)\nSGP4 + Sun ECI + IGRF-14 + Brazil Geofence"]
        HKEP["HKEP (Prio 20, 10 Hz Base)\nSole Periodic TM & HK Producer"]
        WDOG["WDOG (Prio 25, 2 Hz)\n5-Task Heartbeat Supervisor"]
        QTX[("queue_tx\n10 x csp_packet_t")]
    end

    GYRO --> CTRL
    MAG --> CTRL
    CTRL -->|"ADET_EVENT_NEW_SENSORS"| ADET
    CSS --> ADET
    ORBT -->|"orbit_reference_t\n(r, v, Sun, B_IGRF14, Eclipse)"| ADET
    ORBT -->|"LVLH / Sun Refs"| CTRL
    ADET -->|"attitude_estimate_t\n(q_B2I, bias, lock)"| CTRL
    CTRL --> MTQ
    CTRL <--> RW

    CTRL -.->|"Snapshots"| HKEP
    ADET -.->|"Snapshots"| HKEP
    ORBT -.->|"Lat/Lon/Status"| HKEP
    HKEP --> QTX
    QTX --> TMTC
    TMTC <--> CAN
    TMTC -->|"CSP TCs (Port 12)"| CTRL
    TMTC -->|"SET_TIME / SET_TLE"| ORBT

    CTRL -.->|"HB"| WDOG
    ADET -.->|"HB"| WDOG
    TMTC -.->|"HB"| WDOG
    ORBT -.->|"HB"| WDOG
    HKEP -.->|"HB"| WDOG
    WDOG -->|"All Alive: Refresh\nAny Dead: Safe + Reset"| IWDG
```

---

## Operating Modes & FDIR

```mermaid
stateDiagram-v2
    [*] --> DETUMBLING: Boot Default (IWDG Armed)

    DETUMBLING --> DETUMBLING: "|w| >= 5.0 dps (B-dot Active)"
    DETUMBLING --> DETUMBLE_DWELL: "|w| < 5.0 dps (Coils Coast)"
    DETUMBLE_DWELL --> DETUMBLING: "|w| >= 5.0 dps"
    DETUMBLE_DWELL --> POINTING_NADIR: "5.0 s Dwell + RW Online + MEKF Lock"
    DETUMBLE_DWELL --> RW_CONTROL: "5.0 s Dwell + RW Online (Wait MEKF Lock)"

    RW_CONTROL --> POINTING_NADIR: "MEKF Converged (Auto-Upgrade)"
    POINTING_NADIR --> POINTING_DESAT: "|RW| >= 4000 RPM"
    POINTING_DESAT --> POINTING_NADIR: "|RW| <= 1000 RPM"

    POINTING_INERTIAL --> DETUMBLING: "Tumble FDIR (|w| >= 25 dps for 2.0 s)"
    POINTING_NADIR --> DETUMBLING: "Tumble FDIR (|w| >= 25 dps for 2.0 s)"
    POINTING_SUN --> DETUMBLING: "Tumble FDIR (|w| >= 25 dps for 2.0 s)"
    RW_CONTROL --> DETUMBLING: "Tumble FDIR (|w| >= 25 dps for 2.0 s)"

    SAFE --> DETUMBLING: "TC SET_MODE (1)"
    DETUMBLING --> SAFE: "TC SET_MODE (0) or Watchdog Fault"
```

### FDIR Summary

| Fault Domain | Detection | Automated Recovery |
| --- | --- | --- |
| **Task Hang / Deadlock** | Per-task deadlines (`CTRL`/`ADET`: 1.5 s, `TMTC`/`HKEP`: 2.0 s, `ORBT`: 5.0 s) | `SAFE` mode, Coast coils & RWs, withhold IWDG refresh → hardware reset |
| **Loss of Pointing / Tumble** | `‖ω‖ >= 25 dps` sustained for `2.0 s` | Coast RWs immediately and fall back to magnetic `DETUMBLING` |
| **Gyroscope (`A3G4250D`)** | Periodic `WHO_AM_I`/`CTRL` SEU check, `ZYXDA` stall, stuck raw XYZ | Internal calibration memory `BOOT` + re-init with 1 s backoff |
| **Magnetorquers (`DRV8833`)** | Hardware `nFAULT` (`PD8/PD9`), `TMCS1101` overcurrent (`> 1.2 A`) & open-coil | Immediate bridge sleep/coast + latched fault mask (`HK_ADCS_FAULTS`) |
| **Reaction Wheels (`I2C1`)** | Hardware `RW_FAULT` (`PD3`), CRC-8 mismatch, I2C error counter | Override to Coast, graceful offline degradation (B-dot remains active) |
| **CAN Link (`MCP2515`)** | `EFLG` Bus-Off / RX overflow / TX slot timeout | Full chip reset & Normal-mode reconfiguration + event telemetry (`0x16`) |
| **Eclipse / Sun Sensor** | Orbital eclipse flag or dark CSS (`< 0.15 V`) | Seamless Gyro + IGRF-14 Mag propagation in MEKF; holds last Sun target |

---

## Hardware Specifications & Pinout

| Peripheral | Component | Bus / Timer | STM32F411VCT6 Pins | Key Parameters |
| --- | --- | --- | --- | --- |
| **System Clock** | `XTAL1` 8.000 MHz | HSE Bypass → PLL | `PH0` | `76.8 MHz` SYSCLK (`APB1=38.4`, `APB2=76.8 MHz`) |
| **ADC Master Clocks** | `U28` & `U23` `ADS1257` | `TIM1_CH2N`, `TIM10_CH1` | `PE10` (AF1), `PB8` (AF3) | Exact `7.680 MHz`, 50% duty (`ARR=9, CCR=5`) |
| **OBDH CAN Bus** | `MCP2515` + `SN65HVD230DR` | `SPI4` (4.8 MHz, Mode 0) | `PE2/5/6`, `PE4` CS, `PE3` EXTI3, `PC13` RST | `8 MHz` XTAL, `500 kbps` default (`125k/250k/500k`) |
| **Gyroscope** | `ST A3G4250D` | `I2C3` (400 kHz) | `PA8` SCL, `PC9` SDA, `PA10` CS=1, `PA9` SA0=0 | Addr `0x68`, ±245 dps, `8.75 mdps/LSB`, die temp |
| **Magnetometer** | `HMC1002` + `HMC1001` + `ADS1257` | `SPI5` (1.2 MHz, Mode 1) | `PE12/13/14`, `PE11` CS, `PE9` DRDY, `PD11`/`PC6` S/R | 24-bit, `BUFEN=0`, 8 V AN-201 Set/Reset chopping |
| **Coarse Sun Sensor** | 2-Ch Photodiodes + `ADS1257` | `SPI3` (1.2 MHz, Mode 1) | `PC10/11/12`, `PA15` CS, `PD1` DRDY | `AIN0`/`AIN1` vs `AGND`, `REF5025` 2.5 V, `BUFEN=0` |
| **Magnetorquers** | `2× DRV8833RTYR` | `TIM2` (X), `TIM4` (Y/Z) | X:`PA0/1`, Y:`PD14/15`, Z:`PD12/13`, `PB12/PD10` nSLEEP, `PD8/9` nFAULT | `20 kHz` slow-decay PWM, `±0.2 A·m²` |
| **Current Sensing** | `4× TMCS1101A3B` | `ADC1` (12-bit, 16× avg) | `PC5` (X), `PB0` (Y), `PC4` (Z), `PB1` (+5V) | `200 mV/A`, boot-time zero calibration |
| **Reaction Wheels** | Expansion Board (`J9`) | `I2C1` (400 kHz) | `PB6` SCL, `PB7` SDA, `PD2` EN, `PD3` FAULT | Addr `0x42`, CRC-8/SMBUS, Coast/Torque/Speed |
| **EHS Interface** | `J6` Header | GPIO | `PC7` `enable_ehs`, `PC8` `boot_ehs` | Boot safe `LOW` |
| **Debug UART (Opt.)** | `J10` Header | `USART2` (115200 8N1) | `PD5` TX, `PD6` RX, `NRST` | Compiled only with `-DADCS_ENABLE_DEBUG_CONSOLE=ON` |

---

## CSP v1 / CAN 2.0B Protocol

Wire-compatible with `libcsp 1.x` CFP (`SRC[28:24] | DST[23:19] | TYPE[18] | REMAIN[17:10] | ID[9:0]`).

| Parameter | Default | Compile Override |
| --- | --- | --- |
| AOCS Node Address | `4` | `ADCS_CSP_ADDRESS` |
| OBDH Node Address | `1` | `ADCS_CSP_OBDH_ADDRESS` |
| CAN Bitrate | `500000 bps` | `MCP2515_CAN_BITRATE_BPS` |
| MCP2515 Crystal | `8000000 Hz` | `MCP2515_FOSC_HZ` |

### Service Ports

| Port | Service | Request → Reply |
| --- | --- | --- |
| `1` | CSP Ping | Any payload → echoed payload |
| `4` | CSP Reboot | `uint32` BE `0x80078007` → Coast actuators + MCU reset |
| `6` | CSP Uptime | Empty → `uint32` BE uptime in seconds |
| `10` | Housekeeping | `[HK ID]` (`0x01` STATUS, `0x02` POWER, `0x03` TEMP, `0x04` FAULTS) → `[HK ID][payload + 9 B orbit]` |
| `11` | Telemetry | `[TM ID]` (`0x10` QUAT, `0x11` GYRO, `0x12` BFIELD, `0x13` MODE, `0x14` BDOT, `0x17` SUN, `0x18` RW, `0x19` ATTITUDE) |
| `12` | Telecommands | `[CMD ID][args]` → `[CMD ID][result]` (`0x00` OK, `0x01` Unknown, `0x02` Bad Len, `0x03` Bad Arg) |
| `13` | Events (TX) | `0x15` `ADCS_TM_PARSER_ERROR`, `0x16` `ADCS_TM_LINK_ERROR` |

### Telecommands (Port 12)

| ID | Telecommand | Payload |
| --- | --- | --- |
| `0x01` | `ADCS_CMD_SET_MODE` | `u8`: `0` SAFE, `1` DETUMBLING, `2` RW_CONTROL, `3` RW_MANUAL_TEST, `4` POINTING_INERTIAL, `5` POINTING_NADIR, `6` POINTING_SUN |
| `0x02` | `ADCS_CMD_SET_BDOT_GAIN` | `float32 LE` (`0 .. 1e6 A·m²·s/T`) |
| `0x03` | `ADCS_CMD_SET_BDOT_ENABLED` | `u8`: `0` → SAFE, non-zero → DETUMBLING |
| `0x04` | `ADCS_CMD_SET_TIME` | `uint32 BE` Unix UTC seconds (`>= 2020-01-01T00:00:00Z`) |
| `0x05` | `ADCS_CMD_SET_TLE` | `138 B` ASCII: NORAD TLE Line 1 (`69 B`) + Line 2 (`69 B`), verified mod-10 checksum |
| `0x06` | `ADCS_CMD_SET_RW_CMD` | `u8 rw_mode (0..2)` + `3× float32 LE` (`13 B`) |
| `0x07` | `ADCS_CMD_SET_EHS` | `u8 enable (0\|1)` + `u8 boot (0\|1)` (`2 B`) |
| `0x08` | `ADCS_CMD_CLEAR_MTQ_FAULTS` | Empty (`0 B`) |
| `0x09` | `ADCS_CMD_SET_TARGET_QUAT` | `4× float32 LE` (`16 B`): target `q_B2I [w, x, y, z]` |
| `0x0A` | `ADCS_CMD_SET_POINTING_GAINS` | `2× float32 LE` (`8 B`): `Kp` (N·m) and `Kd` (N·m·s) |
| `0x0B` | `ADCS_CMD_SET_AUTO_POINTING` | `u8 enable (0\|1)` + `u8 target_mode (2\|4\|5\|6)` (`2 B`) |

---

## Repository Structure

```text
aocs/ (branch: dev_firmware)
├── CMakeLists.txt                       # RTEMS 6 CMake build (flight + optional QEMU targets)
├── LICENSE                              # GNU GPL v3.0
├── cmake/arm-rtems6-toolchain.cmake     # Portable RTEMS 6 ARM toolchain file
├── simulations/                         # QEMU Cortex-M4 6-DOF SIL plant & runner script
│   ├── README.md
│   ├── run_qemu.sh
│   └── qemu_sil/
└── src/
    ├── board/                           # STM32F411VCT6 pinout & 76.8 MHz / 7.68 MHz clock tree
    ├── csp/                             # CSP v1 / CFP CAN fragmentation, CRC32C, node router
    ├── drivers/                         # A3G4250D, ADS1257, HMC100x, CSS, DRV8833, RW I2C, MCP2515, ADC1, SPI, I2C, EHS, UART2
    ├── libs/
    │   ├── attitude_determination/      # Attitude math, TRIAD, IGRF-14 (2025.0 N=8), 6-state MEKF
    │   └── libpredict/                  # Embedded static SGP4/SDP4 + ECI Sun ephemeris (GPLv2)
    └── rtems/                           # Init, RTEMS confdefs, queues, and all 6 flight tasks
```

---

## Compiling and Building

### Dependencies

- **RTEMS 6 Toolchain** (`arm-rtems6-gcc` + `arm/stm32f4` BSP installed via Waf)
- **CMake** `>= 3.15` and `pkg-config`
- **stlink-tools** (for flashing via SWD) and optionally **qemu-system-arm** (for SIL emulation)

### Flight Build (STM32F411VCT6)

The CMake toolchain resolves the RTEMS prefix automatically via `-DRTEMS_PREFIX`, the `RTEMS_PREFIX` environment variable, or `arm-rtems6-gcc` in `PATH`:

```bash
export RTEMS_PREFIX="$HOME/rtems/6"
cmake -S . -B out \
  -DORBIT_PREDICTION_TLE_LINE_1='<69-char mission TLE line 1>' \
  -DORBIT_PREDICTION_TLE_LINE_2='<69-char mission TLE line 2>'
cmake --build out
```

Outputs: `out/app.elf` (stripped, LTO-optimized) and `out/app.bin`, followed by an exact Flash/RAM size report (`arm-rtems6-size`).

### Flashing

```bash
st-flash write out/app.bin 0x08000000
```

---

## QEMU 6-DOF Simulation

Run the compiled RTEMS 6 Cortex-M4 binary directly in **QEMU (`netduinoplus2`)** with either the full closed-loop 6-DOF virtual spacecraft (`--sil`) or untouched flight firmware (`--bare`):

```bash
./simulations/run_qemu.sh          # Full 6-DOF SIL + live 1 Hz USART2 telemetry & interactive keys
./simulations/run_qemu.sh --bare   # Untouched flight firmware (RCC startup shim only)
./simulations/run_qemu.sh --gdb    # Start halted for arm-rtems6-gdb on TCP port 1234
```

See [`simulations/README.md`](simulations/README.md) for scenarios, interactive keyboard controls, and GDB debugging steps.

---

## License

This firmware is free software licensed under the **GNU General Public License v3.0 or later** ([`LICENSE`](LICENSE)).
Copyright (C) 2026 **SpaceLab (UFSC)** & **Felipe Juliano**. Third-party library `src/libs/libpredict` is licensed under GPL v2.
