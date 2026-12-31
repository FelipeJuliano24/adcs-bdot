<h1 align="center">AOCS — Hardware Rev. 2 (KiCad 9.0)</h1>

<p align="center">
  <strong>4-Layer STM32F411VCT6 CubeSat AOCS Flight Board (Schematic, Layout, 3D STEP &amp; Verified ERC/DRC)</strong><br/>
  Designed and developed by <strong>SpaceLab (UFSC)</strong> &amp; <strong>Felipe Juliano</strong>
</p>

<p align="center">
  <a href="LICENSE"><img alt="License: GPL v3" src="https://img.shields.io/badge/License-GPLv3-blue.svg?style=for-the-badge"></a>
  <a href="https://github.com/FelipeJuliano24/aocs/actions/workflows/kicad-erc-drc.yml"><img alt="KiCad 9 ERC & DRC" src="https://github.com/FelipeJuliano24/aocs/actions/workflows/kicad-erc-drc.yml/badge.svg?branch=dev_hardware"></a>
  <img alt="EDA: KiCad 9.0.9" src="https://img.shields.io/badge/KiCad-9.0.9-314CB0?style=for-the-badge">
  <img alt="PCB: 4-Layer" src="https://img.shields.io/badge/PCB-4--Layer%20(16%20Zones)-2E7D32?style=for-the-badge">
  <a href="docs/adcs_board_schematic.pdf"><img alt="Schematic PDF" src="https://img.shields.io/badge/Schematic-6--Page%20PDF-B71C1C?style=for-the-badge"></a>
</p>

<p align="center">
  <a href="#hardware-block-diagram">Block Diagram</a> •
  <a href="#power-distribution-tree">Power Tree</a> •
  <a href="#specifications--stackup">Specifications</a> •
  <a href="#pinout--connector-matrix">Pinout &amp; Connectors</a> •
  <a href="#schematic-sheets">Schematic PDF</a> •
  <a href="#rev-2-design-changes">Rev. 2 Changelog</a> •
  <a href="#manufacturing--verification">Manufacturing</a>
</p>

---

## Overview

This branch hosts the complete **KiCad 9.0.9** 4-layer hardware design for the **AOCS Rev. 2** CubeSat control board based on the **STM32F411VCT6 (LQFP100)** microcontroller, aligned pin-for-pin with the RTEMS 6 flight firmware on [`dev_firmware`](https://github.com/FelipeJuliano24/aocs/tree/dev_firmware).

- **Verified by official KiCad 9.0.9 CI** (`.github/workflows/kicad-erc-drc.yml`):
  - **ERC:** `0` errors, `0` warnings
  - **DRC (16 refilled copper zones + schematic parity):** `0` errors, `0` unconnected nets, `0` schematic/PCB parity mismatches
- **Full 6-page schematic PDF:** [`docs/adcs_board_schematic.pdf`](docs/adcs_board_schematic.pdf)

---

## Hardware Block Diagram

```mermaid
flowchart TB
    MCU["STM32F411VCT6 (LQFP100)\n76.8 MHz PLL from 8 MHz XTAL1 (PH0)\nTIM1/TIM10 -> 7.68 MHz ADC Clocks"]

    subgraph COMMS["OBDH & Expansion Interfaces"]
        CAN["OBDH CAN 2.0B (500 kbps)\nU1 MCP2515 (8 MHz Y1) + U22 SN65HVD230DR\n120 Ohm Term (R2 + JP1)"]
        RW["Reaction Wheels Header (J9)\nI2C1 400 kHz (0x42) + RW_EN + RW_FAULT\nPull-ups R103/R104/R105, Pull-down R106"]
        EHS["EHS Header (J6)\nPC7 enable_ehs, PC8 boot_ehs"]
        DBG["Debug UART2 (J10) + SWD (J8)\nPD5/PD6 + NRST"]
        SD["microSD Slot (J1, Reserved)\nSPI1 PA4..PA7"]
    end

    subgraph SENSORS["Attitude Sensors"]
        GYRO["3-Axis MEMS Gyro (U19)\nST A3G4250D (+/-245 dps)\nI2C3 400 kHz (0x68)"]
        MAG["3-Axis AMR Magnetometer\nHMC1002 (X/Y) + HMC1001 (Z) + LM324 (G=72.1)\nU28 ADS1257 (24-bit SPI5) + U32 8V Set/Reset"]
        CSS["2-Ch Coarse Sun Sensor (J5)\nAIN0/AIN1 vs AGND + U24 REF5025 (2.5V)\nU23 ADS1257 (24-bit SPI3)"]
    end

    subgraph ACTUATORS["Magnetorquers & Current FDIR"]
        MTQ["2x TI DRV8833RTYR (U30 X, U31 Y/Z)\n20 kHz Slow-Decay PWM (TIM2/TIM4)\nnSLEEP Pull-downs R107/R108, nFAULT R101/R102"]
        CURR["4x TI TMCS1101A3B (200 mV/A)\nU2 Coil X, U3 Coil Y, U4 Coil Z, U20 +5V Bus\nSTM32 ADC1 (PC5, PB0, PC4, PB1)"]
    end

    MCU <-->|"SPI4 + EXTI3 + PC13 RST"| CAN
    MCU <-->|"I2C1 PB6/PB7 + PD2/PD3"| RW
    MCU -->|"PC7/PC8"| EHS
    MCU <-->|"USART2 / SWD"| DBG
    MCU -.->|"SPI1"| SD

    MCU <-->|"I2C3 PA8/PC9 + PA9/PA10"| GYRO
    MCU <-->|"SPI5 + PE9 DRDY + PE10 7.68MHz + PD11/PC6 S/R"| MAG
    MCU <-->|"SPI3 + PD1 DRDY + PB8 7.68MHz"| CSS

    MCU -->|"TIM2 PA0/1 + TIM4 PD12..15 + nSLEEP/nFAULT"| MTQ
    MTQ -->|"Coil Currents"| CURR
    CURR -->|"ADC1 Analog"| MCU
```

---

## Power Distribution Tree

```mermaid
flowchart LR
    VIN["EPS Input (+5V Bus)"] --> U20["U20 TMCS1101A3B\n+5V Rail Current Monitor\n(PB1 / ADC1_IN9)"]
    U20 --> P5V["+5V Plane (In2.Cu)"]

    P5V --> REG33["3.3 V Regulator"]
    REG33 --> P3V3["+3V3 Plane (In1.Cu)\nSTM32F411, A3G4250D, MCP2515,\nSN65HVD230DR, J9 RW Logic"]

    P5V --> MTQ_VM["U30 & U31 DRV8833 VM\n3-Axis Magnetorquer H-Bridges\n(U2/U3/U4 TMCS1101 Current Monitors)"]
    P5V --> MAG_AVDD["HMC1002/HMC1001 5V Bridges\nLM324 + U28/U23 ADS1257 AVDD"]
    P5V --> REF1["U15 REF5025 (2.500 V)\nMag ADS1257 VREF"]
    P5V --> REF2["U24 REF5025 (2.500 V)\nCSS ADS1257 VREF"]
    P5V --> BOOST["8 V Set/Reset Boost\nU32 UCC27524A -> T3/T4 MOSFETs\nAN-201 AMR Domain Flipping"]
```

---

## Specifications & Stackup

### Electrical & PCB Specifications

| Parameter | Specification |
| --- | --- |
| **Microcontroller** | STMicroelectronics `STM32F411VCT6` (ARM Cortex-M4F, 512 KB Flash, 128 KB SRAM, LQFP100) |
| **System Clock** | `8.000 MHz` active oscillator `XTAL1` (`ECS-2520MVLC-080-CN-TR`) → `76.8 MHz` PLL SYSCLK |
| **PCB Stackup (4 Layers)** | `F.Cu` (Signals + GND) / `In1.Cu` (`+3V3`) / `In2.Cu` (`+5V`) / `B.Cu` (Signals + GND) |
| **Design Rules** | Min copper clearance `0.16 mm` (routed `>= 0.193 mm`), 0 via-in-pad on SMD pads, 16 filled copper zones |
| **CAN Interface** | `MCP2515` (`8 MHz` crystal `Y1`) + `SN65HVD230DR` (`3.3 V` transceiver), switchable `120 Ω` termination (`R2 + JP1`) |
| **Magnetometer Front-End** | `HMC1002` (X/Y) + `HMC1001` (Z), `LM324` diff gain `G = 360k / 4.99k = 72.14`, `U28 ADS1257` 24-bit ADC, 8 V Set/Reset chopping |
| **Sun Sensor Front-End** | 2-channel differential photodiode inputs (`AIN0`, `AIN1` vs `AGND`), `U23 ADS1257` 24-bit ADC + `U24 REF5025` `2.500 V` |
| **Gyroscope** | `ST A3G4250D` (`±245 dps`, `I2C3` @ `400 kHz`, address `0x68`, internal die temp sensor) |
| **Magnetorquers** | `2× TI DRV8833RTYR` (`20 kHz` PWM), hardware `nSLEEP` pull-downs (`R107/R108`) & `nFAULT` pull-ups (`R101/R102`) |
| **Current Sensing** | `4× TI TMCS1101A3B` Hall-effect (`200 mV/A`, bidirectional zero `0.5 × VDDA`), 3 coils + `+5V` bus |
| **Reaction Wheels Port** | `J9` (`2053380006` 6-pin Molex): `I2C1` (`4.7 kΩ` `R103/R104`), `RW_EN` (`10 kΩ` PD `R106`), `RW_FAULT` (`10 kΩ` PU `R105`), `+3V3`, `GND` |
| **Bench Debug Port** | `J10` (`MTLW-104-05-G-S-170-ND` 4-pin Samtec): `NRST`, `USART2_TX` (`PD5`), `USART2_RX` (`PD6`), `GND` |

---

## Pinout & Connector Matrix

| Subsystem | Signal | STM32F411 Pin | Alternate Function / Role |
| --- | --- | --- | --- |
| **CAN (`SPI4`)** | `SCK / MISO / MOSI / CS` | `PE2 / PE5 / PE6 / PE4` | `AF05` (`SPI4`), GPIO CS |
| **CAN Control** | `nINT / nRESET` | `PE3 / PC13` | `EXTI3` falling-edge IRQ, active-low reset |
| **Gyro (`I2C3`)** | `SCL / SDA / CS / SA0` | `PA8 / PC9 / PA10 / PA9` | `AF04` (`I2C3`), `CS=HIGH` (I2C), `SA0=LOW` (`0x68`) |
| **Mag (`SPI5`)** | `SCK / MISO / MOSI / CS / DRDY` | `PE12 / PE13 / PE14 / PE11 / PE9` | `AF06` (`SPI5`), active-low DRDY |
| **Mag Clock & S/R** | `CLKIN (7.68 MHz) / SRI_IN / SRI_IN2` | `PE10 / PD11 / PC6` | `TIM1_CH2N` (`AF01`), Set/Reset X/Y & Z |
| **CSS (`SPI3`)** | `SCK / MISO / MOSI / CS / DRDY` | `PC10 / PC11 / PC12 / PA15 / PD1` | `AF06` (`SPI3`), `SS_INT` DRDY |
| **CSS Clock** | `CLKIN (7.68 MHz)` | `PB8` | `TIM10_CH1` (`AF03`) |
| **MTQ X (`U30`)** | `AIN1 / AIN2 / nSLEEP / nFAULT` | `PA0 / PA1 / PB12 / PD8` | `TIM2_CH1/2` (`AF01`), `R107` 10 kΩ PD, `R101` 10 kΩ PU |
| **MTQ Y (`U31`)** | `AIN1 / AIN2 / nSLEEP / nFAULT` | `PD14 / PD15 / PD10 / PD9` | `TIM4_CH3/4` (`AF02`), `R108` 10 kΩ PD, `R102` 10 kΩ PU |
| **MTQ Z (`U31`)** | `BIN1 / BIN2` | `PD12 / PD13` | `TIM4_CH1/2` (`AF02`, shares `U31` `nSLEEP`/`nFAULT`) |
| **ADC1 Currents** | `COIL_X / COIL_Y / COIL_Z / BUS_5V` | `PC5 / PB0 / PC4 / PB1` | `ADC1_IN15 / IN8 / IN14 / IN9` (`TMCS1101A3B`) |
| **RW Port (`J9`)** | `SCL / SDA / RW_EN / RW_FAULT` | `PB6 / PB7 / PD2 / PD3` | `I2C1` (`AF04`), `4.7 kΩ` PUs, `10 kΩ` PD/PU |
| **EHS (`J6`)** | `enable_ehs / boot_ehs` | `PC7 / PC8` | GPIO outputs (safe LOW at boot) |
| **Debug (`J10`)** | `USART2_TX / USART2_RX / NRST` | `PD5 / PD6 / NRST` | `USART2` (`AF07`, `115200 8N1`) |

---

## Schematic Sheets

View or download the verified 6-page schematic PDF: **[`docs/adcs_board_schematic.pdf`](docs/adcs_board_schematic.pdf)**

| Page | Sheet File | Contents |
| --- | --- | --- |
| **1** | `adcs_board.kicad_sch` | Industry-standard hierarchical top-level block diagram with inter-sheet buses |
| **2** | `mcu.kicad_sch` | `STM32F411VCT6`, `XTAL1` 8 MHz clock, pin allocation, `J8` SWD, `J9` RW, `J10` Debug UART2 |
| **3** | `mcu_circuits.kicad_sch` | Decoupling, `MCP2515` + `SN65HVD230DR` CAN, `A3G4250D` Gyro, `J1` microSD, `J6` EHS, pull-ups/pull-downs |
| **4** | `magnetometer.kicad_sch` | `HMC1002` + `HMC1001`, `LM324` differential amplifiers, `U28 ADS1257`, `U15 REF5025`, `U32` 8 V Set/Reset driver |
| **5** | `corsesunsensor.kicad_sch` | 2-channel Coarse Sun Sensor (`J5`), `U23 ADS1257`, `U24 REF5025` |
| **6** | `hcp_sch.kicad_sch` | `U30` / `U31` `DRV8833RTYR` H-bridges, `U2/U3/U4/U20` `TMCS1101A3B` current monitors, power stage |

---

## Rev. 2 Design Changes

1. **Magnetorquer PWM & Safe-Boot Fixes (`mcu.kicad_sch`, `hcp_sch.kicad_sch`):**
   - Remapped `U30` X-axis (`AIN1u7`/`AIN2u7`) from non-PWM `PB13/PB14` to **`PA0/PA1` (`TIM2_CH1/2`)** (avoiding JTAG `PB4` `NJTRST`).
   - Added **`R107` / `R108` (`10 kΩ`)** pull-downs on `nsleepu7`/`nsleepu8` so H-bridges stay Hi-Z during MCU reset.
2. **Coarse Sun Sensor / ADC1 Conflict Cleanup (`corsesunsensor.kicad_sch`, `adcs_board.kicad_sch`):**
   - Removed unused `U23` `AIN2` RC network (`R35`, `C73`, `C75`) and its dead `AIN2` tie to `currentcoilx`; marked `U23` Pin 4 as `no_connect`.
3. **Magnetometer Set/Reset Allocation (`mcu.kicad_sch`):**
   - Dedicated `PD11` (`SRI_IN` for `HMC1002` X/Y) and `PC6` (`SRI_IN2` for `HMC1001` Z).
4. **Reaction Wheels Expansion (`J9`, `mcu.kicad_sch`, `mcu_circuits.kicad_sch`):**
   - Added 6-pin Molex `J9` (`2053380006`) with `I2C1` (`PB6/PB7`, `R103/R104` `4.7 kΩ`), `PD2` `RW_EN` (`R106` `10 kΩ` PD), `PD3` `RW_FAULT` (`R105` `10 kΩ` PU), `+3V3`, and `GND`.
5. **Bench Debug Header (`J10`, `mcu.kicad_sch`, `mcu_circuits.kicad_sch`):**
   - Added 4-pin Samtec `J10` (`MTLW-104-05-G-S-170-ND`) with `NRST`, `PD5` (`USART2_TX`), `PD6` (`USART2_RX`), and `GND`.
6. **Top-Level Block Diagram & Full 4-Layer Routing (`adcs_board.kicad_pcb`):**
   - Converted Sheet 1 to a connected industry-standard hierarchical block diagram with annotations across all 6 sheets; routed all 15 new/modified nets with 0 ERC/DRC/parity issues.

---

## Manufacturing & Verification

1. Open `adcs_board/adcs_board.kicad_pro` in **KiCad 9.0.9+**.
2. Open `adcs_board/adcs_board.kicad_pcb` and press **`B`** (*Fill All Zones*) to verify all 16 copper zones.
3. Run native **ERC** and **DRC** (or inspect the latest green run of the [`KiCad 9 ERC & DRC`](https://github.com/FelipeJuliano24/aocs/actions/workflows/kicad-erc-drc.yml) GitHub Actions workflow) before exporting Gerbers, Drill, BOM, and Pick-and-Place files.

---

## License

Licensed under the **GNU General Public License v3.0** ([`LICENSE`](LICENSE)).
Copyright (C) 2026 **SpaceLab (UFSC)** & **Felipe Juliano**.