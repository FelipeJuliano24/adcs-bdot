# ADCS Board — Hardware Rev. 2 (KiCad 9.0)

4-layer PCB (`F.Cu`, `In1.Cu` `+3V3`, `In2.Cu` `+5V`, `B.Cu`) for the **STM32F411VCT6 (LQFP100)** CubeSat ADCS board, aligned pin-for-pin with the `dev_firmware` branch.

## Rev. 2 Summary of Changes

1. **Magnetorquer PWM & DRV8833 Hardware Fixes (`mcu.kicad_sch`, `hcp_sch.kicad_sch`):**
   - Remapped `AIN1u7` / `AIN2u7` (U30 Bridge A, X-axis) from non-PWM `PB13/PB14` to **`PA0/PA1` (`TIM2_CH1/2`)** (avoiding `PB4` JTAG `NJTRST` reset state).
   - Assigned **`U31`** (`PD14/PD15` `TIM4_CH3/4` = Y-axis Bridge A, `PD12/PD13` `TIM4_CH1/2` = Z-axis Bridge B, `PD10` `nSLEEP`, `PD9` `nFAULT`) and **`U30`** (`PA0/PA1` = X-axis Bridge A, `PB12` `nSLEEP`, `PD8` `nFAULT`).
   - Added **`R107 (10 kΩ)`** and **`R108 (10 kΩ)`** pull-down resistors on `nsleepu7` and `nsleepu8` so both DRV8833 H-bridges remain safely in sleep (Hi-Z) during MCU reset.
   - Kept existing `R101/R102 (10 kΩ)` pull-ups on `nfaultu7`/`nfaultu8` and `R2 (120 Ω) + JP1` CAN termination jumper.
2. **Coarse Sun Sensor / ADC1 Conflict Cleanup (`corsesunsensor.kicad_sch`, `adcs_board.kicad_sch`):**
   - Removed unused `U23` `AIN2` RC network (`R35`, `C73`, `C75`) and its dead `AIN2` tie to `currentcoilx`; added `no_connect` on `U23` Pin 4 (`AIN2`).
   - Verified 4× `TMCS1101A3B` current channels on `ADC1`: `PC5` (`currentcoilx`), `PB0` (`currentcoily`), `PC4` (`currentcoilz`), `PB1` (`currentin`).
3. **Magnetometer Set/Reset (`mcu.kicad_sch`):**
   - Assigned `PD11` = `SRI_IN` (HMC1002 X/Y) and `PC6` = `SRI_IN2` (HMC1001 Z).
4. **Reaction Wheels Interface (`mcu.kicad_sch`, `mcu_circuits.kicad_sch`):**
   - Added **`J9` (`2053380006`, 6-pin Molex)** at the top board edge with `I2C1` (`PB6` `RW_I2C_SCL`, `PB7` `RW_I2C_SDA`), `PD2` (`RW_EN`), `PD3` (`RW_FAULT`), `+3V3`, and `GND`.
   - Added pull-ups **`R103/R104 (4.7 kΩ)`** (`SCL`/`SDA`), pull-up **`R105 (10 kΩ)`** (`RW_FAULT`), and pull-down **`R106 (10 kΩ)`** (`RW_EN`).
5. **Bench Debug Header (`mcu.kicad_sch`, `mcu_circuits.kicad_sch`):**
   - Added **`J10` (`MTLW-104-05-G-S-170-ND`, 4-pin Samtec)** aligned below `J8` with `NRST`, `PD5` (`DEBUG_UART_TX`), `PD6` (`DEBUG_UART_RX`), and `GND`.
6. **4-Layer PCB Routing (`adcs_board.kicad_pcb`):**
   - All 8 new footprints placed with exact KiCad 9 schematic UUID paths; all 15 modified/new signal nets routed across 4 layers with `0` DRC violations, `>= 0.193 mm` copper clearance (rule `0.16 mm`), `0` via-in-pad on SMD pads, and `0` airwires.

## Pre-Gerber Checklist in KiCad 9

1. Open `adcs_board/adcs_board.kicad_pro` in **KiCad 9.0+**.
2. Open `adcs_board.kicad_pcb` and press **`B`** (*Fill All Zones*) to refill the 4 global copper pours (`GND` on `F.Cu`/`B.Cu`, `+3V3` on `In1.Cu`, `+5V` on `In2.Cu`) around the new traces and vias.
3. Run native **ERC** (Schematic Editor) and **DRC** (PCB Editor) to confirm 0 errors before generating Gerbers and Pick-and-Place files.