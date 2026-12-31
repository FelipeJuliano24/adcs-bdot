<h1 align="center">AOCS — QEMU 6-DOF SIL Simulation</h1>

<p align="center">
  <strong>Emulação e Simulação Software-in-the-Loop (SIL) do Firmware AOCS (RTEMS 6 / STM32F4) no QEMU</strong>
</p>

<p align="center">
  <a href="../README.md"><img alt="Back to Firmware" src="https://img.shields.io/badge/Branch-dev__firmware-0A66C2?style=for-the-badge"></a>
  <img alt="Machine: netduinoplus2" src="https://img.shields.io/badge/QEMU-netduinoplus2%20(Cortex--M4)-6A1B9A?style=for-the-badge">
  <a href="../LICENSE"><img alt="License: GPL v3" src="https://img.shields.io/badge/License-GPLv3-blue.svg?style=for-the-badge"></a>
</p>

---

## Arquitetura da Simulação

Esta pasta compila e executa o firmware **RTEMS 6 (ARM Cortex-M4)** real do **AOCS** dentro do `qemu-system-arm -M netduinoplus2`, conectando uma planta 6-DOF de CubeSat 3U **apenas pelos hooks `__attribute__((weak))`** já existentes nos drivers de hardware — deixando o build de voo padrão 100% intocado.

```mermaid
flowchart LR
    TERM["Terminal do Usuário\n(Teclado + Telemetria 1 Hz)"]
    subgraph QEMU["QEMU netduinoplus2 (STM32F405 Cortex-M4F)"]
        UART["USART2 (serial1) + USART3 (serial2)\nMultiplexados em stdio"]
        subgraph FW["Firmware AOCS Real (RTEMS 6)"]
            TASKS["6 Tasks RTEMS\nCTRL • ADET • ORBT • HKEP • TMTC • WDOG"]
            DRV["Drivers Reais\nA3G4250D • HMC100x • ADS1257 • CSS\nDRV8833 • ADC1 • RW I2C1 • MCP2515"]
        end
        subgraph SIL["simulations/qemu_sil/qemu_sil_plant.cpp"]
            HOOKS["Overrides dos Hooks Weak\n(I2C, SPI, ADC, PWM, IWDG)"]
            PLANT["Planta Física 6-DOF\nDinâmica de Euler + 3 RWs + SGP4/IGRF-14"]
        end
    end

    TERM <-->|"USART2 TX/RX + Ctrl-A x"| UART
    UART <--> FW
    TASKS <--> DRV
    DRV <--> HOOKS
    HOOKS <--> PLANT
```

### Arquivos

| Arquivo | Função |
| --- | --- |
| [`run_qemu.sh`](run_qemu.sh) | Script único para configurar, compilar e lançar `app.elf` no QEMU (`--sil`, `--bare` ou `--gdb`). |
| [`qemu_sil/qemu_sil_plant.cpp`](qemu_sil/qemu_sil_plant.cpp) | Planta 6-DOF + modelos virtuais de barramento (`A3G4250D`, `ADS1257` Mag/CSS, `HMC100x` S/R, `DRV8833` + `TMCS1101`, `RW` CRC-8 e `MCP2515` CAN) + telemetria 1 Hz (`-DADCS_QEMU_SIM=ON`). |
| [`qemu_sil/qemu_bare_shim.cpp`](qemu_sil/qemu_bare_shim.cpp) | Shim mínimo (`-Wl,--wrap=bsp_start`) para rodar o firmware de voo **sem sensores virtuais** no QEMU `< 9.2` (`-DADCS_QEMU_BARE=ON`). |

> **Nota sobre QEMU `< 9.2`:** versões empacotadas em distros como Ubuntu 22.04/24.04 retornam `0` no registrador `RCC` (`0x40023800`), fazendo o `bsp_start()` do BSP `arm/stm32f4` travar esperando `RCC_CR_HSIRDY`. Nos builds QEMU, `-Wl,--wrap=bsp_start` pula apenas essa espera de oscilador e inicializa o NVIC normalmente.

---

## Pré-requisitos

1. Toolchain **RTEMS 6** (`arm-rtems6-gcc` no `PATH` ou `RTEMS_PREFIX` exportado).
2. **CMake** `>= 3.15` e `pkg-config`.
3. **QEMU ARM**:
   ```bash
   sudo apt-get install qemu-system-arm   # Ubuntu / Debian
   sudo dnf install qemu-system-arm       # Fedora
   sudo pacman -S qemu-system-arm         # Arch Linux
   ```

---

## Como Usar

### 1. Simulação 6-DOF Completa (padrão)

```bash
./simulations/run_qemu.sh
```

Sequência observada ao vivo em ~65 segundos na serial (`1 Hz`):

```mermaid
flowchart LR
    A["T+0s: Boot RTEMS 6\n6 Tasks + SGP4/IGRF-14\nCAN TM + WDOG OK"] --> B["T+2s: TRIAD + MEKF\nLock < 0.2°\nEstima bias gyro"]
    B --> C["T+2..32s: B-dot\nDETUMB/BDOT\n|w| cai < 5.0 dps"]
    C --> D["T+33..37s: Dwell\nDETUMB/DWELL\n5.0 s confirmação"]
    D --> E["T+38..58s: Slew + Desat\nPT_NAD/SLEW -> P_DSAT\n3 RWs + Desat Magnética"]
    E --> F["T+59s+: Nadir Lock\nPT_NAD/LOCK\nErro < 0.05°"]
```

### 2. Cenários Prontos

| Comando | Descrição |
| --- | --- |
| `./simulations/run_qemu.sh` | Cenário `full` (padrão): ciclo completo Detumble → Dwell → Nadir Slew/Desat → Lock (~65 s) |
| `./simulations/run_qemu.sh --scenario pointing` | Taxa inicial baixa → vai direto para apontamento Nadir (~20 s até lock) |
| `./simulations/run_qemu.sh --scenario desat` | Rodas iniciam em `4600 / -4300 / 4100 RPM` → demonstra dessaturação magnética imediata |
| `./simulations/run_qemu.sh --scenario high-tumble` | Tumble elevado (`18, -14, 12 dps`) para teste estendido de B-dot |
| `./simulations/run_qemu.sh --bare` | Firmware de voo puro sem sensores virtuais (FDIR degradado) |

### 3. Comandos Interativos no Terminal (Modo SIL)

| Tecla | Ação |
| --- | --- |
| `0` / `1` / `2` | Seleciona `SAFE` / `DETUMBLING` / `RW_CONTROL` |
| `4` / `5` / `6` | Seleciona `POINTING_INERTIAL` / `POINTING_NADIR` / `POINTING_SUN` |
| `t` | Injeta kick de `+32 dps` (aciona FDIR de recuperação de tumble após 2 s) |
| `d` | Acelera rodas virtuais para `[4800, -4500, 4200] RPM` (aciona `P_DSAT`) |
| `h` | Reimprime o banner de ajuda |
| `Ctrl-A` depois `x` | Encerra o QEMU |
| `Ctrl-A` depois `c` | Alterna para o monitor do QEMU |

### 4. Debug com GDB

```bash
# Terminal 1: inicia QEMU pausado no reset (porta 1234, símbolos -g preservados)
./simulations/run_qemu.sh --gdb

# Terminal 2: conecta arm-rtems6-gdb
arm-rtems6-gdb out/qemu-sil-full/app.elf
(gdb) target remote localhost:1234
(gdb) break control_task
(gdb) break attitude_determination_task
(gdb) continue
```

### 5. Opções Avançadas

```bash
./simulations/run_qemu.sh --timeout 90 --log out/sim_run.log       # Salva log e para em 90 s
./simulations/run_qemu.sh --rtems-prefix /opt/rtems/6 --build-only # Apenas compila
./simulations/run_qemu.sh --elf out/qemu-sil-full/app.elf          # Roda ELF existente
```
