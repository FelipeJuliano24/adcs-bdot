# ADCS Rev. 2 — Simulação e Emulação no QEMU (STM32F4 / RTEMS 6)

Esta pasta permite compilar e rodar o firmware real **RTEMS 6 (ARM Cortex-M4)** do ADCS diretamente no **QEMU** (`qemu-system-arm -M netduinoplus2`), mantendo o build de voo padrão 100% intocado.

## Arquitetura

| Arquivo | Função |
| --- | --- |
| [`run_qemu.sh`](run_qemu.sh) | Script único para configurar, compilar e executar o `app.elf` no QEMU (SIL, Bare ou GDB). |
| [`qemu_sil/qemu_sil_plant.cpp`](qemu_sil/qemu_sil_plant.cpp) | Planta física 6-DOF + periféricos virtuais conectados apenas pelos hooks `__attribute__((weak))` dos drivers reais (`-DADCS_QEMU_SIM=ON`). |
| [`qemu_sil/qemu_bare_shim.cpp`](qemu_sil/qemu_bare_shim.cpp) | Shim mínimo de 20 linhas (`-Wl,--wrap=bsp_start`) para rodar o firmware de voo **sem sensores virtuais** no QEMU `< 9.2` (`-DADCS_QEMU_BARE=ON`). |

### Por que o shim de `bsp_start` existe?

No QEMU anterior à versão 9.2 (como o pacote padrão do Ubuntu 22.04/24.04), o registrador `RCC` (`0x40023800`) não é emulado e retorna `0`, fazendo o `bsp_start()` do BSP `arm/stm32f4` do RTEMS travar em `while (!(rcc->cr & RCC_CR_HSIRDY))` antes mesmo de chegar na task `Init`. Nos builds de QEMU (`ADCS_QEMU_SIM=ON` ou `ADCS_QEMU_BARE=ON`), o linker aplica `-Wl,--wrap=bsp_start` para pular apenas essa espera de oscilador e inicializar o NVIC normalmente. O build de voo padrão (`cmake -S . -B out`) **não** inclui nenhum arquivo desta pasta.

## Pré-requisitos

1. Toolchain **RTEMS 6** para `arm-rtems6` (`RTEMS_PREFIX` exportado ou `arm-rtems6-gcc` no `PATH`).
2. **CMake** >= 3.15 e `pkg-config`.
3. **QEMU ARM**:
   ```bash
   # Ubuntu / Debian
   sudo apt-get install qemu-system-arm

   # Fedora
   sudo dnf install qemu-system-arm

   # Arch Linux
   sudo pacman -S qemu-system-arm
   ```

## Como Usar

### 1. Simulação 6-DOF completa no RTEMS + QEMU (padrão)

Executa todas as 6 tasks reais do RTEMS (`CTRL`, `ADET`, `ORBT`, `HKEP`, `TMTC`, `WDOG`) com todos os drivers reais (`A3G4250D`, `HMC100x` Set/Reset + `ADS1257`, `CSS` `ADS1257`, `DRV8833` + `ADC1 TMCS1101`, `RW I2C1` com CRC-8 e `MCP2515` CAN/CFP) fechados em malha com uma dinâmica 6-DOF de CubeSat 3U em LEO (SGP4 + IGRF-14 + Sol):

```bash
./simulations/run_qemu.sh
```

Em ~60 segundos você verá na serial (1 Hz):
1. Boot do RTEMS 6 e inicialização das 6 tasks + CAN/CSP (`CAN_TM` subindo continuamente via `HKEP -> TMTC -> MCP2515`) + Watchdog (`WDOG=OK`).
2. Cold-start TRIAD + convergência do MEKF 6-estados (`MEKF=OK(...)`), estimando e cancelando o bias do giroscópio (`[+0.45, -0.35, +0.25] dps`).
3. Detumbling magnético B-dot (`DETUMB/BDOT`), reduzindo `|w|` abaixo de `5.0 dps`, seguido de 5 s de confirmação (`DETUMB/DWELL`).
4. Transição autônoma para apontamento Nadir (`PT_NAD/SLEW -> PT_NAD/LOCK`), acionando as 3 rodas de reação até travar erro `< 1°`.

#### Atalhos interativos no terminal (modo SIL)

| Tecla | Ação |
| --- | --- |
| `0` | Modo `SAFE` (bobinas e rodas em Coast) |
| `1` | Modo `DETUMBLING` (B-dot) |
| `2` | Modo `RW_CONTROL` (rate damping) |
| `4` | Modo `POINTING_INERTIAL` |
| `5` | Modo `POINTING_NADIR` (LVLH) |
| `6` | Modo `POINTING_SUN` |
| `t` | Injeta perturbação de `+32 dps` (testa FDIR de recuperação de tumble) |
| `d` | Acelera rodas para `[4800, -4500, 4200] RPM` (testa dessaturação magnética `P_DSAT`) |
| `h` | Reimprime ajuda |
| `Ctrl-A` depois `x` | Encerra o QEMU |
| `Ctrl-A` depois `c` | Alterna para o monitor do QEMU |

### 2. Cenários prontos

```bash
# Apontamento Nadir imediato (~20 s até lock)
./simulations/run_qemu.sh --scenario pointing

# Apontamento Nadir + dessaturação magnética das rodas já no início
./simulations/run_qemu.sh --scenario desat

# Detumbling com taxa inicial alta (18, -14, 12 dps)
./simulations/run_qemu.sh --scenario high-tumble
```

### 3. Modo Bare (firmware de voo sem sensores virtuais)

Para ver apenas a CPU Cortex-M4 + escalonador RTEMS + comportamento FDIR degradado quando nenhum chip externo responde nos barramentos:

```bash
./simulations/run_qemu.sh --bare
```

### 4. Debug passo a passo com GDB

```bash
# Terminal 1: inicia QEMU pausado no reset na porta 1234
./simulations/run_qemu.sh --gdb

# Terminal 2: conecta o GDB (símbolos completos preservados com -g)
arm-rtems6-gdb out/qemu-sil-full/app.elf
(gdb) target remote localhost:1234
(gdb) break control_task
(gdb) break attitude_determination_task
(gdb) continue
```

### 5. Outras opções úteis

```bash
# Salvar log completo da serial e encerrar após 90 s
./simulations/run_qemu.sh --timeout 90 --log out/sim_run.log

# Especificar prefixo do RTEMS explicitamente e compilar sem abrir o QEMU
./simulations/run_qemu.sh --rtems-prefix /opt/rtems/6 --build-only

# Rodar um .elf já compilado
./simulations/run_qemu.sh --elf out/qemu-sil-full/app.elf
```

## Mapeamento Serial no QEMU (`netduinoplus2`)

O `run_qemu.sh` multiplexa `USART2`, `USART3` e o monitor do QEMU em um único `stdio`:
- `serial0` (`USART1`, `0x40011000`): `null`
- `serial1` (`USART2`, `0x40004400`): `debug_uart2` da placa ADCS Rev. 2 (telemetria 1 Hz + entrada de teclado no modo SIL)
- `serial2` (`USART3`, `0x40004800`): console padrão `printk` (`ADCS_LOG`) do BSP `arm/stm32f4` do RTEMS 6
