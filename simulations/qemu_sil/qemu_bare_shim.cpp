/*
 * qemu_bare_shim.cpp
 *
 * Copyright (C) 2026, SpaceLab.
 * Copyright (C) 2026, Felipe Juliano.
 *
 * This file is part of AOCS.
 *
 * AOCS is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * AOCS is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with AOCS. If not, see <http://www.gnu.org/licenses/>.
 *
 */

/**
 * \brief Minimal QEMU STM32F4 BSP startup shim for bare-metal emulation
 *        (-DADCS_QEMU_BARE=ON).
 *
 * On QEMU < 9.2 (including Ubuntu 22.04/24.04 packaged qemu-system-arm 6.2/8.2),
 * the STM32F405 RCC peripheral at 0x40023800 is unimplemented and reads as 0.
 * RTEMS 6's arm/stm32f4 bsp_start() spins forever in init_main_osc() waiting
 * for RCC_CR_HSIRDY before Init() is ever reached.
 *
 * Linking with -Wl,--wrap=bsp_start skips only the RCC oscillator spin-wait
 * while leaving every flight driver, peripheral register access, and FDIR path
 * completely untouched.
 */

#if defined(__arm__) || defined(__thumb__)

#include <bsp/irq-generic.h>

extern "C" void __wrap_bsp_start(void)
{
    bsp_interrupt_initialize();
}

#endif /* __arm__ || __thumb__ */
