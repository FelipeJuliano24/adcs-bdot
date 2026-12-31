/*
 * stm32f411_spi.h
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
 * \brief Multi-bus bare-metal STM32F411 SPI master driver (RM0383 Section 20).
 *
 * Manages the active SPI buses on the ADCS Rev. 2 board:
 *   - SPI_BUS_SUN (SPI3, APB1 @ 38.4 MHz): Coarse Sun Sensor ADS1257 (Mode 1, 1.2 MHz)
 *   - SPI_BUS_CAN (SPI4, APB2 @ 76.8 MHz): OBDH CAN MCP2515          (Mode 0, 4.8 MHz)
 *   - SPI_BUS_MAG (SPI5, APB2 @ 76.8 MHz): Magnetometer ADS1257      (Mode 1, 1.2 MHz)
 */

#ifndef STM32F411_SPI_H
#define STM32F411_SPI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SPI_BUS_SUN = 0, /* SPI3: PC10/11/12 (AF06), CS PA15 */
    SPI_BUS_CAN = 1, /* SPI4: PE2/5/6   (AF05), CS PE4  */
    SPI_BUS_MAG = 2, /* SPI5: PE12/13/14(AF06), CS PE11 */
    SPI_BUS_COUNT = 3
} stm32f411_spi_bus_t;

typedef enum {
    SPI_MODE_0 = 0, /* CPOL=0, CPHA=0 (MCP2515) */
    SPI_MODE_1 = 1, /* CPOL=0, CPHA=1 (ADS1257) */
    SPI_MODE_2 = 2, /* CPOL=1, CPHA=0 */
    SPI_MODE_3 = 3  /* CPOL=1, CPHA=1 */
} stm32f411_spi_mode_t;

/* RM0383 Section 20.5.1 SPI_CR1 BR[2:0] baud-rate prescaler codes. */
typedef enum {
    SPI_BR_DIV2   = 0U,
    SPI_BR_DIV4   = 1U,
    SPI_BR_DIV8   = 2U,
    SPI_BR_DIV16  = 3U,
    SPI_BR_DIV32  = 4U,
    SPI_BR_DIV64  = 5U,
    SPI_BR_DIV128 = 6U,
    SPI_BR_DIV256 = 7U
} stm32f411_spi_br_t;

/* Initialises the specified SPI peripheral, GPIO pins, CS line (HIGH) and mutex. */
bool stm32f411_spi_init(
    stm32f411_spi_bus_t bus,
    stm32f411_spi_mode_t mode,
    stm32f411_spi_br_t prescaler);

bool stm32f411_spi_is_ready(stm32f411_spi_bus_t bus);

/*
 * Atomic full-duplex transfer: acquires bus mutex, asserts CS LOW, transfers
 * length bytes (tx may be NULL to clock 0x00, rx may be NULL to discard),
 * deasserts CS HIGH, and releases mutex.
 */
bool stm32f411_spi_transfer(
    stm32f411_spi_bus_t bus,
    const uint8_t *tx,
    uint8_t *rx,
    size_t length);

/*
 * Fine-grained bus lock / CS control for devices like ADS1257 that require
 * inter-byte timing delays (t6 >= 6.5 us) while keeping CS asserted.
 */
bool stm32f411_spi_lock(stm32f411_spi_bus_t bus);
void stm32f411_spi_unlock(stm32f411_spi_bus_t bus);
void stm32f411_spi_cs_assert(stm32f411_spi_bus_t bus, bool active_low);
bool stm32f411_spi_transfer_unlocked(
    stm32f411_spi_bus_t bus,
    const uint8_t *tx,
    uint8_t *rx,
    size_t length);

/* Weak hardware hooks (overridable in host unit tests). */
bool stm32f411_spi_hw_init(
    stm32f411_spi_bus_t bus,
    stm32f411_spi_mode_t mode,
    stm32f411_spi_br_t prescaler);
void stm32f411_spi_hw_cs_set(stm32f411_spi_bus_t bus, bool active_low);
bool stm32f411_spi_hw_transfer_raw(
    stm32f411_spi_bus_t bus,
    const uint8_t *tx,
    uint8_t *rx,
    size_t length);

#ifdef __cplusplus
}
#endif

#endif /* STM32F411_SPI_H */
