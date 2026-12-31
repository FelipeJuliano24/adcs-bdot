/*
 * i2c_commons.h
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
 * \brief Multi-bus thread-safe STM32F411 I2C master driver with deterministic
 *        timeouts and 9-clock bus-hang recovery (RM0383 Section 18).
 *
 * ADCS Rev. 2 I2C buses:
 *   - I2C_BUS_RW   (I2C1: PB6 SCL / PB7 SDA, AF04, 400 kHz): Reaction Wheels
 *   - I2C_BUS_GYRO (I2C3: PA8 SCL / PC9 SDA, AF04, 400 kHz): A3G4250D Gyroscope
 */

#ifndef I2C_COMMONS_H
#define I2C_COMMONS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    I2C_BUS_RW   = 0, /* I2C1: PB6/PB7 (Reaction Wheels slave board) */
    I2C_BUS_GYRO = 1, /* I2C3: PA8/PC9 (A3G4250D gyroscope) */
    I2C_BUS_COUNT = 2
} i2c_bus_id_t;

/* Initialises one STM32F411 I2C peripheral, GPIO pins, recovery and mutex. */
bool i2c_bus_init(i2c_bus_id_t bus);

/* Returns true if the specified I2C bus was successfully initialised. */
bool i2c_bus_is_ready(i2c_bus_id_t bus);

/* Writes one byte to a slave register on the given I2C bus. */
bool i2c_bus_write_register(
    i2c_bus_id_t bus,
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    uint8_t value);

/* Writes multiple consecutive bytes starting at reg_addr on the given I2C bus. */
bool i2c_bus_write_registers(
    i2c_bus_id_t bus,
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    const uint8_t *data,
    size_t length);

/* Reads one byte from a slave register using Repeated START. */
bool i2c_bus_read_register(
    i2c_bus_id_t bus,
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    uint8_t *value);

/* Reads multiple consecutive bytes starting at reg_addr using Repeated START. */
bool i2c_bus_read_registers(
    i2c_bus_id_t bus,
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    uint8_t *buffer,
    size_t length);

/* Weak hardware hooks (overridable in host unit tests). */
bool i2c_hw_init_bus(i2c_bus_id_t bus);
bool i2c_hw_write_registers(
    i2c_bus_id_t bus,
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    const uint8_t *data,
    size_t length);
bool i2c_hw_read_registers(
    i2c_bus_id_t bus,
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    uint8_t *buffer,
    size_t length);

#ifdef __cplusplus
}
#endif

#endif /* I2C_COMMONS_H */
