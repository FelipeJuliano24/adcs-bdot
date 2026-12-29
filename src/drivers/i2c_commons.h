/*
 * i2c_commons.h
 *
 * Copyright (C) 2026, SpaceLab.
 *
 * This file is part of ACS B-DOT.
 *
 * ACS B-DOT is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * ACS B-DOT is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with ACS B-DOT. If not, see <http://www.gnu.org/licenses/>.
 *
 */

/**
 * \brief Thread-safe STM32F4 I2C master driver with deterministic timeouts
 *        and 9-clock bus-hang recovery (RM0090 Section 27).
 *
 * Default pinout (override via -D build flags to match the final STM32F4 PCB):
 *   I2C1: PB6 (SCL, AF4) / PB7 (SDA, AF4), 100 kHz Standard Mode.
 */

#ifndef I2C_COMMONS_H
#define I2C_COMMONS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Default STM32F4 I2C instance: 1 = I2C1, 2 = I2C2, 3 = I2C3. */
#ifndef SENSOR_I2C_INSTANCE
#define SENSOR_I2C_INSTANCE 1U
#endif

/* Default I2C clock frequency (BM1422AGMV supports up to 400 kHz). */
#ifndef SENSOR_I2C_SPEED_HZ
#define SENSOR_I2C_SPEED_HZ 100000U
#endif

/* Default GPIO port indices: 0=A, 1=B, 2=C, 3=D, ... */
#ifndef SENSOR_I2C_SCL_GPIO_PORT
#define SENSOR_I2C_SCL_GPIO_PORT 1U /* GPIOB */
#endif

#ifndef SENSOR_I2C_SCL_GPIO_PIN
#define SENSOR_I2C_SCL_GPIO_PIN 6U /* PB6 */
#endif

#ifndef SENSOR_I2C_SDA_GPIO_PORT
#define SENSOR_I2C_SDA_GPIO_PORT 1U /* GPIOB */
#endif

#ifndef SENSOR_I2C_SDA_GPIO_PIN
#define SENSOR_I2C_SDA_GPIO_PIN 7U /* PB7 */
#endif

#ifndef SENSOR_I2C_GPIO_AF
#define SENSOR_I2C_GPIO_AF 4U /* AF4 = I2C1/2/3 on STM32F4 */
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Initialises the STM32F4 I2C peripheral, GPIO pins and mutex. */
bool init_sensor_i2c(void);

/* Returns true if the I2C bus was successfully initialised. */
bool sensor_i2c_is_ready(void);

/* Writes one byte to a slave register (7-bit slave address). */
bool i2c_write_register(uint8_t slave_addr_7bit, uint8_t reg_addr, uint8_t value);

/* Writes multiple consecutive bytes starting at reg_addr. */
bool i2c_write_registers(
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    const uint8_t *data,
    size_t length);

/* Reads one byte from a slave register using Repeated START. */
bool i2c_read_register(uint8_t slave_addr_7bit, uint8_t reg_addr, uint8_t *value);

/* Reads multiple consecutive bytes starting at reg_addr using Repeated START. */
bool i2c_read_registers(
    uint8_t slave_addr_7bit,
    uint8_t reg_addr,
    uint8_t *buffer,
    size_t length);

#ifdef __cplusplus
}
#endif

#endif /* I2C_COMMONS_H */
