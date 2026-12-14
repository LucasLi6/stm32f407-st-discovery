/*
 * Software-I2C transaction lock.
 * Originally the PCA9685 (servo) and PCF8574 (RL9-16) shared PB6/PB7, so every
 * bit-bang I2C transaction had to hold this mutex to avoid interleaving. The
 * PCF8574 is now on its own bus (PB12/PB13); the lock is kept as a cheap guard
 * in case the buses are ever shared again.
 */

#ifndef __I2C_BUS_H__
#define __I2C_BUS_H__

#include <rtthread.h>

void i2c_bus_init(void);    /* idempotent; auto-called on first lock */
void i2c_bus_lock(void);
void i2c_bus_unlock(void);

#endif
