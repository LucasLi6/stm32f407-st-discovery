/*
 * PCF8574 8-bit I2C I/O expander — 8-channel relay module (RL9-16).
 * Software I2C on PB12 (SCL) / PB13 (SDA) — its own bus, separate from the
 * PCA9685 (PB6/PB7), so the 5V relay board can't pull the 3.3V servo bus high.
 * Address 0x20 (A0 = A1 = A2 = GND).
 *
 * PCF8574 is quasi-bidirectional and has no registers: a relay byte is
 * written straight after the address. Outputs are active-low in this design
 * (bit 0 -> relay energized), matching the relay module's optocoupler inputs.
 */

#include "pcf8574.h"
#include "i2c_bus.h"
#include <rtdevice.h>
#include <board.h>

#define PCF_SCL_PIN   GET_PIN(B, 12)
#define PCF_SDA_PIN   GET_PIN(B, 13)

#define PCF_SCL(x)    rt_pin_write(PCF_SCL_PIN, (x))
#define PCF_SDA(x)    rt_pin_write(PCF_SDA_PIN, (x))

/* PCF8574 is specified up to 100 kHz; keep transitions comfortably slow. */
static void i2c_delay(void)
{
    for (volatile uint32_t i = 0; i < 200; i++);
}

/* ---- software I2C primitives (mirrors pca9685.c bit-bang style) ---- */
static void i2c_start(void)
{
    PCF_SDA(1);
    i2c_delay();
    PCF_SCL(1);
    i2c_delay();
    PCF_SDA(0);      /* SDA falls while SCL high -> START */
    i2c_delay();
    PCF_SCL(0);
    i2c_delay();
}

static void i2c_stop(void)
{
    PCF_SDA(0);
    i2c_delay();
    PCF_SCL(1);
    i2c_delay();
    PCF_SDA(1);      /* SDA rises while SCL high -> STOP */
    i2c_delay();
}

/* Shift out one byte, then clock the 9th bit to read ACK.
 * Returns 0 on ACK (SDA pulled low), -1 on NACK. */
static int i2c_write_byte(uint8_t byte)
{
    for (int i = 7; i >= 0; i--)
    {
        PCF_SDA((byte >> i) & 1);
        i2c_delay();
        PCF_SCL(1);
        i2c_delay();
        PCF_SCL(0);
        i2c_delay();
    }
    PCF_SDA(1);
    i2c_delay();
    PCF_SCL(1);
    i2c_delay();
    int ack = (rt_pin_read(PCF_SDA_PIN) == 0) ? 0 : -1;
    PCF_SCL(0);
    i2c_delay();
    return ack;
}

/* ---- public API ---- */
int pcf8574_write(uint8_t data)
{
    i2c_bus_lock();
    i2c_start();
    if (i2c_write_byte((uint8_t)(PCF8574_ADDR << 1)) != 0) { i2c_stop(); i2c_bus_unlock(); return -1; }
    if (i2c_write_byte(data)                          != 0) { i2c_stop(); i2c_bus_unlock(); return -1; }
    i2c_stop();
    i2c_bus_unlock();
    return 0;
}

int pcf8574_init(void)
{
    rt_pin_mode(PCF_SCL_PIN, PIN_MODE_OUTPUT_OD);
    rt_pin_mode(PCF_SDA_PIN, PIN_MODE_OUTPUT_OD);
    PCF_SCL(1);
    PCF_SDA(1);
    rt_thread_mdelay(10);

    /* write all-off (0xFF); a NACK here means the device isn't on the bus */
    return pcf8574_write(0xFF);
}
