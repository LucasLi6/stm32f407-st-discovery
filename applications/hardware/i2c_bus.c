/*
 * Shared software-I2C bus mutex for PB6/PB7 — see i2c_bus.h.
 */

#include "i2c_bus.h"

static struct rt_mutex _bus_mtx;
static int            _inited = 0;

void i2c_bus_init(void)
{
    if (_inited) return;
    rt_mutex_init(&_bus_mtx, "i2cbus", RT_IPC_FLAG_FIFO);
    _inited = 1;
}

void i2c_bus_lock(void)
{
    i2c_bus_init();   /* safe: first lock always happens in main thread at boot */
    rt_mutex_take(&_bus_mtx, RT_WAITING_FOREVER);
}

void i2c_bus_unlock(void)
{
    rt_mutex_release(&_bus_mtx);
}
