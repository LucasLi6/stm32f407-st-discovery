/*
 * 16-channel relay driver.
 *   RL1-8  : GPIO PE0..PE7            (active-low: pin LOW -> relay energized)
 *   RL9-16 : PCF8574 P0..P7 over I2C   (active-low: bit 0    -> relay energized)
 */

#ifndef __RELAY_H__
#define __RELAY_H__

#include <rtthread.h>

#define RELAY_ON    PIN_LOW    /* active-low: pin LOW -> relay energized */
#define RELAY_OFF   PIN_HIGH

void relay_init(void);
void relay_set(int num, int on);    /* num 1-16, on 1/0 */

#endif
