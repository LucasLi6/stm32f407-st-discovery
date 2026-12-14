/*
 * PCF8574 8-bit I2C I/O expander — 8-channel relay module (RL9-16).
 */

#ifndef __PCF8574_H__
#define __PCF8574_H__

#include <rtthread.h>

#define PCF8574_ADDR   0x20    /* 7-bit, A0 = A1 = A2 = GND */

int  pcf8574_init(void);           /* init pins, write all-off; 0 = device ACKed */
int  pcf8574_write(uint8_t data);  /* write one relay byte; 0 = ACK, -1 = NACK */

#endif
