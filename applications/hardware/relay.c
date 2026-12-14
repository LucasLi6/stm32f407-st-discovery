/*
 * 16-channel relay driver.
 *   RL1-8  : GPIO PE0..PE7            (active-low)
 *   RL9-16 : PCF8574 P0..P7 over I2C   (active-low)
 */

#include "relay.h"
#include "pcf8574.h"
#include <rtdevice.h>
#include <board.h>

#define RELAY_PIN(i)  GET_PIN(E, (i))   /* i = 0..7 -> PE0..PE7 */

/* PCF8574 output latch (active-low: 0 = energized, 1 = off). */
static uint8_t pcf8574_state = 0xFF;

void relay_init(void)
{
    for (int i = 0; i < 8; i++)
    {
        rt_pin_mode(RELAY_PIN(i), PIN_MODE_OUTPUT);
        rt_pin_write(RELAY_PIN(i), RELAY_OFF);
    }

    /* PCF8574 expander (RL9-16), all off */
    pcf8574_state = 0xFF;
    if (pcf8574_init() != 0)
        rt_kprintf("[HW] PCF8574 not detected (check PB6/PB7 wiring, addr 0x20)\r\n");

    /* CP 推杆 OFF 态 = RL4 开、RL5 关：上电即让 RL4 开启，CP 处于 OFF（安全）态 */
    relay_set(4, 1);
}

void relay_set(int num, int on)
{
    if (num >= 1 && num <= 8)
    {
        rt_pin_write(RELAY_PIN(num - 1), on ? RELAY_ON : RELAY_OFF);
    }
    else if (num >= 9 && num <= 16)
    {
        uint8_t bit = (uint8_t)(1u << (num - 9));
        if (on)
            pcf8574_state &= (uint8_t)~bit;   /* clear bit -> relay energized */
        else
            pcf8574_state |= bit;             /* set bit   -> relay off */
        pcf8574_write(pcf8574_state);
    }
}
