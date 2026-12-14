/*
 * MFRC522 (RC522) 13.56 MHz RFID reader — ISO14443A / Mifare.
 * Bit-bang SPI (mode 0, MSB first) on PA5 (SCK) / PA6 (MISO) / PA7 (MOSI),
 * with CS = PA4 and RST = PA8. IRQ (PA0) is not used; the driver polls the
 * CommIrqReg register instead.
 */

#ifndef __RC522_H__
#define __RC522_H__

#include <rtthread.h>

int  rc522_init(void);                     /* 0 = ok, -1 = module not detected */
int  rc522_request(uint8_t atqa[2]);       /* REQA; 0 = a card answered */
int  rc522_anticoll(uint8_t uid[4]);       /* read 4-byte UID, verify BCC */
int  rc522_select(const uint8_t uid[4]);   /* select card (it then stops answering REQA) */

/* Session lock: serialize whole scan sessions between shell `rfid` and HMI.
 * timeout_ms < 0 waits forever, 0 = try once. 0 = acquired, -1 = busy. */
int  rc522_lock(int timeout_ms);
void rc522_unlock(void);

#endif
