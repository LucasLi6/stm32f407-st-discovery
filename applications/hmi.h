/*
 * TJC (淘晶驰) USART HMI serial screen link on UART3 + RFID auto-run config.
 *
 * Protocol (screen recmod=0, 115200 8N1):
 *   screen -> MCU: AA 55 10 FF FF FF  (HELLO / init handshake)
 *                  AA 55 11 FF FF FF  (RFID_START / start one card scan)
 *   MCU -> screen: ASCII command followed by FF FF FF, no CR/LF
 *                  sys0=1  init ACK
 *                  sys1=1  RFID valid
 *                  sys1=2  RFID invalid / read error
 *                  sys1=3  RFID timeout
 *                  sys2=4  main script starts running
 *                  sys2=5  main script finished normally
 *                  sys2=0  main script stopped / abnormal
 */

#ifndef __HMI_H__
#define __HMI_H__

#include <rtthread.h>

/* RFID auto-run persisted config: load RAM copy + register flash region.
 * Call at boot before the first flash_config_commit(). Returns 0. */
int  rfid_auto_config_init(void);

/* 0 = off, 1 = on (default off on first boot / invalid flash config) */
int  rfid_auto_get(void);

/* Change persisted auto-run flag. Only writes flash when value changes.
 * Returns 0 on success, -1 on invalid argument. */
int  rfid_auto_set(int on);

/* Start HMI UART3 driver open + lightweight receive thread. Returns 0 on ok. */
int  hmi_init(void);

/* Main-script status notifications (called from thread_store top-level runner).
 * hmi_notify_main_start() sends sys2=4.
 * hmi_notify_main_done(ok): ok!=0 sends sys2=5, ok==0 sends sys2=0. */
void hmi_notify_main_start(void);
void hmi_notify_main_done(int ok);

/* Send one native TJC command (string without FF terminator) atomically. */
void hmi_send_command(const char *cmd);

#endif /* __HMI_H__ */
