/*
 * MFRC522 (RC522) RFID reader — bit-bang SPI driver.
 *
 * Wires (3.3 V logic, matching the RC522 module):
 *   PA5 = SCK, PA6 = MISO, PA7 = MOSI   (SPI mode 0, MSB first)
 *   PA4 = NSS/CS, PA8 = RST, PA0 = IRQ  (IRQ unused, the driver polls)
 *
 * SPI address byte: bit7 = 1 read / 0 write, bit6 = 0,
 *                   bits5..1 = register address, bit0 = 0.
 *   -> read  addr = 0x80 | (reg << 1), write addr = reg << 1.
 *
 * Card UID (ISO14443A / Mifare): REQA (0x26) -> anticollision
 * (SEL=0x93, NVB=0x20) -> 4-byte UID + BCC -> select (SEL=0x93, NVB=0x70).
 */

#include "rc522.h"
#include <rtdevice.h>
#include <board.h>

#define RC522_SCK_PIN   GET_PIN(A, 5)
#define RC522_MISO_PIN  GET_PIN(A, 6)
#define RC522_MOSI_PIN  GET_PIN(A, 7)
#define RC522_CS_PIN    GET_PIN(A, 4)
#define RC522_RST_PIN   GET_PIN(A, 8)
#define RC522_IRQ_PIN   GET_PIN(A, 0)

#define RC522_SCK(x)   rt_pin_write(RC522_SCK_PIN, (x))
#define RC522_MOSI(x)  rt_pin_write(RC522_MOSI_PIN, (x))
#define RC522_CS(x)    rt_pin_write(RC522_CS_PIN, (x))
#define RC522_RST(x)   rt_pin_write(RC522_RST_PIN, (x))
#define RC522_MISO()   rt_pin_read(RC522_MISO_PIN)

/* ---- registers ---- */
#define REG_COMMAND      0x01
#define REG_COMIRQ       0x04
#define REG_FIFODATA     0x09
#define REG_FIFOLEVEL    0x0A
#define REG_BITFRAMING   0x0D
#define REG_COLL         0x0E
#define REG_MODE         0x11
#define REG_TXCONTROL    0x14
#define REG_TXASK        0x15
#define REG_TMODE        0x2A
#define REG_TPRESCALER   0x2B
#define REG_TRELOAD_H    0x2C
#define REG_TRELOAD_L    0x2D
#define REG_VERSION      0x37

/* ---- commands ---- */
#define CMD_IDLE         0x00
#define CMD_TRANSCEIVE   0x0C
#define CMD_SOFTRESET    0x0F

/* ---- CommIrqReg bits ---- */
#define IRQ_TIMER        0x01
#define IRQ_ERR          0x02
#define IRQ_RX           0x20

/* RC522 SPI is specified up to ~10 MHz; keep each half-bit comfortably slow. */
static void spi_delay(void)
{
    for (volatile uint32_t i = 0; i < 16; i++);
}

/* Shift one byte out MSB-first, returning the byte clocked in on MISO. */
static uint8_t spi_transfer(uint8_t out)
{
    uint8_t in = 0;
    for (int i = 7; i >= 0; i--)
    {
        RC522_MOSI((out >> i) & 1);   /* MOSI changes while SCK is low */
        spi_delay();
        RC522_SCK(1);                 /* rising edge: slave latches MOSI, we sample MISO */
        spi_delay();
        if (RC522_MISO()) in |= (uint8_t)(1 << i);
        RC522_SCK(0);                 /* falling edge */
        spi_delay();
    }
    return in;
}

static uint8_t rc522_read_reg(uint8_t reg)
{
    uint8_t v;
    RC522_CS(0);
    spi_transfer((uint8_t)(0x80 | (reg << 1)));
    v = spi_transfer(0x00);
    RC522_CS(1);
    return v;
}

static void rc522_write_reg(uint8_t reg, uint8_t val)
{
    RC522_CS(0);
    spi_transfer((uint8_t)(reg << 1));
    spi_transfer(val);
    RC522_CS(1);
}

static struct rt_mutex _rc522_mtx;
static int _rc522_mtx_ready = 0;

int rc522_lock(int timeout_ms)
{
    rt_int32_t ticks;
    if (!_rc522_mtx_ready) return -1;
    if (timeout_ms < 0)
        ticks = RT_WAITING_FOREVER;
    else
        ticks = (rt_int32_t)rt_tick_from_millisecond(timeout_ms);
    return (rt_mutex_take(&_rc522_mtx, ticks) == RT_EOK) ? 0 : -1;
}

void rc522_unlock(void)
{
    if (_rc522_mtx_ready) rt_mutex_release(&_rc522_mtx);
}

int rc522_init(void)
{
    static int inited = 0;
    static int result = -1;

    if (inited) return result;   /* idempotent: probe once, cache the outcome */
    inited = 1;
    rt_mutex_init(&_rc522_mtx, "rc522", RT_IPC_FLAG_FIFO);
    _rc522_mtx_ready = 1;

    rt_pin_mode(RC522_CS_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(RC522_SCK_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(RC522_MOSI_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(RC522_MISO_PIN, PIN_MODE_INPUT_PULLUP);
    rt_pin_mode(RC522_RST_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(RC522_IRQ_PIN, PIN_MODE_INPUT_PULLUP);

    RC522_CS(1);
    RC522_SCK(0);
    RC522_MOSI(0);
    RC522_RST(1);

    /* hard reset via the RST pin */
    RC522_RST(0);
    rt_thread_mdelay(10);
    RC522_RST(1);
    rt_thread_mdelay(50);

    /* soft reset, then wait for the PowerDown bit (bit4) to clear */
    rc522_write_reg(REG_COMMAND, CMD_SOFTRESET);
    {
        uint32_t t = rt_tick_get();
        while (rc522_read_reg(REG_COMMAND) & 0x10)
        {
            if (rt_tick_get() - t > rt_tick_from_millisecond(200)) break;
            rt_thread_mdelay(1);
        }
    }

    /* timer: auto-start, 25 us period, 25 ms timeout (drives CommIrqReg TimerIRq) */
    rc522_write_reg(REG_TMODE, 0x80);
    rc522_write_reg(REG_TPRESCALER, 0xA9);
    rc522_write_reg(REG_TRELOAD_H, 0x03);
    rc522_write_reg(REG_TRELOAD_L, 0xE8);

    /* 100 % ASK modulation, CRC preset 0x6363 */
    rc522_write_reg(REG_TXASK, 0x40);
    rc522_write_reg(REG_MODE, 0x3D);

    /* antenna on (Tx1RFEn / Tx2RFEn) */
    {
        uint8_t txc = rc522_read_reg(REG_TXCONTROL);
        if ((txc & 0x03) != 0x03)
            rc522_write_reg(REG_TXCONTROL, (uint8_t)(txc | 0x03));
    }

    /* version check: 0x00 / 0xFF means nothing is answering on the bus */
    {
        uint8_t ver = rc522_read_reg(REG_VERSION);
        if (ver == 0x00 || ver == 0xFF)
        {
            result = -1;
            return -1;
        }
    }

    result = 0;
    return 0;
}

/*
 * Transceive: send `tx` (tx_last_bits = valid bits of the final byte),
 * wait for a response and read it into `rx` (at most rx_max bytes).
 * Returns the number of bytes received, or -1 on timeout / error.
 */
static int rc522_transceive(const uint8_t *tx, int tx_len, int tx_last_bits,
                            uint8_t *rx, int rx_max)
{
    uint8_t framing = (uint8_t)(tx_last_bits & 0x07);

    rc522_write_reg(REG_COMMAND, CMD_IDLE);                    /* cancel pending cmd */
    rc522_write_reg(REG_COLL, (uint8_t)(rc522_read_reg(REG_COLL) & 0x7F));
    rc522_write_reg(REG_COMIRQ, 0x7F);                         /* clear all IRQ flags */
    rc522_write_reg(REG_FIFOLEVEL, 0x80);                      /* flush FIFO */

    for (int i = 0; i < tx_len; i++)
        rc522_write_reg(REG_FIFODATA, tx[i]);

    rc522_write_reg(REG_BITFRAMING, framing);
    rc522_write_reg(REG_COMMAND, CMD_TRANSCEIVE);
    rc522_write_reg(REG_BITFRAMING, (uint8_t)(framing | 0x80)); /* StartSend */

    {
        uint32_t t = rt_tick_get();
        for (;;)
        {
            uint8_t irq = rc522_read_reg(REG_COMIRQ);
            if (irq & IRQ_RX) break;                             /* data ready */
            if (irq & (IRQ_TIMER | IRQ_ERR)) return -1;          /* timeout / error */
            if (rt_tick_get() - t > rt_tick_from_millisecond(50)) return -1;
        }
    }

    {
        int n = rc522_read_reg(REG_FIFOLEVEL) & 0x7F;
        if (n > rx_max) n = rx_max;
        for (int i = 0; i < n; i++)
            rx[i] = rc522_read_reg(REG_FIFODATA);
        return n;
    }
}

int rc522_request(uint8_t atqa[2])
{
    uint8_t tx[1] = { 0x26 };   /* REQA, 7-bit frame */
    uint8_t rx[4];
    int n = rc522_transceive(tx, 1, 7, rx, sizeof(rx));
    if (n < 2) return -1;       /* expect ATQA (2 bytes) */
    if (atqa) { atqa[0] = rx[0]; atqa[1] = rx[1]; }
    return 0;
}

int rc522_anticoll(uint8_t uid[4])
{
    uint8_t tx[2] = { 0x93, 0x20 };   /* SEL=0x93, NVB=0x20 (cascade level 1, no UID bits) */
    uint8_t rx[8];
    int n = rc522_transceive(tx, 2, 0, rx, sizeof(rx));
    if (n < 5) return -1;             /* expect UID[4] + BCC[1] */
    if ((uint8_t)(rx[0] ^ rx[1] ^ rx[2] ^ rx[3]) != rx[4]) return -1; /* BCC check */
    uid[0] = rx[0]; uid[1] = rx[1]; uid[2] = rx[2]; uid[3] = rx[3];
    return 0;
}

int rc522_select(const uint8_t uid[4])
{
    uint8_t tx[7];
    tx[0] = 0x93;                                  /* SEL */
    tx[1] = 0x70;                                  /* NVB = 0x70: full 40-bit UID follows */
    for (int i = 0; i < 4; i++) tx[2 + i] = uid[i];
    tx[6] = (uint8_t)(uid[0] ^ uid[1] ^ uid[2] ^ uid[3]);  /* BCC */
    uint8_t rx[2];
    int n = rc522_transceive(tx, 7, 0, rx, sizeof(rx));
    return (n >= 1) ? 0 : -1;                      /* expect SAK */
}
