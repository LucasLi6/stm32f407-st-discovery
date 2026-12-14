/*
 * TJC USART HMI link (UART3: PB10 TX / PB11 RX, 115200 8N1, recmod=0)
 * + RFID scan coordinator + persisted `rfid auto` configuration.
 *
 * All sector-2 writes go through flash_config. The rfid auto block sits in
 * the free gap after the WiFi-mode block (0x08008800 + 128 = 0x08008880) and
 * before the OTA config (0x08009800). 0x08008900 is word-aligned and unused.
 */

#include "hmi.h"
#include "flash_config.h"
#include "thread_store.h"
#include "hardware/rc522.h"
#include <rtdevice.h>
#include <board.h>
#include <string.h>

/* ---------------- persisted rfid auto-run config ---------------- */

#define RFID_AUTO_FLASH_BASE   0x08008900UL
#define RFID_AUTO_MAGIC        0x52464944UL   /* "RFID" */
#define RFID_AUTO_VERSION      1UL

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t auto_run;      /* 0 = off, 1 = on */
    uint32_t reserved;
} rfid_auto_raw_t;          /* 16 bytes, word aligned */

static rfid_auto_raw_t _rfid_cfg;

static int _rfid_auto_wb(void)
{
    _rfid_cfg.magic    = RFID_AUTO_MAGIC;
    _rfid_cfg.version  = RFID_AUTO_VERSION;
    _rfid_cfg.auto_run = _rfid_cfg.auto_run ? 1UL : 0UL;
    _rfid_cfg.reserved = 0;
    flash_config_write_words(RFID_AUTO_FLASH_BASE, (const uint32_t *)&_rfid_cfg,
                             sizeof(_rfid_cfg) / 4);
    return (int)sizeof(_rfid_cfg);
}

int rfid_auto_config_init(void)
{
    const rfid_auto_raw_t *f = (const rfid_auto_raw_t *)RFID_AUTO_FLASH_BASE;

    if (f->magic == RFID_AUTO_MAGIC &&
        f->version == RFID_AUTO_VERSION &&
        (f->auto_run == 0 || f->auto_run == 1))
    {
        _rfid_cfg.magic    = RFID_AUTO_MAGIC;
        _rfid_cfg.version  = RFID_AUTO_VERSION;
        _rfid_cfg.auto_run = f->auto_run;
        _rfid_cfg.reserved = 0;
    }
    else
    {
        /* first boot / invalid flash: default off, do not force a commit */
        _rfid_cfg.magic    = RFID_AUTO_MAGIC;
        _rfid_cfg.version  = RFID_AUTO_VERSION;
        _rfid_cfg.auto_run = 0;
        _rfid_cfg.reserved = 0;
    }

    flash_config_register(RFID_AUTO_FLASH_BASE, sizeof(_rfid_cfg), _rfid_auto_wb);
    return 0;
}

int rfid_auto_get(void)
{
    return _rfid_cfg.auto_run ? 1 : 0;
}

int rfid_auto_set(int on)
{
    uint32_t v = on ? 1UL : 0UL;
    if (_rfid_cfg.auto_run == v)
        return 0;                      /* unchanged: do not touch flash */
    _rfid_cfg.auto_run = v;
    flash_config_commit();             /* flash_config replays all regions */
    return 0;
}

/* ---------------- UART3 HMI link ---------------- */

#define HMI_DEVICE          "uart3"
#define HMI_THREAD_STACK    2048
#define HMI_THREAD_PRIO     19

#define HMI_CMD_HELLO       0x10
#define HMI_CMD_RFID_START  0x11

#define HMI_SCAN_POLL_MS    50
#define HMI_SCAN_TIMEOUT_MS 15000

static rt_device_t     _hmi_dev = RT_NULL;
static struct rt_mutex _tx_mutex;
static volatile int    _hmi_ready = 0;

/* receive frame reassembly buffer */
static uint8_t _rxbuf[12];
static int     _rxlen = 0;

/* scan state machine (lives in the single HMI thread) */
static volatile int _scan_active = 0;
static int      _scan_locked = 0;
static uint32_t _scan_start_tick = 0;
static uint32_t _scan_next_poll = 0;
static int      _scan_read_err = 0;

/* ---- unified thread-safe sender: ASCII cmd + FF FF FF, no CR/LF ---- */
void hmi_send_command(const char *cmd)
{
    char buf[40];
    int n = 0;

    if (!_hmi_ready || !_hmi_dev || !cmd)
        return;

    while (cmd[n] && n < (int)sizeof(buf) - 4)
    {
        buf[n] = cmd[n];
        n++;
    }
    buf[n++] = (char)0xFF;
    buf[n++] = (char)0xFF;
    buf[n++] = (char)0xFF;

    /* bounded wait: a stuck screen must never stall mechanical control */
    if (rt_mutex_take(&_tx_mutex, rt_tick_from_millisecond(20)) != RT_EOK)
        return;
    rt_device_write(_hmi_dev, 0, buf, n);
    rt_mutex_release(&_tx_mutex);
}

void hmi_notify_main_start(void)
{
    hmi_send_command("sys2=4");
}

void hmi_notify_main_done(int ok)
{
    hmi_send_command(ok ? "sys2=5" : "sys2=0");
}

/* ---- RFID scan state machine (single scan at a time) ---- */

static void _scan_finish(int result)
{
    int locked = _scan_locked;
    _scan_active = 0;
    _scan_locked = 0;
    if (locked)
        rc522_unlock();

    if (result == 1)
    {
        /* valid UID: report first, then optionally auto-run main script */
        hmi_send_command("sys1=1");

        if (rfid_auto_get())
        {
            int mi = thread_store_index("main");
            if (mi >= 0)
            {
                /* thread_store_run is atomic and rejects running/editing;
                 * if unsafe it simply returns -1 and no order starts. */
                (void)thread_store_run(mi);
            }
        }
    }
    else if (result == 2)
    {
        hmi_send_command("sys1=2");
    }
    else
    {
        hmi_send_command("sys1=3");
    }
}

static void _scan_start(void)
{
    if (_scan_active)
        return;                 /* duplicate request: ignore, no second scan */

    if (rc522_init() != 0)
    {
        hmi_send_command("sys1=2");   /* reader error */
        return;
    }

    if (rc522_lock(0) != 0)
    {
        hmi_send_command("sys1=2");   /* RC522 busy (e.g. shell rfid scan) */
        return;
    }

    _scan_locked     = 1;
    _scan_active     = 1;
    _scan_read_err   = 0;
    _scan_start_tick = rt_tick_get();
    _scan_next_poll  = _scan_start_tick;
}

static void _scan_tick(void)
{
    uint8_t uid[4];
    uint32_t now;

    if (!_scan_active)
        return;

    now = rt_tick_get();

    if (now - _scan_start_tick >= rt_tick_from_millisecond(HMI_SCAN_TIMEOUT_MS))
    {
        _scan_finish(3);        /* timeout */
        return;
    }

    /* compare as signed difference (wrap-safe) */
    if ((int32_t)(now - _scan_next_poll) < 0)
        return;
    _scan_next_poll = now + rt_tick_from_millisecond(HMI_SCAN_POLL_MS);

    if (rc522_request(RT_NULL) == 0)
    {
        if (rc522_anticoll(uid) == 0)
        {
            rc522_select(uid);
            _scan_finish(1);    /* any legally read UID is valid */
            return;
        }
        /* card answered but UID read failed repeatedly -> read error */
        if (++_scan_read_err >= 3)
        {
            _scan_finish(2);
            return;
        }
        return;
    }

    _scan_read_err = 0;
}

/* ---- frame parser: handles partial / merged / bad frames + resync ---- */

static void _rx_consume(int n)
{
    if (n <= 0) return;
    if (n >= _rxlen) { _rxlen = 0; return; }
    rt_memmove(_rxbuf, _rxbuf + n, (size_t)(_rxlen - n));
    _rxlen -= n;
}

static void _rx_dispatch(uint8_t cmd)
{
    if (cmd == HMI_CMD_HELLO)
    {
        /* repeated HELLO: ACK + current making status only. Never reset
         * an order or start mechanical action. */
        hmi_send_command("sys0=1");
        if (thread_store_main_active())
            hmi_send_command("sys2=4");
    }
    else if (cmd == HMI_CMD_RFID_START)
    {
        _scan_start();
    }
}

static void _rx_parse(void)
{
    while (_rxlen > 0)
    {
        if (_rxbuf[0] != 0xAA)
        {
            int i = 0;
            while (i < _rxlen && _rxbuf[i] != 0xAA) i++;
            _rx_consume(i);
            continue;
        }
        if (_rxlen < 2)
            return;
        if (_rxbuf[1] != 0x55)
        {
            _rx_consume(1);     /* resync on next AA */
            continue;
        }
        if (_rxlen < 6)
            return;             /* partial frame: wait for more bytes */

        if (_rxbuf[3] == 0xFF && _rxbuf[4] == 0xFF && _rxbuf[5] == 0xFF &&
            (_rxbuf[2] == HMI_CMD_HELLO || _rxbuf[2] == HMI_CMD_RFID_START))
        {
            uint8_t cmd = _rxbuf[2];
            _rx_consume(6);
            _rx_dispatch(cmd);
            continue;           /* handles concatenated frames */
        }

        /* bad frame / bad tail: drop one byte and rescan for AA 55 */
        _rx_consume(1);
    }
}

static void _rx_feed(uint8_t b)
{
    if (_rxlen >= (int)sizeof(_rxbuf))
        _rx_consume(1);
    _rxbuf[_rxlen++] = b;
    _rx_parse();
}

static void _hmi_thread(void *p)
{
    uint8_t ch;

    (void)p;
    while (1)
    {
        while (_hmi_dev && rt_device_read(_hmi_dev, 0, &ch, 1) == 1)
            _rx_feed(ch);

        _scan_tick();

        rt_thread_mdelay(5);
    }
}

static int _hmi_open_uart3(void)
{
    struct serial_configure cfg = RT_SERIAL_CONFIG_DEFAULT;

    _hmi_dev = rt_device_find(HMI_DEVICE);
    if (_hmi_dev == RT_NULL)
    {
        rt_kprintf("[HMI] %s not found\r\n", HMI_DEVICE);
        return -1;
    }

    if (_hmi_dev->ref_count == 0)
    {
        if (rt_device_open(_hmi_dev, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX) != RT_EOK)
        {
            rt_kprintf("[HMI] %s open failed\r\n", HMI_DEVICE);
            _hmi_dev = RT_NULL;
            return -1;
        }
    }

    cfg.baud_rate = BAUD_RATE_115200;
    cfg.data_bits = DATA_BITS_8;
    cfg.stop_bits = STOP_BITS_1;
    cfg.parity    = PARITY_NONE;
    cfg.bufsz     = 64;
    cfg.flowcontrol = RT_SERIAL_FLOWCONTROL_NONE;
    rt_device_control(_hmi_dev, RT_DEVICE_CTRL_CONFIG, &cfg);

    return 0;
}

int hmi_init(void)
{
    rt_thread_t tid;

    rt_mutex_init(&_tx_mutex, "hmitx", RT_IPC_FLAG_FIFO);
    _rxlen = 0;

    if (_hmi_open_uart3() != 0)
    {
        rt_kprintf("[HMI] UART3 unavailable (screen features disabled)\r\n");
        return -1;
    }

    _hmi_ready = 1;

    tid = rt_thread_create("hmi", _hmi_thread, RT_NULL,
                           HMI_THREAD_STACK, HMI_THREAD_PRIO, 10);
    if (tid == RT_NULL)
    {
        _hmi_ready = 0;
        rt_kprintf("[HMI] thread create failed\r\n");
        return -1;
    }
    rt_thread_startup(tid);
    return 0;
}
