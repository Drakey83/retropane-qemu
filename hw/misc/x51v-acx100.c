/*
 * TI ACX100 (TNETW1100B) Wi-Fi chip on the Dell Axim X51v's PC Card
 * socket 0: the host interface only.
 *
 * Copyright (c) 2026 The RetroPane OS contributors
 *
 * This code is licensed under the GNU GPL v2 or later.
 *
 * Follows RetroPane's clean-room record (retropane-os docs/hw/acx100.md,
 * "Register access" and "Plan" step 3) and the chip model its driver is
 * tested against (retropane-os drivers/acx100/src/tests.rs): the same
 * behaviour, so the driver, this model and the X51v's answers are one
 * story. Nothing here comes from TI's firmware; the embedded CPU is not
 * run. What the firmware would answer is played by the model:
 *
 * - The window (socket 0's common memory): 32-bit registers. An offset
 *   below "direct-below" (0x400 by default, Windows Mobile's driver;
 *   acx-mac80211 uses 0x20) is the register itself; any offset is reached
 *   through the address/data pair, the register's offset to +4, its value
 *   at +8. The card's bus is 16 bits wide: the PXA splits each 32-bit
 *   access into two card cycles, low half first, so a read latches the
 *   whole register at its low half and a write takes effect at its high
 *   half.
 * - 0x900 reads the ID 0x8400104C (Windows Mobile's driver compares it).
 * - Chip memory (1 MiB here) through the slave registers: the address at
 *   0x14, the data word at 0x18, 0x1C = 0x10000 to step the address by
 *   itself.
 * - IRQ status at 0xA4, acknowledged by writing its bits to 0xAC.
 * - 0x2D8 bit 0 holds the embedded CPU: its release raises "firmware up"
 *   (0x4000) in the IRQ status, as the firmware does once started.
 * - The command mailbox: its chip-memory address at 0x2A4; a doorbell
 *   (0x7C bit 0) runs the command there: status 1 (done) in the high half
 *   of the mailbox's first word and "command done" (0x200) in the IRQ
 *   status. Every command is logged (-d unimp).
 * - The memory map (information type 8) as Windows Mobile's bring-up
 *   finds it (FUN_024efca4, retropane-os acx100.md "The bring-up"): the
 *   firmware sets the code's end (0xA000) and the pool's end (0x14000);
 *   the host writes each area's start by CONFIGURE of the map, and the
 *   firmware answers each area's end once it is configured: the WEP
 *   cache's (1 KiB after WEP options, type 7), the templates' (their
 *   sizes, commands 0x13-0x16 and 0x0A), the queues' (the queue
 *   configuration's size, type 3, which also gives the rings' places).
 * - ENABLE_RX on channel 6 starts RetroPane-AP's beacons, one every 100
 *   TU (102.4 ms of virtual time) into the receive ring: a passive scan
 *   hears it.
 * - The transmit doorbell (0x7C bit 2) finishes each descriptor the chip
 *   owns along the ring (control 0x80 clear): control 0xC0 set, results
 *   zero, "transmit done" (0x2). A probe request among them is answered by
 *   a modelled access point, "RetroPane-AP" (open, channel 6, 1-11 Mbit/s):
 *   its probe response written into the next receive descriptor the chip
 *   owns, a buffer from the pool, control 0xC0, and "receive" (0x8) raised.
 *   So a scan is a frame sent and one received end to end.
 * - Other registers hold what was written.
 *
 * Unpowered (the board's power bits and reset line: x51v.c) the socket
 * reads 0 as the PXA's floating bus does in this model; the chip loses
 * its state.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "chardev/char-fe.h"
#include "hw/pcmcia.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-properties-system.h"
#include "qom/object.h"
#include "hw/misc/x51v-acx100.h"

OBJECT_DECLARE_SIMPLE_TYPE(X51vAcx100State, X51V_ACX100)

#define ACX_ID              0x8400104Cu
#define ACX_NREGS           0x1000      /* 4 KiB of register space */
#define ACX_MEM_SIZE        (1u << 20)  /* chip memory modelled */

#define R_PAIR_ADDR         0x04
#define R_PAIR_DATA         0x08
#define R_SLV_MEM_ADDR      0x14
#define R_SLV_MEM_DATA      0x18
#define R_SLV_MEM_CTL       0x1C
#define R_INT_TRIGGER       0x7C
#define R_IRQ_STATUS        0xA4
#define R_IRQ_ACK           0xAC
#define R_CMD_MAILBOX       0x2A4
#define R_INFO_MAILBOX      0x2A8
#define R_ECPU_CTL          0x2D8
#define R_ID                0x900

#define AUTO_INCREMENT      0x10000u
#define IRQ_TX_DONE         0x0002u
#define IRQ_RX              0x0008u
#define IRQ_CMD_DONE        0x0200u
#define IRQ_FW_READY        0x4000u

#define BELL_COMMAND        0x1u
#define BELL_TX             0x4u

#define CMD_INTERROGATE     0x01
#define CMD_CONFIGURE       0x02
#define CMD_ENABLE_RX       0x03
#define IE_QUEUE_CONFIG     0x0003
#define IE_BLOCK_SIZE       0x0004
#define IE_MEMORY_CONFIG    0x0005
#define CMD_INIT_MEMORY     0x12
#define CMD_JOIN            0x0B
#define CHAIN_END           0x02000000u
#define FRAME_MAX           2346
#define IE_WEP_OPTIONS      0x0007
#define IE_MEMORY_MAP       0x0008

/* The memory map's words: code, WEP cache, templates, queues, pool; each
 * start and end. The firmware's own, as the X51v's answered (retropane-os
 * R649, kit os-0014): the code's end 0xAA00 and the pool's end 0xFD44. */
#define MAP_CODE_END        0xAA00u
#define MAP_POOL_END        0xFD44u
#define WEP_CACHE           0x400u
#define AP_CHANNEL          6
#define BEACON_NS           102400000LL
/* Received frames in 256-byte blocks chained as a send's are (the link
 * word at +0: the next block's address over 32, CHAIN_END on the last):
 * the first holds the 12-byte header from +4 and 240 bytes of the frame
 * from +16, each after 252 from +4 (the X51v, R650/R649). The model's
 * own blocks lie past the pool's end, clear of the host's areas. */
#define RX_BLOCKS_AT        0x10000u
#define RX_BLOCK            0x100u
#define RX_NBLOCKS          64u
#define RX_FIRST_ROOM       (RX_BLOCK - RX_FRAME_AT)
#define RX_ROOM             (RX_BLOCK - 4)
/* The received level RetroPane-AP's frames carry (+0x2C and the header's
 * +6; the X51v read 37-94, the owner's access point 78-83). */
#define RX_LEVEL            80

/* Descriptors (acx100.md "Receive and transmit"). */
#define TXD_BUF             0x08
#define TXD_LEN             0x10
#define TXD_CTL             0x24
#define TXD_RESULT          0x26
#define TX_FRAME_AT         4
#define RXD_BUF             0x08
#define RXD_LEN             0x10
#define RXD_CTL             0x28
#define RXD_RATE            0x29
#define RXD_STATUS          0x2A
#define RXD_SNR             0x2B
#define RXD_SIGNAL          0x2C
#define RXD_UNUSED          0x2E    /* read 8 on every frame (R648) */
#define RX_FRAME_AT         16
#define RING_MAX            256

/* Where the model puts its mailboxes in chip memory (the firmware's
 * choice on the chip; read back by the driver, never assumed). */
#define CMD_MAILBOX_AT      0x000F0000u
#define INFO_MAILBOX_AT     0x000F1000u

struct X51vAcx100State {
    PCMCIACardState parent_obj;

    uint32_t direct_below;
    uint32_t regs[ACX_NREGS / 4];
    uint8_t *mem;
    uint32_t pair;
    uint32_t slave;
    uint32_t irq;
    uint32_t read_latch;    /* a register read at its low half */
    uint32_t write_low;     /* a write's low half, until its high half */
    uint32_t commands;      /* doorbells rung since power-up */
    uint32_t tx_next;       /* the next transmit descriptor (0: none) */
    uint32_t rx_next;       /* the next receive descriptor (0: none) */
    uint32_t rx_buf;        /* the next receive block handed out */
    uint32_t sent;          /* frames sent since power-up */
    uint32_t received;      /* frames given to the host */
    uint32_t map[10];       /* the memory map as the host wrote it */
    bool wep_done;          /* WEP options configured */
    uint32_t templates;     /* the templates' bytes configured */
    uint32_t queues;        /* the queue configuration's size */
    uint8_t rx_channel;     /* ENABLE_RX's channel (0: off) */
    uint32_t block;         /* the pool's block size (CONFIGURE type 4) */
    uint32_t tx_area;       /* the transmit blocks' start (type 5) */
    uint32_t tx_blocks;     /* and their number */
    uint32_t bad_chains;    /* sends whose chain was broken */
    uint8_t joined[6];      /* JOIN's network (all zero: none) */
    uint16_t next_aid;      /* the next association ID RetroPane-AP gives */
    QEMUTimer *beacon;      /* RetroPane-AP's beacons */
    /* The air (property `air`): every frame sent goes out on it, every
     * frame it brings is received; RetroPane-AP is off while connected.
     * Records both ways: a 16-bit little-endian length, then that many
     * bytes. To the host the first byte names what follows: 0 a frame
     * sent, 1 the channel listened on, 2 a JOIN (the BSSID, the
     * channel). */
    CharBackend air;
    uint8_t air_in[4 + FRAME_MAX];
    uint32_t air_have;
};

static uint32_t acx_mem_word(X51vAcx100State *s, uint32_t at)
{
    return ldl_le_p(s->mem + (at & (ACX_MEM_SIZE - 4)));
}

static void acx_mem_set(X51vAcx100State *s, uint32_t at, uint32_t v)
{
    stl_le_p(s->mem + (at & (ACX_MEM_SIZE - 4)), v);
}

static uint8_t acx_mem_byte(X51vAcx100State *s, uint32_t at)
{
    return s->mem[at & (ACX_MEM_SIZE - 1)];
}

static void acx_mem_byte_set(X51vAcx100State *s, uint32_t at, uint8_t v)
{
    s->mem[at & (ACX_MEM_SIZE - 1)] = v;
}

static uint16_t acx_mem_half(X51vAcx100State *s, uint32_t at)
{
    return acx_mem_byte(s, at) | acx_mem_byte(s, at + 1) << 8;
}

static void acx_mem_half_set(X51vAcx100State *s, uint32_t at, uint16_t v)
{
    acx_mem_byte_set(s, at, v & 0xFF);
    acx_mem_byte_set(s, at + 1, v >> 8);
}

static void acx_power_on_state(X51vAcx100State *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->mem, 0, ACX_MEM_SIZE);
    s->regs[R_CMD_MAILBOX / 4] = CMD_MAILBOX_AT;
    s->regs[R_INFO_MAILBOX / 4] = INFO_MAILBOX_AT;
    s->regs[R_ECPU_CTL / 4] = 1;    /* the CPU held until released */
    s->pair = 0;
    s->slave = 0;
    s->irq = 0;
    s->read_latch = 0;
    s->write_low = 0;
    s->commands = 0;
    s->tx_next = 0;
    s->rx_next = 0;
    s->rx_buf = 0;
    s->sent = 0;
    s->received = 0;
    memset(s->map, 0, sizeof(s->map));
    s->map[1] = MAP_CODE_END;
    s->map[9] = MAP_POOL_END;
    s->wep_done = false;
    s->templates = 0;
    s->queues = 0;
    s->block = 0;
    s->tx_area = 0;
    s->tx_blocks = 0;
    s->bad_chains = 0;
    memset(s->joined, 0, sizeof(s->joined));
    s->next_aid = 0;
    s->rx_channel = 0;
    if (s->beacon) {
        timer_del(s->beacon);
    }
}

/* The map as the firmware answers it: the host's starts, each end once
 * its area is configured. */
static uint32_t acx_map_word(X51vAcx100State *s, int k)
{
    switch (k) {
    case 3:
        return s->wep_done && s->map[2] ? s->map[2] + WEP_CACHE : 0;
    case 5:
        return s->templates && s->map[4] ? s->map[4] + s->templates : 0;
    case 7:
        return s->queues && s->map[6] ? s->map[6] + s->queues : 0;
    default:
        return s->map[k];
    }
}

/* RetroPane-AP's frame `fc` (a probe response or a beacon) to `sta`, into
 * the next receive descriptor the chip owns. */
static const uint8_t ap_bssid[6] = { 0x02, 0x52, 0x50, 0x00, 0x00, 0x01 };

/* Frame `f` (`n` bytes) from RetroPane-AP into the next receive
 * descriptor the chip owns, its interrupt raised. */
static void acx_ap_deliver(X51vAcx100State *s, const uint8_t *f, uint32_t n)
{
    uint32_t d = s->rx_next, buf, i, at, done, take, next;
    uint8_t ctl;

    if (!d) {
        return;
    }
    ctl = acx_mem_byte(s, d + RXD_CTL);
    if ((ctl & 0xC0) == 0xC0) {
        qemu_log_mask(LOG_UNIMP, "x51v-acx100: no receive descriptor free, "
                      "RetroPane-AP's frame dropped\n");
        return;
    }
    buf = RX_BLOCKS_AT + (s->rx_buf++ % RX_NBLOCKS) * RX_BLOCK;
    for (i = 4; i < RX_FRAME_AT; i++) {
        acx_mem_byte_set(s, buf + i, 0);
    }
    /* the header's level (+6) and SNR (+7), as the descriptor's */
    acx_mem_byte_set(s, buf + 4 + 6, RX_LEVEL);
    take = n < RX_FIRST_ROOM ? n : RX_FIRST_ROOM;
    for (i = 0; i < take; i++) {
        acx_mem_byte_set(s, buf + RX_FRAME_AT + i, f[i]);
    }
    at = buf;
    done = take;
    while (done < n) {
        next = RX_BLOCKS_AT + (s->rx_buf++ % RX_NBLOCKS) * RX_BLOCK;
        acx_mem_set(s, at, (next >> 5) & 0x7FFFF);
        take = n - done < RX_ROOM ? n - done : RX_ROOM;
        for (i = 0; i < take; i++) {
            acx_mem_byte_set(s, next + 4 + i, f[done + i]);
        }
        done += take;
        at = next;
    }
    acx_mem_set(s, at, CHAIN_END);
    acx_mem_set(s, d + RXD_BUF, buf);
    acx_mem_half_set(s, d + RXD_LEN, n);
    acx_mem_byte_set(s, d + RXD_RATE, 110);
    acx_mem_byte_set(s, d + RXD_STATUS, 1);
    acx_mem_byte_set(s, d + RXD_SNR, 0);
    acx_mem_byte_set(s, d + RXD_SIGNAL, RX_LEVEL);
    acx_mem_byte_set(s, d + RXD_UNUSED, 8);
    acx_mem_byte_set(s, d + RXD_CTL, 0xC0);
    s->rx_next = acx_mem_word(s, d);
    s->received++;
    s->irq |= IRQ_RX;
    qemu_log_mask(LOG_UNIMP, "x51v-acx100: RetroPane-AP sent 0x%02x "
                  "(%u bytes at descriptor 0x%x)\n", f[0], n, d);
}

/* A management frame's header from RetroPane-AP to `sta`. */
static uint32_t acx_ap_header(uint8_t *f, uint8_t fc, const uint8_t *sta)
{
    f[0] = fc;
    f[1] = 0;
    f[2] = f[3] = 0;
    memcpy(f + 4, sta, 6);
    memcpy(f + 10, ap_bssid, 6);
    memcpy(f + 16, ap_bssid, 6);
    f[22] = f[23] = 0;
    return 24;
}

/* RetroPane-AP's answer to a station's authentication (open system:
 * transaction 2, success) or association request (success, the next
 * association ID, its rates), when the request is for it and well made;
 * anything else unanswered, as a real access point leaves it. */
static void acx_ap_answer(X51vAcx100State *s, const uint8_t *req, uint32_t len)
{
    uint8_t f[64];
    uint32_t n;

    if (len < 24 || memcmp(req + 4, ap_bssid, 6)
        || memcmp(req + 16, ap_bssid, 6)) {
        return;
    }
    memset(f, 0, sizeof(f));
    if (req[0] == 0xB0 && len >= 30 && req[24] == 0 && req[25] == 0
        && req[26] == 1 && req[27] == 0) {
        n = acx_ap_header(f, 0xB0, req + 10);
        f[n++] = 0;             /* open system */
        f[n++] = 0;
        f[n++] = 2;             /* transaction 2 */
        f[n++] = 0;
        f[n++] = 0;             /* success */
        f[n++] = 0;
        acx_ap_deliver(s, f, n);
    } else if (req[0] == 0x00 && len >= 28) {
        uint16_t aid = ++s->next_aid;

        n = acx_ap_header(f, 0x10, req + 10);
        f[n++] = 0x01;          /* capability: an access point */
        f[n++] = 0x00;
        f[n++] = 0;             /* success */
        f[n++] = 0;
        f[n++] = aid & 0xFF;    /* association ID, top two bits set */
        f[n++] = (aid >> 8) | 0xC0;
        f[n++] = 1;             /* supported rates: 1, 2, 5.5, 11 */
        f[n++] = 4;
        f[n++] = 0x82;
        f[n++] = 0x84;
        f[n++] = 0x8B;
        f[n++] = 0x96;
        acx_ap_deliver(s, f, n);
    }
}

static void acx_ap_frame(X51vAcx100State *s, uint8_t fc, const uint8_t *sta)
{
    static const uint8_t *bssid = ap_bssid;
    static const char ssid[] = "RetroPane-AP";
    uint8_t f[96];
    uint32_t n = 0;

    memset(f, 0, sizeof(f));
    f[n++] = fc;                /* management: probe response or beacon */
    f[n++] = 0x00;
    n += 2;                     /* duration */
    memcpy(f + n, sta, 6);
    n += 6;
    memcpy(f + n, bssid, 6);
    n += 6;
    memcpy(f + n, bssid, 6);
    n += 6;
    n += 2;                     /* sequence */
    n += 8;                     /* timestamp */
    f[n++] = 100;               /* beacon interval: 100 TU */
    f[n++] = 0;
    f[n++] = 0x01;              /* capability: an access point, open */
    f[n++] = 0x00;
    f[n++] = 0;                 /* SSID */
    f[n++] = sizeof(ssid) - 1;
    memcpy(f + n, ssid, sizeof(ssid) - 1);
    n += sizeof(ssid) - 1;
    f[n++] = 1;                 /* supported rates: 1, 2, 5.5, 11 */
    f[n++] = 4;
    f[n++] = 0x82;
    f[n++] = 0x84;
    f[n++] = 0x8B;
    f[n++] = 0x96;
    f[n++] = 3;                 /* DS parameter set: channel 6 */
    f[n++] = 1;
    f[n++] = 6;
    if (fc == 0x80) {
        f[n++] = 5;             /* TIM: count 0, DTIM period 1 */
        f[n++] = 4;
        f[n++] = 0;
        f[n++] = 1;
        f[n++] = 0;
        f[n++] = 0;
    }
    acx_ap_deliver(s, f, n);
}

/* Whether the air is connected (RetroPane-AP then stays quiet). */
static bool acx_air(X51vAcx100State *s)
{
    return qemu_chr_fe_backend_connected(&s->air);
}

/* One record to the air: `kind`, then `n` bytes. */
static void acx_air_send(X51vAcx100State *s, uint8_t kind, const uint8_t *b,
                         uint32_t n)
{
    uint8_t head[3] = { (n + 1) & 0xFF, (n + 1) >> 8, kind };

    if (!acx_air(s)) {
        return;
    }
    qemu_chr_fe_write_all(&s->air, head, sizeof(head));
    qemu_chr_fe_write_all(&s->air, b, n);
}

static int acx_air_can_receive(void *opaque)
{
    X51vAcx100State *s = opaque;

    return sizeof(s->air_in) - s->air_have;
}

/* Bytes from the air: each whole record a frame received (into the next
 * descriptor the chip owns, as RetroPane-AP's are); a record longer
 * than a frame drops the link's bytes and is logged. */
static void acx_air_receive(void *opaque, const uint8_t *buf, int size)
{
    X51vAcx100State *s = opaque;

    while (size > 0) {
        uint32_t take = MIN((uint32_t)size, sizeof(s->air_in) - s->air_have);
        uint32_t n;

        memcpy(s->air_in + s->air_have, buf, take);
        s->air_have += take;
        buf += take;
        size -= take;
        while (s->air_have >= 2) {
            n = s->air_in[0] | (s->air_in[1] << 8);
            if (n > FRAME_MAX) {
                qemu_log_mask(LOG_GUEST_ERROR, "x51v-acx100: the air sent "
                              "a %u-byte record, dropped\n", n);
                s->air_have = 0;
                break;
            }
            if (s->air_have < 2 + n) {
                break;
            }
            if (s->rx_channel) {
                acx_ap_deliver(s, s->air_in + 2, n);
            }
            memmove(s->air_in, s->air_in + 2 + n, s->air_have - 2 - n);
            s->air_have -= 2 + n;
        }
    }
}

static void acx_beacon(void *opaque)
{
    static const uint8_t all[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    X51vAcx100State *s = opaque;

    if (s->rx_channel != AP_CHANNEL || acx_air(s)) {
        return;
    }
    acx_ap_frame(s, 0x80, all);
    timer_mod(s->beacon, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + BEACON_NS);
}

/* A frame of `len` bytes gathered along its chain from `buf` (each block
 * its link word, then its bytes; the link the next block's address over
 * 32, CHAIN_END on the last: Windows Mobile's FUN_024f4edc), every block
 * inside the transmit area; the blocks used, or 0 for a broken chain (one
 * ending early, running on past the frame, or leaving the area). */
static uint32_t acx_gather(X51vAcx100State *s, uint32_t buf, uint32_t len,
                           uint8_t *out)
{
    uint32_t room = (s->block ? s->block : 256) - 4;
    uint32_t end = s->tx_area + s->tx_blocks * (room + 4);
    uint32_t got = 0, n = 0, at = buf, w, take, i;

    if (!len || len > FRAME_MAX) {
        return 0;
    }
    for (;;) {
        if (s->tx_area && (at < s->tx_area || at + room + 4 > end)) {
            return 0;
        }
        n++;
        take = MIN(len - got, room);
        for (i = 0; i < take; i++) {
            out[got + i] = acx_mem_byte(s, at + 4 + i);
        }
        got += take;
        w = acx_mem_word(s, at);
        if (got == len) {
            return w == CHAIN_END ? n : 0;
        }
        if (w & CHAIN_END) {
            return 0;
        }
        at = (w & 0x7FFFF) << 5;
    }
}

/* A management frame's elements, after its 24-byte header, walk to its
 * exact end (a gathered frame's bytes in order). */
static bool acx_elements_whole(const uint8_t *f, uint32_t len)
{
    uint32_t at = 24;

    while (at + 2 <= len) {
        at += 2 + f[at + 1];
    }
    return at == len;
}

/* The transmit doorbell: each descriptor the chip owns, along the ring,
 * sent and finished. */
static void acx_transmit(X51vAcx100State *s)
{
    uint32_t d = s->tx_next, k;

    for (k = 0; d && k < RING_MAX; k++) {
        uint8_t ctl = acx_mem_byte(s, d + TXD_CTL);
        uint32_t buf, len, blocks;
        uint8_t fc, sta[6], frame[FRAME_MAX];
        int i;

        if ((ctl & 0x80) || (ctl & 0xC0) == 0xC0) {
            break;              /* the host's, or finished already */
        }
        buf = acx_mem_word(s, d + TXD_BUF);
        len = acx_mem_half(s, d + TXD_LEN);
        blocks = acx_gather(s, buf, len, frame);
        fc = frame[0];
        s->sent++;
        acx_mem_byte_set(s, d + TXD_CTL, ctl | 0xC0);
        for (i = 0; i < 4; i++) {
            acx_mem_byte_set(s, d + TXD_RESULT + i, 0);
        }
        s->irq |= IRQ_TX_DONE;
        if (!blocks) {
            s->bad_chains++;
            acx_mem_byte_set(s, d + TXD_RESULT, 0xFF);
            qemu_log_mask(LOG_UNIMP, "x51v-acx100: a broken chain at 0x%x "
                          "(%u bytes), nothing sent\n", buf, len);
        } else {
            qemu_log_mask(LOG_UNIMP, "x51v-acx100: sent a frame, %u bytes "
                          "in %u blocks, frame control 0x%02x\n",
                          len, blocks, fc);
        }
        if (blocks) {
            acx_air_send(s, 0, frame, len);
        }
        if (acx_air(s)) {
            /* the air answers, not RetroPane-AP */
        } else if (blocks && fc == 0x40 && len >= 24
                   && acx_elements_whole(frame, len)) {
            for (i = 0; i < 6; i++) {
                sta[i] = frame[10 + i];
            }
            acx_ap_frame(s, 0x50, sta);
        }
        /* a station's request on RetroPane-AP's channel, once joined */
        if (blocks && !acx_air(s) && s->rx_channel == AP_CHANNEL
            && !memcmp(s->joined, ap_bssid, 6)) {
            acx_ap_answer(s, frame, len);
        }
        d = acx_mem_word(s, d);
    }
    s->tx_next = d;
}

static uint32_t acx_reg_read(X51vAcx100State *s, uint32_t r)
{
    uint32_t v;

    switch (r) {
    case R_ID:
        return ACX_ID;
    case R_IRQ_STATUS:
        return s->irq;
    case R_SLV_MEM_ADDR:
        return s->slave;
    case R_SLV_MEM_DATA:
        v = acx_mem_word(s, s->slave);
        if (s->regs[R_SLV_MEM_CTL / 4] == AUTO_INCREMENT) {
            s->slave += 4;
        }
        return v;
    default:
        return r < ACX_NREGS ? s->regs[r / 4] : 0;
    }
}

static void acx_command(X51vAcx100State *s)
{
    uint32_t at = s->regs[R_CMD_MAILBOX / 4];
    uint32_t first = acx_mem_word(s, at);
    uint16_t code = first & 0xFFFF;

    s->commands++;
    qemu_log_mask(LOG_UNIMP, "x51v-acx100: command 0x%02x (%u), "
                  "parameters 0x%08x 0x%08x\n", code, s->commands,
                  acx_mem_word(s, at + 4), acx_mem_word(s, at + 8));
    if (code == CMD_INTERROGATE
        && (acx_mem_word(s, at + 4) & 0xFFFF) == IE_MEMORY_MAP) {
        int k;

        for (k = 0; k < 10; k++) {
            acx_mem_set(s, at + 8 + 4 * k, acx_map_word(s, k));
        }
    }
    if (code == CMD_CONFIGURE
        && (acx_mem_word(s, at + 4) & 0xFFFF) == IE_MEMORY_MAP) {
        /* the host's starts; the ends and the firmware's words kept */
        int k;

        for (k = 2; k <= 8; k += 2) {
            s->map[k] = acx_mem_word(s, at + 8 + 4 * k);
        }
    }
    if (code == CMD_CONFIGURE
        && (acx_mem_word(s, at + 4) & 0xFFFF) == IE_WEP_OPTIONS) {
        s->wep_done = true;
    }
    if ((code >= 0x13 && code <= 0x16) || code == 0x0A) {
        /* a template: its 16-bit size first, rounded to words */
        s->templates += ((acx_mem_word(s, at + 4) & 0xFFFF) + 2 + 3) & ~3u;
    }
    if (code == CMD_CONFIGURE
        && (acx_mem_word(s, at + 4) & 0xFFFF) == IE_BLOCK_SIZE) {
        s->block = acx_mem_word(s, at + 8) & 0xFFFF;
    }
    if (code == CMD_CONFIGURE
        && (acx_mem_word(s, at + 4) & 0xFFFF) == IE_MEMORY_CONFIG) {
        /* two zero words, the pool's start, the transmit area's start,
         * then 16-bit receive and transmit block counts */
        s->tx_area = acx_mem_word(s, at + 20);
        s->tx_blocks = acx_mem_word(s, at + 24) >> 16;
    }
    if (code == CMD_INIT_MEMORY && s->tx_area && s->tx_blocks) {
        /* Assumed (Windows Mobile keeps only a head, tail and count,
         * FUN_024f51d0, so the firmware links the area): each block's
         * word the next's address over 32, the last CHAIN_END. */
        uint32_t b = s->block ? s->block : 256, k;

        for (k = 0; k < s->tx_blocks; k++) {
            uint32_t here = s->tx_area + k * b;

            acx_mem_set(s, here, k + 1 < s->tx_blocks
                        ? ((here + b) >> 5) & 0x7FFFF : CHAIN_END);
        }
    }
    if (code == CMD_JOIN) {
        /* the network's address, reversed (Windows Mobile's
         * FUN_024f2e70), and its channel at +14 */
        int k;

        for (k = 0; k < 6; k++) {
            s->joined[k] = acx_mem_byte(s, at + 4 + 5 - k);
        }
        s->rx_channel = acx_mem_byte(s, at + 4 + 14);
        qemu_log_mask(LOG_UNIMP, "x51v-acx100: joined "
                      "%02x:%02x:%02x:%02x:%02x:%02x on channel %u\n",
                      s->joined[0], s->joined[1], s->joined[2], s->joined[3],
                      s->joined[4], s->joined[5], s->rx_channel);
        {
            uint8_t j[7];

            memcpy(j, s->joined, 6);
            j[6] = s->rx_channel;
            acx_air_send(s, 2, j, 7);
        }
        if (s->rx_channel == AP_CHANNEL) {
            timer_mod(s->beacon,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + BEACON_NS / 2);
        }
    }
    if (code == CMD_ENABLE_RX) {
        s->rx_channel = acx_mem_word(s, at + 4) & 0xFF;
        acx_air_send(s, 1, &s->rx_channel, 1);
        if (s->rx_channel == AP_CHANNEL) {
            timer_mod(s->beacon,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + BEACON_NS / 2);
        }
    }
    if (code == CMD_CONFIGURE
        && (acx_mem_word(s, at + 4) & 0xFFFF) == IE_QUEUE_CONFIG) {
        /* type/len at +4, the area's size +8, the receive queue +12,
         * options and count +16, the ends +20 and +24, the transmit
         * queue +28 */
        s->queues = acx_mem_word(s, at + 8);
        s->rx_next = acx_mem_word(s, at + 12);
        s->tx_next = acx_mem_word(s, at + 28);
        qemu_log_mask(LOG_UNIMP, "x51v-acx100: the queues: receive at 0x%x, "
                      "transmit at 0x%x\n", s->rx_next, s->tx_next);
    }
    acx_mem_set(s, at, code | 1u << 16);
    s->irq |= IRQ_CMD_DONE;
}

static void acx_reg_write(X51vAcx100State *s, uint32_t r, uint32_t v)
{
    switch (r) {
    case R_ID:
    case R_IRQ_STATUS:
        return;     /* read only */
    case R_SLV_MEM_ADDR:
        s->slave = v;
        return;
    case R_SLV_MEM_DATA:
        acx_mem_set(s, s->slave, v);
        if (s->regs[R_SLV_MEM_CTL / 4] == AUTO_INCREMENT) {
            s->slave += 4;
        }
        return;
    case R_IRQ_ACK:
        s->irq &= ~v;
        return;
    case R_ECPU_CTL:
        if ((s->regs[r / 4] & 1) && !(v & 1)) {
            s->irq |= IRQ_FW_READY;
        }
        break;
    case R_INT_TRIGGER:
        if (v & BELL_COMMAND) {
            acx_command(s);
        }
        if (v & BELL_TX) {
            acx_transmit(s);
        }
        return;     /* the doorbell is a pulse */
    default:
        break;
    }
    if (r < ACX_NREGS) {
        s->regs[r / 4] = v;
    }
}

/* A window offset to the register it reaches: the pair's data word goes to
 * the register the pair names; under the bound, the offset itself. */
static bool acx_target(X51vAcx100State *s, uint32_t word, uint32_t *r)
{
    if (word == R_PAIR_DATA) {
        *r = s->pair;
        return true;
    }
    if (word < s->direct_below) {
        *r = word;
        return true;
    }
    return false;
}

static uint16_t acx_common_read(PCMCIACardState *card, uint32_t at)
{
    X51vAcx100State *s = X51V_ACX100(card);
    uint32_t word = at & ~3u, r;

    if (at & 2) {
        return s->read_latch >> 16;
    }
    if (word == R_PAIR_ADDR) {
        s->read_latch = s->pair;
    } else if (acx_target(s, word, &r)) {
        s->read_latch = acx_reg_read(s, r);
    } else {
        qemu_log_mask(LOG_GUEST_ERROR, "x51v-acx100: read at 0x%x past "
                      "the direct bound 0x%x\n", word, s->direct_below);
        s->read_latch = 0;
    }
    return s->read_latch & 0xFFFF;
}

static void acx_common_write(PCMCIACardState *card, uint32_t at,
                             uint16_t value)
{
    X51vAcx100State *s = X51V_ACX100(card);
    uint32_t word = at & ~3u, v, r;

    if (!(at & 2)) {
        s->write_low = value;
        return;
    }
    v = s->write_low | (uint32_t)value << 16;
    if (word == R_PAIR_ADDR) {
        s->pair = v;
    } else if (acx_target(s, word, &r)) {
        acx_reg_write(s, r, v);
    } else {
        qemu_log_mask(LOG_GUEST_ERROR, "x51v-acx100: write at 0x%x past "
                      "the direct bound 0x%x\n", word, s->direct_below);
    }
}

static uint8_t acx_attr_read(PCMCIACardState *card, uint32_t at)
{
    return 0;   /* the ACX100's CIS is not recorded yet */
}

static void acx_attr_write(PCMCIACardState *card, uint32_t at, uint8_t v)
{
}

static uint16_t acx_io_read(PCMCIACardState *card, uint32_t at)
{
    return 0;
}

static void acx_io_write(PCMCIACardState *card, uint32_t at, uint16_t v)
{
}

static int acx_attach(PCMCIACardState *card)
{
    return 0;
}

static int acx_detach(PCMCIACardState *card)
{
    return 0;
}

void x51v_acx100_power(PCMCIACardState *card, bool on)
{
    if (!on) {
        acx_power_on_state(X51V_ACX100(card));
    }
}

static void acx_realize(DeviceState *dev, Error **errp)
{
    X51vAcx100State *s = X51V_ACX100(dev);

    s->mem = g_malloc0(ACX_MEM_SIZE);
    s->beacon = timer_new_ns(QEMU_CLOCK_VIRTUAL, acx_beacon, s);
    s->air_have = 0;
    qemu_chr_fe_set_handlers(&s->air, acx_air_can_receive, acx_air_receive,
                             NULL, NULL, s, NULL, true);
    acx_power_on_state(s);
}

static void acx_reset(DeviceState *dev)
{
    acx_power_on_state(X51V_ACX100(dev));
}

static Property acx_properties[] = {
    DEFINE_PROP_UINT32("direct-below", X51vAcx100State, direct_below, 0x400),
    DEFINE_PROP_CHR("air", X51vAcx100State, air),
    DEFINE_PROP_END_OF_LIST(),
};

static void acx_class_init(ObjectClass *oc, void *data)
{
    PCMCIACardClass *pcc = PCMCIA_CARD_CLASS(oc);
    DeviceClass *dc = DEVICE_CLASS(oc);

    pcc->attach = acx_attach;
    pcc->detach = acx_detach;
    pcc->attr_read = acx_attr_read;
    pcc->attr_write = acx_attr_write;
    pcc->common_read = acx_common_read;
    pcc->common_write = acx_common_write;
    pcc->io_read = acx_io_read;
    pcc->io_write = acx_io_write;
    dc->realize = acx_realize;
    dc->reset = acx_reset;
    device_class_set_props(dc, acx_properties);
}

static const TypeInfo acx_info = {
    .name = TYPE_X51V_ACX100,
    .parent = TYPE_PCMCIA_CARD,
    .instance_size = sizeof(X51vAcx100State),
    .class_init = acx_class_init,
};

static void acx_register_types(void)
{
    type_register_static(&acx_info);
}

type_init(acx_register_types)
