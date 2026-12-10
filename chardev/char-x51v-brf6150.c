/*
 * The X51v's Bluetooth radio, a TI BRF6150, as a character device behind
 * the PXA270's BTUART: `-chardev x51v-brf6150,id=bt -serial ... -serial
 * chardev:bt` (the BTUART is the second serial port).
 *
 * What it models (retropane-os docs/hw/bluetooth.md, emulator.md):
 * - HCI over H4: each whole command packet (01, opcode, length, its
 *   parameters) answered with a Command Complete naming it, status 0.
 * - Read Local Version (0x1001): HCI 1.2, TI's manufacturer number (13)
 *   and LMP subversion 0x0DB0, which TI's naming reads as chip 3, version
 *   3.48: the script TIInit_3_3_48.bts, the one the X51v's ROM ships.
 * - Read BD_ADDR (0x1009): the address 00:52:50:42:54:01.
 * - The answers leave at the pace the UART takes them, a few bytes each
 *   tick of virtual time, never more than it can hold.
 * - Inquiry (0x0401): Command Status, then three devices in range, each
 *   an Inquiry Result with RSSI at its moment of virtual time (a keyboard
 *   at 0.3 s, -45 dBm; a headset at 0.8 s, -62; a phone at 1.5 s, -78),
 *   then Inquiry Complete when the inquiry's length has passed. Write
 *   Inquiry Mode (0x0C45) is taken. Inquiry Cancel (0x0402) ends it.
 * - Remote Name Request (0x0419): Command Status, then 0.1 s later the
 *   keyboard's and headset's names; the phone doesn't answer its page
 *   (status 0x04, page timeout, after 0.5 s): every path of a host's
 *   naming is met.
 * - TI's sleep protocol (HCILL, read from Dell's BTHCI.dll): once the
 *   radio's address has been read (the set-up done), 200 ms of virtual
 *   time with nothing said either way and no inquiry or name under way,
 *   the radio sends 0x30 (going to sleep) and sleeps when the host
 *   answers 0x31. Asleep, it answers the host's 0x32 with 0x33 and wakes;
 *   any other byte sent to it asleep is lost (counted), as a sleeping
 *   chip's UART would lose it.
 * - Hand-over (the X51v 2026-12-09, retropane-os R649): the radio Windows
 *   Mobile leaves answers nothing (every byte lost, counted) until its
 *   reset line (CPLD 0x18 bit 0, "bt-run") is pulled low and released;
 *   the reset clears its state (sleep off, any inquiry ended).
 * - The speed change (TI's 0xFF36): its Command Complete, then the next
 *   whole command is answered with HCI Hardware Error, code 0x06, never
 *   its own answer (the X51v 2026-12-09: the first command at the new
 *   speed is lost).
 * Not modelled: the baud change itself (the UART model has no line speed),
 * connections. Assumed: what turns sleep on (the ROM or a vendor
 * command; here the address read), the 200 ms.
 *
 * Copyright (c) 2026 RetroPane OS contributors.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "chardev/char.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_CHARDEV_X51V_BRF6150 "chardev-x51v-brf6150"
OBJECT_DECLARE_SIMPLE_TYPE(Brf6150Chardev, CHARDEV_X51V_BRF6150)

#define CMD_MAX     (4 + 255)
#define OUT_MAX     4096
#define PACE_NS     20000       /* a few bytes every 20 us */

struct Brf6150Chardev {
    Chardev parent;
    uint8_t cmd[CMD_MAX];
    unsigned cmd_n;
    uint8_t out[OUT_MAX];
    unsigned out_head, out_n;
    QEMUTimer *pace;
    uint32_t commands;
    /* the inquiry: the next device to answer (0-2), 3 its Complete, 4 none;
     * the name asked, its device (0-2) or -1 */
    QEMUTimer *later;
    /* HCILL: on once set up; going to sleep (0x30 sent), asleep; the
     * idle timer; bytes lost while asleep */
    QEMUTimer *idle;
    bool ll_on, ll_going, ll_asleep;
    uint32_t ll_lost;
    /* answering nothing until reset (hand-over, or the line low); the
     * reset line's level; a speed change just answered */
    bool held, line, speed_changed;
    uint32_t held_lost;
    int inq_next;
    int64_t inq_start, inq_end;
    int name_of;
};

/* The devices in range: address, class, clock offset, RSSI, when (ms
 * after the inquiry's start), name ("" never answers its page). */
static const struct {
    uint8_t addr[6];
    uint32_t class;
    uint16_t clock;
    int8_t rssi;
    unsigned at_ms;
    const char *name;
} brf_devices[3] = {
    { { 0x01, 0x4B, 0x42, 0x50, 0x52, 0x02 }, 0x002540, 0x1234, -45, 300,
      "RetroPane Keyboard" },
    { { 0x02, 0x48, 0x53, 0x50, 0x52, 0x02 }, 0x200404, 0x0ABC, -62, 800,
      "RetroPane Headset" },
    { { 0x03, 0x50, 0x48, 0x50, 0x52, 0x02 }, 0x5A020C, 0x0777, -78, 1500,
      "" },
};

static void brf_queue(Brf6150Chardev *s, const uint8_t *b, unsigned n)
{
    unsigned i;

    for (i = 0; i < n && s->out_n < OUT_MAX; i++) {
        s->out[(s->out_head + s->out_n) % OUT_MAX] = b[i];
        s->out_n++;
    }
    if (!timer_pending(s->pace)) {
        timer_mod(s->pace, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + PACE_NS);
    }
}

static void brf_pace(void *opaque)
{
    Brf6150Chardev *s = opaque;
    Chardev *chr = CHARDEV(s);
    uint8_t b[16];
    int room = qemu_chr_be_can_write(chr);
    unsigned n = 0;

    while (n < sizeof(b) && n < (unsigned)MAX(room, 0) && s->out_n) {
        b[n++] = s->out[s->out_head];
        s->out_head = (s->out_head + 1) % OUT_MAX;
        s->out_n--;
    }
    if (n) {
        qemu_chr_be_write(chr, b, n);
    }
    if (s->out_n) {
        timer_mod(s->pace, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + PACE_NS);
    }
}

/* Command Complete for `opcode`, status 0, then `ret` (its return
 * parameters after the status). */
static void brf_complete(Brf6150Chardev *s, uint16_t opcode,
                         const uint8_t *ret, unsigned n)
{
    uint8_t e[3 + 4 + 32];

    e[0] = 0x04;
    e[1] = 0x0E;
    e[2] = 4 + n;
    e[3] = 1;                   /* one command may follow */
    e[4] = opcode & 0xFF;
    e[5] = opcode >> 8;
    e[6] = 0;
    memcpy(e + 7, ret, n);
    brf_queue(s, e, 7 + n);
}

/* Command Status for `opcode`, status 0. */
static void brf_status(Brf6150Chardev *s, uint16_t opcode)
{
    uint8_t e[7] = { 0x04, 0x0F, 4, 0, 1, opcode & 0xFF, opcode >> 8 };

    brf_queue(s, e, sizeof(e));
}

static void brf_later_at(Brf6150Chardev *s, int64_t ns)
{
    timer_mod(s->later, ns);
}

/* The inquiry's next answer, or a name's. */
static void brf_later(void *opaque)
{
    Brf6150Chardev *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (s->name_of >= 0) {
        int k = s->name_of;
        uint8_t e[3 + 1 + 6 + 248];

        memset(e, 0, sizeof(e));
        e[0] = 0x04;
        e[1] = 0x07;
        e[2] = 1 + 6 + 248;
        e[3] = brf_devices[k].name[0] ? 0x00 : 0x04;
        memcpy(e + 4, brf_devices[k].addr, 6);
        memcpy(e + 10, brf_devices[k].name, strlen(brf_devices[k].name));
        brf_queue(s, e, sizeof(e));
        s->name_of = -1;
    }
    if (s->inq_next < 3 && now >= s->inq_start
        + (int64_t)brf_devices[s->inq_next].at_ms * 1000000) {
        int k = s->inq_next++;
        uint8_t e[3 + 1 + 14];

        e[0] = 0x04;
        e[1] = 0x22;
        e[2] = 15;
        e[3] = 1;
        memcpy(e + 4, brf_devices[k].addr, 6);
        e[10] = 1;              /* page scan repetition mode R1 */
        e[11] = 0;
        e[12] = brf_devices[k].class & 0xFF;
        e[13] = (brf_devices[k].class >> 8) & 0xFF;
        e[14] = brf_devices[k].class >> 16;
        e[15] = brf_devices[k].clock & 0xFF;
        e[16] = brf_devices[k].clock >> 8;
        e[17] = (uint8_t)brf_devices[k].rssi;
        brf_queue(s, e, sizeof(e));
    } else if (s->inq_next == 3 && now >= s->inq_end) {
        uint8_t e[4] = { 0x04, 0x01, 1, 0 };

        brf_queue(s, e, sizeof(e));
        s->inq_next = 4;
    }
    if (s->inq_next < 3) {
        brf_later_at(s, s->inq_start
                     + (int64_t)brf_devices[s->inq_next].at_ms * 1000000);
    } else if (s->inq_next == 3) {
        brf_later_at(s, s->inq_end);
    }
}

/* Something was said: the radio stays awake another 200 ms. */
static void brf_busy(Brf6150Chardev *s)
{
    if (s->ll_on && !s->ll_asleep) {
        timer_mod(s->idle, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 200000000LL);
    }
}

static void brf_idle(void *opaque)
{
    Brf6150Chardev *s = opaque;
    uint8_t b = 0x30;

    if (s->ll_asleep || s->ll_going || s->inq_next < 4 || s->name_of >= 0
        || s->out_n > 0 || s->cmd_n > 0) {
        brf_busy(s);
        return;
    }
    s->ll_going = true;
    brf_queue(s, &b, 1);
}

static void brf_command(Brf6150Chardev *s)
{
    static const uint8_t version[] = {
        0x02, 0x00, 0x00,       /* HCI 1.2, revision 0 */
        0x02,                   /* LMP 1.2 */
        0x0D, 0x00,             /* Texas Instruments */
        0xB0, 0x0D,             /* LMP subversion: 3, 3.48 */
    };
    static const uint8_t addr[] = { 0x01, 0x54, 0x42, 0x50, 0x52, 0x00 };
    uint16_t opcode = s->cmd[1] | s->cmd[2] << 8;

    s->commands++;
    qemu_log_mask(LOG_UNIMP, "x51v-brf6150: command 0x%04x (%u), %u bytes\n",
                  opcode, s->commands, s->cmd[3]);
    switch (opcode) {
    case 0x1001:
        brf_complete(s, opcode, version, sizeof(version));
        break;
    case 0x1009:
        brf_complete(s, opcode, addr, sizeof(addr));
        s->ll_on = true;
        brf_busy(s);
        break;
    case 0xFF36:                /* TI's speed change */
        brf_complete(s, opcode, NULL, 0);
        s->speed_changed = true;
        break;
    case 0x0401:                /* Inquiry: LAP, length, responses */
        brf_status(s, opcode);
        s->inq_start = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        s->inq_end = s->inq_start
            + (int64_t)(s->cmd[3] >= 4 ? s->cmd[7] : 1) * 1280000000LL;
        s->inq_next = 0;
        brf_later_at(s, s->inq_start + brf_devices[0].at_ms * 1000000LL);
        break;
    case 0x0402:                /* Inquiry Cancel */
        s->inq_next = 4;
        brf_complete(s, opcode, NULL, 0);
        break;
    case 0x0419: {              /* Remote Name Request */
        int k;

        brf_status(s, opcode);
        s->name_of = -1;
        for (k = 0; k < 3 && s->cmd[3] >= 6; k++) {
            if (!memcmp(s->cmd + 4, brf_devices[k].addr, 6)) {
                s->name_of = k;
            }
        }
        if (s->name_of >= 0) {
            brf_later_at(s, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)
                         + (brf_devices[s->name_of].name[0] ? 100 : 500)
                         * 1000000LL);
        }
        break;
    }
    default:
        brf_complete(s, opcode, NULL, 0);
        break;
    }
}

static int brf_write(Chardev *chr, const uint8_t *buf, int len)
{
    Brf6150Chardev *s = CHARDEV_X51V_BRF6150(chr);
    int i;

    if (s->held) {
        s->held_lost += len;
        return len;
    }
    for (i = 0; i < len; i++) {
        uint8_t b = buf[i];

        if (s->cmd_n == 0 && b >= 0x30 && b <= 0x33) {
            if (b == 0x31 && s->ll_going) {
                s->ll_going = false;
                s->ll_asleep = true;
            } else if (b == 0x32 && s->ll_asleep) {
                uint8_t a = 0x33;

                s->ll_asleep = false;
                brf_queue(s, &a, 1);
                brf_busy(s);
            }
            continue;
        }
        if (s->ll_asleep) {
            s->ll_lost++;
            continue;
        }
        brf_busy(s);
        if (s->cmd_n == 0 && b != 0x01) {
            continue;           /* only commands are answered */
        }
        s->cmd[s->cmd_n++] = b;
        if (s->cmd_n >= 4 && s->cmd_n == 4u + s->cmd[3]) {
            if (s->speed_changed) {
                static const uint8_t err[] = { 0x04, 0x10, 0x01, 0x06 };

                s->speed_changed = false;
                qemu_log_mask(LOG_UNIMP, "x51v-brf6150: the first command "
                              "after the speed change lost: Hardware Error "
                              "0x06\n");
                brf_queue(s, err, sizeof(err));
            } else {
                brf_command(s);
            }
            s->cmd_n = 0;
        }
    }
    return len;
}

/* The open model, for the reset line (one radio on the board). */
static Brf6150Chardev *brf_board;

void x51v_brf6150_reset_line(bool running);
void x51v_brf6150_reset_line(bool running)
{
    Brf6150Chardev *s = brf_board;

    if (!s) {
        return;
    }
    if (!running) {
        /* in reset: its state gone */
        s->held = true;
        s->ll_on = s->ll_going = s->ll_asleep = false;
        s->speed_changed = false;
        s->cmd_n = 0;
        s->inq_next = 4;
        s->name_of = -1;
        timer_del(s->later);
        timer_del(s->idle);
    } else if (!s->line) {
        s->held = false;
        qemu_log_mask(LOG_UNIMP, "x51v-brf6150: out of reset (%u bytes "
                      "lost before)\n", s->held_lost);
    }
    s->line = running;
}

static void brf_open(Chardev *chr, ChardevBackend *backend,
                     bool *be_opened, Error **errp)
{
    Brf6150Chardev *s = CHARDEV_X51V_BRF6150(chr);

    /* Windows Mobile's radio: line high, answering nothing until reset */
    s->held = true;
    s->line = true;
    brf_board = s;

    s->pace = timer_new_ns(QEMU_CLOCK_VIRTUAL, brf_pace, s);
    s->later = timer_new_ns(QEMU_CLOCK_VIRTUAL, brf_later, s);
    s->idle = timer_new_ns(QEMU_CLOCK_VIRTUAL, brf_idle, s);
    s->inq_next = 4;
    s->name_of = -1;
    *be_opened = true;
}

static void brf_finalize(Object *obj)
{
    Brf6150Chardev *s = CHARDEV_X51V_BRF6150(obj);

    if (brf_board == s) {
        brf_board = NULL;
    }
    if (s->pace) {
        timer_free(s->pace);
    }
    if (s->later) {
        timer_free(s->later);
    }
    if (s->idle) {
        timer_free(s->idle);
    }
}

static void brf_class_init(ObjectClass *oc, void *data)
{
    ChardevClass *cc = CHARDEV_CLASS(oc);

    cc->open = brf_open;
    cc->chr_write = brf_write;
}

static const TypeInfo brf_type_info = {
    .name = TYPE_CHARDEV_X51V_BRF6150,
    .parent = TYPE_CHARDEV,
    .instance_size = sizeof(Brf6150Chardev),
    .instance_finalize = brf_finalize,
    .class_init = brf_class_init,
};

static void brf_register_types(void)
{
    type_register_static(&brf_type_info);
}

type_init(brf_register_types);
