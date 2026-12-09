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
 * Not modelled: the baud change (the UART model has no line speed), TI's
 * sleep protocol, radio traffic.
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
        break;
    default:
        brf_complete(s, opcode, NULL, 0);
        break;
    }
}

static int brf_write(Chardev *chr, const uint8_t *buf, int len)
{
    Brf6150Chardev *s = CHARDEV_X51V_BRF6150(chr);
    int i;

    for (i = 0; i < len; i++) {
        uint8_t b = buf[i];

        if (s->cmd_n == 0 && b != 0x01) {
            continue;           /* only commands are answered */
        }
        s->cmd[s->cmd_n++] = b;
        if (s->cmd_n >= 4 && s->cmd_n == 4u + s->cmd[3]) {
            brf_command(s);
            s->cmd_n = 0;
        }
    }
    return len;
}

static void brf_open(Chardev *chr, ChardevBackend *backend,
                     bool *be_opened, Error **errp)
{
    Brf6150Chardev *s = CHARDEV_X51V_BRF6150(chr);

    s->pace = timer_new_ns(QEMU_CLOCK_VIRTUAL, brf_pace, s);
    *be_opened = true;
}

static void brf_finalize(Object *obj)
{
    Brf6150Chardev *s = CHARDEV_X51V_BRF6150(obj);

    if (s->pace) {
        timer_free(s->pace);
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
