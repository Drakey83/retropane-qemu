/*
 * Dell Axim X51v built-in flash: an M-Systems DiskOnChip G3, for reading.
 *
 * Copyright (c) 2026 The RetroPane OS contributors
 *
 * This code is licensed under the GNU GPL v2 or later.
 *
 * Follows RetroPane's clean-room spec (retropane-os docs/hw/flash.md, read
 * from the code of Dell's driver, not yet seen on the device):
 *
 * - the register window 0x0800-0x1FFF of chip select 0; a read is of the
 *   register named in 0x101A last (its low bit apart);
 * - each chip wakes after a few normal modes given with their complement;
 * - a page is fetched for both planes (0x60 and three address bytes, twice,
 *   then 0x30) and given from 0 or 528 (0x05, the place in fours, 0xE0);
 * - the error correction's remainder and flag over a given sector.
 *
 * A command that writes, erases or isn't known, and a write to any other
 * register, KILLS the chip: every read is 0 until the machine starts again,
 * and it says so. RetroPane must never send one.
 *
 * What the pages hold is made up here: the factory's list of good blocks in
 * page 4 of block 0 (blocks 37 and 1200 bad), "CNAND" in block 2's first
 * page, "S4BB" in the spare bytes of blocks 100-1099. Block 8 reads with
 * two bits wrong and block 9 with six.
 */

#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"

#define TYPE_X51V_DOCG3 "x51v-docg3"
OBJECT_DECLARE_SIMPLE_TYPE(X51vDocg3State, X51V_DOCG3)

#define BASE        0x0800
#define CHIPS       4
#define CHIP_ID     0x0200
#define SECTOR      528
#define COVERED     520
#define CODE        7
#define WORD_BITS   ((COVERED + CODE) * 8)
/* The BCH code's generator, x^56 left out. */
#define GENERATOR   0x4274b322a225b3ULL
#define MASK56      ((1ULL << 56) - 1)

struct X51vDocg3State {
    SysBusDevice parent_obj;

    MemoryRegion mmio;
    uint16_t read_of;
    uint16_t mode;
    uint8_t chip;
    uint8_t waking;
    bool dead;
    uint8_t addr[8];
    uint8_t naddr;
    uint32_t page[2];
    uint8_t out[SECTOR];
    uint16_t at;
    uint8_t remainder[CODE];
};

static void die(X51vDocg3State *s, const char *what, unsigned v)
{
    if (!s->dead) {
        error_report("x51v-docg3: FLASH KILLED: %s 0x%x is not a read's",
                     what, v);
    }
    s->dead = true;
}

/* x^power over the code's generator. */
static uint64_t power_of(unsigned power)
{
    uint64_t r = 1;

    while (power--) {
        bool top = r >> 55 & 1;

        r = (r << 1) & MASK56;
        if (top) {
            r ^= GENERATOR;
        }
    }
    return r;
}

static void give(X51vDocg3State *s)
{
    unsigned odd = s->addr[0] == SECTOR / 4;
    uint32_t page = s->page[odd];
    unsigned block = page / 64, n = 0, i, k;
    uint64_t r = 0;
    /* in the page, in the spare bytes, in the code; then three more */
    static const uint16_t wrong[] = { 77, 4100, 4170, 9, 2222, 3333 };

    if (s->addr[0] != 0 && !odd) {
        die(s, "place", s->addr[0]);
        return;
    }
    memset(s->out, 0xff, sizeof(s->out));
    if (block == 0 && page % 64 == 4) {
        s->out[37 / 8] &= ~(1 << 37 % 8);
        s->out[1200 / 8] &= ~(1 << 1200 % 8);
    } else if (page % 64 == 0) {
        if (block == 2) {
            memcpy(s->out, "CNAND", 5);
        }
        if (block >= 100 && block < 1100) {
            memcpy(s->out + 512, "S4BB", 4);
        }
    }
    n = block == 8 ? 2 : block == 9 ? 6 : 0;
    for (i = 0; i < n; i++) {
        s->out[wrong[i] / 8] ^= 1 << wrong[i] % 8;
        r ^= power_of(WORD_BITS - 1 - wrong[i]);
    }
    memset(s->remainder, 0, sizeof(s->remainder));
    for (k = 0; k < 56; k++) {
        s->remainder[k / 8] |= (r >> (55 - k) & 1) << k % 8;
    }
    s->at = 0;
}

static uint64_t docg3_read(void *opaque, hwaddr offset, unsigned size)
{
    X51vDocg3State *s = opaque;
    unsigned at = offset + BASE;
    bool here = s->chip < CHIPS && !s->waking;
    unsigned k;

    if (s->dead) {
        return 0;
    }
    if ((s->read_of & ~1) != at) {
        warn_report("x51v-docg3: 0x%x read, 0x%x named", at, s->read_of);
        return 0;
    }
    switch (at) {
    case 0x0800:
        if (s->at + 1 >= SECTOR) {
            return 0xffff;
        }
        s->at += 2;
        return s->out[s->at - 2] | s->out[s->at - 1] << 8;
    case 0x1000:
        return here ? CHIP_ID : 0;
    case 0x1074:
        return here ? (uint16_t)~CHIP_ID : 0;
    case 0x100E:
    case 0x107C:
        return 0x80;
    case 0x1038:
        return 0x11;
    case 0x1042:
        for (k = 0; k < CODE; k++) {
            if (s->remainder[k]) {
                return 0x80;
            }
        }
        return 0;
    case 0x1048 ... 0x104E:
        k = at - 0x1048;
        return s->remainder[k] | (k + 1 < CODE ? s->remainder[k + 1] << 8 : 0);
    default:
        return 0;
    }
}

static void docg3_command(X51vDocg3State *s, unsigned c)
{
    switch (c) {
    case 0xFF:
    case 0x60:
    case 0x05:
        if (c != 0x60) {
            s->naddr = 0;
        }
        break;
    case 0x00:
    case 0xA2:
    case 0x22:
        break;
    case 0x30:
        if (s->naddr != 6) {
            die(s, "address bytes", s->naddr);
            break;
        }
        s->page[0] = s->addr[0] | s->addr[1] << 8 | s->addr[2] << 16;
        s->page[1] = s->addr[3] | s->addr[4] << 8 | s->addr[5] << 16;
        s->naddr = 0;
        break;
    case 0xE0:
        give(s);
        break;
    default:
        die(s, "command", c);
    }
}

static void docg3_write(void *opaque, hwaddr offset, uint64_t value,
                        unsigned size)
{
    X51vDocg3State *s = opaque;
    unsigned at = offset + BASE;

    if (s->dead) {
        return;
    }
    switch (at) {
    case 0x103E:    /* time */
    case 0x101E:    /* the data's end */
    case 0x1040:    /* error correction */
        break;
    case 0x100C:
        s->mode = value;
        break;
    case 0x1072:
        if (s->mode == 5 && value == 0xFA) {
            s->waking -= s->waking > 0;
        } else {
            die(s, "mode", s->mode);
        }
        break;
    case 0x100A:
        s->chip = value;
        break;
    case 0x101A:
        s->read_of = value;
        break;
    case 0x1032:
        switch (value) {
        case 0x00: case 0x05: case 0x09: case 0x0E: case 0x12:
            break;
        default:
            die(s, "sequence", value);
        }
        break;
    case 0x1034:
        docg3_command(s, value);
        break;
    case 0x1036:
        if (s->naddr < sizeof(s->addr)) {
            s->addr[s->naddr++] = value;
        }
        break;
    case 0x1038:
        if (value != 0x10) {
            die(s, "control", value);
        }
        break;
    default:
        die(s, "a write to", at);
    }
}

static const MemoryRegionOps docg3_ops = {
    .read = docg3_read,
    .write = docg3_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 2, .max_access_size = 2 },
};

static void docg3_reset(DeviceState *dev)
{
    X51vDocg3State *s = X51V_DOCG3(dev);

    s->read_of = s->mode = s->at = 0;
    s->chip = s->naddr = 0;
    s->waking = 6;
    s->dead = false;
    memset(s->out, 0xff, sizeof(s->out));
    memset(s->remainder, 0, sizeof(s->remainder));
}

static void docg3_init(Object *obj)
{
    X51vDocg3State *s = X51V_DOCG3(obj);

    memory_region_init_io(&s->mmio, obj, &docg3_ops, s, TYPE_X51V_DOCG3,
                          0x2000 - BASE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
}

static const VMStateDescription vmstate_docg3 = {
    .name = TYPE_X51V_DOCG3,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT16(read_of, X51vDocg3State),
        VMSTATE_UINT16(mode, X51vDocg3State),
        VMSTATE_UINT8(chip, X51vDocg3State),
        VMSTATE_UINT8(waking, X51vDocg3State),
        VMSTATE_BOOL(dead, X51vDocg3State),
        VMSTATE_UINT8_ARRAY(addr, X51vDocg3State, 8),
        VMSTATE_UINT8(naddr, X51vDocg3State),
        VMSTATE_UINT32_ARRAY(page, X51vDocg3State, 2),
        VMSTATE_UINT8_ARRAY(out, X51vDocg3State, SECTOR),
        VMSTATE_UINT16(at, X51vDocg3State),
        VMSTATE_UINT8_ARRAY(remainder, X51vDocg3State, CODE),
        VMSTATE_END_OF_LIST()
    },
};

static void docg3_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->reset = docg3_reset;
    dc->vmsd = &vmstate_docg3;
}

static const TypeInfo docg3_info = {
    .name = TYPE_X51V_DOCG3,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(X51vDocg3State),
    .instance_init = docg3_init,
    .class_init = docg3_class_init,
};

static void docg3_register_types(void)
{
    type_register_static(&docg3_info);
}

type_init(docg3_register_types)
