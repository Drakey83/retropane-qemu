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
 * - Other registers hold what was written.
 *
 * Unpowered (the board's power bits and reset line: x51v.c) the socket
 * reads 0 as the PXA's floating bus does in this model; the chip loses
 * its state.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "hw/pcmcia.h"
#include "hw/qdev-properties.h"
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
#define IRQ_CMD_DONE        0x0200u
#define IRQ_FW_READY        0x4000u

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
};

static uint32_t acx_mem_word(X51vAcx100State *s, uint32_t at)
{
    return ldl_le_p(s->mem + (at & (ACX_MEM_SIZE - 4)));
}

static void acx_mem_set(X51vAcx100State *s, uint32_t at, uint32_t v)
{
    stl_le_p(s->mem + (at & (ACX_MEM_SIZE - 4)), v);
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
        if (v & 1) {
            acx_command(s);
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
    acx_power_on_state(s);
}

static void acx_reset(DeviceState *dev)
{
    acx_power_on_state(X51V_ACX100(dev));
}

static Property acx_properties[] = {
    DEFINE_PROP_UINT32("direct-below", X51vAcx100State, direct_below, 0x400),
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
