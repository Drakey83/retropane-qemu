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
 * - Connections (retropane-os P-S3): see "Connections" below.
 * Not modelled: the baud change itself (the UART model has no line speed),
 * more than one connection, SCO. Assumed: what turns sleep on (the ROM or a vendor
 * command; here the address read), the 200 ms.
 *
 * Copyright (c) 2026 RetroPane OS contributors.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>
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

/* An L2CAP channel on the device's side. */
typedef struct {
    uint16_t psm, ours, theirs;
    bool up, conf_in, conf_out;
    bool media;                 /* AVDTP's second channel */
} BrfChan;

/* One connection: its device (-1 none) and handle, encrypted, the key
 * kept, the frame put back together, the device's channels and signalling
 * id, its script (-1 not started). Device 1 (the headset) has the second,
 * every other device the first. */
typedef struct {
    int conn;
    uint16_t handle;
    bool incoming, enc, keyed, boot;
    uint8_t key[16];
    uint8_t frame[1024];
    unsigned frame_n;
    BrfChan ch[4];
    uint8_t sig_id;
    int script;
} BrfLink;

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
    /* the radio woke the host (0x32 sent), waiting for its 0x33 */
    bool ll_waking;
    /* device 0 is a game controller (the chardev's id "btpad") */
    bool pad;
    /* device 0 is a bonded keyboard (the chardev's id "btbond"), or a
     * bonded controller ("btpadbond"), that pages the host once page scan
     * is on */
    bool bond;
    /* a bonded controller and a bonded headset at once ("bthspad",
     * retropane-os R804, R812): the headset calls the host as soon as page
     * scan is on, as the Astro A50 does when switched on (os-0038), though
     * the host may be calling it; the controller 6 s later. The headset
     * opens its own AVDTP channel and refuses the host's. */
    bool two;
    /* the host's page of the headset waits for the headset's own call */
    bool crossed, called;
    QEMUTimer *hpage;
    /* AVRCP with absolute volume ("bthspad", "bthsvol"): the headset opens
     * its channel once the sound starts, keeps 16 levels of its own, and
     * answers a set with the one it took */
    bool rc;
    uint8_t rc_watch, rc_level;
    bool rc_watched;
    uint32_t rc_sets;
    /* pages the headset has let pass unanswered since the emulator started
     * (it misses the first, as the Astro A50 did: retropane-os
     * bta2dp-0023, found by inquiry, then page timeout 0x04) */
    unsigned head_missed;
    QEMUTimer *page;
    /* the connections, and the one the event in hand is about */
    BrfLink link[2], *l;
    /* the host's ACL packet being read (from its 0x02) */
    uint8_t acl[5 + 1024];
    unsigned acl_n;
    /* the first device's script's timer; counts */
    QEMUTimer *play;
    /* A2DP: streaming, and what the headset heard */
    bool streaming;
    bool opened;                /* AVDTP's open taken: media may come */
    uint32_t media_packets, media_frames, media_bad, media_bytes;
    uint32_t acl_packets, echoes;
    /* HFP (retropane-os P-S5), the headset as the hands-free unit: RFCOMM's
     * session and its channel's DLCI, the credits the host gave, our MSC
     * sent, the AT script's step and the answer line read so far */
    bool rf_open, rf_msc;
    uint8_t rf_dlci;
    unsigned rf_credits;
    int hf_step;
    bool hsp;                   /* the headset has the Headset profile only */
    char hf_line[128];
    unsigned hf_n;
    /* the voice link: up; the host's SCO packet being read (from its
     * 0x03); what the headset heard and its microphone's phase and level */
    bool sco_up;
    uint8_t sco[3 + 255];
    unsigned sco_n;
    uint32_t sco_packets, sco_samples, mic_phase, mic_level;
    uint64_t sco_sq;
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

    if (s->ll_asleep) {
        if (!s->ll_waking && room > 0) {
            uint8_t w = 0x32;

            s->ll_waking = true;
            qemu_chr_be_write(chr, &w, 1);
        }
        if (!s->ll_waking) {
            timer_mod(s->pace, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + PACE_NS);
        }
        return;
    }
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


/*
 * Connections (retropane-os ADR-0033 P-S3 and P-S4, rp-bthid and
 * rp-bta2dp): device 0 (the keyboard, or with the chardev's id "btpad" a
 * game controller) and device 1 (the headset) answer their page; the
 * phone times out. Legacy pairing: no key kept, so a PIN is asked; the
 * keyboard takes any 16 digits (its user types what the host shows), the
 * controller its fixed "1234" (a generic one's; a host tries the common
 * PINs in turn) and the headset its fixed "0000". The headset is an
 * A2DP sink: SDP's AudioSink record (AVDTP on PSM 0x19), AVDTP's
 * discover, capabilities (SBC, everything, bitpool 2-53), configuration,
 * open, start, suspend, close and abort accepted, and the media packets
 * counted (RTP, then SBC frames each checked for its sync word). Then encryption,
 * L2CAP's channels (connect, configure both ways, disconnect, echo),
 * an SDP record holding a HID report descriptor, HIDP's SET_PROTOCOL
 * answered, and once both HID channels are open a short script of input
 * reports. The device's frames go to the host in ACL pieces of 100
 * bytes (reassembly met); each host ACL packet is counted back with
 * Number Of Completed Packets. Asleep (HCILL), the radio wakes the host
 * with 0x32 before anything it has to send.
 * Assumed: the buffer sizes Read Buffer Size gives (339 bytes, 8).
 *
 * A bonded keyboard (the chardev's id "btbond"; retropane-os R667, the
 * OS's Bluetooth input): device 0 already paired, its link key
 * BRF_BOND_KEY kept on both sides (through the radio's reset: the key is
 * the keyboard's). Once the host turns page scan on (Write_Scan_Enable
 * with bit 1), the keyboard pages it 0.5 s later: Connection Request;
 * Accept gives Connection Complete, Reject a failed one with its reason.
 * The host authenticates with the kept key (Link Key Request Reply,
 * compared) and encrypts; then the keyboard opens HID's control channel
 * and, once that is configured both ways, the interrupt channel, as a
 * HID device does on reconnecting (the host answers its Connection
 * Requests). Its script: the Windows key, Down 24 times and Enter, each
 * pressed and let go (the shell's Start menu's last entry, "Back to
 * loader" in test images).
 *
 * A bonded controller (the chardev's id "btpadbond"; retropane-os R670,
 * the OS's controller list): the same reconnect, the controller's own
 * reports: button 3, the stick down 24 times, button 1, each let go. In
 * the PS4's button order button 3 is Back and button 1 nothing, so only a
 * host that maps the controller through its list (button 3 Start, button
 * 1 A) reaches "Back to loader".
 */
#define CONN_HANDLE 0x0010
#define SCO_HANDLE  0x0020
#define ACL_LEN     339
#define ACL_NUM     8
#define DEV_PIECE   100
/* the bonded keyboard's link key */
static const uint8_t BRF_BOND_KEY[16] = {
    0x52, 0x65, 0x74, 0x72, 0x6F, 0x50, 0x61, 0x6E,
    0x65, 0x42, 0x6F, 0x6E, 0x64, 0x4B, 0x65, 0x79,
};
/* its script: the Windows key, Down x 24, Enter, each with its release */
#define BOND_DOWNS  24
#define BOND_REPORTS (2 + 2 * BOND_DOWNS + 2)

static uint16_t brf_le16(const uint8_t *p)
{
    return p[0] | p[1] << 8;
}

static uint32_t brf_class(Brf6150Chardev *s, int k)
{
    return (k == 0 && s->pad) ? 0x002508 : brf_devices[k].class;
}

static const char *brf_name(Brf6150Chardev *s, int k)
{
    return (k == 0 && s->pad) ? "RetroPane Controller" : brf_devices[k].name;
}

/* A HID gamepad: report 1, X and Y (8 bits), 14 buttons, 2 bits pad. */
static const uint8_t brf_pad_desc[] = {
    0x05, 0x01, 0x09, 0x05, 0xA1, 0x01, 0x85, 0x01,
    0x09, 0x30, 0x09, 0x31, 0x15, 0x00, 0x26, 0xFF, 0x00,
    0x75, 0x08, 0x95, 0x02, 0x81, 0x02,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x0E, 0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x0E, 0x81, 0x02,
    0x75, 0x01, 0x95, 0x02, 0x81, 0x03, 0xC0,
};

/* The scripts: a keyboard's boot reports ("hi", Enter, Esc, each key
 * then nothing held), a controller's (button 1, the stick right, button
 * 2, each let go). */
static const uint8_t brf_kb_script[][8] = {
    { 0, 0, 0x0B }, { 0 }, { 0, 0, 0x0C }, { 0 },
    { 0, 0, 0x28 }, { 0 }, { 0, 0, 0x29 }, { 0 },
};
static const uint8_t brf_pad_script[][5] = {
    { 1, 0x80, 0x80, 0, 0 }, { 1, 0x80, 0x80, 1, 0 }, { 1, 0x80, 0x80, 0, 0 },
    { 1, 0xFF, 0x80, 0, 0 }, { 1, 0x80, 0x80, 0, 0 }, { 1, 0x80, 0x80, 2, 0 },
    { 1, 0x80, 0x80, 0, 0 },
};

static void brf_event(Brf6150Chardev *s, uint8_t code, const uint8_t *p,
                      unsigned n)
{
    uint8_t e[3 + 32];

    e[0] = 0x04;
    e[1] = code;
    e[2] = n;
    memcpy(e + 3, p, n);
    brf_queue(s, e, 3 + n);
}

/* The connection of `handle` taken in hand; false when none has it. */
static bool brf_by_handle(Brf6150Chardev *s, uint16_t handle)
{
    int i;

    for (i = 0; i < 2; i++) {
        if (s->link[i].conn >= 0 && s->link[i].handle == (handle & 0x0FFF)) {
            s->l = &s->link[i];
            return true;
        }
    }
    return false;
}

/* The connection `addr`'s device has, or would have, taken in hand: its
 * number, 3 for no device here. */
static int brf_by_addr(Brf6150Chardev *s, const uint8_t *addr)
{
    int k;

    for (k = 0; k < 3 && memcmp(addr, brf_devices[k].addr, 6); k++) {
    }
    s->l = &s->link[k == 1];
    return k;
}

/* One L2CAP frame from the device, in ACL pieces. */
static void brf_frame(Brf6150Chardev *s, uint16_t cid, const uint8_t *p,
                      unsigned n)
{
    uint8_t f[4 + 1024];
    unsigned total = 4 + n, off = 0;

    if (n > 1024) {
        return;
    }
    f[0] = n;
    f[1] = n >> 8;
    f[2] = cid;
    f[3] = cid >> 8;
    memcpy(f + 4, p, n);
    while (off < total) {
        unsigned k = MIN(DEV_PIECE, total - off);
        uint16_t hf = s->l->handle | ((off == 0 ? 2 : 1) << 12);
        uint8_t a[5 + DEV_PIECE];

        a[0] = 0x02;
        a[1] = hf & 0xFF;
        a[2] = hf >> 8;
        a[3] = k;
        a[4] = 0;
        memcpy(a + 5, f + off, k);
        brf_queue(s, a, 5 + k);
        off += k;
    }
}

static void brf_sig(Brf6150Chardev *s, uint8_t code, uint8_t id,
                    const uint8_t *d, unsigned n)
{
    uint8_t c[4 + 1000];

    if (n > 1000) {
        return;
    }
    c[0] = code;
    c[1] = id;
    c[2] = n;
    c[3] = n >> 8;
    memcpy(c + 4, d, n);
    brf_frame(s, 0x0001, c, 4 + n);
}

static BrfChan *brf_chan(Brf6150Chardev *s, uint16_t ours)
{
    int i;

    for (i = 0; i < 4; i++) {
        if (s->l->ch[i].up && s->l->ch[i].ours == ours) {
            return &s->l->ch[i];
        }
    }
    return NULL;
}

static BrfChan *brf_chan_psm(Brf6150Chardev *s, uint16_t psm)
{
    int i;

    for (i = 0; i < 4; i++) {
        if (s->l->ch[i].up && s->l->ch[i].psm == psm) {
            return &s->l->ch[i];
        }
    }
    return NULL;
}

static void brf_drop(Brf6150Chardev *s)
{
    if (s->l == &s->link[0]) {
        timer_del(s->play);
        goto link;
    }
    s->rc_watched = false;
    s->opened = false;
    if (s->media_packets) {
        qemu_log_mask(LOG_UNIMP, "x51v-brf6150: the headset heard %u media "
                      "packets, %u SBC frames (%u bad), %u bytes\n",
                      s->media_packets, s->media_frames, s->media_bad,
                      s->media_bytes);
    }
    if (s->sco_packets) {
        qemu_log_mask(LOG_UNIMP, "x51v-brf6150: the headset heard %u voice "
                      "packets, %u samples, RMS %u\n", s->sco_packets,
                      s->sco_samples, (unsigned)sqrt((double)s->sco_sq
                                                     / s->sco_samples));
    }
    s->sco_up = false;
    s->sco_n = 0;
    s->sco_packets = s->sco_samples = s->mic_phase = s->mic_level = 0;
    s->sco_sq = 0;
    s->rf_open = s->rf_msc = false;
    s->rf_dlci = 0;
    s->rf_credits = 0;
    s->hf_step = 0;
    s->hf_n = 0;
    s->media_packets = s->media_frames = s->media_bad = s->media_bytes = 0;
    s->streaming = false;
link:
    s->l->conn = -1;
    s->l->incoming = false;
    s->l->enc = false;
    s->l->boot = false;
    s->l->script = -1;
    s->l->frame_n = 0;
    memset(s->l->ch, 0, sizeof(s->l->ch));
}

/* A link made with device `k`, its handle the first free one. */
static void brf_join(Brf6150Chardev *s, int k, bool incoming)
{
    BrfLink *other = &s->link[s->l == &s->link[0]];

    brf_drop(s);
    s->l->conn = k;
    s->l->incoming = incoming;
    s->l->handle = CONN_HANDLE + (other->conn >= 0
                                  && other->handle == CONN_HANDLE);
}

/* The bonded keyboard opens `psm` (an L2CAP Connection Request). */
static void brf_open_chan(Brf6150Chardev *s, uint16_t psm)
{
    uint8_t a[4];
    BrfChan *c;
    int i;

    for (i = 0; i < 4 && s->l->ch[i].up; i++) {
    }
    if (i == 4) {
        return;
    }
    c = &s->l->ch[i];
    memset(c, 0, sizeof(*c));
    c->up = true;
    c->psm = psm;
    c->ours = 0x0040 + i;
    a[0] = psm & 0xFF;
    a[1] = psm >> 8;
    a[2] = c->ours & 0xFF;
    a[3] = c->ours >> 8;
    brf_sig(s, 0x02, ++s->l->sig_id, a, 4);
}

/* A reconnecting keyboard: the control channel first, the interrupt
 * channel once the control channel is configured both ways. */
static void brf_next_chan(Brf6150Chardev *s)
{
    BrfChan *c = brf_chan_psm(s, 0x11);

    if (!s->l->incoming || !s->l->enc) {
        return;
    }
    if (s->l->conn == 1) {
        /* the headset opens AVDTP's signalling itself, and says nothing on
         * it: the host is to begin */
        if (!brf_chan_psm(s, 0x19)) {
            brf_open_chan(s, 0x19);
        }
        return;
    }
    if (!c) {
        brf_open_chan(s, 0x11);
    } else if (c->conf_in && c->conf_out && !brf_chan_psm(s, 0x13)) {
        brf_open_chan(s, 0x13);
    }
}

/* The bonded keyboard pages the host. */
static void brf_page(void *opaque)
{
    Brf6150Chardev *s = opaque;
    uint8_t e[10];

    s->l = &s->link[0];
    if (!s->bond || s->l->conn >= 0 || s->held) {
        return;
    }
    memcpy(e, brf_devices[0].addr, 6);
    e[6] = brf_class(s, 0) & 0xFF;
    e[7] = (brf_class(s, 0) >> 8) & 0xFF;
    e[8] = brf_class(s, 0) >> 16;
    e[9] = 1;                   /* ACL */
    qemu_log_mask(LOG_UNIMP, "x51v-brf6150: the bonded keyboard pages the "
                  "host\n");
    brf_event(s, 0x04, e, 10);
}

/* The bonded headset calls the host. */
static void brf_hpage(void *opaque)
{
    Brf6150Chardev *s = opaque;
    uint8_t e[10];

    if (s->link[1].conn >= 0 || s->held) {
        return;
    }
    s->called = true;
    memcpy(e, brf_devices[1].addr, 6);
    e[6] = brf_class(s, 1) & 0xFF;
    e[7] = (brf_class(s, 1) >> 8) & 0xFF;
    e[8] = brf_class(s, 1) >> 16;
    e[9] = 1;                   /* ACL */
    qemu_log_mask(LOG_UNIMP, "x51v-brf6150: the bonded headset calls the "
                  "host%s\n", s->crossed ? ", which is calling it" : "");
    brf_event(s, 0x04, e, 10);
}

/* Both HID channels open (and a keyboard switched to boot): the script. */
static void brf_ready(Brf6150Chardev *s)
{
    BrfChan *c = brf_chan_psm(s, 0x11), *i = brf_chan_psm(s, 0x13);

    if (s->l->script >= 0 || !c || !i || !c->conf_in || !c->conf_out
        || !i->conf_in || !i->conf_out || (!s->pad && !s->l->boot)) {
        return;
    }
    s->l->script = 0;
    timer_mod(s->play, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 300000000LL);
}

static void brf_play(void *opaque)
{
    Brf6150Chardev *s = opaque;
    BrfChan *i = (s->l = &s->link[0], brf_chan_psm(s, 0x13));
    uint8_t r[1 + 8];
    int n = s->bond ? BOND_REPORTS
        : s->pad ? ARRAY_SIZE(brf_pad_script) : ARRAY_SIZE(brf_kb_script);

    if (!i || s->l->script < 0 || s->l->script >= n) {
        return;
    }
    r[0] = 0xA1;
    if (s->bond && !s->pad) {
        int k = s->l->script;

        memset(r + 1, 0, 8);
        if (k == 0) {
            r[1] = 0x08;        /* left GUI: the Windows key */
        } else if (k % 2 == 0 && k < 2 + 2 * BOND_DOWNS) {
            r[3] = 0x51;        /* Down */
        } else if (k == 2 + 2 * BOND_DOWNS) {
            r[3] = 0x28;        /* Enter */
        }
        brf_frame(s, i->theirs, r, 9);
    } else if (s->pad && s->bond) {
        int k = s->l->script;

        /* report 1, the stick centred, no button held */
        r[1] = 1;
        r[2] = r[3] = 0x80;
        r[4] = r[5] = 0;
        if (k == 0) {
            r[4] = 0x04;        /* button 3 */
        } else if (k % 2 == 0 && k < 2 + 2 * BOND_DOWNS) {
            r[3] = 0xFF;        /* the stick down */
        } else if (k == 2 + 2 * BOND_DOWNS) {
            r[4] = 0x01;        /* button 1 */
        }
        brf_frame(s, i->theirs, r, 6);
    } else if (s->pad) {
        memcpy(r + 1, brf_pad_script[s->l->script], 5);
        brf_frame(s, i->theirs, r, 6);
    } else {
        memcpy(r + 1, brf_kb_script[s->l->script], 8);
        brf_frame(s, i->theirs, r, 9);
    }
    s->l->script++;
    if (s->l->script < n) {
        timer_mod(s->play, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)
                  + 150000000LL);
    }
}

/* SDP: a ServiceSearchAttributeRequest answered with the record its UUID
 * asks for: the headset's sink or hands-free record, the controller's
 * Device ID record (0x1200) or else its HID record. */
static void brf_sdp(Brf6150Chardev *s, BrfChan *c, const uint8_t *p,
                    unsigned n)
{
    static const uint8_t head[] = {
        0x09, 0x00, 0x01, 0x35, 0x03, 0x19, 0x11, 0x24,
        0x09, 0x00, 0x04, 0x35, 0x0D, 0x35, 0x06, 0x19, 0x01, 0x00,
        0x09, 0x00, 0x11, 0x35, 0x03, 0x19, 0x00, 0x11,
    };
    static const uint8_t sink[] = {
        0x09, 0x00, 0x01, 0x35, 0x03, 0x19, 0x11, 0x0B,
        0x09, 0x00, 0x04, 0x35, 0x10, 0x35, 0x06, 0x19, 0x01, 0x00,
        0x09, 0x00, 0x19, 0x35, 0x06, 0x19, 0x00, 0x19, 0x09, 0x01, 0x03,
    };
    uint8_t rec[160], rsp[200];
    unsigned d = sizeof(brf_pad_desc), r = 0, l;

    if (n < 5 || p[0] != 0x06) {
        return;
    }
    if (s->l->conn == 1 && s->hsp && n >= 10 && p[5] == 0x35 && p[7] == 0x19
        && p[8] == 0x11 && p[9] == 0x1E) {
        /* an HSP-only headset: no Handsfree record, an empty list */
        rsp[0] = 0x07;
        rsp[1] = p[1];
        rsp[2] = p[2];
        rsp[3] = 0;
        rsp[4] = 5;
        rsp[5] = 0;
        rsp[6] = 2;
        rsp[7] = 0x35;
        rsp[8] = 0;
        rsp[9] = 0;
        brf_frame(s, c->theirs, rsp, 10);
        return;
    }
    if (s->l->conn == 1 && n >= 10 && p[5] == 0x35 && p[7] == 0x19
        && p[8] == 0x11 && (p[9] == 0x1E || p[9] == 0x08)) {
        /* Handsfree: ((L2CAP), (RFCOMM, channel 1)) */
        static const uint8_t hf[] = {
            0x09, 0x00, 0x01, 0x35, 0x03, 0x19, 0x11, 0x1E,
            0x09, 0x00, 0x04, 0x35, 0x0C, 0x35, 0x03, 0x19, 0x01, 0x00,
            0x35, 0x05, 0x19, 0x00, 0x03, 0x08, 0x01,
        };

        memcpy(rec, hf, sizeof(hf));
        rec[7] = p[9];          /* Handsfree 0x111E or Headset 0x1108 */
        r = sizeof(hf);
        goto send;
    }
    if (s->pad && n >= 10 && p[5] == 0x35 && p[7] == 0x19
        && p[8] == 0x12 && p[9] == 0x00) {
        /* Device ID: vendor 0x5250, product 0x4B01 (RetroPane's own IDs:
         * the check's controller list names it) */
        static const uint8_t pnp[] = {
            0x09, 0x00, 0x01, 0x35, 0x03, 0x19, 0x12, 0x00,
            0x09, 0x02, 0x01, 0x09, 0x52, 0x50,
            0x09, 0x02, 0x02, 0x09, 0x4B, 0x01,
        };

        memcpy(rec, pnp, sizeof(pnp));
        r = sizeof(pnp);
        goto send;
    }
    if (s->l->conn == 1) {
        memcpy(rec, sink, sizeof(sink));
        r = sizeof(sink);
        goto send;
    }
    memcpy(rec, head, sizeof(head));
    r = sizeof(head);
    rec[r++] = 0x09;
    rec[r++] = 0x02;
    rec[r++] = 0x06;
    rec[r++] = 0x35;
    rec[r++] = d + 6;
    rec[r++] = 0x35;
    rec[r++] = d + 4;
    rec[r++] = 0x08;
    rec[r++] = 0x22;
    rec[r++] = 0x25;
    rec[r++] = d;
    memcpy(rec + r, brf_pad_desc, d);
    r += d;
send:
    /* the lists: a sequence of one record */
    l = 4 + r;
    rsp[0] = 0x07;
    rsp[1] = p[1];
    rsp[2] = p[2];
    rsp[3] = (2 + l + 1) >> 8;
    rsp[4] = (2 + l + 1) & 0xFF;
    rsp[5] = l >> 8;
    rsp[6] = l & 0xFF;
    rsp[7] = 0x35;
    rsp[8] = r + 2;
    rsp[9] = 0x35;
    rsp[10] = r;
    memcpy(rsp + 11, rec, r);
    rsp[11 + r] = 0;
    brf_frame(s, c->theirs, rsp, 12 + r);
}

/* AVDTP from the host (the source) on the signalling channel: each
 * command accepted, with the sink's answers. */
static void brf_avdtp(Brf6150Chardev *s, BrfChan *c, const uint8_t *p,
                      unsigned n)
{
    static const uint8_t caps[] = {
        0x01, 0x00,                             /* media transport */
        0x07, 0x06, 0x00, 0x00, 0xFF, 0xFF, 2, 53,  /* SBC, all, 2-53 */
    };
    uint8_t a[2 + sizeof(caps)];
    unsigned k = 2;

    if (n < 2 || (p[0] & 3) != 0) {
        return;                 /* only single-packet commands */
    }
    a[0] = (p[0] & 0xF0) | 0x02;
    a[1] = p[1] & 0x3F;
    switch (a[1]) {
    case 0x01:                  /* discover: one audio sink, SEID 1 */
        a[2] = 1 << 2;
        a[3] = 0 << 4 | 1 << 3;
        k = 4;
        break;
    case 0x02:
    case 0x0C:                  /* capabilities */
        memcpy(a + 2, caps, sizeof(caps));
        k = 2 + sizeof(caps);
        break;
    case 0x06:                  /* open */
        s->opened = true;
        break;
    case 0x07:                  /* start */
        s->streaming = true;
        break;
    case 0x08:                  /* close */
    case 0x09:                  /* suspend */
    case 0x0A:                  /* abort */
        s->streaming = false;
        s->opened &= a[1] == 0x09;
        break;
    }
    qemu_log_mask(LOG_UNIMP, "x51v-brf6150: AVDTP signal 0x%02x accepted\n",
                  a[1]);
    brf_frame(s, c->theirs, a, k);
    if (a[1] == 0x07 && s->rc && !brf_chan_psm(s, 0x17)) {
        brf_open_chan(s, 0x17);
    }
}

/* An AVRCP answer: a vendor-dependent PDU of BT SIG's. */
static void brf_rc_send(Brf6150Chardev *s, BrfChan *c, uint8_t label,
                        uint8_t type, uint8_t pdu, const uint8_t *d,
                        unsigned n)
{
    uint8_t a[13 + 8] = { label << 4 | 2, 0x11, 0x0E, type, 0x48, 0x00,
                          0x00, 0x19, 0x58, pdu, 0, 0, n };

    memcpy(a + 13, d, n);
    brf_frame(s, c->theirs, a, 13 + n);
}

/* AVRCP from the host (the controller of the volume): the events asked,
 * the volume watched, and sets, each taken as the headset's own nearest
 * level below (the A50 took 64 as 56, os-0038) and then reported. */
static void brf_avrcp(Brf6150Chardev *s, BrfChan *c, const uint8_t *p,
                      unsigned n)
{
    uint8_t label = p[0] >> 4, d[3];

    if (n < 14 || (p[0] & 0x0E) != 0 || p[5] != 0x00) {
        return;                 /* only single-packet vendor commands */
    }
    switch (p[9]) {
    case 0x10:                  /* the events it has: the volume */
        d[0] = 3;
        d[1] = 1;
        d[2] = 0x0D;
        brf_rc_send(s, c, label, 0x0C, p[9], d, 3);
        break;
    case 0x31:                  /* told of the next change */
        if (p[13] != 0x0D) {
            break;
        }
        s->rc_watch = label;
        s->rc_watched = true;
        d[0] = 0x0D;
        d[1] = s->rc_level;
        brf_rc_send(s, c, label, 0x0F, p[9], d, 2);
        break;
    case 0x50: {                /* Set Absolute Volume */
        uint8_t v = p[13] & 0x7F, was = s->rc_level;

        s->rc_level = v ? (v - 1) / 8 * 8 : 0;
        s->rc_sets++;
        qemu_log_mask(LOG_UNIMP, "x51v-brf6150: the headset's volume set to "
                      "%u, taken as %u (%u sets)\n", v, s->rc_level,
                      s->rc_sets);
        brf_rc_send(s, c, label, 0x09, p[9], &s->rc_level, 1);
        if (s->rc_watched && s->rc_level != was) {
            s->rc_watched = false;
            d[0] = 0x0D;
            d[1] = s->rc_level;
            brf_rc_send(s, c, s->rc_watch, 0x0D, 0x31, d, 2);
        }
        break;
    }
    }
}

/* A media packet: RTP's 12 bytes, SBC's header (its frame count), then
 * the frames, each starting 0x9C. */
static void brf_media(Brf6150Chardev *s, const uint8_t *p, unsigned n)
{
    unsigned frames, i, at = 13;

    s->media_packets++;
    s->media_bytes += n;
    if (n < 14 || !s->streaming) {
        s->media_bad++;
        return;
    }
    frames = p[12] & 0x0F;
    for (i = 0; i < frames && at < n; i++) {
        /* the frame's length from its header (A2DP spec, SBC 12.9) */
        unsigned blocks, mode, sub, bp, len;

        if (p[at] != 0x9C || at + 4 > n) {
            s->media_bad++;
            return;
        }
        blocks = 4 * (((p[at + 1] >> 4) & 3) + 1);
        mode = (p[at + 1] >> 2) & 3;
        sub = (p[at + 1] & 1) ? 8 : 4;
        bp = p[at + 2];
        if (mode == 0) {
            len = 4 + (4 * sub * 1) / 8 + (blocks * 1 * bp + 7) / 8;
        } else if (mode == 1) {
            len = 4 + (4 * sub * 2) / 8 + (blocks * 2 * bp + 7) / 8;
        } else if (mode == 2) {
            len = 4 + (4 * sub * 2) / 8 + (blocks * bp + 7) / 8;
        } else {
            len = 4 + (4 * sub * 2) / 8 + (sub + blocks * bp + 7) / 8;
        }
        s->media_frames++;
        at += len;
    }
    if (at != n) {
        s->media_bad++;
    }
}

static void brf_signal(Brf6150Chardev *s, uint8_t code, uint8_t id,
                       const uint8_t *d, unsigned n)
{
    uint8_t a[8];
    BrfChan *c;
    int i;

    switch (code) {
    case 0x02:                  /* connection request */
        if (n < 4) {
            return;
        }
        for (i = 0; i < 4 && s->l->ch[i].up; i++) {
        }
        a[2] = d[2];
        a[3] = d[3];
        a[6] = a[7] = 0;
        c = brf_chan_psm(s, 0x19);
        if (s->two && s->l->conn == 1 && brf_le16(d) == 0x19 && c
            && !s->opened) {
            /* its own signalling channel leads: the host's refused */
            qemu_log_mask(LOG_UNIMP, "x51v-brf6150: the headset refuses the "
                          "host's AVDTP channel beside its own\n");
            a[0] = a[1] = 0;
            a[4] = 0x04;        /* no resources */
            a[5] = 0;
            brf_sig(s, 0x03, id, a, 8);
            return;
        }
        if (i == 4 || (brf_le16(d) != 0x01 && brf_le16(d) != 0x11
                       && brf_le16(d) != 0x13 && brf_le16(d) != 0x19
                       && brf_le16(d) != 0x03)) {
            a[0] = a[1] = 0;
            a[4] = 0x02;        /* PSM not supported */
            a[5] = 0;
            brf_sig(s, 0x03, id, a, 8);
            return;
        }
        c = &s->l->ch[i];
        memset(c, 0, sizeof(*c));
        c->media = brf_le16(d) == 0x19 && brf_chan_psm(s, 0x19);
        c->up = true;
        c->psm = brf_le16(d);
        c->ours = 0x0040 + i;
        c->theirs = brf_le16(d + 2);
        a[0] = c->ours & 0xFF;
        a[1] = c->ours >> 8;
        a[4] = a[5] = 0;
        brf_sig(s, 0x03, id, a, 8);
        a[0] = c->theirs & 0xFF;
        a[1] = c->theirs >> 8;
        a[2] = a[3] = 0;
        brf_sig(s, 0x04, ++s->l->sig_id, a, 4);
        break;
    case 0x03:                  /* connection response (to the device) */
        if (n < 8 || !(c = brf_chan(s, brf_le16(d + 2)))) {
            return;
        }
        if (brf_le16(d + 4) == 1) {
            return;             /* pending: the answer comes later */
        }
        if (brf_le16(d + 4) != 0) {
            qemu_log_mask(LOG_UNIMP, "x51v-brf6150: the host refused PSM "
                          "0x%04x (result %u)\n", c->psm, brf_le16(d + 4));
            c->up = false;
            return;
        }
        c->theirs = brf_le16(d);
        a[0] = c->theirs & 0xFF;
        a[1] = c->theirs >> 8;
        a[2] = a[3] = 0;
        brf_sig(s, 0x04, ++s->l->sig_id, a, 4);
        break;
    case 0x04:                  /* configuration request */
        if (n < 4 || !(c = brf_chan(s, brf_le16(d)))) {
            return;
        }
        a[0] = c->theirs & 0xFF;
        a[1] = c->theirs >> 8;
        a[2] = a[3] = a[4] = a[5] = 0;
        brf_sig(s, 0x05, id, a, 6);
        c->conf_in = true;
        brf_ready(s);
        brf_next_chan(s);
        break;
    case 0x05:                  /* configuration response */
        if (n < 6 || !(c = brf_chan(s, brf_le16(d)))) {
            return;
        }
        if (brf_le16(d + 4) == 0) {
            c->conf_out = true;
            brf_ready(s);
            brf_next_chan(s);
        }
        break;
    case 0x06:                  /* disconnection request */
        if (n < 4) {
            return;
        }
        memcpy(a, d, 4);
        brf_sig(s, 0x07, id, a, 4);
        if ((c = brf_chan(s, brf_le16(d)))) {
            c->up = false;
        }
        break;
    case 0x08:                  /* echo */
        s->echoes++;
        brf_sig(s, 0x09, id, d, n);
        break;
    case 0x0A:                  /* information: not supported */
        if (n >= 2) {
            a[0] = d[0];
            a[1] = d[1];
            a[2] = 1;
            a[3] = 0;
            brf_sig(s, 0x0B, id, a, 4);
        }
        break;
    }
}

/* TS 07.10's FCS (CRC-8, x^8 + x^2 + x + 1 reflected). */
static uint8_t brf_fcs(const uint8_t *p, unsigned n)
{
    uint8_t c = 0xFF;
    int k;

    while (n--) {
        c ^= *p++;
        for (k = 0; k < 8; k++) {
            c = (c & 1) ? (c >> 1) ^ 0xE0 : c >> 1;
        }
    }
    return 0xFF - c;
}

/* One RFCOMM frame to the host: `credits` > 0 adds a credit byte (UIH with
 * P/F, the credit-based flow the host asked for). */
static void brf_rf_send(Brf6150Chardev *s, BrfChan *c, uint8_t dlci,
                        bool cr, uint8_t ctl, uint8_t credits,
                        const uint8_t *info, unsigned n)
{
    uint8_t f[5 + 127];
    unsigned at = 3;

    if (n > 127) {
        return;
    }
    f[0] = dlci << 2 | cr << 1 | 1;
    f[1] = ctl | (credits ? 0x10 : 0);
    f[2] = n << 1 | 1;
    if (credits) {
        f[at++] = credits;
    }
    memcpy(f + at, info, n);
    at += n;
    f[at] = brf_fcs(f, (ctl & 0xEF) == 0xEF ? 2 : 3);
    brf_frame(s, c->theirs, f, at + 1);
}

/* The hands-free unit's AT commands, one sent after each answer's OK (or
 * ERROR): the service level connection (HFP 1.7's minimum: no features,
 * the indicators, event reporting on), then its speaker volume and its
 * battery (the common extension, level 6 of 9). */
static const char *const brf_hf_script[] = {
    "AT+BRSF=0\r", "AT+CIND=?\r", "AT+CIND?\r", "AT+CMER=3,0,0,1\r",
    "AT+VGS=9\r", "AT+IPHONEACCEV=1,1,6\r",
};

/* A headset with the Headset profile only (the chardev's id "bthsp"): no
 * service level connection, its button pressed (HSP's AT+CKPD=200) and its
 * speaker volume. */
static const char *const brf_hs_script[] = {
    "AT+CKPD=200\r", "AT+VGS=9\r",
};

static void brf_hf_next(Brf6150Chardev *s, BrfChan *c)
{
    const char *l;
    const char *const *script = s->hsp ? brf_hs_script : brf_hf_script;
    int n = s->hsp ? (int)ARRAY_SIZE(brf_hs_script)
                   : (int)ARRAY_SIZE(brf_hf_script);

    if (s->hf_step >= n || !s->rf_credits) {
        return;
    }
    l = script[s->hf_step++];
    s->rf_credits--;
    /* each line gives the host back the credit its answer will use */
    brf_rf_send(s, c, s->rf_dlci, false, 0xEF, 1, (const uint8_t *)l,
                strlen(l));
}

/* RFCOMM from the host (the audio gateway, the session's initiator). */
static void brf_rfcomm(Brf6150Chardev *s, BrfChan *c, const uint8_t *p,
                       unsigned n)
{
    uint8_t dlci, ctl;
    unsigned len, hdr = 3, credit = 0;
    const uint8_t *info;

    if (n < 4 || !(p[2] & 1)) {
        return;
    }
    dlci = p[0] >> 2;
    ctl = p[1] & ~0x10;
    len = p[2] >> 1;
    if (ctl == 0xEF && (p[1] & 0x10) && dlci) {
        credit = p[hdr];
        hdr++;
    }
    if (hdr + len + 1 != n) {
        return;
    }
    info = p + hdr;
    switch (ctl) {
    case 0x2F:                  /* SABM: the session, or the channel */
        brf_rf_send(s, c, dlci, true, 0x73, 0, NULL, 0);
        if (!dlci) {
            s->rf_open = true;
        } else if (dlci == s->rf_dlci) {
            qemu_log_mask(LOG_UNIMP, "x51v-brf6150: the hands-free channel "
                          "open (DLCI %u)\n", dlci);
            s->hf_step = 0;
            s->hf_n = 0;
            brf_hf_next(s, c);
        }
        return;
    case 0x43:                  /* DISC */
        brf_rf_send(s, c, dlci, true, 0x73, 0, NULL, 0);
        return;
    case 0xEF:
        break;
    default:
        return;
    }
    if (dlci == 0) {
        /* a multiplexer command: PN answered with 7 credits, MSC answered
         * and ours sent */
        unsigned ty, vl;

        if (len < 2) {
            return;
        }
        ty = info[0] & 0xFC;
        vl = info[1] >> 1;
        if (2 + vl > len) {
            return;
        }
        if (ty == 0x80 && vl == 8 && (info[0] & 2)) {
            uint8_t a[2 + 8];

            s->rf_dlci = info[2] & 0x3F;
            s->rf_credits = info[9] & 7;
            a[0] = 0x81;
            a[1] = 8 << 1 | 1;
            a[2] = s->rf_dlci;
            a[3] = 0xE0;
            memcpy(a + 4, info + 4, 5);
            a[9] = 7;
            brf_rf_send(s, c, 0, true, 0xEF, 0, a, sizeof(a));
        } else if (ty == 0xE0 && vl >= 2 && (info[0] & 2)) {
            uint8_t a[4] = { 0xE1, 2 << 1 | 1, info[2], info[3] };

            brf_rf_send(s, c, 0, true, 0xEF, 0, a, 4);
            if (!s->rf_msc) {
                s->rf_msc = true;
                a[0] = 0xE3;
                a[2] = s->rf_dlci << 2 | 3;
                a[3] = 0x8D;
                brf_rf_send(s, c, 0, false, 0xEF, 0, a, 4);
            }
        }
        return;
    }
    if (dlci != s->rf_dlci) {
        return;
    }
    s->rf_credits += credit;
    /* the gateway's answers: a line ending in OK or ERROR moves the
     * script on */
    while (len--) {
        char ch = *info++;

        if (ch == '\n' || ch == '\r') {
            s->hf_line[s->hf_n] = 0;
            if (!strcmp(s->hf_line, "OK") || !strcmp(s->hf_line, "ERROR")) {
                qemu_log_mask(LOG_UNIMP, "x51v-brf6150: the gateway "
                              "answered %s to step %d\n", s->hf_line,
                              s->hf_step);
                brf_hf_next(s, c);
            }
            s->hf_n = 0;
        } else if (s->hf_n + 1 < sizeof(s->hf_line)) {
            s->hf_line[s->hf_n++] = ch;
        }
    }
}

/* One voice packet from the host (after its 0x03): heard (its level kept),
 * and answered by the microphone: a 440 Hz tone at twice the RMS of what
 * was just heard, so the host's measured microphone level shows its own
 * tone arrived at its level. */
static void brf_voice(Brf6150Chardev *s)
{
    unsigned len = s->sco[2], i, k = len / 2;
    uint64_t sq = 0;
    uint8_t a[4 + 255];

    if (!s->sco_up || (brf_le16(s->sco) & 0x0FFF) != SCO_HANDLE || len & 1) {
        return;
    }
    for (i = 0; i < k; i++) {
        int16_t v = (int16_t)brf_le16(s->sco + 3 + 2 * i);

        sq += (int64_t)v * v;
    }
    s->sco_sq += sq;
    s->sco_samples += k;
    s->sco_packets++;
    s->mic_level = k ? 2 * (uint32_t)sqrt((double)sq / k) : 0;
    a[0] = 0x03;
    a[1] = SCO_HANDLE & 0xFF;
    a[2] = SCO_HANDLE >> 8;
    a[3] = len;
    for (i = 0; i < k; i++) {
        double ph = 2.0 * M_PI * (double)s->mic_phase / 8000.0;
        int16_t v = (int16_t)(MIN(s->mic_level, 32767u) * sin(ph));

        s->mic_phase = (s->mic_phase + 440) % 8000;
        a[4 + 2 * i] = (uint16_t)v & 0xFF;
        a[5 + 2 * i] = (uint16_t)v >> 8;
    }
    brf_queue(s, a, 4 + len);
}

static void brf_l2cap(Brf6150Chardev *s, uint16_t cid, const uint8_t *p,
                      unsigned n)
{
    BrfChan *c;

    if (cid == 0x0001) {
        while (n >= 4) {
            unsigned len = brf_le16(p + 2);

            if (4 + len > n) {
                break;
            }
            brf_signal(s, p[0], p[1], p + 4, len);
            p += 4 + len;
            n -= 4 + len;
        }
        return;
    }
    if (!s->l->enc || !(c = brf_chan(s, cid))) {
        return;
    }
    if (c->psm == 0x01) {
        brf_sdp(s, c, p, n);
    } else if (c->psm == 0x03) {
        brf_rfcomm(s, c, p, n);
    } else if (c->psm == 0x19) {
        /* the first AVDTP channel signals, the second carries media */
        if (!c->media) {
            brf_avdtp(s, c, p, n);
        } else {
            brf_media(s, p, n);
        }
    } else if (c->psm == 0x17) {
        brf_avrcp(s, c, p, n);
    } else if (c->psm == 0x11 && n >= 1 && p[0] >> 4 == 0x7) {
        uint8_t hs = 0x00;      /* HANDSHAKE: successful */

        s->l->boot = !(p[0] & 1);
        brf_frame(s, c->theirs, &hs, 1);
        brf_ready(s);
    }
}

/* One ACL packet from the host (after its 0x02). */
static void brf_acl(Brf6150Chardev *s)
{
    uint16_t hf = brf_le16(s->acl + 1);
    unsigned pb = (hf >> 12) & 3, n = brf_le16(s->acl + 3);
    uint8_t done[] = { 0x01, hf & 0xFF, (hf >> 8) & 0x0F, 1, 0 };

    s->acl_packets++;
    brf_event(s, 0x13, done, sizeof(done));
    if (!brf_by_handle(s, hf)) {
        return;
    }
    if (pb == 2 || pb == 0) {
        s->l->frame_n = 0;
    }
    if (s->l->frame_n + n > sizeof(s->l->frame)) {
        s->l->frame_n = 0;
        return;
    }
    memcpy(s->l->frame + s->l->frame_n, s->acl + 5, n);
    s->l->frame_n += n;
    if (s->l->frame_n >= 4) {
        unsigned want = 4 + brf_le16(s->l->frame);

        if (s->l->frame_n >= want) {
            brf_l2cap(s, brf_le16(s->l->frame + 2), s->l->frame + 4, want - 4);
            s->l->frame_n = 0;
        }
    }
}

/* The link commands; false when `opcode` isn't one. */
static bool brf_link_command(Brf6150Chardev *s, uint16_t opcode)
{
    const uint8_t *d = s->cmd + 4;
    unsigned n = s->cmd[3];
    uint8_t e[23];
    int k;

    switch (opcode) {
    case 0x1005: {              /* Read Buffer Size */
        static const uint8_t b[] = {
            ACL_LEN & 0xFF, ACL_LEN >> 8, 0, ACL_NUM, 0, 0, 0,
        };

        brf_complete(s, opcode, b, sizeof(b));
        return true;
    }
    case 0x0405:                /* Create Connection */
        brf_status(s, opcode);
        if (n < 6) {
            return true;
        }
        k = brf_by_addr(s, d);
        if (s->two && k == 1 && s->l->conn < 0 && !s->called) {
            /* the headset is about to call the host itself: this page's
             * answer comes after that (Connection Already Exists) */
            s->crossed = true;
            return true;
        }
        e[0] = (k <= 1 && s->l->conn < 0) ? 0x00 : 0x04;
        if (k == 1 && e[0] == 0 && s->head_missed < 1 && !s->two) {
            /* the headset misses its first page: the host must page again */
            s->head_missed++;
            e[0] = 0x04;
            qemu_log_mask(LOG_UNIMP, "x51v-brf6150: the headset misses "
                          "this page (page timeout)\n");
        }
        if (e[0] == 0) {
            brf_join(s, k, false);
        } else if (s->l->conn >= 0) {
            e[0] = 0x0B;        /* connected already */
        }
        e[1] = s->l->handle & 0xFF;
        e[2] = s->l->handle >> 8;
        memcpy(e + 3, d, 6);
        e[9] = 1;
        e[10] = 0;
        brf_event(s, 0x03, e, 11);
        return true;
    case 0x0409:                /* Accept Connection Request */
    case 0x040A:                /* Reject Connection Request */
        brf_status(s, opcode);
        if (n < 6) {
            return true;
        }
        k = brf_by_addr(s, d);
        if (!(k == 0 ? s->bond : k == 1 && s->two) || s->l->conn >= 0) {
            return true;
        }
        e[0] = opcode == 0x0409 ? 0x00 : (n >= 7 ? d[6] : 0x0F);
        if (e[0] == 0) {
            brf_join(s, k, true);
        }
        e[1] = s->l->handle & 0xFF;
        e[2] = s->l->handle >> 8;
        memcpy(e + 3, d, 6);
        e[9] = 1;
        e[10] = 0;
        qemu_log_mask(LOG_UNIMP, "x51v-brf6150: the host %s the bonded "
                      "%s\n", e[0] == 0 ? "accepted" : "rejected",
                      k ? "headset" : s->pad ? "controller" : "keyboard");
        brf_event(s, 0x03, e, 11);
        if (k == 1 && s->crossed) {
            s->crossed = false;
            e[0] = 0x0B;
            brf_event(s, 0x03, e, 11);
        }
        return true;
    case 0x0C1A:                /* Write Scan Enable */
        brf_complete(s, opcode, NULL, 0);
        if (s->bond && n >= 1 && (d[0] & 0x02) && s->link[0].conn < 0) {
            timer_mod(s->page, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)
                      + (s->two ? 6000000000LL : 500000000LL));
        }
        if (s->two && n >= 1 && (d[0] & 0x02) && s->link[1].conn < 0) {
            timer_mod(s->hpage, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)
                      + 1000000000LL);
        }
        return true;
    case 0x0411:                /* Authentication Requested */
        brf_status(s, opcode);
        if (n >= 2 && brf_by_handle(s, brf_le16(d))) {
            brf_event(s, 0x17, brf_devices[s->l->conn].addr, 6);
        }
        return true;
    case 0x040B:                /* Link Key Request Reply */
        if (n >= 6) {
            brf_by_addr(s, d);
        }
        brf_complete(s, opcode, d, 6);
        e[0] = (s->l->keyed && n >= 22 && !memcmp(d + 6, s->l->key, 16)) ? 0 : 0x06;
        e[1] = s->l->handle & 0xFF;
        e[2] = s->l->handle >> 8;
        brf_event(s, 0x06, e, 3);
        return true;
    case 0x040C:                /* Link Key Request Negative Reply */
        if (n >= 6) {
            brf_by_addr(s, d);
        }
        brf_complete(s, opcode, d, 6);
        if (s->l->conn >= 0) {
            brf_event(s, 0x16, brf_devices[s->l->conn].addr, 6);
        }
        return true;
    case 0x040D: {              /* PIN Code Request Reply */
        bool ok = false;
        unsigned len = n >= 7 ? d[6] : 0, i;

        if (n >= 6) {
            brf_by_addr(s, d);
        }
        brf_complete(s, opcode, d, 6);
        if (s->pad && s->l->conn != 1) {
            /* a generic controller's fixed PIN: 1234, not 0000 (a host
             * must try the common ones in turn) */
            ok = len == 4 && n >= 23 && !memcmp(d + 7, "1234", 4);
        } else if (s->l->conn == 1) {
            ok = len == 4 && n >= 23 && !memcmp(d + 7, "0000", 4);
        } else if (len == 16 && n >= 23) {
            ok = true;
            for (i = 0; i < 16; i++) {
                ok &= d[7 + i] >= '0' && d[7 + i] <= '9';
            }
        }
        if (ok) {
            for (i = 0; i < 16; i++) {
                s->l->key[i] = 0xA5 ^ (i * 29) ^ d[7 + (i % len)];
            }
            s->l->keyed = true;
            memcpy(e, brf_devices[s->l->conn].addr, 6);
            memcpy(e + 6, s->l->key, 16);
            e[22] = 0;          /* a combination key */
            brf_event(s, 0x18, e, 23);
        }
        qemu_log_mask(LOG_UNIMP, "x51v-brf6150: PIN of %u digits %s\n",
                      len, ok ? "taken" : "refused");
        e[0] = ok ? 0 : 0x05;
        e[1] = s->l->handle & 0xFF;
        e[2] = s->l->handle >> 8;
        brf_event(s, 0x06, e, 3);
        return true;
    }
    case 0x040E:                /* PIN Code Request Negative Reply */
        if (n >= 6) {
            brf_by_addr(s, d);
        }
        brf_complete(s, opcode, d, 6);
        e[0] = 0x05;
        e[1] = s->l->handle & 0xFF;
        e[2] = s->l->handle >> 8;
        brf_event(s, 0x06, e, 3);
        return true;
    case 0x0413:                /* Set Connection Encryption */
        brf_status(s, opcode);
        if (n < 2 || !brf_by_handle(s, brf_le16(d))) {
            return true;
        }
        s->l->enc = s->l->keyed && n >= 3 && d[2] == 1;
        e[0] = s->l->enc ? 0 : 0x05;
        e[1] = s->l->handle & 0xFF;
        e[2] = s->l->handle >> 8;
        e[3] = s->l->enc;
        brf_event(s, 0x08, e, 4);
        brf_next_chan(s);
        return true;
    case 0x0428:                /* Setup Synchronous Connection (eSCO) */
    case 0x0407:                /* Add SCO Connection */
        brf_status(s, opcode);
        s->l = &s->link[1];
        if (s->l->conn != 1 || !s->l->enc || n < 2
            || (brf_le16(d) & 0x0FFF) != s->l->handle) {
            e[0] = 0x0C;        /* Command Disallowed */
        } else {
            e[0] = 0;
            s->sco_up = true;
        }
        e[1] = SCO_HANDLE & 0xFF;
        e[2] = SCO_HANDLE >> 8;
        memcpy(e + 3, brf_devices[1].addr, 6);
        if (opcode == 0x0428) {
            /* eSCO, 7.5 ms apart, 2 slots to retransmit, 60 bytes each
             * way, CVSD */
            e[9] = 2;
            e[10] = 12;
            e[11] = 2;
            e[12] = 60;
            e[13] = 0;
            e[14] = 60;
            e[15] = 0;
            e[16] = 2;
            brf_event(s, 0x2C, e, 17);
        } else {
            e[9] = 0;
            e[10] = 0;
            brf_event(s, 0x03, e, 11);
        }
        qemu_log_mask(LOG_UNIMP, "x51v-brf6150: the voice link %s (%s)\n",
                      e[0] ? "refused" : "made",
                      opcode == 0x0428 ? "eSCO" : "SCO");
        return true;
    case 0x0406:                /* Disconnect */
        brf_status(s, opcode);
        if (n >= 2 && (brf_le16(d) & 0x0FFF) == SCO_HANDLE) {
            /* the voice link alone: the ACL link stays */
            e[0] = 0;
            e[1] = SCO_HANDLE & 0xFF;
            e[2] = SCO_HANDLE >> 8;
            e[3] = 0x16;
            brf_event(s, 0x05, e, 4);
            s->sco_up = false;
            return true;
        }
        if (n >= 2 && brf_by_handle(s, brf_le16(d))) {
            qemu_log_mask(LOG_UNIMP, "x51v-brf6150: disconnected (%u ACL "
                          "packets from the host, %u echoes)\n",
                          s->acl_packets, s->echoes);
            e[0] = 0;
            e[1] = s->l->handle & 0xFF;
            e[2] = s->l->handle >> 8;
            e[3] = 0x16;
            brf_event(s, 0x05, e, 4);
            brf_drop(s);
        }
        return true;
    }
    return false;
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
        e[3] = brf_name(s, k)[0] ? 0x00 : 0x04;
        memcpy(e + 4, brf_devices[k].addr, 6);
        memcpy(e + 10, brf_name(s, k), strlen(brf_name(s, k)));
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
        e[12] = brf_class(s, k) & 0xFF;
        e[13] = (brf_class(s, k) >> 8) & 0xFF;
        e[14] = brf_class(s, k) >> 16;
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
    if (brf_link_command(s, opcode)) {
        return;
    }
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

        if (s->cmd_n == 0 && s->acl_n == 0 && s->sco_n == 0 && b >= 0x30
            && b <= 0x33) {
            if (b == 0x31 && s->ll_going) {
                /* asleep only with nothing left to send (a radio never
                 * sleeps mid-packet); else it stays awake, and the
                 * host's next wake is answered */
                s->ll_going = false;
                if (s->out_n == 0) {
                    s->ll_asleep = true;
                } else {
                    brf_busy(s);
                }
            } else if (b == 0x32 && !s->ll_asleep) {
                /* a wake while awake (the host took the sleep, the radio
                 * didn't): answered all the same */
                uint8_t a = 0x33;

                brf_queue(s, &a, 1);
                brf_busy(s);
            } else if (b == 0x33 && s->ll_waking) {
                /* the host answered the radio's wake: send what waits */
                s->ll_waking = false;
                s->ll_asleep = false;
                brf_busy(s);
                timer_mod(s->pace, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)
                          + PACE_NS);
            } else if (b == 0x32 && s->ll_asleep) {
                uint8_t a = 0x33;

                s->ll_asleep = false;
                s->ll_waking = false;
                brf_queue(s, &a, 1);
                brf_busy(s);
            }
            continue;
        }
        if (s->ll_asleep) {
            s->ll_lost++;
            continue;
        }
        /* a command or data after the radio's 0x30: the sleep is off */
        s->ll_going = false;
        brf_busy(s);
        if (s->sco_n || (s->cmd_n == 0 && s->acl_n == 0 && b == 0x03)) {
            /* a voice packet: its type byte dropped, then handle, length
             * and samples */
            if (s->sco_n == 0) {
                s->sco_n = 1;
                continue;
            }
            s->sco[s->sco_n - 1] = b;
            s->sco_n++;
            if (s->sco_n >= 4 && s->sco_n == 4u + s->sco[2]) {
                brf_voice(s);
                s->sco_n = 0;
            }
            continue;
        }
        if (s->acl_n || (s->cmd_n == 0 && b == 0x02)) {
            if (s->acl_n < sizeof(s->acl)) {
                s->acl[s->acl_n++] = b;
            } else {
                s->acl_n = 0;   /* longer than any the radio takes */
                continue;
            }
            if (s->acl_n >= 5 && s->acl_n == 5u + brf_le16(s->acl + 3)) {
                brf_acl(s);
                s->acl_n = 0;
            }
            continue;
        }
        if (s->cmd_n == 0 && b != 0x01) {
            continue;           /* only commands and ACL are taken */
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
        s->ll_waking = false;
        s->acl_n = 0;
        /* the bonded devices' own keys outlive the radio's reset */
        s->link[0].keyed = s->bond;
        s->link[1].keyed = s->two;
        s->crossed = s->called = false;
        for (s->l = &s->link[1]; ; s->l = &s->link[0]) {
            brf_drop(s);
            if (s->l == &s->link[0]) {
                break;
            }
        }
        timer_del(s->later);
        timer_del(s->page);
        timer_del(s->hpage);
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
    s->play = timer_new_ns(QEMU_CLOCK_VIRTUAL, brf_play, s);
    s->inq_next = 4;
    s->name_of = -1;
    s->pad = chr->label && (!strcmp(chr->label, "btpad")
                            || !strcmp(chr->label, "btpadbond")
                            || !strcmp(chr->label, "bthspad"));
    s->two = chr->label && !strcmp(chr->label, "bthspad");
    s->rc = s->two || (chr->label && !strcmp(chr->label, "bthsvol"));
    s->rc_level = 64;
    s->hsp = chr->label && !strcmp(chr->label, "bthsp");
    s->bond = chr->label && (!strcmp(chr->label, "btbond")
                             || !strcmp(chr->label, "btpadbond")
                             || s->two);
    s->hpage = timer_new_ns(QEMU_CLOCK_VIRTUAL, brf_hpage, s);
    s->page = timer_new_ns(QEMU_CLOCK_VIRTUAL, brf_page, s);
    if (s->bond) {
        memcpy(s->link[0].key, BRF_BOND_KEY, 16);
        s->link[0].keyed = true;
    }
    if (s->two) {
        memcpy(s->link[1].key, BRF_BOND_KEY, 16);
        s->link[1].keyed = true;
    }
    s->l = &s->link[1];
    brf_drop(s);
    s->l = &s->link[0];
    brf_drop(s);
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
    if (s->play) {
        timer_free(s->play);
    }
    if (s->page) {
        timer_free(s->page);
    }
    if (s->hpage) {
        timer_free(s->hpage);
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
