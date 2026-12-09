/*
 * Intel 2700G ("Marathon") multimedia accelerator: display subsystem model.
 *
 * Copyright (c) 2026 The RetroPane OS contributors
 *
 * This code is licensed under the GNU GPL v2 or later.
 *
 * Models what RetroPane OS needs: local memory, the register file, and
 * scan-out of the graphics and video planes, mixed by the display controller
 * (layer slots and blend modes), to a QEMU console. The register semantics
 * follow RetroPane's clean-room spec (retropane-os docs/hw/2700g.md, "Plane
 * composition"), which draws on the public Linux mbxfb register definitions.
 * The mixing arithmetic is the spec's exactly, so RetroPane's tests can
 * compare screendumps against a reference bit for bit.
 *
 * The MBX core's 2D engine runs solid fills, copies (clipped, colour-keyed,
 * in either direction, converting between formats) and blends, written to
 * its command window (see "The MBX core" below); reading an MBX offset that
 * doesn't exist, or one on the wrong block, is a bus error, as it hangs the
 * device. The display counts scan lines, sets its line and frame events and
 * raises its interrupt output ("irq", GPIO85 on the X51v) as measured.
 * The MBX 3D core renders its direct path (objects, lists and region
 * arrays the CPU writes) as measured (see "The MBX 3D core" below), and its
 * tile accelerator bins a vertex stream into the objects, lists and region
 * array the X51v's writes (see "The tile accelerator" below).
 *
 * Not modelled (the registers just read back what was written): the 2D
 * engine's other operations (scaling, rotation, palettes,
 * masks, ROPs other than copy and pattern copy), the MVED1 decoder, the
 * hardware cursor, colour keys, the video plane's gamma, the video scaler
 * (the video plane is shown 1:1), scan-out under/overruns and the PLLs.
 *
 * Gamma (graphics plane): while GSCTRL bit 26 is set, each 8-bit lane of
 * the plane's pixels goes through the 17-entry table GFXGAM0-16
 * (0x00RRGGBB, a point every 16 levels, entry 16 at 256) before mixing,
 * linear between points, truncated (RetroPane's reference, retropane-os
 * drivers/mbx-display scanout::gamma). The table starts as Windows Mobile
 * leaves it on the X51v, a grey ramp (retropane-os rp-nightlight,
 * 2026-10-16); GSCTRL starts at 0, so gamma is off until software sets it.
 * The table's form and WM's ramp are measured; the interpolation is
 * assumed.
 *
 * The panel's backlight is not the 2700G's, but it decides what the screen
 * shows: the "backlight" GPIO input (the X51v's CPLD 0x18 bit 2) low shows
 * black with the picture kept in memory, as on the device. Tests read it
 * with `qom-get /machine/peripheral/mbx2700g backlight`.
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/irq.h"
#include "qapi/error.h"
#include "hw/sysbus.h"
#include "hw/qdev-properties.h"
#include "hw/display/intel-2700g.h"
#include "ui/console.h"
#include "ui/pixel_ops.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include <math.h>

#define REG_WINDOW      0x20000
#define NREGS           (0x4000 / 4)

/* Registers (byte offsets in the register block). */
#define R_MINTENABLE    0x0018
#define R_DISPPLL       0x003C
#define R_PLLSTAT       0x0040
#define R_VOVRCLK       0x0044
#define R_ODFBPWR       0x0064
#define R_ODFBSTAT      0x0068
#define R_ID            0x0FF0
#define R_LMPWR         0x1008
#define R_LMPWRSTAT     0x100C
#define R_GSCTRL        0x2000
#define R_VSCTRL        0x2004
#define R_GBBASE        0x2020
#define R_VBBASE        0x2024
#define R_GSCADR        0x2060
#define R_VSCADR        0x2064
#define R_VUBASE        0x2084
#define R_VVBASE        0x20A4
#define R_GSADR         0x20C0
#define R_GFXGAM0       0x2250
#define GAMMA_ENTRIES   17
#define R_VSADR         0x20C4
#define R_DSCTRL        0x2154
#define R_BGCOLOR       0x2174
#define R_DINTRS        0x2178
#define R_DINTRE        0x217C
#define R_DVLNUM        0x2308
#define R_DVECTRL       0x2310
#define R_DHDET         0x2314
#define R_DVDET         0x2318

/* One layout for both planes: xSCTRL, xSCADR, xSADR, xBBASE. */
#define SCTRL_FMT(v)        (((v) >> 27) & 0xF)
#define SCTRL_WIDTH(v)      ((((v) >> 11) & 0x7FF) + 1)
#define SCTRL_HEIGHT(v)     (((v) & 0x7FF) + 1)
#define VSCTRL_CSC_EN       (1u << 25)
#define GSCTRL_GAMMA_EN     (1u << 26)
#define SCADR_STR_EN        (1u << 31)
#define SCADR_COLKEY_EN     (1u << 30)
#define SCADR_BLEND_M(v)    (((v) >> 27) & 0x3)
#define SCADR_BLEND_POS(v)  (((v) >> 24) & 0x3)
#define SCADR_BASE(v)       (((v) & 0x7FFFFF) * 16)
#define SADR_STRIDE(v)      (((((v) >> 22) & 0x3FF) + 1) * 16)
#define SADR_X(v)           (((v) >> 11) & 0x7FF)
#define SADR_Y(v)           ((v) & 0x7FF)
#define BBASE_GLALPHA(v)    (((v) >> 24) & 0xFF)
#define VUBASE_UVHALFSTR    (1u << 31)
#define CBASE(v)            ((uint64_t)((v) & 0xFFFFFF) * 8)
#define VOVRCLK_EN          (1u << 0)
#define DSCTRL_SYNCGEN_EN   (1u << 31)

enum {
    FMT_ARGB4444 = 0x4,
    FMT_ARGB1555 = 0x5,
    FMT_RGB888   = 0x6,
    FMT_RGB565   = 0x7,
    FMT_ARGB8888 = 0x8,
    /* Video plane. */
    FMT_YUV_PLANAR = 0x9,               /* 4:2:0 with UVHALFSTR, else 4:2:2 */
    FMT_UY0VY1   = 0xC,
    FMT_VY0UY1   = 0xD,
    FMT_Y0UY1V   = 0xE,
    FMT_Y0VY1U   = 0xF,
};

enum { BLEND_NONE, BLEND_INV, BLEND_GLOB, BLEND_PIX };

/* Panel default until the guest programs the plane: 3.7" VGA, portrait. */
#define DEFAULT_WIDTH   480
#define DEFAULT_HEIGHT  640

#define SCAN_EVENTS     16

typedef struct ScanLog {
    int64_t frame;                  /* frames since the epoch; -1: none */
    uint32_t start[2];              /* GSCADR, VSCADR as the frame began */
    int n;
    struct {
        uint16_t line;
        uint8_t video;
        uint32_t val;
    } ev[SCAN_EVENTS];
} ScanLog;

OBJECT_DECLARE_SIMPLE_TYPE(Intel2700GState, INTEL_2700G)

/* The tile accelerator's words a vertex at most: x, y, z, 1/w, colour, two u, v. */
#define TA_VERT_WORDS   9
#define TA_TILES        (128 * 128)     /* tile coordinates are 7 bits */
#define TA_PORT             0x14000
#define TA_END_PORT         0x16000
#define TA_PORT_SIZE        0x1000
#define TA_START            0x800
#define TA_DONE             (1u << 4)
#define TA_SCENE_END        (1u << 7)       /* 0x85C */
#define TA_END_WORD         0xF0000000u
#define TA_MASK_KNOWN       0x5Fu
/*
 * A strip's, fan's or list's word with bit 21: its corners leave out the
 * z word (x, y, 1/w, colour, u, v, ...), the depth taken from 1/w
 * (retropane-os docs/hw/2700g.md "Bit 21: shown": the X51v's runs 142-145,
 * Half-Life's frames with it against without, 0 of 307,200 pixels apart;
 * Dell's D3D driver's D3DMZB_USEW). Modelled as the corner with its z word
 * made the 1/w word, the depth the device draws.
 */
#define TA_PRIM_NO_Z        (1u << 21)
#define TA_TSP_SECOND_UV    (1u << 16)
#define TA_TSP_COLOURLESS   (1u << 14)
#define TA_CLEAR_TSP        0x22206F80u     /* the GLES clear's (0x0226DFF0) */
#define TA_CLIP_ON          (1u << 29)
#define TA_REGION_HEADER    (1u << 29)
#define TA_BLOCK_BYTES      64
#define TA_LINK_SLOT        60              /* word 15 */
#define TA_PAGE             0x1000u
#define TA_REACH            0x800000u       /* the manager's 8 MiB */
#define TA_MAX_VERTS        (1 << 20)

typedef struct TAVert {
    uint32_t w[TA_VERT_WORDS];
} TAVert;

/* The tile accelerator: the stream's parser and the scene it bins. */
typedef struct TAState {
    bool on;                        /* started (0x800 = 1), no scene end yet */
    bool fault;                     /* a word refused: no done this scene */
    bool aliased;                   /* written past the 8 MiB reach, logged */
    int64_t done_ns;                /* status bit 4 due; M3_NONE: none */
    uint32_t cursor;                /* the parameter memory's next free byte */
    uint32_t scene_bytes;           /* taken this scene (and skipped) */
    uint32_t entries;               /* list entries this scene */
    /* The state block's words, kept across primitives and scenes. */
    uint32_t tsp, isp, tex[2][3], clip, word6;
    bool textured;                  /* the last TSP's block had mask bit 2 */
    uint32_t mask;                  /* a state block being read; 0: none */
    int field;                      /* its next field (ta_next_field) */
    uint32_t prim;                  /* the primitive being read; 0: none */
    int vwords, vat;                /* words a vertex; of the current one */
    bool no_z;                      /* the primitive's corners lack z */
    TAVert cur;
    GArray *verts;                  /* the primitive's vertices so far */
    uint32_t cols, rows;
    uint32_t *head, *tail, *block;  /* each tile's list: first, next, block */
} TAState;

struct Intel2700GState {
    SysBusDevice parent_obj;

    MemoryRegion vram;
    MemoryRegion regs_mr;
    QemuConsole *con;
    uint32_t regs[NREGS];
    bool dark;      /* backlight input low; an input level, kept on reset */

    /* The display's events: scan lines counted from the virtual clock. */
    qemu_irq irq;                   /* asserted high; GPIO85 is its inverse */
    QEMUTimer *ev_timer;
    int64_t ev_epoch;               /* virtual ns at line ev_base */
    int64_t ev_base;                /* lines since the epoch at ev_epoch */
    int64_t line_ns;                /* a scan line, from DISPPLL */
    int64_t ev_line;                /* lines since then, events applied */

    /* The MBX core: its registers and the 2D engine's command parser. */
    uint32_t mbx[0x1000 / 4];
    uint32_t mbx_state;
    int32_t mbx_skip;               /* words left to drop; -1: until the end */
    uint32_t mbx_dest, mbx_addr, mbx_colour, mbx_xy0, mbx_xy1;
    uint32_t mbx_src, mbx_src_addr, mbx_origin, mbx_op;
    uint32_t mbx_clip_x, mbx_clip_y, mbx_key, mbx_keymask;
    uint32_t mbx_blend;
    /* The 1 bpp mask for the next operation (B11): set by 0x4, 0x5, 0xE4. */
    uint32_t mbx_mask_off, mbx_mask_size, mbx_mask_stride, mbx_mask_addr;
    bool mbx_mask_armed;
    /* The source palette (0xC0000000, its address) and the scale word (B9). */
    uint32_t mbx_pal_addr, mbx_scale;

    /* The 3D core (see "The MBX 3D core" below). */
    int64_t m3_done_ns;             /* render done due; INT64_MIN: none */
    int64_t m3_ready_ns;            /* memory manager ready due */
    bool m3_pm_set;                 /* the memory manager was started */
    bool m3_hung;                   /* until a reset */
    bool m3_hang_needs_clock;       /* a two-unit hang: a reset alone keeps it */
    bool m3_clock_cycled;           /* the 3D clock went off since it hung */
    QEMUTimer *m3_timer;            /* render done, for its interrupt */

    /* The tile accelerator (see "The tile accelerator" below). */
    TAState ta;

    /*
     * Plane start writes in a frame, by scan line: a GSCADR or VSCADR
     * write takes effect at once, mid-frame (retropane-os rp-gpubench W1
     * and W4, 2026-10-19: written at line 320 and back at 560 every frame,
     * a band showed between them). The last complete frame is drawn so.
     */
    ScanLog scan_cur, scan_prev;

    /*
     * The rp-gpubench findings, each on by default; off only for mutation
     * checks (retropane-os emu-gpubench must fail without each).
     */
    bool rect;                      /* "mbx-3d-rect" */
    bool rows;                      /* "mbx-3d-rows" */
    bool repoint;                   /* "plane-repoint" */
    bool video_rgb;                 /* "video-rgb" */
};

/*
 * The MBX core (retropane-os docs/hw/2700g.md, "The MBX 2D engine"):
 * its register block at +0x4000 and the 2D engine's command window at
 * +0x15000. Commands run the moment their last word arrives, so the FIFO
 * always reads empty and a fence is written at once.
 */
#define MBX_BASE        0x4000
#define MBX_SIZE        0x1000
#define MBX_RESET       0x080
#define MBX_STATUS      0x12C
#define MBX_ENABLE      0x130
#define MBX_CLEAR       0x134
#define MBX_ID          0xF00
#define MBX_REV         0xF10
#define MBX_ID_VALUE    0x01020000      /* measured on the X51v */
#define MBX_REV_VALUE   0x00010000
#define MBX_2D_PORT     0x15000
#define MBX_2D_SIZE     0x1000

/* 2D command words. */
#define CMD_DEST        0xA             /* top nibble: destination surface */
#define CMD_END         0x70000000      /* end of batch */
#define CMD_KEY         0x20000001      /* colour key and mask follow */
#define CMD_BLEND       0x20000004      /* the blend state word follows */
#define ROP_PATCOPY     0xF0F0

/*
 * Offsets of the MBX block that exist (the ones Dell's driver touches).
 * Reading any other one is a bus error here; on the device unimplemented
 * addresses in the 2700G's register block hang the bus.
 */
static bool mbx_known(hwaddr off)
{
    return off == MBX_RESET || off == MBX_STATUS || off == MBX_ENABLE ||
           off == MBX_CLEAR || (off >= 0x300 && off <= 0x30C) ||
           (off >= 0x600 && off <= 0x6FC) || (off >= 0x800 && off <= 0x85C) ||
           off == MBX_ID || off == MBX_REV || off >= 0xFE0;
}

/*
 * Offsets of the MBX block that froze Windows Mobile when read on the
 * system block (rp-wmgpu v3-v6): a wrong base is caught, not read as 0.
 */
static bool system_block_freezes(hwaddr addr)
{
    return addr == MBX_STATUS || addr == 0x30C || addr == 0x85C ||
           addr == MBX_ID;
}

/*
 * 2D format codes (surface words, bits 15-19; retropane-os docs/hw/2700g.md,
 * measured 2026-10-14 by rp-mbx-blend).
 */
#define MBX_FMT(surf)       (((surf) >> 15) & 0x1F)
#define MBX_COVERAGE4       0x5         /* 4 bpp coverage, high nibble first */
/*
 * Indexed sources through the source palette (retropane-os rp-mbx-blend B9,
 * X51v 2026-10-21): 1 bpp high bit first and 8 bpp, each index a 32-bit
 * ARGB entry at the palette's address (0xC0000000, then it). 2 and 4 bpp
 * (codes 1, 2) not measured.
 */
#define MBX_INDEX1          0x0
#define MBX_INDEX8          0x3
#define MBX_ARGB4444        0x7
#define MBX_XRGB1555        0x8         /* 8 and 9: 1:5:5:5, read with alpha 0 */
#define MBX_XRGB1555_9      0x9
#define MBX_RGB565          0xA
#define MBX_ARGB8888        0xC         /* 13-15 act as 12 */

static int mbx_bpp(uint32_t dest)
{
    switch (MBX_FMT(dest)) {
    case 0x6:
        return 1;
    case 0xA:
        return 2;                       /* RGB565 */
    case 0xB:
        return 3;
    case 0xC:
        return 4;
    default:
        return 0;
    }
}

/*
 * The command parser. A command starts with a word whose top nibble names
 * it; some take more words. State words (destination, source, origin,
 * clip, key) stay set until replaced; the operation header, its colour
 * (unless bit 16) and the destination rectangle draw.
 */
enum {
    MBX_IDLE,
    MBX_DEST_ADDR,
    MBX_SRC_ADDR,
    MBX_CLIP_X,
    MBX_CLIP_Y,
    MBX_KEY,
    MBX_KEY_MASK,
    MBX_BLEND_WORD,
    MBX_COLOUR,
    MBX_XY0,
    MBX_XY1,
    MBX_SKIP,       /* drop mbx_skip words; -1: until CMD_END */
    MBX_MASK_ADDR,  /* the mask's address after 0xE4 | stride */
    MBX_PAL_ADDR,   /* the source palette's address after 0xC0000000 */
};

#define OP_NO_COLOUR    (1u << 16)
#define OP_BLEND        (1u << 17)      /* apply the blend state word */
#define OP_CLIP         (1u << 18)
#define OP_KEY          (1u << 20)
/*
 * Bit 23 is Dell's driver's "y not positive", but on the X51v it does not
 * make a copy walk bottom-up (retropane-os docs/hw/2700g.md, measured
 * 2026-10-14: an 8 px downward overlap smears exactly as a top-down copy),
 * and the driver never sends it with a real overlap. Rows always run top
 * down here; the bit is accepted and has no effect.
 */
#define OP_BOTTOM_UP    (1u << 23)
#define OP_RIGHT_LEFT   (1u << 24)
#define OP_ROTATE       (3u << 25)
#define ROP_SRCCOPY     0xCCCC
#define SCALE_1_TO_1    0x60800200

static void mbx_skip(Intel2700GState *s, int words, const char *what, uint32_t w)
{
    if (what) {
        qemu_log_mask(LOG_UNIMP, "intel-2700g: 2D %s 0x%08x\n", what, w);
    }
    s->mbx_skip = words;
    s->mbx_state = words ? MBX_SKIP : MBX_IDLE;
}

/*
 * The engine decodes 32 MiB of addresses, wrapping (measured 2026-10-14):
 * local memory at 0-16 MiB, then 16 MiB that read as this constant in
 * every word; 32 MiB mirrors 0. No address reaches system RAM.
 */
#define MBX_DECODE      0x01FFFFFFu
#define MBX_UNMAPPED    0x1000008Cu

/*
 * The stride is 15-bit two's complement: a negative one walks up through
 * memory, which is how a copy down over itself runs bottom first in one
 * command (measured 2026-10-14: exact at shifts 1 and 8; strides
 * 0x7F80 = -128 and 0x7C40 = -960).
 */
static int32_t mbx_stride(uint32_t surf)
{
    return sextract32(surf, 0, 15);
}

static uint32_t mbx_at(uint32_t surf, uint32_t addr, int x, int y)
{
    return ((addr & 0x03FFFFFC) + (uint32_t)(y * mbx_stride(surf))
            + (uint32_t)x * mbx_bpp(surf)) & MBX_DECODE;
}

static uint8_t *mbx_pixel(uint8_t *vram, uint32_t surf, uint32_t addr,
                          int x, int y)
{
    uint32_t at = mbx_at(surf, addr, x, y);

    if (at + mbx_bpp(surf) > INTEL_2700G_VRAM_SIZE) {
        return NULL;
    }
    return vram + at;
}

/* Bits per source pixel (sources know more formats than destinations). */
static int mbx_src_bits(uint32_t surf)
{
    switch (MBX_FMT(surf)) {
    case MBX_INDEX1:
        return 1;
    case MBX_INDEX8:
        return 8;
    case MBX_COVERAGE4:
        return 4;
    case MBX_ARGB4444:
    case MBX_XRGB1555:
    case MBX_XRGB1555_9:
        return 16;
    case 0xD:
    case 0xE:
    case 0xF:
        return 32;
    default:
        return mbx_bpp(surf) * 8;
    }
}

/* A source pixel: local memory, or the constant past it. */
static uint32_t mbx_read(uint8_t *vram, uint32_t surf, uint32_t addr,
                         int x, int y)
{
    int bits = mbx_src_bits(surf);
    uint32_t at = ((addr & 0x03FFFFFC) + (uint32_t)(y * mbx_stride(surf))
                   + (uint32_t)x * bits / 8) & MBX_DECODE;
    uint32_t v = 0;

    for (int k = 0; k < MAX(bits / 8, 1); k++) {
        uint32_t b = at + k < INTEL_2700G_VRAM_SIZE ? vram[at + k]
                     : (MBX_UNMAPPED >> (8 * ((at + k) & 3))) & 0xFF;
        v |= b << (8 * k);
    }
    if (bits == 4) {
        v = x & 1 ? v & 0xF : v >> 4;   /* high nibble first (measured) */
    } else if (bits == 1) {
        v = (v >> (7 - (x & 7))) & 1;   /* high bit first (B9, measured) */
    }
    return v;
}

/*
 * A pixel as 8-bit (a, r, g, b), channels widened by bit replication (as
 * measured: a 5-bit 31 blends as 255). A coverage pixel takes its colour
 * from the colour word, xRGB8888. False: a format with no known meaning.
 */
static bool mbx_argb(int fmt, uint32_t v, uint32_t colour, int c[4])
{
    switch (fmt) {
    case MBX_COVERAGE4:
        c[0] = v * 17;
        c[1] = (colour >> 16) & 0xFF;
        c[2] = (colour >> 8) & 0xFF;
        c[3] = colour & 0xFF;
        return true;
    case MBX_ARGB4444:
        for (int k = 0; k < 4; k++) {
            c[k] = ((v >> (12 - 4 * k)) & 0xF) * 17;
        }
        return true;
    case MBX_XRGB1555:
    case MBX_XRGB1555_9:
        c[0] = 0;
        for (int k = 1; k < 4; k++) {
            int f = (v >> (15 - 5 * k)) & 0x1F;
            c[k] = f << 3 | f >> 2;
        }
        return true;
    case MBX_RGB565: {
        int r = (v >> 11) & 0x1F, g = (v >> 5) & 0x3F, b = v & 0x1F;

        c[0] = 255;
        c[1] = r << 3 | r >> 2;
        c[2] = g << 2 | g >> 4;
        c[3] = b << 3 | b >> 2;
        return true;
    }
    case MBX_ARGB8888:
    case 0xD:
    case 0xE:
    case 0xF:
        for (int k = 0; k < 4; k++) {
            c[k] = (v >> (24 - 8 * k)) & 0xFF;
        }
        return true;
    default:
        return false;
    }
}

/* (a, r, g, b) to a destination pixel, truncated to its bits (measured). */
static bool mbx_pack(int fmt, const int c[4], uint32_t *v)
{
    switch (fmt) {
    case MBX_RGB565:
        *v = (c[1] >> 3) << 11 | (c[2] >> 2) << 5 | c[3] >> 3;
        return true;
    case MBX_ARGB8888:
        *v = (uint32_t)c[0] << 24 | c[1] << 16 | c[2] << 8 | c[3];
        return true;
    default:
        return false;
    }
}

/*
 * The blend (header bit 17), as measured on the X51v 2026-10-14 (rp-mbx-blend
 * B1-B3, every pixel exact): result = (s * Fs + d * Fd) >> 8 per channel,
 * saturated at 255, then truncated to the destination's bits. The blend
 * word's bits 27-24 pick Fd and 23-20 Fs; other bits changed nothing. Alpha
 * is 8-bit (4-bit values times 17) and weighs a + (a >> 7) out of 256.
 */
enum { F_ONE, F_A, F_ZERO, F_INV_A };
static const uint8_t mbx_factors[16] = {
    F_ONE, F_A, F_ZERO, F_A,            /* 3: "A" from another source? */
    F_ZERO, F_ZERO, F_ZERO, F_ZERO, F_ZERO,
    F_INV_A, F_ONE, F_INV_A, F_ONE, F_ONE, F_ONE, F_ONE,
};

static int mbx_factor(int code, int a)
{
    int w = a + (a >> 7);

    switch (mbx_factors[code & 0xF]) {
    case F_ONE:
        return 256;
    case F_A:
        return w;
    case F_ZERO:
        return 0;
    default:
        return 256 - w;
    }
}

static void mbx_blend(uint32_t word, const int src[4], int dst[4])
{
    int fs = mbx_factor(word >> 20, src[0]);
    int fd = mbx_factor(word >> 24, src[0]);

    /* The destination's own alpha (32 bpp) is kept: not measured. */
    for (int k = 1; k < 4; k++) {
        dst[k] = MIN((src[k] * fs + dst[k] * fd) >> 8, 255);
    }
}

/* How a pixel gets from the source (or colour word) to the destination. */
enum { MBX_SOLID, MBX_RAW, MBX_CONVERT, MBX_BLEND, MBX_GENERAL };

/* GDI's ROP3: bit (p << 2 | s << 1 | d) of `rop`, for every bit. */
static uint32_t mbx_rop3(uint8_t rop, uint32_t p, uint32_t src, uint32_t d)
{
    uint32_t out = 0;

    for (int k = 0; k < 32; k++) {
        int i = ((p >> k) & 1) << 2 | ((src >> k) & 1) << 1 | ((d >> k) & 1);

        out |= (uint32_t)((rop >> i) & 1) << k;
    }
    return out;
}

/* Whether a ROP3 reads the source (its result depends on S). */
static bool mbx_rop_reads_source(uint8_t rop)
{
    return ((rop >> 2) ^ rop) & 0x33;
}

/*
 * The mask's bit for pixel (i, j) of the rectangle: rows `stride` bytes
 * apart, high bit first; the bit offset measured only at width 8, where
 * offset 3 rotated each row's byte (B11): (i + offset) mod width.
 */
static bool mbx_mask_bit(Intel2700GState *s, uint8_t *vram, int i, int j)
{
    int width = (s->mbx_mask_size >> 14) & 0xFFF;
    int b = width ? (i + (int)s->mbx_mask_off) % width : i;
    uint32_t at = ((s->mbx_mask_addr & 0x03FFFFFC) +
                   (uint32_t)j * s->mbx_mask_stride + (uint32_t)b / 8) &
                  MBX_DECODE;

    if (at >= INTEL_2700G_VRAM_SIZE) {
        return false;
    }
    return (vram[at] >> (7 - b % 8)) & 1;
}

static void mbx_draw(Intel2700GState *s)
{
    uint8_t *vram = memory_region_get_ram_ptr(&s->vram);
    uint32_t op = s->mbx_op;
    uint32_t dest = s->mbx_dest;
    int bpp = mbx_bpp(dest);
    int x0 = (s->mbx_xy0 >> 16) & 0x1FFF, y0 = s->mbx_xy0 & 0x1FFF;
    int x1 = (s->mbx_xy1 >> 16) & 0x1FFF, y1 = s->mbx_xy1 & 0x1FFF;
    int cx0 = x0, cy0 = y0, cx1 = x1, cy1 = y1;
    int sfmt = MBX_FMT(s->mbx_src), dfmt = MBX_FMT(dest);
    bool indexed = sfmt == MBX_INDEX1 || sfmt == MBX_INDEX8;
    /*
     * The scale word (B9b, X51v: nearest pixel): output pixel i of the
     * rectangle shows source pixel (i * s) >> 5, s = 32 x src / dst: 32
     * is 1:1, 16 doubles, 64 halves, 21 gives x1.5's 0 0 1 1 2 3 3 4 ...
     */
    int xs = (s->mbx_scale >> 18) & 0x3FF, ys = (s->mbx_scale >> 4) & 0x3FFF;

    if (indexed) {
        sfmt = MBX_ARGB8888;            /* what the palette gives */
    }
    if (!xs || !ys) {                   /* never sent: as 1:1 (reset state */
        xs = ys = 32;                   /* not measured) */
    }
    int c[4], d[4];
    uint32_t packed;
    int how;

    if (!bpp) {
        qemu_log_mask(LOG_GUEST_ERROR, "intel-2700g: 2D destination 0x%08x:"
                      " unknown format\n", s->mbx_dest);
        return;
    }
    /*
     * Any ROP3 (retropane-os rp-mbx-blend B10, X51v 2026-10-22: all 256
     * are GDI's with the colour word as the pattern), and a ROP4 through
     * the 1 bpp mask armed by 0x4/0x5/0xE4 (B11: the low byte where the
     * mask is 1, the high where 0). Both go the general way below; the
     * mask is used by this operation only (not measured further).
     */
    bool masked = s->mbx_mask_armed;
    bool general = masked || ((op & 0xFFFF) != ROP_PATCOPY &&
                              (op & 0xFFFF) != ROP_SRCCOPY);

    s->mbx_mask_armed = false;
    /*
     * Header bit 21: the operation writes nothing (retropane-os
     * rp-mbx-blend B7c and B10d, X51v 2026-10-21/22: copies and fills, no
     * stray writes, no hang); what it is for is not known.
     */
    if (op & (1u << 21)) {
        return;
    }
    if (general && (op & OP_BLEND)) {
        qemu_log_mask(LOG_UNIMP, "intel-2700g: 2D ROP 0x%04x with blending\n",
                      op & 0xFFFF);
        return;
    }
    /*
     * With bit 17 the engine reads the source whatever the ROP (measured: a
     * fill with it blended the last source surface, not its colour).
     * Without it, copies convert between formats and ignore alpha, except
     * that a coverage source writes 32-bit pixels, coverage x 17 as alpha
     * over the colour word, whatever the destination's format (measured:
     * the 16 bpp test row read back as eight such pixels).
     */
    if (op & OP_BLEND) {
        how = MBX_BLEND;
        if (!mbx_argb(sfmt, 0, 0, c) || !mbx_pack(dfmt, c, &packed)) {
            qemu_log_mask(LOG_UNIMP, "intel-2700g: 2D blend from 0x%08x to"
                          " 0x%08x\n", s->mbx_src, dest);
            return;
        }
    } else if (general) {
        how = MBX_GENERAL;
    } else if ((op & 0xFFFF) != ROP_SRCCOPY) {
        how = MBX_SOLID;
    } else if (sfmt == MBX_COVERAGE4) {
        how = MBX_CONVERT;
        dest = (dest & ~(0x1Fu << 15)) | MBX_ARGB8888 << 15;
        dfmt = MBX_ARGB8888;
        bpp = 4;
    } else if (sfmt == dfmt) {
        how = MBX_RAW;
    } else if (mbx_argb(sfmt, 0, 0, c) && mbx_pack(dfmt, c, &packed)) {
        how = MBX_CONVERT;
    } else if (mbx_src_bits(s->mbx_src) == bpp * 8) {
        how = MBX_RAW;                  /* formats not known: copied as bits */
    } else {
        qemu_log_mask(LOG_UNIMP, "intel-2700g: 2D copy with format conversion"
                      " (0x%08x to 0x%08x)\n", s->mbx_src, s->mbx_dest);
        return;
    }
    if (op & OP_CLIP) {                 /* right and bottom exclusive */
        cx0 = MAX(x0, (int)(s->mbx_clip_x & 0x1FFF));
        cx1 = MIN(x1, (int)((s->mbx_clip_x >> 16) & 0x1FFF));
        cy0 = MAX(y0, (int)(s->mbx_clip_y & 0x1FFF));
        cy1 = MIN(y1, (int)((s->mbx_clip_y >> 16) & 0x1FFF));
    }
    /*
     * Pixel by pixel, rows top down (OP_BOTTOM_UP has no effect, as on
     * the chip), right to left with OP_RIGHT_LEFT, reading the source as
     * it is at that moment: an overlapping copy in the wrong direction
     * smears, as it does on the chip.
     *
     * Rotation (bits 25-26; retropane-os rp-mbx-blend B11, X51v
     * 2026-10-22, every pixel): the rectangle is the source's shape, w x
     * h from (x0, y0); pixel (i, j) of it lands 1: 90 degrees clockwise
     * at (x0 + h - 1 - j, y0 + i); 2: 180 at (x0 + w - 1 - i, y0 + h - 1
     * - j); 3: 270 clockwise at (x0 + j, y0 + w - 1 - i). With a clip the
     * turned pixels outside it are dropped (not measured).
     */
    int rot = (op & OP_ROTATE) >> 25;
    int w = x1 - x0, h = y1 - y0;

    if (rot) {
        cx0 = x0, cy0 = y0, cx1 = x1, cy1 = y1;
    }
    for (int j = 0; j < cy1 - cy0; j++) {
        for (int i = 0; i < cx1 - cx0; i++) {
            int ri = op & OP_RIGHT_LEFT ? cx1 - cx0 - 1 - i : i;
            int x = cx0 + ri, y = cy0 + j;
            int sx = ((s->mbx_origin >> 14) & 0x1FFF) + ((x - x0) * xs >> 5);
            int sy = (s->mbx_origin & 0x1FFF) + ((y - y0) * ys >> 5);
            int ti = x - x0, tj = y - y0;    /* in the source's shape */

            switch (rot) {
            case 1:
                x = x0 + h - 1 - tj, y = y0 + ti;
                break;
            case 2:
                x = x0 + w - 1 - ti, y = y0 + h - 1 - tj;
                break;
            case 3:
                x = x0 + tj, y = y0 + w - 1 - ti;
                break;
            }
            if (rot && (op & OP_CLIP) &&
                (x < (int)(s->mbx_clip_x & 0x1FFF) ||
                 x >= (int)((s->mbx_clip_x >> 16) & 0x1FFF) ||
                 y < (int)(s->mbx_clip_y & 0x1FFF) ||
                 y >= (int)((s->mbx_clip_y >> 16) & 0x1FFF))) {
                continue;
            }
            uint8_t *p = mbx_pixel(vram, dest, s->mbx_addr, x, y);
            uint32_t v = s->mbx_colour;

            if (how == MBX_GENERAL) {
                uint8_t rop = masked && !mbx_mask_bit(s, vram, ti, tj)
                              ? (op >> 8) & 0xFF : op & 0xFF;
                uint32_t src = 0, old = 0;

                if (!p) {
                    qemu_log_mask(LOG_UNIMP, "intel-2700g: 2D write past the"
                                  " end of local memory\n");
                    return;
                }
                if (mbx_rop_reads_source(rop)) {
                    src = mbx_read(vram, s->mbx_src, s->mbx_src_addr, sx, sy);
                    if ((op & OP_KEY) &&
                        (src & s->mbx_keymask) == s->mbx_key) {
                        continue;
                    }
                    if (sfmt != dfmt && mbx_argb(sfmt, src, s->mbx_colour, c)) {
                        mbx_pack(dfmt, c, &src);
                    }
                }
                for (int k = 0; k < bpp; k++) {
                    old |= (uint32_t)p[k] << (8 * k);
                }
                v = mbx_rop3(rop, s->mbx_colour, src, old);
                for (int k = 0; k < bpp; k++) {
                    p[k] = v >> (8 * k);
                }
                continue;
            }
            if (how != MBX_SOLID) {
                v = mbx_read(vram, s->mbx_src, s->mbx_src_addr, sx, sy);
                if (indexed) {
                    v = mbx_read(vram, MBX_ARGB8888 << 15, s->mbx_pal_addr,
                                 v, 0);
                }
                if ((op & OP_KEY) && (v & s->mbx_keymask) == s->mbx_key) {
                    continue;       /* the key colour: left as it was */
                }
            }
            if (!p) {
                /* Writes there were never measured: dropped, logged. */
                qemu_log_mask(LOG_UNIMP, "intel-2700g: 2D write past the end"
                              " of local memory\n");
                return;
            }
            if (how == MBX_CONVERT || how == MBX_BLEND) {
                mbx_argb(sfmt, v, s->mbx_colour, c);
                if (how == MBX_BLEND) {
                    uint32_t old = 0;

                    for (int k = 0; k < bpp; k++) {
                        old |= (uint32_t)p[k] << (8 * k);
                    }
                    mbx_argb(dfmt, old, 0, d);
                    mbx_blend(s->mbx_blend, c, d);
                    memcpy(c, d, sizeof(c));
                }
                mbx_pack(dfmt, c, &v);
            }
            for (int k = 0; k < bpp; k++) {
                p[k] = v >> (8 * k);
            }
        }
    }
}

static void mbx_command(Intel2700GState *s, uint32_t w)
{
    switch (s->mbx_state) {
    case MBX_IDLE:
        switch (w >> 28) {
        case 0x0:
            if (w == 1) {
                s->mbx_state = MBX_CLIP_X;
            } else {
                mbx_skip(s, -1, "command", w);
            }
            return;
        case 0x2:
            if (w == CMD_KEY) {
                s->mbx_state = MBX_KEY;
            } else if (w == CMD_BLEND) {
                s->mbx_state = MBX_BLEND_WORD;
            } else {
                mbx_skip(s, (w & 0xF) ? 1 : 0, "state", w);
            }
            return;
        case 0x3:
            s->mbx_origin = w;
            return;
        case 0x6:                       /* kept until replaced (B9b) */
            s->mbx_scale = w;
            return;
        case 0x7:                       /* end of batch */
            return;
        case 0x8:
            s->mbx_op = w;
            s->mbx_state = w & OP_NO_COLOUR ? MBX_XY0 : MBX_COLOUR;
            return;
        case 0x9:
            s->mbx_src = w;
            s->mbx_state = MBX_SRC_ADDR;
            return;
        case CMD_DEST:
            s->mbx_dest = w;
            s->mbx_state = MBX_DEST_ADDR;
            return;
        case 0x4:                       /* mask bit offset (B11) */
            s->mbx_mask_off = (w >> 14) & 7;
            return;
        case 0x5:                       /* mask width << 14 | rows (B11) */
            s->mbx_mask_size = w & 0x0FFFFFFF;
            return;
        case 0xE:
            if ((w >> 24) == 0xE4) {    /* mask stride, then its address */
                s->mbx_mask_stride = w & 0x7FFF;
                s->mbx_state = MBX_MASK_ADDR;
            } else {
                mbx_skip(s, 1, "mask", w);
            }
            return;
        case 0xC:                       /* the source palette's address */
            s->mbx_state = MBX_PAL_ADDR;
            return;
        case 0xD:                       /* the brush palette: not measured */
            mbx_skip(s, 1, "brush palette", w);
            return;
        default:
            mbx_skip(s, -1, "command", w);
            return;
        }
    case MBX_DEST_ADDR:
        s->mbx_addr = w;
        break;
    case MBX_MASK_ADDR:
        s->mbx_mask_addr = w;
        s->mbx_mask_armed = true;
        break;
    case MBX_PAL_ADDR:                  /* kept until replaced (B9d) */
        s->mbx_pal_addr = w;
        break;
    case MBX_SRC_ADDR:
        s->mbx_src_addr = w;
        break;
    case MBX_CLIP_X:
        s->mbx_clip_x = w;
        s->mbx_state = MBX_CLIP_Y;
        return;
    case MBX_CLIP_Y:
        s->mbx_clip_y = w;
        break;
    case MBX_KEY:
        s->mbx_key = w;
        s->mbx_state = MBX_KEY_MASK;
        return;
    case MBX_KEY_MASK:
        s->mbx_keymask = w;
        s->mbx_key &= w;
        break;
    case MBX_BLEND_WORD:                /* kept until replaced, as on the chip */
        s->mbx_blend = w;
        break;
    case MBX_COLOUR:
        s->mbx_colour = w;
        s->mbx_state = MBX_XY0;
        return;
    case MBX_XY0:
        s->mbx_xy0 = w;
        s->mbx_state = MBX_XY1;
        return;
    case MBX_XY1:
        s->mbx_xy1 = w;
        s->mbx_state = MBX_IDLE;
        mbx_draw(s);
        return;
    default:                            /* MBX_SKIP */
        if (s->mbx_skip > 0) {
            if (--s->mbx_skip == 0) {
                s->mbx_state = MBX_IDLE;
            }
        } else if (w == CMD_END) {
            s->mbx_state = MBX_IDLE;
        }
        return;
    }
    s->mbx_state = MBX_IDLE;
}

/*
 * The display's events (retropane-os docs/hw/2700g.md, measured on the X51v
 * 2026-10-14 by rp-mbx-blend): 645 lines a frame (0-644) at 27.46 us a line,
 * 56.46 Hz. DINTRS stays a plain read/write register (a 1 written sets a
 * bit, as on the chip); the hardware sets HBLNK0 (bit 0) as each line
 * starts and VEVENT0 (bit 2) as the line in DVECTRL bits 16-27 starts.
 * HBLNK1 and VEVENT1 never set; neither do the under/overrun bits here.
 * The interrupt (GPIO85 on the X51v, low when asserted) is asserted while
 * an event enabled in DINTRE is set and MINTENABLE bit 15 is on.
 * Events are applied when the registers are touched or a timer, armed only
 * for an enabled event not yet set, fires: no per-line timer otherwise.
 */
#define LINE_NS             27460       /* at Windows Mobile's DISPPLL */
#define DISPPLL_WM          0xEC5
#define FRAME_LINES         645
#define EV_HBLNK0           (1u << 0)
#define EV_VEVENT0          (1u << 2)
#define DVECTRL_VLINE(v)    (((v) >> 16) & 0xFFF)
#define MINT_DISPLAY        (1u << 15)

static int64_t i2700g_line(Intel2700GState *s)
{
    return s->ev_base +
           (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->ev_epoch) / s->line_ns;
}

/*
 * A scan line's time at display PLL setting `v` (13 MHz x M / (N x 2^P);
 * M bits 12-7, N 6-4, P 3-1), in proportion to Windows Mobile's 0xEC5
 * (23.5625 MHz: 27.46 us a line, 56.46 Hz, measured). The loader moves
 * the panel to 0xFC5, 60 Hz (retropane-os Display::adopt; display
 * calibration C3). 0 for a setting that makes no clock.
 */
static int64_t line_ns_for(uint32_t v)
{
    int64_t m = (v >> 7) & 63, n = (v >> 4) & 7, p = (v >> 1) & 7;

    if (!(v & 1) || m == 0 || n == 0) {
        return 0;
    }
    return LINE_NS * 29 * (n << p) / (16 * m);
}

/* A new display clock: the line count carries on at the new pace. */
static void i2700g_set_pll(Intel2700GState *s, uint32_t v)
{
    int64_t ns = line_ns_for(v);

    if (ns == 0) {
        qemu_log_mask(LOG_UNIMP, "intel-2700g: DISPPLL 0x%x makes no clock;"
                      " the line time is kept\n", v);
        return;
    }
    s->ev_base = i2700g_line(s);
    s->ev_epoch = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->line_ns = ns;
}

/* A plane start write, kept by the scan line it came on. */
static void scan_note(Intel2700GState *s, bool video, uint32_t val)
{
    int64_t now = i2700g_line(s), frame = now / FRAME_LINES;
    ScanLog *c = &s->scan_cur;

    if (c->frame != frame) {
        s->scan_prev = *c;
        c->frame = frame;
        c->start[0] = s->regs[R_GSCADR / 4];
        c->start[1] = s->regs[R_VSCADR / 4];
        c->n = 0;
    }
    if (c->n < SCAN_EVENTS) {
        c->ev[c->n].line = now % FRAME_LINES;
        c->ev[c->n].video = video;
        c->ev[c->n].val = val;
        c->n++;
    }
}

/*
 * The last complete frame's plane start writes, if it had any: the
 * frame just before the one being scanned.
 */
static const ScanLog *scan_last(Intel2700GState *s)
{
    int64_t frame = i2700g_line(s) / FRAME_LINES;

    if (s->scan_cur.frame == frame - 1) {
        return &s->scan_cur;
    }
    if (s->scan_cur.frame == frame && s->scan_prev.frame == frame - 1) {
        return &s->scan_prev;
    }
    return NULL;
}

/* A plane's start register as row `y` was scanned in `log`'s frame. */
static uint32_t scan_value(const ScanLog *log, bool video, int y)
{
    uint32_t v = log->start[video];

    for (int i = 0; i < log->n; i++) {
        if (log->ev[i].video == video && log->ev[i].line < y) {
            v = log->ev[i].val;
        }
    }
    return v;
}

/* The first line after `after` (lines since the epoch) that is `vline`. */
static int64_t i2700g_next_vline(int64_t after, uint32_t vline)
{
    int64_t at = after - after % FRAME_LINES + vline;

    if (vline >= FRAME_LINES) {
        return -1;                      /* never reached */
    }
    return at > after ? at : at + FRAME_LINES;
}

static void i2700g_events(Intel2700GState *s)
{
    int64_t now = i2700g_line(s);
    int64_t v = i2700g_next_vline(s->ev_line,
                                  DVECTRL_VLINE(s->regs[R_DVECTRL / 4]));

    if (now <= s->ev_line) {
        return;
    }
    s->regs[R_DINTRS / 4] |= EV_HBLNK0;
    if (v >= 0 && v <= now) {
        s->regs[R_DINTRS / 4] |= EV_VEVENT0;
    }
    s->ev_line = now;
}

static void i2700g_irq_update(Intel2700GState *s)
{
    uint32_t status = s->regs[R_DINTRS / 4], enable = s->regs[R_DINTRE / 4];
    bool on = s->regs[R_MINTENABLE / 4] & MINT_DISPLAY;
    uint32_t awaited = on ? enable & ~status : 0;
    int64_t next = -1;

    qemu_set_irq(s->irq, on && (status & enable));
    if (awaited & EV_HBLNK0) {
        next = s->ev_line + 1;
    }
    if (awaited & EV_VEVENT0) {
        int64_t v = i2700g_next_vline(s->ev_line,
                                      DVECTRL_VLINE(s->regs[R_DVECTRL / 4]));

        if (v >= 0 && (next < 0 || v < next)) {
            next = v;
        }
    }
    if (next >= 0) {
        timer_mod(s->ev_timer,
                  s->ev_epoch + (next - s->ev_base) * s->line_ns);
    } else {
        timer_del(s->ev_timer);
    }
}

static void i2700g_ev_tick(void *opaque)
{
    Intel2700GState *s = opaque;

    i2700g_events(s);
    i2700g_irq_update(s);
}

/*
 * The MBX 3D core's direct path (retropane-os ADR-0024/ADR-0026,
 * docs/hw/2700g.md "The scene bytes"), as measured on the X51v by rp-mbx3d
 * versions 3-23 and rp-mbx3d-api runs 1-3. A port of rp-mbx3d-render's
 * host model (drivers/mbx3d-render/src/model.rs): the two must agree, so a
 * change here goes there too.
 *
 * Writing 1 to 0x680 renders the region array at 0x608: two words a tile
 * (x | y << 8, bit 31 on the last; the tile's object list), each 8 x 16
 * tile written whole into the target at 0x65C (stride 0x660 words),
 * uncovered pixels white, unlisted tiles untouched, and a tile whose header
 * has bit 25 (the TA's empty tile: rp-tabench run 4, "tiles without a quad
 * left untouched") skipped. Lists hold strip pointers up to an 0xF... end
 * word, an 0xE... word linking on to the list's next block (the TA's
 * 16-word blocks, word 15: Dell's captured frame, retropane-os
 * local/g7-dell-frame.bin). A strip pointer: bits 30-25 a triangle mask
 * (bit 30 the strip's first triangle), bits 24-23 the object's class (1
 * flat or Gouraud, 2 one texture, 3 two, 0 the GLES clear's colourless
 * form), bits 22-21 its corners less three, bits 20-0 the offset in words
 * from 0x60C: 0x40800000 the flat 17-word triangle, 0x41000000 the
 * textured 26-word one, 0x60A00000 and 0x61200000 their four-corner
 * forms (all measured); objects of five and six corners and masks with
 * some triangles clear are the TA's (Dell's frame's lists, e.g. 0x48ea7340
 * and 0x08ea9180: a six-corner strip's first and fourth, its fourth only),
 * drawn as the strip's triangles, each the corners i, i+1, i+2 in strip
 * order (odd ones i, i+2, i+1: the winding kept). Class 0 (rp-tabench run
 * 4: the clear's object drew nothing and nothing after it in its tile,
 * audit C80) leaves the tile white and stops its list, logged; class 3
 * hangs the core (rp-glesfeat M), a hang a reset alone keeps until the 3D
 * clock goes off (rp-glesfeat M2, audit C53). Flat shading
 * takes the first vertex's colour, TSP bit 22 Gouraud; textures are
 * twiddled, point sampled at u, v corrected by the corners' 1/w (rp-glesfeat
 * test P; Gouraud colours stay screen-linear: not measured), TEX0 bits 15-13 the format, 27-24/23-20 the
 * sides, 31-28 the address modes (wrap, mirror, clamp); TSP bit 13 blends
 * with the factors in bits 31-26 (each term value x factor >> 8, alpha
 * factors a and 256 - a); TSP bits 11-9 compare depth in GL order (all
 * eight, "less" passing a smaller z: rp-glesfeat D, 2026-10-18), bit 7
 * set = no write; the object's first word is the alpha test (bits 31-29
 * the compare in GL order, 28-21 the reference: rp-glesfeat A), a pixel
 * failing it neither drawn nor writing depth; each
 * tile's depth starts at 0x6DC as a float if its bit 0 is set, else
 * undefined (no compare passes but "always"). Render done (status bit 2)
 * comes ~10 us + 5.25 us a tile + a quad's cost a tile later (fitted to
 * run 2); the parameter memory manager says ready (bit 6) 164 us after
 * 0x838 = 1, only with the 3D clock on (MBXCLK bits 1-0 = 2); without both
 * a start does nothing. TSP bits 16 and 19 hang the core until a reset.
 *
 * Assumed (not measured): pixel centres at +0.5 with a top-left fill rule,
 * Gouraud and modulate rounding, both windings drawn, 0x654/0x658 not
 * clipping. The core keeps its state across the 3D clock off (T9, measured:
 * rp-mbx3d-api run 4).
 * (Version 23's "less never passes" was the depth mode written into the
 * alpha-test bits: an alpha test "alpha < 0".) Not modelled:
 * the interrupt line (render done never edged
 * GPIO85), filtering, depth across renders (0x674).
 */
#define R_MBXCLK            0x0054
#define M3_START            0x680
#define M3_PM_GO            0x838
#define M3_RENDER_DONE      (1u << 2)
/*
 * Set with render done on the X51v, meaning not known (retropane-os
 * rp-gpubench run FI, 2026-10-22: 0x12c read 0x0c or 0x4c at the end of
 * every render, enables 0 or all; the clear wipes it).
 */
#define M3_RENDER_DONE_B3   (1u << 3)
#define M3_PM_READY         (1u << 6)
#define M3_LAST             (1u << 31)
#define M3_ADDR_MASK        0x01FFFFFCu
/*
 * Strip pointers (see above). Four-corner objects (retropane-os R78 item
 * 3): the flat one drew exactly as its two triangles on the X51v
 * (rp-glesfeat G2); the textured one is Dell's display driver's rectangle
 * (ddi_2700g.dll 0x02117d9c, 0x02118414).
 */
#define M3_PTR_MASK(p)      (((p) >> 25) & 0x3F)  /* bit 5: the first triangle */
#define M3_PTR_CLASS(p)     (((p) >> 23) & 3)
#define M3_PTR_CORNERS(p)   ((((p) >> 21) & 3) + 3)
#define M3_LINK             0xEu                  /* top nibble */
#define M3_END              0xFu
#define M3_REGION_EMPTY     (1u << 25)
#define M3_LIST_MAX         16384                 /* words a tile's list */
#define M3_TSP_GOURAUD      (1u << 22)
#define M3_TSP_BLEND        (1u << 13)
#define M3_TSP_NO_WRITE     (1u << 7)
#define M3_TSP_HANGS        ((1u << 16) | (1u << 19))
#define M3_TILE_W           8
#define M3_TILE_H           16
#define M3_NONE             INT64_MIN

typedef struct M3Vertex {
    double x, y, z, u, v;
    double u1, v1;                  /* unit 1's (a two-unit object) */
    double rhw;                     /* 1/w: u, v are corrected by it */
    uint32_t argb;
} M3Vertex;

typedef struct M3Obj {
    uint32_t isp;                   /* the alpha test: 31-29, 28-21 */
    uint32_t tsp;
    bool textured;
    uint32_t tex[3];
    bool two;                       /* a second unit (class 3) */
    uint32_t tex1[3];               /* unit 1's TEX0-2 */
    M3Vertex v[3];
} M3Obj;

/*
 * Dell's full 3D register table (retropane-os 2700g.md "Solved
 * 2026-11-18", Half-Life kit 112, runs 222-225 on the X51v: 0x61C
 * 0x00020007 and 0x648 1). Under it a two-unit object draws (run 224,
 * unit 1's TEX2 bit 27 clear); under the smaller table rp-glesfeat M used
 * (0x61C 0x00020004, 0x648 0) its objects, unit 1's bit 27 clear in all
 * three, hung the 3D core (M, M2, audit C53); Half-Life's, bit 27 set,
 * draw under that smaller table (os-0012, 2026-12-07: 0 render hangs).
 * Assumed: either one is enough (the words never isolated one by one).
 */
static bool m3_two_units_draw(Intel2700GState *s)
{
    return s->mbx[0x61C / 4] == 0x00020007 && (s->mbx[0x648 / 4] & 1);
}

typedef struct M3Tile {
    uint32_t x, y;
    uint32_t c[M3_TILE_W * M3_TILE_H];
    double z[M3_TILE_W * M3_TILE_H];
} M3Tile;

static uint32_t m3_word(Intel2700GState *s, uint32_t a)
{
    a &= M3_ADDR_MASK;
    if (a + 4 > INTEL_2700G_VRAM_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR, "intel-2700g: 3D read past local"
                      " memory at 0x%08x\n", a);
        return 0;
    }
    return ldl_le_p((uint8_t *)memory_region_get_ram_ptr(&s->vram) + a);
}

static double m3_float(uint32_t w)
{
    float f;

    memcpy(&f, &w, sizeof(f));
    return f;
}

/*
 * An object of `n` corners (3 to 6), its corners in v[] (strip order):
 * the header, the x/y pairs, then z, 1/w and the colours (with u and v
 * when textured), n of each. Its triangles are drawn from o->v[] by
 * m3_triangle.
 */
typedef struct M3Strip {
    M3Obj o;                        /* the header; v[] set per triangle */
    int n;
    M3Vertex v[6];
} M3Strip;

static void m3_strip(Intel2700GState *s, uint32_t at, bool textured, int n,
                     M3Strip *st, bool two)
{
    /*
     * A two-unit object (class 3, as this model's TA writes it): the ISP,
     * unit 0's TEX0-2, unit 1's, the TSP; each corner's colour, u0, v0,
     * u1, v1.
     */
    uint32_t h = two ? 8 : textured ? 5 : 2, cw = two ? 5 : 3;
    M3Obj *o = &st->o;
    int k;

    st->n = n;
    textured |= two;
    o->textured = textured;
    o->two = two;
    o->isp = m3_word(s, at);
    o->tsp = m3_word(s, at + 4 * (h - 1));
    for (k = 0; k < 3 && textured; k++) {
        o->tex[k] = m3_word(s, at + 4 * (1 + k));
        o->tex1[k] = two ? m3_word(s, at + 4 * (4 + k)) : 0;
    }
    for (k = 0; k < n; k++) {
        M3Vertex *v = &st->v[k];

        v->x = m3_float(m3_word(s, at + 4 * (h + 2 * k)));
        v->y = m3_float(m3_word(s, at + 4 * (h + 1 + 2 * k)));
        v->z = m3_float(m3_word(s, at + 4 * (h + 2 * n + k)));
        v->rhw = m3_float(m3_word(s, at + 4 * (h + 3 * n + k)));
        v->u1 = v->v1 = 0;
        if (textured) {
            v->argb = m3_word(s, at + 4 * (h + 4 * n + cw * k));
            v->u = m3_float(m3_word(s, at + 4 * (h + 4 * n + cw * k + 1)));
            v->v = m3_float(m3_word(s, at + 4 * (h + 4 * n + cw * k + 2)));
            if (two) {
                v->u1 = m3_float(m3_word(s, at + 4 * (h + 4 * n + cw * k + 3)));
                v->v1 = m3_float(m3_word(s, at + 4 * (h + 4 * n + cw * k + 4)));
            }
        } else {
            v->argb = m3_word(s, at + 4 * (h + 4 * n + k));
            v->u = v->v = 0;
        }
    }
}

static uint32_t m3_twiddle(uint32_t x, uint32_t y)
{
    uint32_t r = 0;
    int b;

    for (b = 0; b < 16; b++) {
        r |= ((y >> b) & 1) << (2 * b) | ((x >> b) & 1) << (2 * b + 1);
    }
    return r;
}

/*
 * A rectangular texture's texel order, `1 << bu` across and `1 << bv` down
 * (retropane-os rp-gpubench G4a, 2026-10-19: 64 x 32, 32 x 64 and
 * 512 x 1024 drew right): twiddled over the shorter side's bits, the
 * longer side's remaining bits above them. A square is m3_twiddle.
 */
static uint32_t m3_twiddle_rect(uint32_t x, uint32_t y, int bu, int bv)
{
    int s = bu < bv ? bu : bv;
    uint32_t mask = (1u << s) - 1;
    uint32_t high = bu > bv ? x >> s : y >> s;

    return m3_twiddle(x & mask, y & mask) | high << (2 * s);
}

static int64_t m3_address(double c, int64_t side, uint32_t mode)
{
    int64_t i = (int64_t)floor(c * side), p;

    switch (mode) {
    case 0:                             /* wrap */
        return ((i % side) + side) % side;
    case 1:                             /* mirror */
        p = ((i % (2 * side)) + 2 * side) % (2 * side);
        return p >= side ? 2 * side - 1 - p : p;
    case 2:                             /* clamp */
        return i < 0 ? 0 : i > side - 1 ? side - 1 : i;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "intel-2700g: texture address mode 3"
                      " (broke sampling on the device)\n");
        return 0;
    }
}

static uint32_t m3_wide(uint32_t c, int bits)
{
    switch (bits) {
    case 5:
        return c << 3 | c >> 2;
    case 6:
        return c << 2 | c >> 4;
    case 4:
        return c * 17;
    case 3:
        return c << 5 | c << 2 | c >> 1;
    default:                            /* 2 */
        return c * 85;
    }
}

static uint32_t m3_argb(uint32_t a, uint32_t r, uint32_t g, uint32_t b)
{
    return a << 24 | r << 16 | g << 8 | b;
}

/* Texel (x, y) of the texture, ARGB8888. */
static uint32_t m3_texel(Intel2700GState *s, const uint32_t tex[3],
                         uint32_t level, uint32_t x, uint32_t y)
{
    uint32_t base = (tex[1] & 0x01FFFFFF) << 7;
    uint32_t format = (tex[0] >> 13) & 0x1F, a, t, k, i;
    /* The two sides' codes apart (rp-gpubench G4a). */
    int bu = 3 + ((tex[0] >> 24) & 15);
    int bv = s->rect ? 3 + ((tex[0] >> 20) & 15) : bu;

    /* Mip levels after the base, each after the larger one (version 25). */
    for (k = 0; k < level; k++) {
        base += ((1u << bu) >> k) * ((1u << bv) >> k) *
                (format == 12 ? 4 : format == 10 ? 1 : 2);
    }
    bu = bu > (int)level ? bu - (int)level : 0;
    bv = bv > (int)level ? bv - (int)level : 0;
    /*
     * TEX0 bit 0 with TEX1 bit 29: row order at a stride of the width
     * (retropane-os rp-gpubench GC2CH, GC2CI on the X51v), no levels: a
     * carousel page read in place (R491).
     */
    if (s->rows && (tex[0] & 1) && (tex[1] & (1u << 29))) {
        i = y << bu | x;
    } else {
        i = m3_twiddle_rect(x, y, bu, bv);
    }

    switch (format) {
    case 12:                            /* ARGB8888 (rp-mbx3d version 24) */
        return m3_word(s, base + 4 * i);
    case 10: {
        /*
         * 8-bit grey (the GLES driver's GL_LUMINANCE): the byte in every
         * channel, alpha too (rp-glesfeat L, 2026-10-18, one-value
         * textures; the bytes' twiddled order is assumed, as 16-bit).
         */
        uint32_t b = base + i;
        uint32_t g = m3_word(s, b & ~3u) >> (8 * (b & 3)) & 0xFF;

        return m3_argb(g, g, g, g);
    }
    case 28:                            /* PVRTC 4 bpp */
    case 16: {                          /* PVRTC 2 bpp */
        /*
         * Approximate (exact for solid blocks, as version 24 drew them):
         * the block's colour A; modulation and the blending between
         * blocks not modelled. Blocks in twiddled order, the modulation
         * word first (version 24: swapped drew black).
         */
        uint32_t bw = format == 28 ? 4 : 8;
        uint32_t c = m3_word(s, base + 8 * m3_twiddle(x / bw, y / 4) + 4)
                     & 0xFFFF;

        if (c & 0x8000) {
            return m3_argb(255, m3_wide((c >> 10) & 31, 5),
                           m3_wide((c >> 5) & 31, 5), m3_wide((c >> 1) & 15, 4));
        }
        return m3_argb(m3_wide((c >> 12) & 7, 3), m3_wide((c >> 8) & 15, 4),
                       m3_wide((c >> 4) & 15, 4), m3_wide((c >> 1) & 7, 3));
    }
    }
    a = base + 2 * i;
    t = m3_word(s, a & ~3u) >> (8 * (a & 2)) & 0xFFFF;
    switch (format) {
    case 0:                             /* ARGB1555 */
        return m3_argb(t & 0x8000 ? 255 : 0, m3_wide((t >> 10) & 31, 5),
                       m3_wide((t >> 5) & 31, 5), m3_wide(t & 31, 5));
    case 2:                             /* RGB565 */
        return m3_argb(255, m3_wide(t >> 11, 5), m3_wide((t >> 5) & 63, 6),
                       m3_wide(t & 31, 5));
    case 4:                             /* ARGB4444 */
        return m3_argb(m3_wide(t >> 12, 4), m3_wide((t >> 8) & 15, 4),
                       m3_wide((t >> 4) & 15, 4), m3_wide(t & 15, 4));
    case 6:                             /* RGB332 in the low byte */
        return m3_argb(255, m3_wide((t >> 5) & 7, 3),
                       m3_wide((t >> 2) & 7, 3), m3_wide(t & 3, 2));
    default:
        qemu_log_mask(LOG_UNIMP, "intel-2700g: texel format %u not decoded"
                      " on the device\n", format);
        return 0xFF000000;
    }
}

/*
 * The texture at (u, v), 0 to 1 across it: point sampled, or with TEX1
 * bit 31 bilinear (version 24: weights between texel centres, each
 * channel truncated; the caller samples at the pixel's corner).
 */
static uint32_t m3_sample(Intel2700GState *s, const uint32_t tex[3],
                          double u, double v, uint32_t level)
{
    uint32_t tex0 = tex[0], mu = tex0 >> 30, mv = (tex0 >> 28) & 3, r = 0;
    uint32_t ku = (tex0 >> 24) & 15, kv = (tex0 >> 20) & 15;
    int64_t su, sv;
    double tu, tv, fx, fy;
    int64_t x0, y0;
    uint32_t q[4];
    int i;

    /*
     * A level past the smaller side's 1-texel mip is sampled there (not
     * measured on the device): a side of 0 divided the host by 0 (a
     * lightmap page's level from its face's size, 2026-12-07).
     */
    if (level > 3 + MIN(ku, kv)) {
        level = 3 + MIN(ku, kv);
    }
    su = (8ll << ku) >> level;
    sv = (8ll << kv) >> level;

    if (!(tex[1] & (1u << 31))) {
        return m3_texel(s, tex, level, m3_address(u, su, mu),
                        m3_address(v, sv, mv));
    }
    tu = u * su - 0.5;
    tv = v * sv - 0.5;
    x0 = (int64_t)floor(tu);
    y0 = (int64_t)floor(tv);
    fx = tu - x0;
    fy = tv - y0;
    for (i = 0; i < 4; i++) {
        double cu = (double)(x0 + (i & 1)) / su + 0.5 / su;
        double cv = (double)(y0 + (i >> 1)) / sv + 0.5 / sv;

        q[i] = m3_texel(s, tex, level, m3_address(cu, su, mu),
                        m3_address(cv, sv, mv));
    }
    for (i = 0; i < 32; i += 8) {
        double c0 = (q[0] >> i) & 0xFF, c1 = (q[1] >> i) & 0xFF;
        double c2 = (q[2] >> i) & 0xFF, c3 = (q[3] >> i) & 0xFF;
        double top = c0 * (1 - fx) + c1 * fx, bottom = c2 * (1 - fx) + c3 * fx;
        uint32_t c = (uint32_t)floor(top * (1 - fy) + bottom * fy);

        r |= (c > 255 ? 255 : c) << i;
    }
    return r;
}

static uint32_t m3_modulate(uint32_t t, uint32_t c)
{
    uint32_t r = 0;
    int i;

    for (i = 0; i < 32; i += 8) {
        r |= ((((t >> i) & 0xFF) * ((c >> i) & 0xFF) + 127) / 255) << i;
    }
    return r;
}

static uint32_t m3_weigh(uint32_t a)
{
    return a == 255 ? 256 : a;
}

static uint32_t m3_blend(uint32_t tsp, uint32_t src, uint32_t dst)
{
    uint32_t fs = (tsp >> 29) & 7, fd = (tsp >> 26) & 7, r = 0;
    bool on = tsp & M3_TSP_BLEND;
    /*
     * An alpha of 255 weighs 256 (retropane-os R421, rp-gpubench run P2's
     * P2c: 0xc08040 at alpha 0xFF over black stores 0xc08040 exactly, not
     * one step low; at 0x55 and 0xAA it stores value x a >> 8 exactly, so
     * a + (a >> 7) is ruled out: it gives 0x80 at 0xAA, the X51v 0x7f). The
     * destination's alpha the same way (assumed: not measured alone).
     */
    uint32_t sa = on ? m3_weigh(src >> 24) : 256;
    uint32_t da = on ? m3_weigh(dst >> 24) : 256;
    int i;

    for (i = 0; i < 32; i += 8) {
        uint32_t sc = (src >> i) & 0xFF, dc = (dst >> i) & 0xFF;
        uint32_t f[2], code[2] = { fs, fd }, other[2] = { dc, sc }, v;
        int k;

        for (k = 0; k < 2; k++) {
            switch (code[k]) {
            case 0:
                f[k] = 0;
                break;
            case 1:
                f[k] = 256;
                break;
            case 2:
                f[k] = other[k];
                break;
            case 3:
                f[k] = 256 - other[k];
                break;
            case 4:
                f[k] = sa;
                break;
            case 5:
                f[k] = 256 - sa;
                break;
            case 6:
                f[k] = da;
                break;
            default:
                f[k] = 256 - da;
                break;
            }
        }
        v = ((sc * f[0]) >> 8) + ((dc * f[1]) >> 8);
        r |= (v > 255 ? 255 : v) << i;
    }
    return r;
}

static double m3_edge(const M3Vertex *a, const M3Vertex *b, double x,
                      double y)
{
    return (b->x - a->x) * (y - a->y) - (b->y - a->y) * (x - a->x);
}

/* The texture coordinates of object `o` at (x, y). */
/*
 * u, v at screen weights w[]: corrected by each corner's 1/w, as the X51v
 * draws (retropane-os rp-glesfeat test P run 1, R289, 2026-11-16: 31 of 31
 * and 34 of 36 probes the perspective-correct texel, none the affine one):
 * u = sum(w u rhw) / sum(w rhw). With the three 1/w equal (every object
 * before R289 sent 1.0) that is the affine sum, taken as such so those
 * pictures stay bit for bit; a 1/w that isn't a positive finite number
 * falls back to it too (never measured).
 */
static void m3_tex_uv(const M3Vertex *v, const double w[3], double *u,
                      double *vv)
{
    double r = w[0] * v[0].rhw + w[1] * v[1].rhw + w[2] * v[2].rhw;
    bool flat = v[0].rhw == v[1].rhw && v[1].rhw == v[2].rhw;
    int i;

    for (i = 0; i < 3 && !flat; i++) {
        flat = !isfinite(v[i].rhw) || v[i].rhw <= 0;
    }
    if (flat || r == 0) {
        *u = w[0] * v[0].u + w[1] * v[1].u + w[2] * v[2].u;
        *vv = w[0] * v[0].v + w[1] * v[1].v + w[2] * v[2].v;
        return;
    }
    *u = (w[0] * v[0].u * v[0].rhw + w[1] * v[1].u * v[1].rhw +
          w[2] * v[2].u * v[2].rhw) / r;
    *vv = (w[0] * v[0].v * v[0].rhw + w[1] * v[1].v * v[1].rhw +
           w[2] * v[2].v * v[2].rhw) / r;
}

static void m3_uv(const M3Obj *o, double x, double y, double area,
                  double *u, double *v)
{
    double w[3];
    int i;

    for (i = 0; i < 3; i++) {
        w[i] = m3_edge(&o->v[(i + 1) % 3], &o->v[(i + 2) % 3], x, y) / area;
    }
    m3_tex_uv(o->v, w, u, v);
}

/*
 * The mip level a pixel samples: with TEX1 bits 30-29 = 1 (the nearest
 * level), the one whose texels match the pixels (the larger step in
 * texels across and down; version 25: a 64 x 64 texture over 16 and 8 px
 * drew levels 2 and 3), up to TEX0 bits 12-9 (0: the base only). Between
 * powers of two the nearest in log2 is assumed.
 */
static uint32_t m3_mip_level(const M3Obj *o, double x, double y, double area)
{
    double u0, v0, u1, v1, u2, v2, size, step;
    uint32_t top, level;

    if ((o->tex[1] & 0x60000000) != 0x20000000) {
        return 0;
    }
    size = 8u << ((o->tex[0] >> 24) & 15);
    m3_uv(o, x, y, area, &u0, &v0);
    m3_uv(o, x + 1, y, area, &u1, &v1);
    m3_uv(o, x, y + 1, area, &u2, &v2);
    step = fmax(hypot(u1 - u0, v1 - v0), hypot(u2 - u0, v2 - v0)) * size;
    top = MIN((o->tex[0] >> 9) & 15, ((o->tex[0] >> 24) & 15) + 3);
    if (step <= 1) {
        return 0;
    }
    level = (uint32_t)lround(log2(step));
    return MIN(level, top);
}

/* A compare in GL order: never, <, ==, <=, >, !=, >=, always. */
static bool m3_compare(uint32_t mode, double a, double b)
{
    switch (mode & 7) {
    case 0:
        return false;
    case 1:
        return a < b;
    case 2:
        return a == b;
    case 3:
        return a <= b;
    case 4:
        return a > b;
    case 5:
        return a != b;
    case 6:
        return a >= b;
    default:
        return true;
    }
}

static void m3_draw(Intel2700GState *s, const M3Obj *o, M3Tile *t)
{
    const M3Vertex *v = o->v;
    double area = m3_edge(&v[0], &v[1], v[2].x, v[2].y), sg;
    uint32_t mode = (o->tsp >> 9) & 7;
    int px, py, i;

    if (area == 0) {
        return;
    }
    sg = area > 0 ? 1 : -1;
    /*
     * Only the pixels inside the triangle's bounds and one more are tested
     * (retropane-os R620/R622): a pixel outside them fails the inside test
     * anyway (the triangle is the hull of its corners, and the edge sums in
     * doubles are exact to far below a pixel), and a pixel that fails it
     * changes nothing. A corner that isn't a finite number keeps the whole
     * tile. The same picture, about a quarter less of the model's time
     * (retropane-os's PC player, every frame of a 1,911-frame demo hashed
     * the same either way).
     */
    int px0 = 0, px1 = M3_TILE_W, py0 = 0, py1 = M3_TILE_H;
    if (isfinite(v[0].x) && isfinite(v[1].x) && isfinite(v[2].x) &&
        isfinite(v[0].y) && isfinite(v[1].y) && isfinite(v[2].y)) {
        double lx = fmin(fmin(v[0].x, v[1].x), v[2].x) - t->x - 1.5;
        double hx = fmax(fmax(v[0].x, v[1].x), v[2].x) - t->x + 1.0;
        double ly = fmin(fmin(v[0].y, v[1].y), v[2].y) - t->y - 1.5;
        double hy = fmax(fmax(v[0].y, v[1].y), v[2].y) - t->y + 1.0;
        px0 = lx <= 0 ? 0 : lx >= M3_TILE_W ? M3_TILE_W : (int)lx;
        px1 = hx <= 0 ? 0 : hx >= M3_TILE_W ? M3_TILE_W : (int)ceil(hx);
        py0 = ly <= 0 ? 0 : ly >= M3_TILE_H ? M3_TILE_H : (int)ly;
        py1 = hy <= 0 ? 0 : hy >= M3_TILE_H ? M3_TILE_H : (int)ceil(hy);
    }
    for (py = py0; py < py1; py++) {
        for (px = px0; px < px1; px++) {
            double x = t->x + px + 0.5, y = t->y + py + 0.5, w[3], z;
            bool inside = true;
            int k = py * M3_TILE_W + px;
            uint32_t src;

            for (i = 0; i < 3; i++) {
                const M3Vertex *a = &v[(i + 1) % 3], *b = &v[(i + 2) % 3];
                double ei = m3_edge(a, b, x, y) * sg;
                double dx = (b->x - a->x) * sg, dy = (b->y - a->y) * sg;
                bool tie = dy > 0 || (dy == 0 && dx < 0);

                inside &= ei > 0 || (ei == 0 && tie);
                w[i] = ei * sg / area;
            }
            if (!inside) {
                continue;
            }
            z = w[0] * v[0].z + w[1] * v[1].z + w[2] * v[2].z;
            if (!m3_compare(mode, z, t->z[k])) {
                continue;
            }
            if (o->tsp & M3_TSP_GOURAUD) {
                int sh;

                src = 0;
                for (sh = 0; sh < 32; sh += 8) {
                    double c = 0;

                    for (i = 0; i < 3; i++) {
                        c += w[i] * ((v[i].argb >> sh) & 0xFF);
                    }
                    c = floor(c + 0.5);
                    src |= (uint32_t)(c < 0 ? 0 : c > 255 ? 255 : c) << sh;
                }
            } else {
                src = v[0].argb;
            }
            if (o->textured) {
                double u, vv, wt[3];
                uint32_t tx;

                /*
                 * Filtered textures sample at the pixel's corner (version
                 * 24: the checker's ramp fits only that).
                 */
                for (i = 0; i < 3; i++) {
                    wt[i] = w[i];
                    if (o->tex[1] & (1u << 31)) {
                        wt[i] = m3_edge(&v[(i + 1) % 3], &v[(i + 2) % 3],
                                        x - 0.5, y - 0.5) / area;
                    }
                }
                m3_tex_uv(v, wt, &u, &vv);

                /*
                 * TEX2 bit 13 (Dell's opaque combine word) makes the
                 * texel's alpha 1 (versions 23 and 24).
                 */
                tx = m3_sample(s, o->tex, u, vv, m3_mip_level(o, x, y, area));
                if (o->tex[2] & (1u << 13)) {
                    tx |= 0xFF000000;
                }
                /*
                 * TEX2 bits 31-28 0xD (Dell's display word, GLES's DECAL
                 * and REPLACE): the texel's colour, the corner's alpha
                 * (retropane-os rp-gpubench CR1, 2026-12-04); 0x8
                 * (MODULATE) multiplies both.
                 */
                if (s->rows && (o->tex[2] >> 28) == 0xD) {
                    src = (m3_modulate(tx, src) & 0xFF000000) | (tx & 0x00FFFFFF);
                } else {
                    src = m3_modulate(tx, src);
                }
                if (o->two) {
                    /*
                     * Unit 1 (retropane-os 2700g.md, kit 112): its TEX2 bit
                     * 27 takes the previous unit's colour, multiplied by
                     * its texel (Dell's MODULATE 0x8E086E10: the world's
                     * texture times its lightmap matched two passes to 101
                     * of 307,200 pixels, run 225); without bit 27 its
                     * texture alone (run 224). Sampled at u1, v1 as unit 0.
                     */
                    M3Vertex v1[3];
                    M3Obj o1 = *o;

                    for (i = 0; i < 3; i++) {
                        v1[i] = v[i];
                        v1[i].u = v[i].u1;
                        v1[i].v = v[i].v1;
                    }
                    memcpy(o1.tex, o->tex1, sizeof(o1.tex));
                    for (i = 0; i < 3; i++) {
                        o1.v[i] = v1[i];
                    }
                    m3_tex_uv(v1, wt, &u, &vv);
                    tx = m3_sample(s, o1.tex, u, vv,
                                   m3_mip_level(&o1, x, y, area));
                    if (o->tex1[2] & (1u << 13)) {
                        tx |= 0xFF000000;
                    }
                    src = (o->tex1[2] & (1u << 27)) ? m3_modulate(tx, src) : tx;
                }
            }
            if (!m3_compare(o->isp >> 29, src >> 24,
                            (o->isp >> 21) & 0xFF)) {
                continue;               /* the alpha test */
            }
            t->c[k] = m3_blend(o->tsp, src, t->c[k]);
            if (!(o->tsp & M3_TSP_NO_WRITE)) {
                t->z[k] = z;
            }
        }
    }
}

/*
 * The 3D core's dither (0x650 bit 3, retropane-os rp-gpubench run P2 on the
 * X51v): a 4 x 4 ordered matrix from the target's first pixel, in sixteenths
 * of a step; 16 never rounds up (drivers/mbx3d-render's DITHER).
 */
static const uint32_t m3_dither[16] = {
    11, 3, 9, 1, 7, 15, 5, 13, 10, 2, 12, 4, 6, 14, 8, 16,
};

/*
 * An 8-bit channel to `bits`: truncated, or one step up where the dropped
 * fraction reaches threshold `t` (sixteenths of a step; < 0: no dither),
 * never past the top (run P2: the 5- and 6-bit channels share the matrix).
 */
static uint32_t m3_channel(uint32_t v, int bits, int t)
{
    int lost = 8 - bits;
    uint32_t q = (v & 0xFF) >> lost, frac = v & ((1u << lost) - 1);

    if (t >= 0 && frac * 16 >= (uint32_t)t << lost && q < (1u << bits) - 1) {
        return q + 1;
    }
    return q;
}

/* Writes tile `t` into the target as 0x650 and 0x644 say (see m3_render). */
static void m3_write_tile(Intel2700GState *s, uint8_t *vram, const M3Tile *t,
                          uint32_t target, uint32_t stride)
{
    uint32_t r650 = s->mbx[0x650 / 4], r644 = s->mbx[0x644 / 4];
    uint32_t format = r650 & 7, bx = (r644 >> 1) & 1, by = r644 & 1;
    bool dither = r650 & 8;
    uint32_t px, py, i, j, k;

    for (py = 0; py < (M3_TILE_H >> by); py++) {
        for (px = 0; px < (M3_TILE_W >> bx); px++) {
            uint32_t sum[4] = { 0, 0, 0, 0 }, c = 0, x, y, r, g, b, v;
            uint64_t row, a;
            int th;

            for (j = 0; j < (1u << by); j++) {
                for (i = 0; i < (1u << bx); i++) {
                    uint32_t p = t->c[((py << by) + j) * M3_TILE_W +
                                      (px << bx) + i];

                    for (k = 0; k < 4; k++) {
                        sum[k] += (p >> (8 * k)) & 0xFF;
                    }
                }
            }
            for (k = 0; k < 4; k++) {
                c |= (sum[k] >> (bx + by)) << (8 * k);
            }
            x = ((uint32_t)t->x >> bx) + px;
            y = ((uint32_t)t->y >> by) + py;
            row = target + (uint64_t)y * stride;
            th = dither ? (int)m3_dither[(y % 4) * 4 + x % 4] : -1;
            r = (c >> 16) & 0xFF;
            g = (c >> 8) & 0xFF;
            b = c & 0xFF;
            switch (format) {
            case 0: case 1: case 2: case 3: case 7:
                switch (format) {
                case 0:
                    v = m3_channel(r, 5, th) << 10 | m3_channel(g, 5, th) << 5 |
                        m3_channel(b, 5, th);
                    break;
                case 1:
                    v = m3_channel(r, 5, th) << 11 | m3_channel(g, 6, th) << 5 |
                        m3_channel(b, 5, th);
                    break;
                case 3:
                    v = 1u << 15 | m3_channel(r, 5, th) << 10 |
                        m3_channel(g, 5, th) << 5 | m3_channel(b, 5, th);
                    break;
                default:                /* 2 and 7: ARGB4444 */
                    v = (c >> 28) << 12 | m3_channel(r, 4, th) << 8 |
                        m3_channel(g, 4, th) << 4 | m3_channel(b, 4, th);
                    break;
                }
                a = row + 2 * (uint64_t)x;
                if (a + 2 <= INTEL_2700G_VRAM_SIZE) {
                    stw_le_p(vram + a, v);
                }
                break;
            case 4:                     /* packed 24-bit, blue first */
                a = row + 3 * (uint64_t)x;
                if (a + 3 <= INTEL_2700G_VRAM_SIZE) {
                    vram[a] = b;
                    vram[a + 1] = g;
                    vram[a + 2] = r;
                }
                break;
            default:                    /* 5 xRGB8888, 6 ARGB8888 */
                a = row + 4 * (uint64_t)x;
                if (a + 4 <= INTEL_2700G_VRAM_SIZE) {
                    stl_le_p(vram + a, format == 5 ? c & 0x00FFFFFF : c);
                }
                break;
            }
        }
    }
}

/* What a quad adds to a tile, quarter-microseconds (rp-mbx3d-api run 2). */
static uint32_t m3_quad_cost(const M3Obj *o)
{
    return o->tsp & M3_TSP_BLEND ? 20 : o->textured ? 4 : 2;
}

/*
 * Renders the region array; returns the render time in microseconds, or
 * -1 if an object hung the core.
 */
static int64_t m3_render(Intel2700GState *s)
{
    uint8_t *vram = memory_region_get_ram_ptr(&s->vram);
    uint32_t regions = s->mbx[0x608 / 4], params = s->mbx[0x60C / 4];
    uint32_t target = s->mbx[0x65C / 4], stride = s->mbx[0x660 / 4] * 4;
    uint32_t r6dc = s->mbx[0x6DC / 4], tiles = 0, cost = 0, k, j;
    double clear_z = r6dc & 1 ? m3_float(r6dc & ~1u) : NAN;
    M3Tile *t = g_new(M3Tile, 1);

    for (k = 0; k < TA_TILES; k++) {
        uint32_t w0 = m3_word(s, regions + 8 * k);
        uint32_t list = m3_word(s, regions + 8 * k + 4) & M3_ADDR_MASK;
        uint32_t objects = 0;

        if (w0 & M3_REGION_EMPTY) {
            /* The TA's empty tile: not rendered, its pixels untouched. */
            if (w0 & M3_LAST) {
                break;
            }
            continue;
        }
        t->x = (w0 & 127) * M3_TILE_W;
        t->y = ((w0 >> 8) & 127) * M3_TILE_H;
        for (j = 0; j < M3_TILE_W * M3_TILE_H; j++) {
            t->c[j] = 0xFFFFFFFF;
            t->z[j] = clear_z;
        }
        for (j = 0; j < M3_LIST_MAX; j++, list += 4) {
            uint32_t p = m3_word(s, list), mask = M3_PTR_MASK(p);
            uint32_t cls = M3_PTR_CLASS(p);
            int n = M3_PTR_CORNERS(p), i;
            M3Strip st;

            if (p >> 28 == M3_END) {
                break;
            }
            if (p >> 28 == M3_LINK) {
                list = (p & M3_ADDR_MASK) - 4;  /* the next block */
                continue;
            }
            /* Triangles past the object's corners, or none, or bit 31. */
            if ((p & M3_LAST) || mask == 0 ||
                (mask & ((1u << (8 - n)) - 1))) {
                qemu_log_mask(LOG_GUEST_ERROR, "intel-2700g: strip pointer"
                              " 0x%08x never measured\n", p);
                break;
            }
            if (cls == 0) {
                qemu_log_mask(LOG_GUEST_ERROR, "intel-2700g: the GLES"
                              " clear's colourless object (0x%08x, class 0):"
                              " tile (%u, %u) left white and its list"
                              " stopped, as rp-tabench run 4 saw on the"
                              " X51v (audit C80)\n", p, t->x / M3_TILE_W,
                              t->y / M3_TILE_H);
                break;
            }
            m3_strip(s, params + (p & 0x001FFFFF) * 4, cls == 2, n, &st,
                     cls == 3);
            /*
             * TEX1 bit 30 without 29 hung the core too (version 24); TSP
             * bits 16 and 19 (the second unit's) outside a two-unit
             * object.
             *
             * A two-unit object (rp-glesfeat M, M2: the hang C53) draws
             * under Dell's full table (kit 112 run 224) or with unit 1's
             * TEX2 bit 27 (kit 112's game word 0x8E086E10 under our own
             * table: os-0012, 0 render hangs); test M had neither.
             */
            if (cls == 3 && !m3_two_units_draw(s) &&
                !(st.o.tex1[2] & (1u << 27))) {
                s->m3_hang_needs_clock = true;
                g_free(t);
                return -1;
            }
            if (((st.o.tsp & M3_TSP_HANGS) && cls != 3) ||
                (st.o.textured && (st.o.tex[1] & 0x60000000) == 0x40000000)) {
                g_free(t);
                return -1;              /* as on the device: until a reset */
            }
            for (i = 0; i < n - 2; i++) {
                if (!(mask & (0x20u >> i))) {
                    continue;
                }
                st.o.v[0] = st.v[i];
                st.o.v[1] = st.v[i + 1 + (i & 1)];
                st.o.v[2] = st.v[i + 2 - (i & 1)];
                m3_draw(s, &st.o, t);
                if (objects > 0) {
                    /* Each triangle half a quad (a strip's: assumed). */
                    cost += m3_quad_cost(&st.o);
                }
            }
            objects++;
        }
        /*
         * The tile's write-out (retropane-os rp-mbx3d version 26, rp-gpubench
         * runs P, P2 and T on the X51v; drivers/mbx3d-render/src/model.rs
         * is the same): 0x650 bits 2-0 the layout, 0 RGB555 with the top
         * bit 0, 1 RGB565, 2 and 7 ARGB4444, 3 ARGB1555 with the top bit 1
         * whatever the alpha, 4 packed 24-bit (blue first), 5 xRGB8888
         * with the top byte 0, 6 ARGB8888; channels truncated, or with
         * bit 3 on a 16-bit layout dithered by run P2's 4 x 4 matrix from
         * the target's first pixel (alpha not dithered). 0x644 bit 0 /
         * bit 1 (run T) halve the rows / the columns, each pixel the
         * average of the two (both: four) rendered ones, an odd sum
         * truncated (assumed). Tiles stay 8 x 16. (Before rp-v0.35.0 only
         * 1, 3 and 6 were written; 9, ADR-0023's dithered screens, went
         * out as 32-bit pixels: retropane-os R414, emu-apps kit11.)
         */
        m3_write_tile(s, vram, t, target, stride);
        tiles++;
        if (w0 & M3_LAST) {
            break;
        }
    }
    g_free(t);
    memory_region_set_dirty(&s->vram, 0, INTEL_2700G_VRAM_SIZE);
    /* Two objects a quad: cost / 2 quarters, then quarters to us. */
    return 10 + tiles * 21 / 4 + cost / 2 / 4;
}

static bool m3_passed(int64_t t)
{
    return t != M3_NONE && qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) >= t;
}

/*
 * Latches the 3D core's status bits whose time has come. Render done edges
 * the interrupt line with 0x130 bits 15 and 2 and MINTENABLE bits 15 and 2
 * (rp-mbx3d version 24: a pulse, at the moment the bit sets).
 */
static void m3_tick(Intel2700GState *s)
{
    if (m3_passed(s->m3_done_ns)) {
        s->m3_done_ns = M3_NONE;
        s->mbx[MBX_STATUS / 4] |= M3_RENDER_DONE | M3_RENDER_DONE_B3;
        if ((s->mbx[MBX_ENABLE / 4] & 0x8004) == 0x8004 &&
            (s->regs[R_MINTENABLE / 4] & 0x8004) == 0x8004) {
            qemu_set_irq(s->irq, 1);
            i2700g_irq_update(s);       /* back to the display's level */
        }
    }
    if (m3_passed(s->m3_ready_ns)) {
        s->m3_ready_ns = M3_NONE;
        s->mbx[MBX_STATUS / 4] |= M3_PM_READY;
    }
    if (m3_passed(s->ta.done_ns)) {
        s->ta.done_ns = M3_NONE;
        s->mbx[MBX_STATUS / 4] |= TA_DONE;
    }
}

static bool m3_clock_on(Intel2700GState *s)
{
    return (s->regs[R_MBXCLK / 4] & 3) == 2;
}

/*
 * The tile accelerator (TA; retropane-os docs/hw/2700g.md "P4", drivers/
 * mbx3d mod ta, R288). Its word stream goes into the window at +0x14000
 * (4 KiB, any offset: a FIFO), a primitive's end is any write to +0x16000,
 * 0x800 = 1 starts a scene after the start table (0x840 the tail buffer,
 * 0x844 the region array, 0x84C/0x850 the target's width and height << 16,
 * 0x85C the grid), and the scene ends with 0xF0000000 in the window while
 * 0x85C bit 7 is set. Status bit 4 then says done.
 *
 * Rule 0. PowerVR's TA bins each primitive into per-tile object lists in
 * hardware; Dreamcast emulators (reicast, flycast) model it by parsing the
 * stream into polygons and rasterising those directly, the region array
 * and lists never built. Ours parses the stream exactly as fed and writes
 * what the X51v's TA writes, so the 3D core above draws the scene from the
 * device's own data structures by the device's path (0x608 pointed at the
 * TA's region array): every renderer that feeds the TA (ref_rp, the ports,
 * a GLES layer) is checked word for word against what the chip reads, and
 * the software's render step is checked with it, not bypassed.
 *
 * Measured (the X51v; retropane-os docs/hw/2700g.md, local/g7-dell-frame.bin
 * Dell's own TA frame, rp-tabench runs 1-9, rp-glesfeat G, G2, L, M):
 * - The state block: 0x1... and a mask; after it, in this order, TSP (bit
 *   0), ISP (1), texture unit 0's TEX0-2 (2), unit 1's (3, read only with
 *   TSP bit 16: without it the TA ignores them, M), the clip word (4),
 *   the bit-6 word (6). Fields left out keep their values (rp-tabench's
 *   "state once" drew right).
 * - Primitives: 0x4... a strip, 0x7... a triangle list (0x5..., a fan, is
 *   the GLES driver's, never fed here: drawn as its triangles, assumed),
 *   then vertices: x, y, z, 1/w, colour, then u, v for each texture unit
 *   (5, 7 or 9 words); the GLES clear's TSP 0x22206F80 untextured sends x,
 *   y, z only. A write to the end window ends the primitive.
 * - Objects (the 3D core's forms above): class 1 ISP, TSP, x/y, z, 1/w,
 *   colour (17 words a triangle); class 2 ISP, TEX0-2, TSP, ..., colour, u,
 *   v (26); class 3 ISP, unit 0's and unit 1's TEX0-2, TSP, ..., colour,
 *   u0, v0, u1, v1 (35; the M log printed 32 of them); class 0 TSP, x/y, z
 *   (10). A strip is one object of up to six corners (Dell's frame's lists),
 *   longer strips split into objects of six sharing two corners.
 * - Its parameter memory: the memory manager's pages (0x828 the first,
 *   0x82C the last), from one pointer for objects and list blocks alike,
 *   none crossing a 4 KiB page (Dell's frame: an object, then each tile's
 *   first block, then the next object; a block that didn't fit its page
 *   moved to the next). List entries are strip pointers with the offset
 *   from 0x83C; 16-word blocks, word 15 a link 0xE0000000 | the next block.
 * - Past the manager's 8 MiB reach the TA's writes land 8 MiB lower
 *   (rp-mbx3d version 14) while its pointers keep the full offset, so the
 *   3D core reads nothing there (rp-tabench run 2's white tiles).
 * - The region array (0x844): every tile of the grid in raster order,
 *   x | y << 8 | bit 29, bit 25 on a tile with no list (rp-tabench run 4),
 *   bit 31 on the last.
 * - Done ~0.64 ms after the scene's end word, a little more for big scenes
 *   (rp-tabench run 9: done minus the feed, 646-951 us): 640 us + 1.8 ns a
 *   list entry here; the feed itself is the emulated CPU's.
 * - A two-unit object hangs the 3D core, a hang a core reset alone keeps
 *   (C53); the TA doesn't start while the core is hung.
 *
 * Assumed (not measured; docs/hw/emulator.md): which tiles get an entry
 * (each triangle's bounding box, clipped to the grid and the clip word:
 * never fewer than the device's, maybe more); a strip's per-tile mask from
 * those boxes; a triangle list's and a fan's objects as single triangles;
 * the pointer continuing across scenes until the manager is set up again,
 * wrapping at its last page (Dell's scenes lay mid-memory); end words
 * written at the scene end; the tail buffer (0x840) not written (its form
 * is unknown); the TA's FIFO level (510 on the device while it bins) not
 * shown. u, v and 1/w go into the objects as fed, as Dell's driver feeds
 * them (u, v plain, 1/w a float per vertex, z GL's window depth: R289's
 * reading of DoomGLES's objects), and the 3D core corrects u, v by 1/w as
 * the X51v does (rp-glesfeat test P).
 *
 * Refused loudly (logged, the scene never says done, as a device that
 * hung would look): unknown mask bits, a primitive word with its low bits
 * set (a polygon offset never measured), an untextured TSP with bit 14
 * but the clear's, words where a state block or primitive belongs that
 * are neither, a primitive ended mid-vertex or mid-state block, a scene
 * larger than the parameter memory.
 */

static void ta_fault(Intel2700GState *s, const char *what, uint32_t w)
{
    qemu_log_mask(LOG_GUEST_ERROR, "intel-2700g: TA: %s (0x%08x); the scene"
                  " is refused and never says done\n", what, w);
    s->ta.fault = true;
}

/* A word into the TA's output, at the manager's 8 MiB alias. */
static void ta_store(Intel2700GState *s, uint32_t a, uint32_t v)
{
    uint8_t *vram = memory_region_get_ram_ptr(&s->vram);

    if (a >= TA_REACH) {
        if (!s->ta.aliased) {
            qemu_log_mask(LOG_GUEST_ERROR, "intel-2700g: TA: parameter"
                          " memory at 0x%08x, past the manager's 8 MiB:"
                          " written 8 MiB lower (rp-mbx3d version 14)\n", a);
            s->ta.aliased = true;
        }
        a &= TA_REACH - 1;
    }
    if (a + 4 <= INTEL_2700G_VRAM_SIZE) {
        stl_le_p(vram + a, v);
    }
}

/*
 * `bytes` of the parameter memory from the one pointer, never across a
 * 4 KiB page; 0 (and the scene refused) when the scene outgrows it.
 */
static uint32_t ta_alloc(Intel2700GState *s, uint32_t bytes)
{
    TAState *ta = &s->ta;
    uint32_t first = s->mbx[0x828 / 4] << 12;
    uint32_t end = (s->mbx[0x82C / 4] + 1) << 12;
    uint32_t c = ta->cursor, at;

    if (ta->fault) {
        return 0;
    }
    if (end <= first) {
        ta_fault(s, "the memory manager has no pages (0x828 past 0x82C)",
                 s->mbx[0x828 / 4]);
        return 0;
    }
    if (c < first || c >= end) {
        c = first;
    }
    if ((c & (TA_PAGE - 1)) + bytes > TA_PAGE) {
        ta->scene_bytes += TA_PAGE - (c & (TA_PAGE - 1));
        c = (c | (TA_PAGE - 1)) + 1;
        if (c >= end) {
            c = first;
        }
    }
    ta->scene_bytes += bytes;
    if (ta->scene_bytes > end - first) {
        ta_fault(s, "the scene outgrew the parameter memory (bytes)",
                 end - first);
        return 0;
    }
    at = c;
    ta->cursor = c + bytes;
    return at;
}

/* Entry `e` onto tile `t`'s list: a new block first, linked on when full. */
static void ta_append(Intel2700GState *s, uint32_t t, uint32_t e)
{
    TAState *ta = &s->ta;

    if (!ta->head[t]) {
        uint32_t b = ta_alloc(s, TA_BLOCK_BYTES);

        if (!b) {
            return;
        }
        ta->head[t] = ta->tail[t] = ta->block[t] = b;
    } else if (ta->tail[t] - ta->block[t] == TA_LINK_SLOT) {
        uint32_t b = ta_alloc(s, TA_BLOCK_BYTES);

        if (!b) {
            return;
        }
        ta_store(s, ta->tail[t], (M3_LINK << 28) | (b & M3_ADDR_MASK));
        ta->tail[t] = ta->block[t] = b;
    }
    ta_store(s, ta->tail[t], e);
    ta->tail[t] += 4;
    ta->entries++;
}

static double ta_float(uint32_t w)
{
    float f;

    memcpy(&f, &w, sizeof(f));
    return f;
}

/*
 * The object class the state makes (0 the clear's colourless form, 1
 * colour, 2 one texture, 3 two), or -1 refused.
 */
static int ta_class(Intel2700GState *s)
{
    TAState *ta = &s->ta;

    if (ta->textured) {
        return ta->tsp & TA_TSP_SECOND_UV ? 3 : 2;
    }
    if (ta->tsp & TA_TSP_COLOURLESS) {
        if (ta->tsp == TA_CLEAR_TSP) {
            return 0;
        }
        ta_fault(s, "an untextured TSP with bit 14 other than the clear's"
                 " 0x22206F80 (its vertex form never measured)", ta->tsp);
        return -1;
    }
    return 1;
}

/* The tile holding coordinate `v` (in tiles), held to lo..hi. */
static int ta_tile(double v, int lo, int hi)
{
    v = floor(v);
    return v < lo ? lo : v > hi ? hi : (int)v;
}

/* One object of `n` corners (3-6) from `v`, written and binned. */
static void ta_object(Intel2700GState *s, const TAVert *const *v, int n,
                      int cls)
{
    TAState *ta = &s->ta;
    int units = cls > 1 ? cls - 1 : 0;
    uint32_t words = cls == 0 ? 1 + 3 * n
                              : 2 + 3 * units + 4 * n + n * (1 + 2 * units);
    uint32_t at = ta_alloc(s, 4 * words), base = s->mbx[0x83C / 4];
    uint32_t ptr, w = 0, cx0 = 0, cx1 = ta->cols - 1, cy0 = 0;
    uint32_t cy1 = ta->rows - 1, x, y;
    int tx0[4], tx1[4], ty0[4], ty1[4], i, k, u;
    int bx0 = INT_MAX, bx1 = -1, by0 = INT_MAX, by1 = -1;

    if (!at) {
        return;
    }
#define PUT(val) ta_store(s, at + 4 * w++, (val))
    if (cls == 0) {
        PUT(ta->tsp);
    } else {
        PUT(ta->isp);
        for (u = 0; u < units; u++) {
            for (k = 0; k < 3; k++) {
                PUT(ta->tex[u][k]);
            }
        }
        PUT(ta->tsp);
    }
    for (k = 0; k < n; k++) {
        PUT(v[k]->w[0]);
        PUT(v[k]->w[1]);
    }
    for (k = 0; k < n; k++) {
        PUT(v[k]->w[2]);
    }
    if (cls > 0) {
        for (k = 0; k < n; k++) {
            PUT(v[k]->w[3]);
        }
        for (k = 0; k < n; k++) {
            PUT(v[k]->w[4]);
            for (u = 0; u < 2 * units; u++) {
                PUT(v[k]->w[5 + u]);
            }
        }
    }
#undef PUT
    ptr = ((uint32_t)cls << 23) | ((uint32_t)(n - 3) << 21) |
          (((at - base) / 4) & 0x001FFFFF);

    /* The tiles: each triangle's box, the grid and the clip word's. */
    if (ta->clip & TA_CLIP_ON) {
        cx0 = ((ta->clip >> 21) & 127) * 2;
        cx1 = MIN(cx1, ((ta->clip >> 14) & 127) * 2 + 1);
        cy0 = (ta->clip >> 7) & 127;
        cy1 = MIN(cy1, ta->clip & 127);
    }
    for (i = 0; i < n - 2; i++) {
        double x0 = INFINITY, x1 = -INFINITY, y0 = INFINITY, y1 = -INFINITY;

        tx0[i] = ty0[i] = 1;
        tx1[i] = ty1[i] = 0;            /* empty unless set below */
        for (k = i; k < i + 3; k++) {
            double fx = ta_float(v[k]->w[0]), fy = ta_float(v[k]->w[1]);

            if (!isfinite(fx) || !isfinite(fy)) {
                x0 = NAN;
                break;
            }
            x0 = MIN(x0, fx);
            x1 = MAX(x1, fx);
            y0 = MIN(y0, fy);
            y1 = MAX(y1, fy);
        }
        if (isnan(x0) || x1 < 0 || y1 < 0 ||
            x0 >= (double)(cx1 + 1) * M3_TILE_W ||
            y0 >= (double)(cy1 + 1) * M3_TILE_H) {
            continue;
        }
        tx0[i] = ta_tile(x0 / M3_TILE_W, cx0, cx1 + 1);
        tx1[i] = ta_tile(x1 / M3_TILE_W, (int)cx0 - 1, cx1);
        ty0[i] = ta_tile(y0 / M3_TILE_H, cy0, cy1 + 1);
        ty1[i] = ta_tile(y1 / M3_TILE_H, (int)cy0 - 1, cy1);
        if (tx0[i] > tx1[i] || ty0[i] > ty1[i]) {
            tx0[i] = 1;
            tx1[i] = 0;
            continue;
        }
        bx0 = MIN(bx0, tx0[i]);
        bx1 = MAX(bx1, tx1[i]);
        by0 = MIN(by0, ty0[i]);
        by1 = MAX(by1, ty1[i]);
    }
    for (y = MAX(by0, 0); (int)y <= by1; y++) {
        for (x = MAX(bx0, 0); (int)x <= bx1; x++) {
            uint32_t mask = 0;

            for (i = 0; i < n - 2; i++) {
                if ((int)x >= tx0[i] && (int)x <= tx1[i] &&
                    (int)y >= ty0[i] && (int)y <= ty1[i]) {
                    mask |= 1u << (30 - i);
                }
            }
            if (mask) {
                ta_append(s, y * ta->cols + x, mask | ptr);
            }
        }
    }
}

/* The primitive's vertices as objects. */
static void ta_primitive(Intel2700GState *s)
{
    TAState *ta = &s->ta;
    const TAVert *v = (const TAVert *)ta->verts->data;
    const TAVert *p[6];
    int n = ta->verts->len, cls = ta_class(s), k, m, i;

    if (cls < 0) {
        return;
    }
    switch (ta->prim >> 28) {
    case 0x4:                           /* a strip: objects of up to six */
        for (k = 0; k + 2 < n && !ta->fault; k += m - 2) {
            m = MIN(6, n - k);
            for (i = 0; i < m; i++) {
                p[i] = &v[k + i];
            }
            ta_object(s, p, m, cls);
        }
        break;
    case 0x5:                           /* a fan */
        for (k = 1; k + 1 < n && !ta->fault; k++) {
            p[0] = &v[0];
            p[1] = &v[k];
            p[2] = &v[k + 1];
            ta_object(s, p, 3, cls);
        }
        break;
    default:                            /* 0x7, a triangle list */
        if (n % 3) {
            qemu_log_mask(LOG_GUEST_ERROR, "intel-2700g: TA: a triangle"
                          " list of %d vertices: the last %d dropped\n",
                          n, n % 3);
        }
        for (k = 0; k + 2 < n && !ta->fault; k += 3) {
            for (i = 0; i < 3; i++) {
                p[i] = &v[k + i];
            }
            ta_object(s, p, 3, cls);
        }
        break;
    }
}

/* The field after `f` that the state block's mask holds (-1: none). */
static int ta_next_field(TAState *ta, int f)
{
    for (; f < 10; f++) {
        bool on = f == 0 ? ta->mask & 1 : f == 1 ? ta->mask & 2
                : f <= 4 ? ta->mask & 4
                : f <= 7 ? (ta->mask & 8) && (ta->tsp & TA_TSP_SECOND_UV)
                : f == 8 ? ta->mask & 0x10 : ta->mask & 0x40;

        if (on) {
            return f;
        }
    }
    return -1;
}

/* The scene's end: end words, the region array, done after its time. */
static void ta_scene_end(Intel2700GState *s)
{
    TAState *ta = &s->ta;
    uint32_t regions = s->mbx[0x844 / 4] & M3_ADDR_MASK, k;
    uint32_t tiles = ta->cols * ta->rows;
    uint8_t *vram = memory_region_get_ram_ptr(&s->vram);

    if (ta->prim || ta->mask) {
        ta_fault(s, "the scene's end inside a primitive or state block",
                 ta->prim | ta->mask);
        return;
    }
    for (k = 0; k < tiles; k++) {
        uint32_t h = (k % ta->cols) | (k / ta->cols) << 8 | TA_REGION_HEADER;
        uint64_t a = regions + 8ull * k;

        if (ta->head[k]) {
            ta_store(s, ta->tail[k], M3_END << 28);
        } else {
            h |= M3_REGION_EMPTY;
        }
        if (k + 1 == tiles) {
            h |= M3_LAST;
        }
        if (a + 8 <= INTEL_2700G_VRAM_SIZE) {
            stl_le_p(vram + a, h);
            stl_le_p(vram + a + 4, ta->head[k] & M3_ADDR_MASK);
        }
    }
    memory_region_set_dirty(&s->vram, 0, INTEL_2700G_VRAM_SIZE);
    ta->on = false;
    ta->done_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  (640 + ta->entries * 18 / 10000) * SCALE_US;
}

/* 0x800 = 1: a scene starts. */
static void ta_start(Intel2700GState *s)
{
    TAState *ta = &s->ta;
    uint32_t w = s->mbx[0x84C / 4] >> 16, h = s->mbx[0x850 / 4] >> 16;

    ta->on = ta->fault = ta->aliased = false;
    ta->mask = ta->prim = 0;
    ta->vat = 0;
    ta->entries = ta->scene_bytes = 0;
    g_array_set_size(ta->verts, 0);
    /* Nothing without the clock and the manager, or with the core hung. */
    if (!m3_clock_on(s) || !s->m3_pm_set || s->m3_hung) {
        qemu_log_mask(LOG_GUEST_ERROR, "intel-2700g: TA started without"
                      " the 3D clock or the memory manager, or hung:"
                      " ignored\n");
        return;
    }
    ta->cols = DIV_ROUND_UP(w, M3_TILE_W);
    ta->rows = DIV_ROUND_UP(h, M3_TILE_H);
    if (!ta->cols || !ta->rows || ta->cols > 128 || ta->rows > 128) {
        qemu_log_mask(LOG_GUEST_ERROR, "intel-2700g: TA: a %u x %u target"
                      " (0x84C, 0x850) has no grid of 1-128 tiles a side\n",
                      w, h);
        return;
    }
    memset(ta->head, 0, sizeof(uint32_t) * TA_TILES);
    ta->on = true;
}

/* A word into the TA's window. */
static void ta_word(Intel2700GState *s, uint32_t w)
{
    TAState *ta = &s->ta;

    if (!ta->on) {
        qemu_log_mask(LOG_GUEST_ERROR, "intel-2700g: TA window written"
                      " (0x%08x) with no scene started\n", w);
        return;
    }
    if (ta->fault) {
        return;
    }
    if (ta->mask) {
        switch (ta->field) {
        case 0:
            ta->tsp = w;
            break;
        case 1:
            ta->isp = w;
            break;
        case 2: case 3: case 4:
            ta->tex[0][ta->field - 2] = w;
            break;
        case 5: case 6: case 7:
            ta->tex[1][ta->field - 5] = w;
            break;
        case 8:
            ta->clip = w;
            break;
        default:
            ta->word6 = w;
            break;
        }
        ta->field = ta_next_field(ta, ta->field + 1);
        if (ta->field < 0) {
            ta->mask = 0;
        }
        return;
    }
    if (ta->prim) {
        ta->cur.w[ta->vat++] = w;
        if (ta->vat == ta->vwords) {
            if (ta->verts->len >= TA_MAX_VERTS) {
                ta_fault(s, "a primitive of over a million vertices",
                         ta->prim);
                return;
            }
            if (ta->no_z) {
                /* z from 1/w: the words from 1/w on move up one. */
                memmove(&ta->cur.w[3], &ta->cur.w[2],
                        sizeof(uint32_t) * (ta->vwords - 2));
            }
            g_array_append_val(ta->verts, ta->cur);
            ta->vat = 0;
        }
        return;
    }
    switch (w >> 28) {
    case 0xF:
        if (w != TA_END_WORD) {
            ta_fault(s, "an end word never measured", w);
        } else if (!(s->mbx[0x85C / 4] & TA_SCENE_END)) {
            ta_fault(s, "the end word with 0x85C bit 7 clear (a context's"
                     " pause, its state saved: not modelled)", w);
        } else {
            ta_scene_end(s);
        }
        break;
    case 0x1:
        if (w & 0x0FFFFFFF & ~TA_MASK_KNOWN) {
            ta_fault(s, "state block mask bits never measured", w);
            break;
        }
        ta->mask = w | (1u << 31);      /* non-zero while being read */
        if (w & 1) {
            ta->textured = w & 4;
        }
        ta->field = ta_next_field(ta, 0);
        if (ta->field < 0) {
            ta->mask = 0;
        }
        break;
    case 0x4: case 0x5: case 0x7: {
        int cls;

        if (w & 0x0FFFFFFF & ~TA_PRIM_NO_Z) {
            ta_fault(s, "a primitive word with its low bits set (a polygon"
                     " offset, never measured)", w);
            break;
        }
        ta->prim = w;
        cls = ta_class(s);
        if (cls < 0) {
            break;
        }
        ta->no_z = w & TA_PRIM_NO_Z;
        if (ta->no_z && cls == 0) {
            ta_fault(s, "the clear's corners without z (never measured)", w);
            break;
        }
        ta->vwords = (cls == 0 ? 3 : 3 + 2 * cls) - (ta->no_z ? 1 : 0);
        ta->vat = 0;
        g_array_set_size(ta->verts, 0);
        break;
    }
    default:
        ta_fault(s, "a word where a state block, primitive or the end"
                 " belongs, never measured", w);
        break;
    }
}

/* A write to the end window: the primitive ends. */
static void ta_end(Intel2700GState *s)
{
    TAState *ta = &s->ta;

    if (!ta->on || ta->fault) {
        return;
    }
    if (ta->mask || ta->vat) {
        ta_fault(s, "a primitive's end inside a state block or a vertex",
                 ta->mask ? ta->mask : ta->prim);
        return;
    }
    if (!ta->prim) {
        qemu_log_mask(LOG_GUEST_ERROR, "intel-2700g: TA: an end with no"
                      " primitive\n");
        return;
    }
    ta_primitive(s);
    ta->prim = 0;
}

/* A write to the MBX block that concerns the 3D core. */
static void m3_write(Intel2700GState *s, hwaddr off, uint32_t val)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), us;

    if (off == MBX_RESET && val == 0x111) {
        s->m3_done_ns = s->m3_ready_ns = M3_NONE;
        s->m3_pm_set = false;
        /* A two-unit hang outlasts a reset unless the 3D clock went off. */
        if (!s->m3_hang_needs_clock || s->m3_clock_cycled) {
            s->m3_hung = s->m3_hang_needs_clock = false;
        }
        s->ta.on = false;
        s->ta.done_ns = M3_NONE;
        s->mbx[MBX_STATUS / 4] &= ~(M3_RENDER_DONE | M3_RENDER_DONE_B3 |
                                    M3_PM_READY | TA_DONE);
    } else if (off == M3_PM_GO && val == 1 && m3_clock_on(s)) {
        s->m3_pm_set = true;
        s->m3_ready_ns = now + 164 * SCALE_US;
        s->ta.cursor = s->mbx[0x828 / 4] << 12;
    } else if (off == TA_START && val == 1) {
        ta_start(s);
    } else if (off == M3_START && val == 1) {
        /* Nothing without the clock and the manager (version 1), or hung. */
        if (!m3_clock_on(s) || !s->m3_pm_set || s->m3_hung) {
            return;
        }
        us = m3_render(s);
        if (us < 0) {
            s->m3_hung = true;
            s->m3_clock_cycled = false;
            return;
        }
        s->m3_done_ns = now + us * SCALE_US;
        timer_mod(s->m3_timer, s->m3_done_ns);
    }
}

static void m3_timer_cb(void *opaque)
{
    m3_tick(opaque);
}

static bool i2700g_event_reg(hwaddr addr)
{
    return addr == R_DINTRS || addr == R_DINTRE || addr == R_DVECTRL ||
           addr == R_MINTENABLE;
}

static MemTxResult i2700g_read(void *opaque, hwaddr addr, uint64_t *data,
                               unsigned size, MemTxAttrs attrs)
{
    Intel2700GState *s = opaque;

    if (addr >= MBX_BASE && addr < MBX_BASE + MBX_SIZE) {
        hwaddr off = addr - MBX_BASE;

        if (!mbx_known(off)) {
            qemu_log_mask(LOG_GUEST_ERROR, "intel-2700g: read of MBX 0x%03"
                          HWADDR_PRIx " (not implemented: the device's bus"
                          " hangs)\n", off);
            return MEMTX_ERROR;
        }
        switch (off) {
        case MBX_ID:
            *data = MBX_ID_VALUE;
            break;
        case MBX_REV:
            *data = MBX_REV_VALUE;
            break;
        case MBX_STATUS:                /* FIFO level 0: commands run at once */
            m3_tick(s);
            *data = s->mbx[off / 4] & ~0x40FF0000u;
            break;
        default:
            *data = off >= 0xFE0 ? 0 : s->mbx[off / 4];
            break;
        }
        return MEMTX_OK;
    }
    if (addr >= MBX_2D_PORT && addr < MBX_2D_PORT + MBX_2D_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR, "intel-2700g: read of the 2D command"
                      " window (write-only)\n");
        return MEMTX_ERROR;
    }
    if ((addr >= TA_PORT && addr < TA_PORT + TA_PORT_SIZE) ||
        (addr >= TA_END_PORT && addr < TA_END_PORT + TA_PORT_SIZE)) {
        qemu_log_mask(LOG_GUEST_ERROR, "intel-2700g: read of the TA's"
                      " windows (write-only)\n");
        return MEMTX_ERROR;
    }
    if (system_block_freezes(addr)) {
        qemu_log_mask(LOG_GUEST_ERROR, "intel-2700g: read of 0x%03" HWADDR_PRIx
                      ": an MBX offset on the system block (froze the"
                      " device)\n", addr);
        return MEMTX_ERROR;
    }
    if (addr >= sizeof(s->regs)) {
        qemu_log_mask(LOG_UNIMP, "intel-2700g: read of 0x%05" HWADDR_PRIx
                      " (outside modelled registers)\n", addr);
        *data = 0;
        return MEMTX_OK;
    }
    switch (addr) {
    case R_PLLSTAT:
        *data = 0xFFFFFFFF;             /* every PLL reports locked */
        break;
    case R_ODFBSTAT:
        *data = s->regs[R_ODFBPWR / 4]; /* power state follows request */
        break;
    case R_LMPWRSTAT:
        *data = s->regs[R_LMPWR / 4];
        break;
    case R_DINTRS:
        i2700g_events(s);
        *data = s->regs[R_DINTRS / 4];
        break;
    case R_DVLNUM:
        *data = i2700g_line(s) % FRAME_LINES;
        break;
    default:
        *data = s->regs[addr / 4];
        break;
    }
    return MEMTX_OK;
}

static MemTxResult i2700g_write(void *opaque, hwaddr addr, uint64_t val,
                                unsigned size, MemTxAttrs attrs)
{
    Intel2700GState *s = opaque;

    if (addr >= MBX_BASE && addr < MBX_BASE + MBX_SIZE) {
        hwaddr off = addr - MBX_BASE;

        if (off == MBX_CLEAR) {
            m3_tick(s);
            s->mbx[MBX_STATUS / 4] &= ~(uint32_t)val;
        } else if (off != MBX_ID && off != MBX_REV && off != MBX_STATUS) {
            s->mbx[off / 4] = val;
            m3_write(s, off, val);
        }
        return MEMTX_OK;
    }
    if (addr >= MBX_2D_PORT && addr < MBX_2D_PORT + MBX_2D_SIZE) {
        mbx_command(s, val);            /* any offset: the window is a FIFO */
        return MEMTX_OK;
    }
    if (addr >= TA_PORT && addr < TA_PORT + TA_PORT_SIZE) {
        ta_word(s, val);                /* any offset: the window is a FIFO */
        return MEMTX_OK;
    }
    if (addr >= TA_END_PORT && addr < TA_END_PORT + TA_PORT_SIZE) {
        ta_end(s);
        return MEMTX_OK;
    }
    if (addr == R_MBXCLK && (val & 3) != 2 && s->m3_hung) {
        s->m3_clock_cycled = true;      /* the 3D clock off: C53's cure */
    }
    if (addr >= sizeof(s->regs)) {
        qemu_log_mask(LOG_UNIMP, "intel-2700g: write 0x%08" PRIx64 " to 0x%05"
                      HWADDR_PRIx " (outside modelled registers)\n", val, addr);
        return MEMTX_OK;
    }
    if (addr == R_ID) {
        return MEMTX_OK;                /* read-only */
    }
    if (addr == R_DISPPLL) {
        i2700g_events(s);               /* what happened at the old pace */
        i2700g_set_pll(s, val);
        s->regs[addr / 4] = val;
        i2700g_irq_update(s);
        return MEMTX_OK;
    }
    if ((addr == R_GSCADR || addr == R_VSCADR) && s->repoint) {
        scan_note(s, addr == R_VSCADR, val);
    }
    if (i2700g_event_reg(addr)) {
        i2700g_events(s);               /* what happened before the write */
        s->regs[addr / 4] = val;
        i2700g_irq_update(s);
        return MEMTX_OK;
    }
    s->regs[addr / 4] = val;
    return MEMTX_OK;
}

static const MemoryRegionOps i2700g_ops = {
    .read_with_attrs = i2700g_read,
    .write_with_attrs = i2700g_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * One plane as scan-out sees it. A pixel is read as (r, g, b, a), 8 bits
 * each; then layers are mixed bottom (slot 0) to top over BGCOLOR:
 *   out = (src * k + out * (255 - k) + 127) / 255
 * with k = 255 (none), a (per-pixel), 255 - a (inverse) or the plane's
 * global alpha (xBBASE[31:24]).
 */
typedef struct Plane {
    bool on;
    int fmt;
    int bpp;                            /* bytes per pixel (Y for planar) */
    int x, y, width, height;            /* on screen */
    uint64_t base, stride;
    uint64_t ubase, vbase;              /* planar chroma */
    bool uvhalf;
    bool csc;
    int mode;
    int slot;
    int glalpha;
    const uint32_t *gamma;              /* GFXGAM0-16 while enabled, else NULL */
} Plane;

static int clamp8(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

/* BT.601, studio range: Y 16-235, Cb/Cr 16-240. */
static void yuv_to_rgb(int y, int u, int v, int *r, int *g, int *b)
{
    int c = y - 16, d = u - 128, e = v - 128;

    *r = clamp8((298 * c + 409 * e + 128) >> 8);
    *g = clamp8((298 * c - 100 * d - 208 * e + 128) >> 8);
    *b = clamp8((298 * c + 516 * d + 128) >> 8);
}

static int bytes_per_pixel(int fmt)
{
    switch (fmt) {
    case FMT_ARGB4444:
    case FMT_ARGB1555:
    case FMT_RGB565:
    case FMT_UY0VY1:
    case FMT_VY0UY1:
    case FMT_Y0UY1V:
    case FMT_Y0VY1U:
        return 2;
    case FMT_RGB888:
        return 3;
    case FMT_ARGB8888:
        return 4;
    case FMT_YUV_PLANAR:
        return 1;                       /* the Y plane */
    default:
        return 0;
    }
}

static Plane plane_from_regs(Intel2700GState *s, bool video, uint32_t scadr)
{
    uint32_t sctrl = s->regs[(video ? R_VSCTRL : R_GSCTRL) / 4];
    uint32_t sadr = s->regs[(video ? R_VSADR : R_GSADR) / 4];
    uint32_t bbase = s->regs[(video ? R_VBBASE : R_GBBASE) / 4];
    uint32_t vubase = s->regs[R_VUBASE / 4];
    Plane p = {
        .fmt = SCTRL_FMT(sctrl),
        .x = SADR_X(sadr),
        .y = SADR_Y(sadr),
        .width = SCTRL_WIDTH(sctrl),
        .height = SCTRL_HEIGHT(sctrl),
        .base = SCADR_BASE(scadr),
        .stride = SADR_STRIDE(sadr),
        .ubase = CBASE(vubase),
        .vbase = CBASE(s->regs[R_VVBASE / 4]),
        .uvhalf = vubase & VUBASE_UVHALFSTR,
        .csc = sctrl & VSCTRL_CSC_EN,
        .mode = SCADR_BLEND_M(scadr),
        .slot = SCADR_BLEND_POS(scadr),
        .glalpha = BBASE_GLALPHA(bbase),
        .gamma = !video && (sctrl & GSCTRL_GAMMA_EN) ?
                 &s->regs[R_GFXGAM0 / 4] : NULL,
    };
    bool video_fmt = p.fmt == FMT_YUV_PLANAR || p.fmt >= FMT_UY0VY1;
    uint64_t size = memory_region_size(&s->vram);

    p.bpp = bytes_per_pixel(p.fmt);
    /*
     * The graphics plane takes RGB formats only; the video plane takes its
     * YUV ones and the graphics plane's RGB ones too (retropane-os
     * rp-gpubench run D, 2026-10-19: VSCTRL 7 showed an RGB565 card
     * exactly, 4, 5, 6 and 8 read it as ARGB4444, ARGB1555, RGB888 and
     * ARGB8888). Codes 0-3 on the video plane (8-bit and an unnamed 16-bit
     * reading) are not modelled: the plane stays off.
     */
    p.on = (scadr & SCADR_STR_EN) && p.bpp != 0 &&
           (video ? video_fmt || s->video_rgb : !video_fmt);
    if (video && !(s->regs[R_VOVRCLK / 4] & VOVRCLK_EN)) {
        p.on = false;                   /* the overlay's clock is off */
    }
    if (p.on && (scadr & SCADR_COLKEY_EN)) {
        qemu_log_mask(LOG_UNIMP, "intel-2700g: colour keys not modelled\n");
    }
    /* Everything the plane reads must lie in local memory. */
    if (p.on && p.base + (uint64_t)(p.height - 1) * p.stride +
                (uint64_t)p.width * p.bpp > size) {
        p.on = false;
    }
    if (p.on && p.fmt == FMT_YUV_PLANAR) {
        uint64_t rows = p.uvhalf ? (p.height + 1) / 2 : p.height;
        uint64_t end = (rows - 1) * (p.stride / 2) + (p.width + 1) / 2;
        if (p.ubase + end > size || p.vbase + end > size) {
            p.on = false;
        }
    }
    return p;
}

/* Reads pixel (px, py) of the plane, in plane coordinates. */
static void plane_pixel(const Plane *p, const uint8_t *vram, int px, int py,
                        int *r, int *g, int *b, int *a)
{
    const uint8_t *q = vram + p->base + (uint64_t)py * p->stride;
    uint32_t v;
    int y, u, w;

    *a = 255;
    switch (p->fmt) {
    case FMT_ARGB4444:
        v = lduw_le_p(q + px * 2);
        *a = ((v >> 12) & 0xF) * 17;
        *r = ((v >> 8) & 0xF) * 17;
        *g = ((v >> 4) & 0xF) * 17;
        *b = (v & 0xF) * 17;
        return;
    case FMT_ARGB1555:
        v = lduw_le_p(q + px * 2);
        *a = (v & 0x8000) ? 255 : 0;
        *r = ((v >> 10) & 0x1F) << 3;
        *g = ((v >> 5) & 0x1F) << 3;
        *b = (v & 0x1F) << 3;
        return;
    case FMT_RGB565:
        v = lduw_le_p(q + px * 2);
        *r = ((v >> 11) & 0x1F) << 3;
        *g = ((v >> 5) & 0x3F) << 2;
        *b = (v & 0x1F) << 3;
        return;
    case FMT_RGB888:
        q += px * 3;
        *r = q[2];
        *g = q[1];
        *b = q[0];
        return;
    case FMT_ARGB8888:
        v = ldl_le_p(q + px * 4);
        *a = v >> 24;
        *r = (v >> 16) & 0xFF;
        *g = (v >> 8) & 0xFF;
        *b = v & 0xFF;
        return;
    case FMT_YUV_PLANAR: {
        uint64_t c = (uint64_t)(p->uvhalf ? py / 2 : py) * (p->stride / 2) +
                     px / 2;
        y = q[px];
        u = vram[p->ubase + c];
        w = vram[p->vbase + c];
        break;
    }
    default: {                          /* packed 4:2:2: two pixels a word */
        const uint8_t *m = q + (px & ~1) * 2;
        int odd = px & 1;

        switch (p->fmt) {
        case FMT_UY0VY1:
            u = m[0]; y = m[1 + 2 * odd]; w = m[2];
            break;
        case FMT_VY0UY1:
            w = m[0]; y = m[1 + 2 * odd]; u = m[2];
            break;
        case FMT_Y0UY1V:
            y = m[2 * odd]; u = m[1]; w = m[3];
            break;
        default:                        /* FMT_Y0VY1U */
            y = m[2 * odd]; w = m[1]; u = m[3];
            break;
        }
        break;
    }
    }
    if (p->csc) {
        yuv_to_rgb(y, u, w, r, g, b);
    } else {
        *r = y;                         /* no conversion: the raw bytes */
        *g = u;
        *b = w;
    }
}

/* Lane `shift` of v through the gamma table: linear between the points
 * at 16 * i, truncated toward zero. */
static int gamma_lane(const uint32_t *t, int v, int shift)
{
    int i = v >> 4, f = v & 15;
    int lo = (t[i] >> shift) & 0xFF, hi = (t[i + 1] >> shift) & 0xFF;

    return lo + (hi - lo) * f / 16;
}

/* The planes on, bottom slot first; graphics before video in one slot. */
static int plane_order(const Plane planes[2], const Plane *order[2])
{
    int n = 0;

    for (int slot = 0; slot < 4; slot++) {
        for (int i = 0; i < 2; i++) {
            if (planes[i].on && planes[i].slot == slot) {
                order[n++] = &planes[i];
            }
        }
    }
    return n;
}

static void i2700g_update(void *opaque)
{
    Intel2700GState *s = opaque;
    bool sync = s->regs[R_DSCTRL / 4] & DSCTRL_SYNCGEN_EN;
    uint32_t dhdet = s->regs[R_DHDET / 4], dvdet = s->regs[R_DVDET / 4];
    uint32_t bg = s->regs[R_BGCOLOR / 4];
    const ScanLog *log = scan_last(s);
    uint32_t gscadr = log ? scan_value(log, false, 0) : s->regs[R_GSCADR / 4];
    uint32_t vscadr = log ? scan_value(log, true, 0) : s->regs[R_VSCADR / 4];
    Plane planes[2] = { plane_from_regs(s, false, gscadr),
                        plane_from_regs(s, true, vscadr) };
    const Plane *order[2];
    int n = 0;
    int width = DEFAULT_WIDTH, height = DEFAULT_HEIGHT;
    int hact = (int)(dhdet & 0xFFF) - (int)((dhdet >> 16) & 0xFFF);
    int vact = (int)(dvdet & 0xFFF) - (int)((dvdet >> 16) & 0xFFF);

    /*
     * The panel's active area comes from the display-enable window; failing
     * that, the graphics plane's size (a guest that only set up a plane).
     */
    if (hact > 0 && vact > 0 && hact <= 2048 && vact <= 2048) {
        width = hact;
        height = vact;
    } else if (planes[0].on) {
        width = planes[0].width;
        height = planes[0].height;
    }
    n = plane_order(planes, order);

    DisplaySurface *surface = qemu_console_surface(s->con);
    if (!surface || surface_width(surface) != width ||
        surface_height(surface) != height) {
        qemu_console_resize(s->con, width, height);
        surface = qemu_console_surface(s->con);
    }

    uint8_t *dst = surface_data(surface);
    int dst_stride = surface_stride(surface);
    uint8_t *vram = memory_region_get_ram_ptr(&s->vram);

    for (int y = 0; y < height; y++) {
        uint32_t *row = (uint32_t *)(dst + y * dst_stride);

        /* A plane start written mid-frame applies from its line on. */
        if (log) {
            uint32_t g = scan_value(log, false, y), v = scan_value(log, true, y);

            if (g != gscadr || v != vscadr) {
                gscadr = g;
                vscadr = v;
                planes[0] = plane_from_regs(s, false, g);
                planes[1] = plane_from_regs(s, true, v);
                n = plane_order(planes, order);
            }
        }
        for (int x = 0; x < width; x++) {
            int r = (bg >> 16) & 0xFF, g = (bg >> 8) & 0xFF, b = bg & 0xFF;

            if (!sync || s->dark) {
                row[x] = 0;             /* display or backlight off: black */
                continue;
            }
            for (int i = 0; i < n; i++) {
                const Plane *p = order[i];
                int px = x - p->x, py = y - p->y;
                int sr, sg, sb, sa, k;

                if (px < 0 || py < 0 || px >= p->width || py >= p->height) {
                    continue;
                }
                plane_pixel(p, vram, px, py, &sr, &sg, &sb, &sa);
                if (p->gamma) {
                    sr = gamma_lane(p->gamma, sr, 16);
                    sg = gamma_lane(p->gamma, sg, 8);
                    sb = gamma_lane(p->gamma, sb, 0);
                }
                switch (p->mode) {
                case BLEND_PIX:
                    k = sa;
                    break;
                case BLEND_INV:
                    k = 255 - sa;
                    break;
                case BLEND_GLOB:
                    k = p->glalpha;
                    break;
                default:
                    k = 255;
                    break;
                }
                r = (sr * k + r * (255 - k) + 127) / 255;
                g = (sg * k + g * (255 - k) + 127) / 255;
                b = (sb * k + b * (255 - k) + 127) / 255;
            }
            row[x] = rgb_to_pixel32(r, g, b);
        }
    }
    dpy_gfx_update_full(s->con);
}

static void i2700g_set_backlight(void *opaque, int n, int level)
{
    Intel2700GState *s = opaque;

    s->dark = !level;
}

static bool i2700g_get_backlight(Object *obj, Error **errp)
{
    return !INTEL_2700G(obj)->dark;
}

static void i2700g_invalidate(void *opaque)
{
}

static const GraphicHwOps i2700g_gfx_ops = {
    .invalidate = i2700g_invalidate,
    .gfx_update = i2700g_update,
};

/* Windows Mobile's gamma table on the X51v, one lane (all three equal). */
static const uint8_t wm_gamma[GAMMA_ENTRIES] = {
    0x00, 0x0F, 0x1F, 0x2F, 0x3F, 0x4F, 0x5F, 0x6F, 0x7F,
    0x8E, 0x9E, 0xAE, 0xBE, 0xCE, 0xDE, 0xEE, 0xFD,
};

static void i2700g_reset(DeviceState *dev)
{
    Intel2700GState *s = INTEL_2700G(dev);

    memset(s->regs, 0, sizeof(s->regs));
    for (int i = 0; i < GAMMA_ENTRIES; i++) {
        s->regs[R_GFXGAM0 / 4 + i] = wm_gamma[i] * 0x010101;
    }
    memset(s->mbx, 0, sizeof(s->mbx));
    s->mbx_state = 0;
    s->mbx_skip = 0;
    s->mbx_blend = 0;
    s->m3_done_ns = s->m3_ready_ns = M3_NONE;
    s->m3_pm_set = s->m3_hung = false;
    s->m3_hang_needs_clock = s->m3_clock_cycled = false;
    s->ta.on = s->ta.fault = false;
    s->ta.done_ns = M3_NONE;
    s->ta.cursor = 0;
    s->ta.mask = s->ta.prim = 0;
    s->ta.tsp = s->ta.isp = s->ta.clip = s->ta.word6 = 0;
    s->ta.textured = false;
    s->ev_epoch = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->ev_base = 0;
    s->line_ns = LINE_NS;
    s->regs[R_DISPPLL / 4] = DISPPLL_WM;    /* as Windows Mobile leaves it */
    s->ev_line = 0;
    s->scan_cur.frame = -1;
    s->scan_prev.frame = -1;
    i2700g_irq_update(s);
}

static void i2700g_realize(DeviceState *dev, Error **errp)
{
    Intel2700GState *s = INTEL_2700G(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    if (!memory_region_init_ram(&s->vram, OBJECT(dev), "intel-2700g.vram",
                                INTEL_2700G_VRAM_SIZE, errp)) {
        return;
    }
    memory_region_init_io(&s->regs_mr, OBJECT(dev), &i2700g_ops, s,
                          "intel-2700g.regs", REG_WINDOW);
    sysbus_init_mmio(sbd, &s->vram);
    sysbus_init_mmio(sbd, &s->regs_mr);
    s->con = graphic_console_init(dev, 0, &i2700g_gfx_ops, s);
    qdev_init_gpio_in_named(dev, i2700g_set_backlight, "backlight", 1);
    qdev_init_gpio_out_named(dev, &s->irq, "irq", 1);
    s->ev_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, i2700g_ev_tick, s);
    s->m3_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, m3_timer_cb, s);
    s->ta.verts = g_array_new(FALSE, FALSE, sizeof(TAVert));
    s->ta.head = g_new0(uint32_t, TA_TILES);
    s->ta.tail = g_new0(uint32_t, TA_TILES);
    s->ta.block = g_new0(uint32_t, TA_TILES);
    object_property_add_bool(OBJECT(dev), "backlight", i2700g_get_backlight,
                             NULL);
}

static const VMStateDescription vmstate_i2700g = {
    .name = "intel-2700g",
    .version_id = 7,
    .minimum_version_id = 7,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, Intel2700GState, NREGS),
        VMSTATE_BOOL(dark, Intel2700GState),
        VMSTATE_UINT32_ARRAY(mbx, Intel2700GState, 0x1000 / 4),
        VMSTATE_UINT32(mbx_state, Intel2700GState),
        VMSTATE_INT32(mbx_skip, Intel2700GState),
        VMSTATE_UINT32(mbx_dest, Intel2700GState),
        VMSTATE_UINT32(mbx_addr, Intel2700GState),
        VMSTATE_UINT32(mbx_colour, Intel2700GState),
        VMSTATE_UINT32(mbx_xy0, Intel2700GState),
        VMSTATE_UINT32(mbx_xy1, Intel2700GState),
        VMSTATE_UINT32(mbx_src, Intel2700GState),
        VMSTATE_UINT32(mbx_src_addr, Intel2700GState),
        VMSTATE_UINT32(mbx_origin, Intel2700GState),
        VMSTATE_UINT32(mbx_op, Intel2700GState),
        VMSTATE_UINT32(mbx_clip_x, Intel2700GState),
        VMSTATE_UINT32(mbx_clip_y, Intel2700GState),
        VMSTATE_UINT32(mbx_key, Intel2700GState),
        VMSTATE_UINT32(mbx_keymask, Intel2700GState),
        VMSTATE_UINT32(mbx_blend, Intel2700GState),
        VMSTATE_UINT32(mbx_mask_off, Intel2700GState),
        VMSTATE_UINT32(mbx_mask_size, Intel2700GState),
        VMSTATE_UINT32(mbx_mask_stride, Intel2700GState),
        VMSTATE_UINT32(mbx_mask_addr, Intel2700GState),
        VMSTATE_BOOL(mbx_mask_armed, Intel2700GState),
        VMSTATE_UINT32(mbx_pal_addr, Intel2700GState),
        VMSTATE_UINT32(mbx_scale, Intel2700GState),
        VMSTATE_INT64(ev_epoch, Intel2700GState),
        VMSTATE_INT64(ev_line, Intel2700GState),
        VMSTATE_TIMER_PTR(ev_timer, Intel2700GState),
        VMSTATE_INT64(m3_done_ns, Intel2700GState),
        VMSTATE_INT64(m3_ready_ns, Intel2700GState),
        VMSTATE_BOOL(m3_pm_set, Intel2700GState),
        VMSTATE_BOOL(m3_hung, Intel2700GState),
        VMSTATE_TIMER_PTR(m3_timer, Intel2700GState),
        VMSTATE_BOOL(m3_hang_needs_clock, Intel2700GState),
        VMSTATE_BOOL(m3_clock_cycled, Intel2700GState),
        /* A TA scene mid-stream isn't kept: only its done and pointer. */
        VMSTATE_INT64(ta.done_ns, Intel2700GState),
        VMSTATE_UINT32(ta.cursor, Intel2700GState),
        VMSTATE_END_OF_LIST()
    },
};

/*
 * mbx-2d (from rp-v0.12.0): the MBX 2D engine is modelled; mbx-blend (from
 * rp-v0.13.0): its blending and the display's events as measured; mbx-3d
 * (from rp-v0.15.0): the 3D core's direct path; mbx-3d-irq (from rp-v0.16.0):
 * its render-done interrupt, bilinear filtering, 32-bit and PVRTC texels;
 * mbx-3d-alpha (from rp-v0.22.0): the alpha test, all eight depth modes,
 * 8-bit grey texels (format code 10); mbx-2d-rop (branch rp-next): every
 * ROP3, ROP4 through a 1 bpp mask, rotation bits 25-26 (retropane-os
 * rp-mbx-blend B10 and B11 on the X51v, 2026-10-22); mbx-2d-pal (branch
 * rp-next): 1 and 8 bpp sources through the source palette, the scale word
 * (nearest pixel), header bit 21 writing nothing (B7, B9, B10); mbx-ta
 * (from rp-v0.32.0): the tile accelerator, its scenes binned into the
 * objects, lists and region array the X51v's TA writes (retropane-os R288);
 * mbx-3d-persp (from rp-v0.33.0): texture coordinates corrected by each
 * corner's 1/w (R289, rp-glesfeat test P); mbx-3d-writeout (from rp-v0.35.0):
 * every 0x650 target layout, its bit 3 dither and 0x644's halving (runs P,
 * P2 and T; R414); mbx-3d-blend255 (from rp-v0.35.1): an alpha of 255
 * weighs 256 in the blend (run P2's P2c; R421).
 */
static bool i2700g_get_mbx_2d(Object *obj, Error **errp)
{
    return true;
}

static Property i2700g_properties[] = {
    DEFINE_PROP_BOOL("mbx-3d-rect", Intel2700GState, rect, true),
    DEFINE_PROP_BOOL("mbx-3d-rows", Intel2700GState, rows, true),
    DEFINE_PROP_BOOL("plane-repoint", Intel2700GState, repoint, true),
    DEFINE_PROP_BOOL("video-rgb", Intel2700GState, video_rgb, true),
    DEFINE_PROP_END_OF_LIST(),
};

static void i2700g_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = i2700g_realize;
    dc->reset = i2700g_reset;
    dc->vmsd = &vmstate_i2700g;
    set_bit(DEVICE_CATEGORY_DISPLAY, dc->categories);
    object_class_property_add_bool(klass, "mbx-2d", i2700g_get_mbx_2d, NULL);
    object_class_property_add_bool(klass, "mbx-3d-alpha", i2700g_get_mbx_2d,
                                   NULL);
    object_class_property_add_bool(klass, "mbx-blend", i2700g_get_mbx_2d,
                                   NULL);
    object_class_property_add_bool(klass, "mbx-3d", i2700g_get_mbx_2d, NULL);
    object_class_property_add_bool(klass, "mbx-3d-irq", i2700g_get_mbx_2d,
                                   NULL);
    object_class_property_add_bool(klass, "mbx-2d-rop", i2700g_get_mbx_2d,
                                   NULL);
    object_class_property_add_bool(klass, "mbx-2d-pal", i2700g_get_mbx_2d,
                                   NULL);
    object_class_property_add_bool(klass, "mbx-ta", i2700g_get_mbx_2d, NULL);
    object_class_property_add_bool(klass, "mbx-3d-persp", i2700g_get_mbx_2d,
                                   NULL);
    object_class_property_add_bool(klass, "mbx-3d-writeout",
                                   i2700g_get_mbx_2d, NULL);
    object_class_property_add_bool(klass, "mbx-3d-blend255",
                                   i2700g_get_mbx_2d, NULL);
    device_class_set_props(dc, i2700g_properties);
}

static const TypeInfo i2700g_info = {
    .name = TYPE_INTEL_2700G,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Intel2700GState),
    .class_init = i2700g_class_init,
};

static void i2700g_register_types(void)
{
    type_register_static(&i2700g_info);
}

type_init(i2700g_register_types)
