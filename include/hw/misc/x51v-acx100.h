/*
 * TI ACX100 Wi-Fi chip on the Dell Axim X51v (hw/misc/x51v-acx100.c).
 *
 * Copyright (c) 2026 The RetroPane OS contributors
 *
 * This code is licensed under the GNU GPL v2 or later.
 */

#ifndef HW_MISC_X51V_ACX100_H
#define HW_MISC_X51V_ACX100_H

#include "hw/pcmcia.h"

#define TYPE_X51V_ACX100 "x51v-acx100"

/* The board switched the chip's power (its power bits and reset line):
 * off loses the chip's state. */
void x51v_acx100_power(PCMCIACardState *card, bool on);

#endif
