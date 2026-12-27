/* SPDX-License-Identifier: GPL-3.0-or-later
 * ELRS SF5 decoder without an FPU (ESP32-S2). Same input words as elrs_dec.h, but only every second sample is used (8 MS/s):
 * half the work for 3 dB. Channels 8 MHz apart fold together, which does not matter for one transmitter. */
#pragma once
#include "elrs_dec.h"
typedef struct { float t0, f, q; } ei_sync_t; /* f is modulo 8 MHz */
void ei_init(void);
float ei_tone(const uint32_t *y, int st, bool down, float *q);
bool ei_acquire(const uint32_t *y, int n, ed_sync_t *s);
bool ei_track(const uint32_t *y, int n, float t0_pred, float df, ed_sync_t *s);
bool ei_payload(const uint32_t *y, int n, const ed_sync_t *s, int nbytes, ed_raw_t *out);
extern bool ei_stats; /* false: skip snr and level, saves time */
