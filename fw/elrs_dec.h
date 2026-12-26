/* ELRS 2.4 GHz SF5 decoder on raw ESP-SDR words (16 MS/s). GPL-3.0-or-later.
 * Word: bits 0-9 I, bits 10-19 -Q, i.e. already the conjugate that ELRS' inverted IQ needs. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#define ED_NS 630.153846f /* samples per symbol: 32 / 812.5 kHz * 16 MHz */
#define ED_PAD(k) ((int)((k) * ED_NS + 0.5f))
typedef struct { float t0, f, q; } ed_sync_t;      /* SFD start (samples), carrier (Hz), quality 0..1 */
typedef struct { uint8_t b[13]; float snr, level; } ed_raw_t;
void ed_init(void);
float ed_tone(const uint32_t *y, int st, bool down, float *q); /* one-symbol de-chirp, tone in Hz */
bool ed_acquire(const uint32_t *y, int n, ed_sync_t *s);
bool ed_track(const uint32_t *y, int n, float t0_pred, float df, ed_sync_t *s);
/* nbytes 8 (500 Hz) or 13 (333 Hz Full); needs 13 or 21 symbols after the 4.25-symbol SFD+fine sync */
bool ed_payload(const uint32_t *y, int n, const ed_sync_t *s, int nbytes, ed_raw_t *out);
extern void (*ed_run)(void (*fn)(void *, int), void *arg);
float ed_grid_err(float f); /* offset from the x.4 MHz ELRS grid, Hz */
/* CRC tracking: init = const ^ nonce */
typedef struct { uint16_t votes[256]; int top; uint8_t high; bool known; uint8_t nonce; } ed_crc_t;
int ed_crc_inits(const uint8_t *b, int nbytes, uint16_t out[4]); /* possible CRC inits for this packet */
bool ed_crc_learn(ed_crc_t *c, const uint8_t *b, int nbytes);     /* true once the high byte is known and matches */
int ed_channels(const uint8_t *b, int nbytes, int16_t ch[16]);    /* permille; returns bitmask of channels written */
