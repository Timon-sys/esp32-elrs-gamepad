/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Packet check on all checksum bits, shared by the S3 and S2 receivers. */
#pragma once
#include "elrs_dec.h"
typedef struct { uint32_t idx; uint8_t low; } nonce_obs_t;
typedef struct { ed_crc_t crc; nonce_obs_t h[16]; int n; bool known, fixed; uint8_t u, n0; int misses; } elrs_auth_t;
/* CRC init low byte = UID5 ^ nonce and the nonce counts packets: solve both, then every packet is checked on all CRC bits. */
static bool elrs_auth(elrs_auth_t *a, const uint8_t *b, int nbytes, uint32_t idx) {
    if (!ed_crc_learn(&a->crc, b, nbytes)) return false;
    uint16_t in[4]; int n = ed_crc_inits(b, nbytes, in);
    bool sync = (b[0] & 3) == 2;
    if (a->known) {
        uint8_t want = a->fixed ? a->u : a->u ^ (sync ? 0 : (uint8_t)(a->n0 + idx));
        for (int k = 0; k < n; k++) if ((in[k] >> 8) == a->crc.high && (uint8_t)in[k] == want) { a->misses = 0; return true; }
        if (sync || ++a->misses < 25) return false;
        a->known = false; a->n = 0; a->misses = 0;
    }
    if (sync) return false;
    a->h[a->n++ & 15] = (nonce_obs_t){idx, a->crc.nonce};
    if (a->n < 10) return false;
    int cnt = a->n < 16 ? a->n : 16;
    /* seen on a T-Pro S without a bound receiver: the nonce is not part of the CRC, the init is the same in every packet */
    for (int r = 0; r < 3; r++) {
        int ok = 0; for (int k = 0; k < cnt; k++) ok += a->h[k].low == a->h[r].low;
        if (ok * 4 >= cnt * 3) { a->known = a->fixed = true; a->u = a->h[r].low; return true; }
    }
    a->fixed = false;
    if (a->n % 8) return false; /* the search below is slow */
    for (int r = 0; r < 3; r++) for (int u = 0; u < 256; u++) {
        uint8_t n0 = (a->h[r].low ^ u) - a->h[r].idx; int ok = 0;
        for (int k = 0; k < cnt; k++) ok += (uint8_t)(a->h[k].low ^ u) == (uint8_t)(n0 + a->h[k].idx);
        if (ok * 4 >= cnt * 3) { a->known = true; a->u = u; a->n0 = n0; return true; }
    }
    return false;
}
