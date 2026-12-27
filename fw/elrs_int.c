/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "elrs_int.h"
#include <math.h>
#include <string.h>
#ifdef ESP_PLATFORM
#include "esp_attr.h"
#define HOT IRAM_ATTR
#define TAB DRAM_ATTR
#else
#define HOT
#define TAB
#endif
#define BW 812500.0f
#define BIN (BW / 32)
#define SLOPE (BW / ED_NS)
#define F8 8e6f
#define N2 316
typedef struct { int16_t r, i; } c16;
typedef struct { int32_t r, i; } ci;
static c16 up[N2], dn[N2], refs[8][N2]; static float ref_f[8]; /* conj(up), up: de-chirp up / down chirps; refs: conj(up) moved to each channel */
static int16_t cs[1280];            /* cos table, Q11; sin(x) = cs[(x + 768) & 1023] */
static ci ser[8][39], tw[32];
static uint8_t rev64[64], edge[64], droop[64];
bool ei_stats = true;
static inline int yi(uint32_t w) { return (int32_t)(w << 22) >> 22; }
static inline int yq(uint32_t w) { return (int32_t)(w << 12) >> 22; }

void ei_init(void) {
    for (int k = 0; k < 8; k++) ref_f[k] = 1e9f;
    for (int k = 0; k < 1280; k++) cs[k] = (int16_t)lrintf(2047 * cosf(6.2831853f * k / 1024));
    for (int n = 0; n < N2; n++) {
        double t = n / 8e6, p = 2 * 3.14159265358979 * (-406250.0 * t + 0.5 * (812500.0 / (32 / 812500.0)) * t * t);
        up[n].r = dn[n].r = (int16_t)lrint(2047 * cos(p)); dn[n].i = (int16_t)lrint(2047 * sin(p)); up[n].i = -dn[n].i;
    }
    for (int k = 0; k < 32; k++) { tw[k].r = lrintf(2048 * cosf(6.2831853f * k / 64)); tw[k].i = -lrintf(2048 * sinf(6.2831853f * k / 64)); }
    int prev = 0;
    for (int k = 0; k < 64; k++) {
        int r = 0; for (int b = 0; b < 6; b++) r |= ((k >> b) & 1) << (5 - b); rev64[k] = r;
        int e = (int)((k + 1) * 315 / 64.0 + 0.5); edge[k] = e - prev; prev = e;
        float x = 3.14159265f * (k < 32 ? k : k - 64) / 64, s = x == 0 ? 1 : sinf(x) / x; droop[k] = (uint8_t)lrintf(8 / (s * s));
    }
}
/* 64 points, radix 2, input in bit-reversed order; |x| must stay below 2^20 after the transform */
static HOT void fft64(ci *x) {
    for (int k = 0; k < 64; k += 4) {
        int ar = x[k].r, ai = x[k].i, br = x[k + 1].r, bi = x[k + 1].i, cr = x[k + 2].r, ci_ = x[k + 2].i, dr = x[k + 3].r, di = x[k + 3].i;
        int pr = ar + br, pi = ai + bi, qr = ar - br, qi = ai - bi, rr = cr + dr, ri = ci_ + di, sr = cr - dr, si = ci_ - di;
        x[k].r = pr + rr; x[k].i = pi + ri; x[k + 2].r = pr - rr; x[k + 2].i = pi - ri;
        x[k + 1].r = qr + si; x[k + 1].i = qi - sr; x[k + 3].r = qr - si; x[k + 3].i = qi + sr;
    }
    for (int h = 4; h < 64; h <<= 1) {
        const int step = 32 / h;
        for (ci *a = x; a < x + 64; a += 2 * h) { ci *b = a + h; int r = b->r, i = b->i; b->r = a->r - r; b->i = a->i - i; a->r += r; a->i += i; }
        for (int j = 1; j < h; j++) {
            const int wr = tw[j * step].r, wi = tw[j * step].i;
            for (ci *a = x + j, *e = x + 64; a < e; a += 2 * h) {
                ci *b = a + h; int r = (b->r * wr - b->i * wi) >> 11, i = (b->r * wi + b->i * wr) >> 11;
                b->r = a->r - r; b->i = a->i - i; a->r += r; a->i += i;
            }
        }
    }
}
HOT float ei_tone(const uint32_t *y, int st, bool down, float *q) {
    const uint32_t *p = y + st; const c16 *r = down ? dn : up; uint32_t en = 0;
    for (int b = 0; b < 39; b++) { /* 1 us pieces, 8 channels of 1 MHz */
        int xr[8], xi[8];
        for (int k = 0; k < 8; k++, p += 2, r++) { int i = yi(*p), u = yq(*p); en += i * i + u * u; xr[k] = (i * r->r - u * r->i) >> 8; xi[k] = (i * r->i + u * r->r) >> 8; }
        int a0 = xr[0] + xr[4], b0 = xi[0] + xi[4], a4 = xr[0] - xr[4], b4 = xi[0] - xi[4], a2 = xr[2] + xr[6], b2 = xi[2] + xi[6], a6 = xr[2] - xr[6], b6 = xi[2] - xi[6];
        int a1 = xr[1] + xr[5], b1 = xi[1] + xi[5], a5 = xr[1] - xr[5], b5 = xi[1] - xi[5], a3 = xr[3] + xr[7], b3 = xi[3] + xi[7], a7 = xr[3] - xr[7], b7 = xi[3] - xi[7];
        int c0 = a0 + a2, d0 = b0 + b2, c2 = a0 - a2, d2 = b0 - b2, c1 = a1 + a3, d1 = b1 + b3, c3 = b1 - b3, d3 = a3 - a1; /* (c3,d3) = -j (x1-x3) */
        ser[0][b].r = (c0 + c1) >> 2; ser[0][b].i = (d0 + d1) >> 2; ser[4][b].r = (c0 - c1) >> 2; ser[4][b].i = (d0 - d1) >> 2;
        ser[2][b].r = (c2 + c3) >> 2; ser[2][b].i = (d2 + d3) >> 2; ser[6][b].r = (c2 - c3) >> 2; ser[6][b].i = (d2 - d3) >> 2;
        int e1 = a4 + b6, f1 = b4 - a6, e3 = a4 - b6, f3 = b4 + a6, g1 = a5 + b7, h1 = b5 - a7, g3 = a5 - b7, h3 = b5 + a7;
        int u1 = ((g1 + h1) * 181) >> 8, v1 = ((h1 - g1) * 181) >> 8, u3 = ((h3 - g3) * 181) >> 8, v3 = ((-g3 - h3) * 181) >> 8;
        ser[1][b].r = (e1 + u1) >> 2; ser[1][b].i = (f1 + v1) >> 2; ser[5][b].r = (e1 - u1) >> 2; ser[5][b].i = (f1 - v1) >> 2;
        ser[3][b].r = (e3 + u3) >> 2; ser[3][b].i = (f3 + v3) >> 2; ser[7][b].r = (e3 - u3) >> 2; ser[7][b].i = (f3 - v3) >> 2;
    }
    int best = 0; uint32_t bp = 0;
    for (int k = 0; k < 8; k++) {
        uint32_t s = 0;
        for (const ci *z = ser[k], *e = z + 39; z < e; z += 3) {
            int a = (z[0].r + z[1].r + z[2].r) >> 1, b = (z[0].i + z[1].i + z[2].i) >> 1, c = (z[0].r - z[2].r) >> 1, d = (z[0].i - z[2].i) >> 1;
            s += (uint32_t)(a * a + b * b) / 16 + (uint32_t)(c * c + d * d) / 16;
        }
        if (s > bp) { bp = s; best = k; }
    }
    ci z[64]; for (int k = 0; k < 64; k++) { int s = rev64[k]; if (s < 39) z[k] = ser[best][s]; else z[k].r = z[k].i = 0; }
    fft64(z);
    uint32_t P[64]; int m = 0;
    for (int k = 0; k < 64; k++) { int a = z[k].r >> 4, b = z[k].i >> 4; P[k] = a * a + b * b; if (P[k] > P[m]) m = k; }
    float a = sqrtf(P[(m + 63) & 63]), b = sqrtf(P[m]), c = sqrtf(P[(m + 1) & 63]);
    float d = (a - c) / (2 * (a - 2 * b + c) + 1e-9f); if (d > .5f) d = .5f; if (d < -.5f) d = -.5f;
    float off = ((m < 32 ? m : m - 64) + d) * 1e6f / 64; uint32_t side[2];
    for (int v = 0; v < 2; v++) { /* tone near a channel edge: ask both neighbours */
        const ci *z2 = ser[(best + (v ? 1 : 7)) & 7]; int r0 = 0, i0 = 0;
        for (int k = 0; k < 39; k++) {
            int t = (m * k) & 63, wr = tw[t & 31].r, wi = tw[t & 31].i; if (t & 32) { wr = -wr; wi = -wi; }
            r0 += (z2[k].r * wr - z2[k].i * wi) >> 11; i0 += (z2[k].r * wi + z2[k].i * wr) >> 11;
        }
        r0 >>= 4; i0 >>= 4; side[v] = r0 * r0 + i0 * i0;
    }
    if (off > 0 && side[0] > side[1]) best--; else if (off < 0 && side[1] > side[0]) best++;
    if (q) *q = ((float)P[m] + (float)(side[0] > side[1] ? side[0] : side[1])) * 268435456.0f / ((float)en * (312.0f * 2047.0f * 2047.0f) + 1);
    best &= 7;
    return (best < 4 ? best : best - 8) * 1e6f + off;
}
static float wrapf(float x, float m) { return x - m * floorf(x / m + 0.5f); }
bool ei_acquire(const uint32_t *y, int n, ed_sync_t *s) {
    float bq = 0, q; int bs = 0; const int need = ED_PAD(17.25f) + 8;
    for (int st = 0; st + ED_PAD(3.25f) + 8 < n; st += 157) { ei_tone(y, st, true, &q); if (q > bq) { bq = q; bs = st; } }
    if (bq < 0.045f) return false;
    float fd = ei_tone(y, bs, true, NULL), fu = ei_tone(y, bs + ED_PAD(2.25f), false, NULL), base = (fd + fu - BIN) / 2, best = 0;
    for (int m = -2; m <= 2; m++)
        for (int h = 0; h < 2; h++) {
            float f = wrapf(base + m * BW / 2 + h * 4e6f, F8);
            if (fabsf(ed_grid_err(f)) > 130e3f) continue;
            float d = wrapf(fd - f, F8);
            for (int j = -2; j <= 1; j++) {
                float t0 = bs + d / SLOPE + j * ED_NS; int it = (int)lrintf(t0);
                if (it < 0 || it + need > n) continue;
                static const float at[4] = {0, 1, 2.25f, 3.25f}; float sc = 0, qv[4], qm = 0; int hits = 0; bool fit[4];
                for (int c = 0; c < 4; c++) {
                    float fc = ei_tone(y, it + ED_PAD(at[c]), c < 2, &qv[c]) - (c < 2 ? 0 : BIN);
                    fit[c] = qv[c] > 0.04f && fabsf(wrapf(fc - f, F8)) < 40e3f; if (qv[c] > qm) qm = qv[c];
                }
                for (int c = 0; c < 4; c++) if (fit[c] && qv[c] > 0.45f * qm) { hits++; sc += qv[c]; }
                if (hits >= 3 && sc > best) { best = sc; s->f = f; s->t0 = t0; s->q = sc / 4; }
            }
        }
    return best > 0.16f;
}
HOT bool ei_track(const uint32_t *y, int n, float t0_pred, float df, ed_sync_t *s) {
    int it = (int)lrintf(t0_pred); if (it < 0 || it + ED_PAD(17.25f) + 2 > n) return false;
    float q, fd = ei_tone(y, it, true, &q); if (q < 0.04f) return false;
    float e = wrapf(ed_grid_err(fd) - df, 1e6f);
    s->f = fd + e; s->t0 = it - e / SLOPE; s->q = q; return fabsf(e) < 300e3f;
}
static TAB const uint8_t white[13] = {0xFF, 0xFE, 0xFC, 0xF8, 0xF0, 0xE1, 0xC2, 0x85, 0x0B, 0x17, 0x2F, 0x5E, 0xBC};
HOT bool ei_payload(const uint32_t *y, int n, const ed_sync_t *s, int nbytes, ed_raw_t *out) {
    const int ncw = 2 * nbytes, nsym = (4 * ncw + 4) / 5; uint8_t nib[26]; memset(nib, 0, sizeof nib);
    if (s->t0 + (4.25f + nsym) * ED_NS + 2 > n) return false;
    const int ch = (int)floorf(-s->f / 1e6f + 0.1f) & 7; c16 *const ref = refs[ch];
    uint32_t ph = 0, dp = (uint32_t)(int32_t)lrintf(-s->f / F8 * 65536.0f) << 16; /* turns / 2^32 per sample */
    if (fabsf(s->f - ref_f[ch]) > 2500) { ref_f[ch] = s->f; for (int k = 0; k < N2; k++, ph += dp) {
        int a = (ph + (1u << 21)) >> 22, c = cs[a], si = cs[a + 256 > 1023 ? a - 768 : a + 256]; si = -si;
        ref[k].r = (up[k].r * c - up[k].i * si) >> 11; ref[k].i = (up[k].r * si + up[k].i * c) >> 11;
    } }
    const int t8 = (int)lrintf((s->t0 + 4.25f * ED_NS + 0.5f) * 256); uint32_t ps = 0, en = 0;
    for (int k = 0; k < nsym; k++) {
        const uint32_t *p = y + ((t8 + k * 161319) >> 8); const c16 *r = ref; ci x[64]; /* 161319 = 630.1538 * 256 */
        if (k == 0 && ei_stats) for (int j = 0; j < 630; j += 2) { int i = yi(p[j]), q = yq(p[j]); en += i * i + q * q; }
        for (int j = 0; j < 64; j++) {
            int ar = 0, ai = 0;
            for (int c = edge[j]; c; c--, p += 2, r++) { uint32_t w = *p; int i = yi(w), q = yq(w), rr = r->r, ri = r->i; ar += i * rr - q * ri; ai += i * ri + q * rr; }
            ci *o = &x[rev64[j]]; o->r = ar >> 9; o->i = ai >> 9;
        }
        fft64(x);
        int m = 0; uint32_t bp = 0;
        for (int j = 0; j < 32; j++) {
            int a = x[j].r >> 8, b = x[j].i >> 8, c = x[j + 32].r >> 8, d = x[j + 32].i >> 8;
            uint32_t v = (uint32_t)(a * a + b * b) * droop[j] + (uint32_t)(c * c + d * d) * droop[j + 32];
            if (v > bp) { bp = v; m = j; }
        }
        if (k == 0 && ei_stats) { float a = hypotf(x[m].r, x[m].i) * sqrtf(droop[m]) + hypotf(x[m + 32].r, x[m + 32].i) * sqrtf(droop[m + 32]); a *= 512.0f / (2.8284f * 315 * 2047); ps = (uint32_t)(a * a * 16); }
        int v = (m - 1) & 31; v ^= v >> 1;
        for (int b = 0, g = 5 * k; b < 5 && g < 4 * ncw; b++, g++) nib[g % ncw] |= ((v >> b) & 1) << (g / ncw);
    }
    for (int j = 0; j < nbytes; j++) out->b[j] = (nib[2 * j] | nib[2 * j + 1] << 4) ^ white[j];
    if (!ei_stats) return true;
    float fs = ps / 16.0f, pt = en / 315.0f, nz = pt - fs; if (nz < pt * 1e-3f) nz = pt * 1e-3f;
    out->snr = 10 * log10f(fs / (nz * (BW / 16e6f)) + 1e-9f); out->level = 10 * log10f(fs / (511.0f * 511.0f) + 1e-9f);
    return true;
}
