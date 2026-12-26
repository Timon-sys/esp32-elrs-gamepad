/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "elrs_dec.h"
#include <math.h>
#include <string.h>
#ifdef ESP_PLATFORM
#include "esp_attr.h"
#define ED_HOT IRAM_ATTR
#else
#define ED_HOT
#endif
#define PI2 6.2831853071795864769f
#define FS 16e6f
#define BW 812500.0f
#define BIN (BW / 32)
#define SLOPE (BW / ED_NS) /* Hz per sample */
#define N1 632
typedef struct { int16_t r, i; } c16;
typedef struct { float r, i; } cf;
typedef struct { c16 up[N1], dn[N1]; cf ser[16][39]; } work_t;
typedef struct { c16 ch[16][N1]; } chan_t; /* conj(up) * exp(-j2pi f t) for the 16 folded channels */
#ifdef ESP_PLATFORM /* ring bank 0: reserved by receiver.c, used only by RING/SPEC/IQS, so ed_init() must run before each ELRS session */
#define WK ((work_t *)0x3fcb0000)
#define CH ((chan_t *)0x3fcc0000) /* ring bank 1 */
#else
static work_t wk; 
#define WK (&wk)
static chan_t chs;
#define CH (&chs)
#endif
#define ref_up (WK->up) /* conj(up), up : multiply to de-chirp up / down chirps */
#define ref_dn (WK->dn)
static float ref_f[16];
void (*ed_run)(void (*fn)(void *, int), void *arg); /* optional: runs fn(arg,0) here and fn(arg,1) on the second core */
static ED_HOT void run2(void (*fn)(void *, int), void *arg) { if (ed_run) ed_run(fn, arg); else { fn(arg, 0); fn(arg, 1); } }
static cf tw64[32]; static uint8_t rev16[16], rev64[64]; static float droop[64];
static uint8_t dec_edge_len[64];

static inline int yi(uint32_t w) { return (int32_t)(w << 22) >> 22; }
static inline int yq(uint32_t w) { return (int32_t)(w << 12) >> 22; }

void ed_init(void) {
    for (int k = 0; k < 16; k++) ref_f[k] = 1e9f;
    for (int n = 0; n < N1; n++) {
        double t = n / 16e6, p = 2 * 3.14159265358979 * (-406250.0 * t + 0.5 * (812500.0 / (32 / 812500.0)) * t * t);
        ref_up[n].r = ref_dn[n].r = (int16_t)lrint(2047 * cos(p));
        ref_dn[n].i = (int16_t)lrint(2047 * sin(p)); ref_up[n].i = -ref_dn[n].i;
    }
    for (int k = 0; k < 32; k++) { tw64[k].r = cosf(PI2 * k / 64); tw64[k].i = -sinf(PI2 * k / 64); }
    for (int k = 0; k < 16; k++) rev16[k] = ((k & 1) << 3) | ((k & 2) << 1) | ((k & 4) >> 1) | ((k & 8) >> 3);
    for (int k = 0; k < 64; k++) { int r = 0; for (int b = 0; b < 6; b++) r |= ((k >> b) & 1) << (5 - b); rev64[k] = r; }
    int prev = 0;
    for (int k = 0; k < 64; k++) { int e = (int)((k + 1) * 630 / 64.0 + 0.5); dec_edge_len[k] = e - prev; prev = e; }
    for (int k = 0; k < 64; k++) { float x = 3.14159265f * (k < 32 ? k : k - 64) / 64; float s = x == 0 ? 1 : sinf(x) / x; droop[k] = 1 / (s * s); }
}
static ED_HOT void fft(cf *x, int n, const uint8_t *rev) { /* radix-2 DIT, twiddles from tw64 */
    for (int k = 0; k < n; k++) if (rev[k] > k) { cf t = x[k]; x[k] = x[rev[k]]; x[rev[k]] = t; }
    for (int k = 0; k < n; k += 4) { /* first two stages without multiplies */
        cf a = x[k], b = x[k + 1], c = x[k + 2], d = x[k + 3];
        cf p = {a.r + b.r, a.i + b.i}, q = {a.r - b.r, a.i - b.i}, r = {c.r + d.r, c.i + d.i}, s = {c.r - d.r, c.i - d.i};
        x[k] = (cf){p.r + r.r, p.i + r.i}; x[k + 2] = (cf){p.r - r.r, p.i - r.i};
        x[k + 1] = (cf){q.r + s.i, q.i - s.r}; x[k + 3] = (cf){q.r - s.i, q.i + s.r};
    }
    for (int h = 4; h < n; h <<= 1) {
        int step = 32 / h;
        for (int j = 0; j < h; j++) {
            const float wr = tw64[j * step].r, wi = tw64[j * step].i;
            for (cf *a = x + j, *e = x + n; a < e; a += 2 * h) {
                cf *b = a + h; float r = b->r * wr - b->i * wi, i = b->r * wi + b->i * wr;
                b->r = a->r - r; b->i = a->i - i; a->r += r; a->i += i;
            }
        }
    }
}
typedef struct { const uint32_t *y; const c16 *ref; float en[2]; } tone_job_t;
static ED_HOT void tone_part(void *arg, int part) {
    tone_job_t *t = arg; cf (*const ser)[39] = WK->ser; float en = 0; const int b0 = part ? 20 : 0, b1 = part ? 39 : 20;
    const c16 *ref = t->ref + 16 * b0; const uint32_t *p = t->y + 16 * b0;
    for (int b = b0; b < b1; b++) {
        cf x[16]; int e = 0;
        for (int k = 0; k < 16; k++, ref++, p++) {
            int i = yi(*p), u = yq(*p); e += i * i + u * u;
            x[k].r = i * ref->r - u * ref->i; x[k].i = i * ref->i + u * ref->r;
        }
        en += e; fft(x, 16, rev16);
        for (int k = 0; k < 16; k++) ser[k][b] = x[k];
    }
    t->en[part] = en;
}
ED_HOT float ed_tone(const uint32_t *y, int st, bool down, float *q) {
    cf (*const ser)[39] = WK->ser; tone_job_t t = {y + st, down ? ref_dn : ref_up, {0, 0}};
    run2(tone_part, &t); const float en = t.en[0] + t.en[1];
    int best = 0; float bp = -1;
    for (int k = 0; k < 16; k++) { /* non-coherent over 3 us pieces: tone anywhere in +-160 kHz and beyond */
        float s = 0;
        for (int b = 0; b < 39; b += 3) {
            float r = ser[k][b].r + ser[k][b + 1].r + ser[k][b + 2].r, i = ser[k][b].i + ser[k][b + 1].i + ser[k][b + 2].i;
            float r2 = ser[k][b].r - ser[k][b + 2].r, i2 = ser[k][b].i - ser[k][b + 2].i;
            s += r * r + i * i + r2 * r2 + i2 * i2;
        }
        if (s > bp) { bp = s; best = k; }
    }
    cf z[64]; memset(z, 0, sizeof z); memcpy(z, ser[best], sizeof ser[best]);
    fft(z, 64, rev64);
    float P[64]; int m = 0;
    for (int k = 0; k < 64; k++) { P[k] = z[k].r * z[k].r + z[k].i * z[k].i; if (P[k] > P[m]) m = k; }
    float a = sqrtf(P[(m + 63) & 63]), b = sqrtf(P[m]), c = sqrtf(P[(m + 1) & 63]);
    float d = (a - c) / (2 * (a - 2 * b + c) + 1e-9f); if (d > .5f) d = .5f; if (d < -.5f) d = -.5f;
    float off = ((m < 32 ? m : m - 64) + d) * 1e6f / 64;
    /* A tone near a channel edge shows up equally in two channels: use both to resolve the 1 MHz ambiguity. */
    float side[2];
    for (int v = 0; v < 2; v++) {
        const cf *z2 = ser[(best + (v ? 1 : 15)) & 15]; float r = 0, i = 0;
        for (int b2 = 0; b2 < 39; b2++) {
            int t = (m * b2) & 63; float wr = t < 32 ? tw64[t].r : -tw64[t - 32].r, wi = t < 32 ? tw64[t].i : -tw64[t - 32].i;
            r += z2[b2].r * wr - z2[b2].i * wi; i += z2[b2].r * wi + z2[b2].i * wr;
        }
        side[v] = r * r + i * i;
    }
    if (off > 0 && side[0] > side[1]) best--;       /* tone between best-1 and best */
    else if (off < 0 && side[1] > side[0]) best++;
    if (q) *q = (P[m] + (side[0] > side[1] ? side[0] : side[1])) / (en * 624.0f * 2047.0f * 2047.0f + 1);
    best &= 15;
    float f = (best < 8 ? best : best - 16) * 1e6f + off;
    return f;
}
float ed_grid_err(float f) { float x = -f / 1e6f - 0.4f; return (x - floorf(x + 0.5f)) * 1e6f; }
static float wrapf(float x, float m) { return x - m * floorf(x / m + 0.5f); }

bool ed_acquire(const uint32_t *y, int n, ed_sync_t *s) {
    float bq = 0, q; int bs = 0; const int need = ED_PAD(17.25f) + 8;
    for (int st = 0; st + ED_PAD(3.25f) + 8 < n; st += 157) { ed_tone(y, st, true, &q); if (q > bq) { bq = q; bs = st; } }
    if (bq < 0.045f) return false;
    float fd = ed_tone(y, bs, true, NULL), fu = ed_tone(y, bs + ED_PAD(2.25f), false, NULL);
    float base = (fd + fu - BIN) / 2, best = 0;
    for (int m = -2; m <= 2; m++)
        for (int h = 0; h < 2; h++) {
            float f = wrapf(base + m * BW / 2 + h * 8e6f, 16e6f);
            if (fabsf(ed_grid_err(f)) > 130e3f) continue;
            float d = wrapf(fd - f, 16e6f);
            for (int j = -2; j <= 1; j++) {
                float t0 = bs + d / SLOPE + j * ED_NS; int it = (int)lrintf(t0);
                if (it < 0 || it + need > n) continue;
                static const float at[4] = {0, 1, 2.25f, 3.25f}; float sc = 0; int hits = 0;
                float qv[4], qm = 0; bool fit[4];
                for (int c = 0; c < 4; c++) { /* two down-chirps, two fine-sync up-chirps of value 1 */
                    float fc = ed_tone(y, it + ED_PAD(at[c]), c < 2, &qv[c]) - (c < 2 ? 0 : BIN);
                    fit[c] = qv[c] > 0.04f && fabsf(wrapf(fc - f, 16e6f)) < 40e3f; if (qv[c] > qm) qm = qv[c];
                }
                /* one symbol late still matches partly: a real chirp is about as strong as its neighbours */
                for (int c = 0; c < 4; c++) if (fit[c] && qv[c] > 0.45f * qm) { hits++; sc += qv[c]; }
                if (hits < 3) continue;
                if (sc > best) { best = sc; s->f = f; s->t0 = t0; s->q = sc / 4; }
            }
        }
    return best > 0.16f;
}
ED_HOT bool ed_track(const uint32_t *y, int n, float t0_pred, float df, ed_sync_t *s) {
    int it = (int)lrintf(t0_pred); if (it < 0 || it + ED_PAD(17.25f) + 2 > n) return false;
    float q, fd = ed_tone(y, it, true, &q); if (q < 0.04f) return false;
    /* tone = f + SLOPE*(t0-it); f lies on the grid at offset df (Hz, ed_grid_err convention) */
    float e = wrapf(ed_grid_err(fd) - df, 1e6f); /* err = -(f shift) */
    s->f = fd + e; s->t0 = it - e / SLOPE; s->q = q; return fabsf(e) < 300e3f;
}
static ED_HOT const c16 *get_ref(float f) {
    int c = (int)floorf(-f / 1e6f + 0.1f) & 15; c16 *o = CH->ch[c]; /* channel k sits at -(k+.4) MHz */
    if (fabsf(f - ref_f[c]) < 2500) return o;
    ref_f[c] = f; float a = -PI2 * f / FS, cr = 1, ci = 0, sr = cosf(a), si = sinf(a);
    for (int n = 0; n < N1; n++) {
        o[n].r = (int16_t)(ref_up[n].r * cr - ref_up[n].i * ci); o[n].i = (int16_t)(ref_up[n].r * ci + ref_up[n].i * cr);
        float t = cr * sr - ci * si; ci = cr * si + ci * sr; cr = t;
    }
    return o;
}
static const uint8_t white[13] = {0xFF, 0xFE, 0xFC, 0xF8, 0xF0, 0xE1, 0xC2, 0x85, 0x0B, 0x17, 0x2F, 0x5E, 0xBC};
static ED_HOT void ed_symbols(const uint32_t *y, const c16 *ref, const ed_sync_t *s, int k0, int k1, uint8_t *sym, float *ps, float *pt) {
    for (int k = k0; k < k1; k++) {
        const uint32_t *p = y + (int)(s->t0 + (4.25f + k) * ED_NS + 0.5f); const c16 *r = ref; cf x[64]; int64_t en = 0;
        for (int j = 0; j < 64; j++) {
            int ar = 0, ai = 0;
            for (int c = dec_edge_len[j]; c; c--, p++, r++) { int i = yi(*p), q = yq(*p); ar += i * r->r - q * r->i; ai += i * r->i + q * r->r; }
            x[j].r = ar; x[j].i = ai;
        }
        if (k < 2) { const uint32_t *e = p - 630; for (int j = 0; j < 630; j++) { int i = yi(e[j]), q = yq(e[j]); en += i * i + q * q; } }
        fft(x, 64, rev64);
        int m = 0; float bp = -1;
        for (int j = 0; j < 32; j++) {
            float v = (x[j].r * x[j].r + x[j].i * x[j].i) * droop[j] + (x[j + 32].r * x[j + 32].r + x[j + 32].i * x[j + 32].i) * droop[j + 32];
            if (v > bp) { bp = v; m = j; }
        }
        sym[k] = m;
        if (k < 2) { /* amplitude of both chirp parts adds up */
            float a = sqrtf((x[m].r * x[m].r + x[m].i * x[m].i) * droop[m]) + sqrtf((x[m + 32].r * x[m + 32].r + x[m + 32].i * x[m + 32].i) * droop[m + 32]);
            a /= 630.0f * 2047.0f; *ps += a * a; *pt += (float)en / 630;
        }
    }
}
typedef struct { const uint32_t *y; const c16 *ref; const ed_sync_t *s; int nsym; uint8_t *sym; float ps, pt; } sym_job_t;
static ED_HOT void sym_part(void *arg, int part) {
    sym_job_t *j = arg; float a = 0, b = 0; int h = j->nsym / 2;
    if (part) ed_symbols(j->y, j->ref, j->s, h, j->nsym, j->sym, &a, &b); else ed_symbols(j->y, j->ref, j->s, 0, h, j->sym, &j->ps, &j->pt);
}
ED_HOT bool ed_payload(const uint32_t *y, int n, const ed_sync_t *s, int nbytes, ed_raw_t *out) {
    const int ncw = 2 * nbytes, nsym = (4 * ncw + 4) / 5; uint8_t nib[26], sym[21]; memset(nib, 0, sizeof nib);
    if (s->t0 + (4.25f + nsym) * ED_NS + 2 > n) return false;
    sym_job_t j0 = {y, get_ref(s->f), s, nsym, sym, 0, 0}; run2(sym_part, &j0); float ps = j0.ps, pt = j0.pt;
    for (int k = 0; k < nsym; k++) {
        int v = (sym[k] - 1) & 31; v ^= v >> 1;
        for (int b = 0, g = 5 * k; b < 5 && g < 4 * ncw; b++, g++) nib[g % ncw] |= ((v >> b) & 1) << (g / ncw);
    }
    for (int j = 0; j < nbytes; j++) out->b[j] = (nib[2 * j] | nib[2 * j + 1] << 4) ^ white[j];
    ps /= 2; pt /= 2; float nz = pt - ps; if (nz < pt * 1e-3f) nz = pt * 1e-3f;
    out->snr = 10 * log10f(ps / (nz * (BW / FS)) + 1e-9f); out->level = 10 * log10f(ps / (511.0f * 511.0f) + 1e-9f);
    return true;
}
static uint16_t crc(const uint8_t *d, int len, uint32_t c, int bits, uint16_t poly) { /* same as Crc2Byte::calc */
    while (len--) {
        uint32_t x = (((c >> (bits - 8)) ^ *d++) & 255) << (bits - 8);
        for (int j = 0; j < 8; j++) x = ((x << 1) ^ ((x >> (bits - 1)) & 1 ? poly : 0)) & 0xFFFF;
        c = ((c << 8) & 0xFFFF) ^ x;
    }
    return c & ((1u << bits) - 1);
}
int ed_crc_inits(const uint8_t *b, int nbytes, uint16_t out[4]) {
    static struct { bool ok; uint16_t in[16], im[16]; int n; uint16_t ker[4]; int nk; } L[2];
    int w = nbytes == 13, len = w ? 11 : 7, bits = w ? 16 : 14; uint16_t poly = w ? 0x3D65 : 0x2E57; uint8_t zero[11] = {0};
    if (!L[w].ok) { /* invert the linear map init -> crc */
        for (int i = 0; i < 16; i++) {
            uint16_t in = 1u << i, im = crc(zero, len, in, bits, poly);
            for (int j = 0; j < L[w].n; j++) if ((im ^ L[w].im[j]) < im) { im ^= L[w].im[j]; in ^= L[w].in[j]; }
            if (im) { /* keep rows sorted by leading bit, descending */
                int j = L[w].n++; for (; j && L[w].im[j - 1] < im; j--) { L[w].im[j] = L[w].im[j - 1]; L[w].in[j] = L[w].in[j - 1]; }
                L[w].im[j] = im; L[w].in[j] = in;
            } else L[w].ker[L[w].nk++] = in;
        }
        L[w].ok = true;
    }
    uint8_t d[11]; memcpy(d, b, len); uint16_t got;
    if (w) got = b[11] | b[12] << 8; else { d[0] &= 3; got = (b[0] >> 2) << 8 | b[7]; }
    uint16_t t = got ^ crc(d, len, 0, bits, poly), in = 0;
    for (int j = 0; j < L[w].n; j++) if ((t ^ L[w].im[j]) < t) { t ^= L[w].im[j]; in ^= L[w].in[j]; }
    if (t) return 0;
    int n = 1 << L[w].nk;
    for (int k = 0; k < n; k++) { out[k] = in; for (int j = 0; j < L[w].nk; j++) if (k >> j & 1) out[k] ^= L[w].ker[j]; }
    return n;
}
bool ed_crc_learn(ed_crc_t *c, const uint8_t *b, int nbytes) {
    uint16_t in[4]; int n = ed_crc_inits(b, nbytes, in); bool ok = false;
    for (int k = 0; k < n; k++) {
        uint8_t h = in[k] >> 8;
        /* up to four keys fit equally well (kernel of the CRC); any of them works, but stay with one */
        if (c->known ? h == c->high : c->top >= 5 && c->votes[h] == c->top) { ok = true; c->high = h; c->nonce = in[k]; break; }
    }
    if (ok) { c->known = true; return true; }
    if (c->top < 5) for (int k = 0; k < n; k++) { int v = ++c->votes[in[k] >> 8]; if (v > c->top) c->top = v; }
    return false;
}
int ed_channels(const uint8_t *b, int nbytes, int16_t ch[16]) {
    int mask = 0, v[4]; const uint8_t *p = b + 1;
#define TEN(p) (v[0] = p[0] | (p[1] & 3) << 8, v[1] = p[1] >> 2 | (p[2] & 15) << 6, v[2] = p[2] >> 4 | (p[3] & 63) << 4, v[3] = p[3] >> 6 | p[4] << 2)
    if (nbytes == 8) {
        TEN(p); for (int k = 0; k < 4; k++) ch[k] = (v[k] * 2 - 1023) * 1000 / 1023;
        ch[4] = b[6] & 0x80 ? 1000 : -1000; int i = b[6] >> 3 & 7, s = b[6] & 7; mask = 0x1f;
        if (i >= 6) { ch[11] = (b[6] & 15) * 2000 / 15 - 1000; mask |= 1 << 11; }
        else { ch[5 + i] = s == 0 ? -1000 : s == 5 ? 1000 : s >= 6 ? 0 : (s * 240 + 391 - 992) * 1000 / 820; mask |= 1 << (5 + i); }
    } else {
        int hi = b[0] >> 6 & 1, a = hi ? 8 : 0, c = hi ? 12 : 4;
        TEN(p); for (int k = 0; k < 4; k++) ch[a + k] = (v[k] * 2 - 992) * 1000 / 820;
        p += 5; TEN(p); for (int k = 0; k < 4; k++) ch[c + k] = (v[k] * 2 - 992) * 1000 / 820;
        mask = 15 << a | 15 << c;
    }
    return mask;
}
