/* SPDX-License-Identifier: GPL-3.0-or-later */
/* "ELRS <ms>": on-chip ELRS receiver (500 Hz LoRa / 333 Hz Full). Included by the S3 receiver.c.
 * Streams 64-byte binary frames until <ms> elapsed (0 = forever) or the host sends any byte. */
#pragma once
#include <math.h>
#include "elrs_dec.h"
#include "driver/gpio.h"
#include "soc/gpio_reg.h"
#include "esp_random.h"
#include "hal/usb_serial_jtag_ll.h"
#define CPS 15u      /* CPU cycles per 16 MS/s sample at 240 MHz */
#define LEAD 130     /* samples captured before the predicted SFD */
#ifdef ELRS_GAMEPAD
#include "gamepad.h"
#define ELRS_STOP() false
#define CHIP_TEMP() pad_temp
#define ELRS_SEND(f) pad_frame(f, sizeof *(f))
#define ELRS_REPLY(t) ((void)0)
#else
#define pad_update(c, s, ok) ((void)0)
#define CHIP_TEMP() (-128)
#define ELRS_STOP() usb_serial_jtag_ll_rxfifo_data_available()
#define ELRS_SEND(f) burst_serial_try_send(f, sizeof *(f))
#define ELRS_REPLY(t) reply(t)
#endif
typedef struct __attribute__((packed)) {
    uint8_t magic[2]; uint16_t seq; int16_t ch[16]; uint16_t seen; /* channels received so far */
    uint8_t mode, lq; int8_t snr, level; int16_t df10; uint16_t rate, proc_us, lead_us; uint32_t good, slots; uint8_t armed, state, resync, gain; int8_t temp; uint8_t sum; /* temp: chip in C, -128 unknown */
} elrs_frame_t;
_Static_assert(sizeof(elrs_frame_t) == 64, "frame size");

/* Wait for CPU cycle `at` (0: now), capture n samples into IQ_BUFFER, return the start cycle. */
static IRAM_ATTR uint32_t elrs_capture(unsigned n, uint32_t at, bool timed) {
    uint32_t owner = REG_READ(SRAM_OWNER_REG), ctrl = 0x80000000u | (1u << 16) | n;
    REG_WRITE(0x60033d5c, 0);
    REG_WRITE(0x60033d90, (1u << 6) | (2u << 12) | (3u << 18));
    if (timed) while ((int32_t)(at - esp_cpu_get_cycle_count()) > 2400) {}
    portDISABLE_INTERRUPTS();
    REG_WRITE(SRAM_OWNER_REG, (owner & ~15u) | 4u);
    REG_WRITE(0x60033d5c, ctrl);
    if (timed) while ((int32_t)(at - esp_cpu_get_cycle_count()) > 0) {}
    uint32_t t = esp_cpu_get_cycle_count();
    REG_WRITE(0x60033d5c, ctrl | (1u << 19));
    REG_WRITE(0x60033d5c, ctrl);
    portENABLE_INTERRUPTS();
    while (!(REG_READ(0x60033d5c) & (1u << 18)) && esp_cpu_get_cycle_count() - t < 480000u) {}
    REG_WRITE(0x60033d5c, 0);
    REG_WRITE(SRAM_OWNER_REG, owner);
    return t;
}
/* On-board WS2812 of the S3 Zero, GPIO21, bytes on the wire in G,R,B order. About 30 us per update. */
#define LED_PIN 21
static IRAM_ATTR void led_rgb(uint8_t r, uint8_t g, uint8_t b) {
    static uint32_t last = 0xffffffff; uint32_t v = (uint32_t)g << 16 | r << 8 | b; if (v == last) return;
    if (last == 0xffffffff) { gpio_reset_pin(LED_PIN); gpio_set_direction(LED_PIN, GPIO_MODE_OUTPUT); gpio_set_level(LED_PIN, 0); esp_rom_delay_us(300); }
    last = v; portDISABLE_INTERRUPTS();
    for (int k = 23; k >= 0; k--) {
        uint32_t hi = v >> k & 1 ? 192 : 84, t = esp_cpu_get_cycle_count(); /* 0.8 / 0.35 us of 1.25 us */
        REG_WRITE(GPIO_OUT_W1TS_REG, 1u << LED_PIN); while (esp_cpu_get_cycle_count() - t < hi) {}
        REG_WRITE(GPIO_OUT_W1TC_REG, 1u << LED_PIN); while (esp_cpu_get_cycle_count() - t < 300) {}
    }
    portENABLE_INTERRUPTS();
}
/* searching: slow blue blink | learning checksum: yellow | locked: green..red by link quality | signal just lost: fast red blink for 2 s */
static IRAM_ATTR void led_status(int state, int mode, int lq, bool armed, int64_t lost_at) {
    uint32_t t = (uint32_t)(esp_timer_get_time() / 1000); (void)mode; (void)armed; const int B = 14;
    if (state == 2) {
        int g = lq <= 50 ? 0 : lq >= 95 ? B : (lq - 50) * B / 45; led_rgb(B - g, g, 0);
    } else if (lost_at && esp_timer_get_time() - lost_at < 2000000) led_rgb(t % 160 < 80 ? B : 0, 0, 0);
    else if (state == 1) led_rgb(B * 2 / 3, B / 2, 0);
    else led_rgb(0, 0, t % 1000 < 500 ? B : 1);
}
/* second core: runs one half of each job; spins only while a session runs */
static struct { void (*fn)(void *, int); void *arg; } job;
static volatile uint32_t job_go, job_done; static volatile bool session; static TaskHandle_t worker;
static IRAM_ATTR void elrs_worker(void *arg) {
    (void)arg; uint32_t last = 0;
    for (;;) {
        if (!session) { ulTaskNotifyTake(pdTRUE, portMAX_DELAY); last = job_done; continue; }
        if (job_go == last) continue;
        last = job_go; __sync_synchronize(); job.fn(job.arg, 1);
        __sync_synchronize(); job_done = last;
    }
}
static IRAM_ATTR void elrs_run(void (*fn)(void *, int), void *arg) {
    job.fn = fn; job.arg = arg; __sync_synchronize(); uint32_t id = job_done + 1; job_go = id;
    fn(arg, 0);
    while (job_done != id) {}
    __sync_synchronize();
}
/* The Wi-Fi AGC changes gain in the middle of LoRa packets (72 % good packets against 97 % with fixed gain), so force the
 * gain and steer it slowly by the measured level. One index is about 1 dB. A gain set with GAIN MANUAL is kept. */
static bool own_agc;
static void elrs_gain(int g) { if (g < 10) g = 10; if (g > 76) g = 76; if (g > (int)gain_max()) g = gain_max(); if (!own_agc || (gain_mode == GAIN_MANUAL && g == (int)gain_code)) return; gain_mode = GAIN_MANUAL; gain_code = g; gain_apply(); }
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
static bool elrs_command(const char *line) {
    unsigned ms; char extra;
    if (sscanf(line, "ELRS %u %c", &ms, &extra) != 1) return false;
#ifndef ELRS_GAMEPAD
    if (burst_serial_port() != BURST_SERIAL_USB) { reply("ERR transport\n"); return true; }
#endif
    ed_init(); ed_run = elrs_run;
    if (!worker) xTaskCreatePinnedToCore(elrs_worker, "elrs", 4096, NULL, 5, &worker, 1);
    own_agc = gain_mode == GAIN_HARDWARE; rx_filter = rx_bandwidth_dcap(0); prepare_rx(); ELRS_REPLY("ELRS 1\n"); rx_filter_apply(); session = true; xTaskNotifyGive(worker);
    static elrs_auth_t auth[2]; memset(auth, 0, sizeof auth);
    static elrs_frame_t fr; memset(&fr, 0, sizeof fr); static int16_t chv[16]; memset(chv, 0, sizeof chv); fr.magic[0] = 0xE1; fr.magic[1] = 0x25; fr.temp = -128;
    const uint32_t *y = IQ_BUFFER; ed_sync_t s; ed_raw_t raw; float df = 0; int mode = 0; unsigned acq_n = 0;
    int64_t t0 = esp_timer_get_time(), rate_t = t0; uint32_t rate_c = 0; float snr = 0, lvl = 0; int64_t lost_at = 0;
    while (!ELRS_STOP() && (!ms || esp_timer_get_time() - t0 < ms * 1000LL)) {
        /* ---- acquire ---- */
        if (rx_recalibration_stale()) { rx_filter_restore(); prepare_rx(); rx_filter_apply(); }
        esp_rom_delay_us(esp_random() % 3000);
        uint32_t at = elrs_capture(16380, 0, false); s = (ed_sync_t){0};
        bool got = ed_acquire(y, 16380, &s);
        { static const uint8_t sweep[4] = {40, 60, 25, 74}; elrs_gain(sweep[acq_n / 3 & 3]); } /* unknown distance: try several gains */
        pad_update(chv, fr.seen, false);
        led_status(0, 0, 0, false, lost_at);
        fr.state = 0; fr.lq = 0; fr.slots = acq_n++;
        if (!got) { if (!(acq_n & 3)) { fr.seq++; fr.temp = CHIP_TEMP(); fr.rate = 0; uint8_t x = 0; for (int k = 0; k < (int)sizeof fr - 1; k++) x += ((uint8_t *)&fr)[k]; fr.sum = x; ELRS_SEND(&fr); vTaskDelay(1); } continue; }
        df = ed_grid_err(s.f);
        /* ---- track; try the last mode first, then the other one ---- */
        uint32_t base = at + (uint32_t)(s.t0 * CPS); bool locked = false;
        for (int attempt = 0; attempt < 2 && !locked; attempt++, mode ^= 1) {
            const int nb = mode ? 13 : 8, nsym = mode ? 21 : 13;
            const unsigned n = (unsigned)((4.25f + nsym) * ED_NS) + LEAD + 90;
            float per = mode ? 3003 * 240.f : 2000 * 240.f, frac = 0; uint32_t next = base, idx = 0; elrs_auth_t *a = &auth[mode];
            uint8_t ring[100] = {0}; int rp = 0, sum = 0, seen = 0, tries = 0, dry = 0, hits = 0, bad = 0;
            #define ADV() do { float f_ = per + frac; uint32_t w_ = (uint32_t)f_; frac = f_ - w_; next += w_; idx++; } while (0)
            while (!ELRS_STOP() && (!ms || esp_timer_get_time() - t0 < ms * 1000LL)) {
                int skipped = -1;
                do { ADV(); skipped++; } while ((int32_t)(next - LEAD * CPS - esp_cpu_get_cycle_count()) < 3600);
                fr.lead_us = (next - LEAD * CPS - esp_cpu_get_cycle_count()) / 240;
                uint32_t st = elrs_capture(n, next - LEAD * CPS, true), c0 = esp_cpu_get_cycle_count();
                bool ok = false, trk = ed_track(y, n, LEAD, df, &s); tries++;
                if (trk && s.q < 0.07f) trk = false;
                if (trk) {
                    seen++; dry = 0;
                    float e = (float)(int32_t)(st + (uint32_t)(int32_t)(s.t0 * CPS) - next); /* cycles */
                    if (ed_payload(y, n, &s, nb, &raw)) ok = elrs_auth(a, raw.b, nb, idx);
                    if (fabsf(e) < 130 * CPS && (ok || (!a->known && s.q > 0.2f))) { frac += .3f * e; per += .01f * e; if (frac < 0) { int k = (int)(-frac) + 1; next -= k; frac += k; } }
                    if (ok) df += .05f * (ed_grid_err(s.f) - df);
                } else dry++;
                for (int k = 0; k <= skipped && k < 100; k++) { int v = ok && k == skipped; sum += v - ring[rp]; ring[rp] = v; rp = (rp + 1) % 100; }
                fr.slots += skipped + 1;
                if (ok) { hits++; bad = 0; } else bad++;
                if (ok) {
                    lost_at = 0; fr.good++; rate_c++; if (!fr.good || lvl == 0) { snr = raw.snr; lvl = raw.level; } snr += .1f * (raw.snr - snr); lvl += .1f * (raw.level - lvl);
                    if (!(raw.b[0] & 3)) { int16_t c[16]; int m = ed_channels(raw.b, nb, c); for (int k = 0; k < 16; k++) if (m >> k & 1) chv[k] = c[k]; memcpy(fr.ch, chv, sizeof chv); fr.seen |= m; fr.armed = mode ? raw.b[0] >> 7 : raw.b[6] >> 7; }
                }
                uint32_t pu = (esp_cpu_get_cycle_count() - c0) / 240; fr.proc_us = pu;
                int64_t now = esp_timer_get_time(); if (now - rate_t >= 1000000) { fr.rate = rate_c; rate_c = 0; rate_t = now; }
                if (!(idx & 63)) { if (lvl > -5) elrs_gain(gain_code - 4); else if (lvl < -18) elrs_gain(gain_code + 4); }
                if (dry && !(dry % 12)) elrs_gain(gain_code + 4);
                fr.gain = gain_code; fr.state = a->known && hits ? 2 : 1; fr.mode = mode; fr.lq = sum; fr.snr = lrintf(snr); fr.level = lrintf(lvl); fr.df10 = lrintf(df / 10);
                if (!a->known) { /* debug values while not locked */
                    fr.ch[0] = seen; fr.ch[1] = tries; fr.ch[2] = trk; fr.ch[3] = lrintf(s.t0 * 10); fr.ch[4] = lrintf(s.q * 1000); fr.ch[5] = lrintf(s.f / 1000);
                    fr.ch[6] = a->crc.top; fr.ch[7] = idx; memcpy(&fr.ch[8], raw.b, 13); fr.ch[15] = lrintf((per / 240.f - (mode ? 3003 : 2000)) * 1000);
                }
                if (ok || !a->known || !(idx & 31)) { fr.seq++; fr.temp = CHIP_TEMP(); uint8_t x = 0; for (int k = 0; k < (int)sizeof fr - 1; k++) x += ((uint8_t *)&fr)[k]; fr.sum = x; ELRS_SEND(&fr); }
                pad_update(chv, fr.seen, ok && !(raw.b[0] & 3));
                if (!(idx & 15)) led_status(fr.state, mode, sum, fr.armed, lost_at);
                if (tries == 24 && seen < 10) break;                    /* wrong mode or lost */
                /* the wrong rate still hits a packet now and then, so valid packets decide: 24 tries at the start, 100 later */
                if (a->known && bad >= (hits ? 100 : 24)) { if (hits) lost_at = esp_timer_get_time(); break; }
                if (dry > 60) { if (a->known && hits) lost_at = esp_timer_get_time(); break; }
                if (!a->known && tries > 150) { memset(a, 0, sizeof *a); break; } /* synced but no valid checksum: sync again */
                locked = a->known && hits;
                if (!(idx & 1023) && rx_recalibration_stale()) { rx_filter_restore(); prepare_rx(); rx_filter_apply(); }
            }
            if (locked) break;
            if (ELRS_STOP()) break;
        }
        fr.resync++;
    }
    if (own_agc) { gain_mode = GAIN_HARDWARE; gain_apply(); }
    session = false; rx_filter_restore(); led_rgb(1, 1, 1);
    burst_serial_send("\nELRSEND\n", 9);
    return true;
}
