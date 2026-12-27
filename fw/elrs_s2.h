/* SPDX-License-Identifier: GPL-3.0-or-later */
/* ELRS 500 Hz receiver for the ESP32-S2 (one core, no FPU). Included by the S2 receiver.c. */
#pragma once
#include <math.h>
#include "elrs_int.h"
#include "elrs_auth.h"
#include "esp_random.h"
#include "esp_private/usb_console.h"
#ifdef ELRS_GAMEPAD
#include "gamepad.h"
/* the console driver is not part of this build, TinyUSB owns the port */
esp_err_t esp_usb_console_set_cb(esp_usb_console_cb_t rx, esp_usb_console_cb_t tx, void *arg) { (void)rx; (void)tx; (void)arg; return ESP_OK; }
ssize_t esp_usb_console_read_buf(char *b, size_t n) { (void)b; (void)n; return 0; }
ssize_t esp_usb_console_write_direct(const void *b, size_t n) { (void)b; return n; }
#define S2_STOP() false
#define S2_TEMP() pad_temp
#define S2_PAD(ok) pad_update(chv, fr.seen, ok)
#else
#define S2_STOP() esp_usb_console_available_for_read()
#define S2_TEMP() (-128)
#define S2_PAD(ok) ((void)0)
#endif
/* USB work runs while the hardware records: about 0.7 ms per packet in which the CPU would only wait */
static void s2_idle(void);
static IRAM_ATTR uint32_t s2_capture(unsigned n, uint32_t at, bool timed) { /* returns the start cycle */
    uint32_t owner = REG_READ(SRAM_OWNER_REG), ctrl = 0x80000000u | (1u << 16) | n;
    REG_WRITE(0x60033d64, 0); REG_WRITE(0x60033d98, (1u << 6) | (2u << 12) | (3u << 18));
    if (timed) while ((int32_t)(at - esp_cpu_get_cycle_count()) > 7200) {} /* 30 us without interrupts: a USB interrupt must not delay the start */
    portDISABLE_INTERRUPTS();
    REG_WRITE(SRAM_OWNER_REG, (owner & ~15u) | 7u); REG_WRITE(0x60033d64, ctrl);
    if (timed) while ((int32_t)(at - esp_cpu_get_cycle_count()) > 0) {}
    uint32_t t = esp_cpu_get_cycle_count();
    REG_WRITE(0x60033d64, ctrl | (1u << 19)); REG_WRITE(0x60033d64, ctrl);
    portENABLE_INTERRUPTS();
    if (timed) s2_idle();
    while (!(REG_READ(0x60033d64) & (1u << 18)) && esp_cpu_get_cycle_count() - t < 480000u) {}
    REG_WRITE(0x60033d64, 0); REG_WRITE(SRAM_OWNER_REG, owner);
    return t;
}
/* "EIVIEW <ms>": live receiver, sends the same 64-byte frames as the S3 firmware. 0 = until the host sends a byte. */
typedef struct __attribute__((packed)) {
    uint8_t magic[2]; uint16_t seq; int16_t ch[16]; uint16_t seen; uint8_t mode, lq; int8_t snr, level; int16_t df10; uint16_t rate, proc_us, lead_us;
    uint32_t good, slots; uint8_t armed, state, resync, gain; int8_t temp; uint8_t sum;
} s2_frame_t;
_Static_assert(sizeof(s2_frame_t) == 64, "frame size");
static void s2_gain(int g) { if (g < 10) g = 10; if (g > 76) g = 76; if (g > (int)gain_max()) g = gain_max(); if (gain_mode == GAIN_MANUAL && g == (int)gain_code) return; gain_mode = GAIN_MANUAL; gain_code = g; gain_apply(); }
static void s2_send(s2_frame_t *f) { f->seq++; f->temp = S2_TEMP(); f->gain = gain_code; uint8_t x = 0; for (int k = 0; k < 63; k++) x += ((uint8_t *)f)[k]; f->sum = x;
#ifdef ELRS_GAMEPAD
    pad_frame(f, sizeof *f);
#else
    static uint8_t b[65]; memcpy(b, f, 64); burst_serial_try_send(b, 65); /* 65: a short last packet, else Windows waits for 4096 bytes */
#endif
}
static s2_frame_t fr; static int16_t chv[16]; static int8_t pend_pad = -1; static bool pend_send;
static void s2_idle(void) {
    if (pend_pad >= 0) S2_PAD(pend_pad);
    if (pend_send) s2_send(&fr);
    pend_pad = -1; pend_send = false;
}
static bool s2_view_command(const char *line) {
    unsigned ms; char extra; if (sscanf(line, "EIVIEW %u %c", &ms, &extra) != 1) return false;
    ei_init(); rx_filter = rx_bandwidth_dcap(0); s2_gain(40); prepare_rx(); rx_filter_apply(); reply("EIVIEW 1\n");
    static elrs_auth_t auth; memset(&auth, 0, sizeof auth); uint32_t part = 0; memset(&fr, 0, sizeof fr); memset(chv, 0, sizeof chv); fr.magic[0] = 0xE1; fr.magic[1] = 0x25; fr.temp = -128;
    const uint32_t *y = IQ_BUFFER; const int LEADS = 130, NS = LEADS + ED_PAD(17.25f) + 90; const uint32_t PER = 480000;
    int64_t t0 = esp_timer_get_time(), rt = t0; uint32_t rc = 0, tries = 0, rekey = 0; int bad = 0; float snr = 0, lvl = -12;
    #define RUN (!S2_STOP() && (!ms || esp_timer_get_time() - t0 < ms * 1000LL))
    while (RUN) {
        ed_sync_t s = {0}; ed_raw_t raw; static const uint8_t sweep[4] = {40, 60, 25, 74};
        if (rx_recalibration_stale()) { rx_filter_restore(); prepare_rx(); rx_filter_apply(); }
        esp_rom_delay_us(esp_random() % 4000); uint32_t c = s2_capture(12284, 0, false); bool got = ei_acquire(y, 12284, &s); S2_PAD(false);
        if (!got) { if (!(++tries % 24)) s2_gain(sweep[tries / 24 & 3]); if (!(tries & 3)) { fr.state = fr.lq = 0; fr.rate = 0; s2_send(&fr); vTaskDelay(1); } continue; }
        float df = ed_grid_err(s.f); uint32_t base = c + (uint32_t)(s.t0 * 15), idx = 0; int miss = 0, sum = 0, rp = 0; uint8_t ring[100] = {0};
        while (miss < 100 && RUN) {
            int n = 0; do { base += PER; idx++; n++; } while ((int32_t)(base - LEADS * 15 - esp_cpu_get_cycle_count()) < 3600);
            fr.lead_us = (base - LEADS * 15 - esp_cpu_get_cycle_count()) / 240; fr.df10 = part; /* bad packets that match half of the key */ fr.resync = rekey; c = s2_capture(NS, base - LEADS * 15, true); uint32_t a = esp_cpu_get_cycle_count(); bool ok = false; const float want = (int32_t)(base - c) / 15.0f;
            ei_stats = !(fr.good & 7);
            const bool rx = ei_track(y, NS, want, df, &s) && ei_payload(y, NS, &s, 8, &raw);
            const bool full = rx && elrs_auth(&auth, raw.b, 8, idx);
            if (rx && !full && auth.known) { uint16_t in[4]; int m = ed_crc_inits(raw.b, 8, in); while (m--) if (in[m] >> 8 == auth.crc.high) { part++; break; } }
            if (full) {
                ok = true; float e = s.t0 - want; base += (int32_t)(e * 15 * 0.3f); df += 0.05f * (ed_grid_err(s.f) - df); if (ei_stats) { snr += .4f * (raw.snr - snr); lvl += .4f * (raw.level - lvl); } rc++; fr.good++;
                if (!(raw.b[0] & 3)) { int16_t v[16]; int m = ed_channels(raw.b, 8, v); for (int k = 0; k < 16; k++) if (m >> k & 1) fr.ch[k] = chv[k] = v[k]; fr.seen |= m; fr.armed = raw.b[6] >> 7; }
            }
            pend_pad = ok && !(raw.b[0] & 3);
            for (int k = n; k > 0; k--) { int v = ok && k == 1; sum += v - ring[rp]; ring[rp] = v; rp = (rp + 1) % 100; }
            /* packets arrive but none fits: wrong key (a repeated reception error can look like one), so learn again */
            if (ok) bad = 0; else if (rx && ++bad >= 100) { memset(&auth, 0, sizeof auth); bad = 0; rekey++; }
            miss = ok ? 0 : miss + 1; fr.slots += n; fr.proc_us = (esp_cpu_get_cycle_count() - a) / 240;
            int64_t now = esp_timer_get_time(); if (now - rt >= 1000000) { fr.rate = rc; rc = 0; rt = now; }
            if (idx % 64 < (unsigned)n) { if (lvl > -5) s2_gain(gain_code - 4); else if (lvl < -18) s2_gain(gain_code + 4); }
            if (idx % 16 < (unsigned)n) { fr.lq = sum; fr.snr = lrintf(snr); fr.level = lrintf(lvl); fr.state = auth.known ? 2 : 1; pend_send = true; }
        }
    }
    #undef RUN
    rx_filter_restore(); reply("\nELRSEND\n"); return true;
}
