/* SPDX-License-Identifier: GPL-3.0-or-later */
/* USB game controller + CDC statistics port for the ELRS receiver (ELRS_GAMEPAD build). Layout like EdgeTX' own USB joystick:
 * 24 buttons, then 8 axes X Y Z Rx Ry Rz Slider Slider = CH1-CH8, 0..2047. Buttons 1-8: CH9-CH16 high, 9-12: CH5-CH8 high, 13: signal ok.
 * CDC: status frames while a program has the port open; the byte 'B' restarts into the USB flash loader. */
#pragma once
#include "tinyusb.h"
#include "class/hid/hid_device.h"
#include "class/cdc/cdc_device.h"
#include "esp_system.h"
#include "esp_mac.h"
#include "driver/temperature_sensor.h"
#include "esp_rom_sys.h"
#include "rom/rtc.h"
#include "soc/rtc_cntl_reg.h"
#if CONFIG_IDF_TARGET_ESP32S2
#include "soc/dport_reg.h"
#endif
#ifdef ELRS_AETR
#define THROTTLE_CH 2 /* CH3 */
#else
#define THROTTLE_CH 1 /* CH2, for remotes that send ATER */
#endif
#define FAILSAFE_US 300000
static const uint8_t pad_desc[] = {
    0x05, 0x01, 0x09, 0x04, 0xA1, 0x01, 0x05, 0x09, 0x19, 0x01, 0x29, 0x18, 0x15, 0x00, 0x25, 0x01, 0x95, 0x18, 0x75, 0x01, 0x81, 0x02,
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x32, 0x09, 0x33, 0x09, 0x34, 0x09, 0x35, 0x09, 0x36, 0x09, 0x36,
    0x16, 0x00, 0x00, 0x26, 0xFF, 0x07, 0x75, 0x10, 0x95, 0x08, 0x81, 0x02, 0xC0};
typedef struct __attribute__((packed)) { uint8_t btn[3]; uint16_t ax[8]; } pad_report_t;
static pad_report_t pad_rep; static volatile bool pad_dirty; static int64_t pad_last_ok; static portMUX_TYPE pad_mux = portMUX_INITIALIZER_UNLOCKED;
enum { EP_NOTIF = 0x81, EP_CDC_OUT = 0x02, EP_CDC_IN = 0x82, EP_HID = 0x83, CFG_LEN = TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN + TUD_HID_DESC_LEN };
static const uint8_t pad_cfg[] = {
    TUD_CONFIG_DESCRIPTOR(1, 3, 0, CFG_LEN, 0, 200),
    TUD_CDC_DESCRIPTOR(0, 4, EP_NOTIF, 8, EP_CDC_OUT, EP_CDC_IN, 64),
    TUD_HID_DESCRIPTOR(2, 5, HID_ITF_PROTOCOL_NONE, sizeof(pad_desc), EP_HID, 64, 1)};
static const tusb_desc_device_t pad_dev = {.bLength = sizeof(tusb_desc_device_t), .bDescriptorType = TUSB_DESC_DEVICE, .bcdUSB = 0x0200,
    .bDeviceClass = TUSB_CLASS_MISC, .bDeviceSubClass = MISC_SUBCLASS_COMMON, .bDeviceProtocol = MISC_PROTOCOL_IAD, .bMaxPacketSize0 = 64,
    .idVendor = 0x303A, .idProduct = 0x4005, .bcdDevice = 0x0101, .iManufacturer = 1, .iProduct = 2, .iSerialNumber = 3, .bNumConfigurations = 1};
static char pad_serial[13]; static const char *pad_str[] = {(const char[]){0x09, 0x04}, "ESP-SDR", "ELRS SDR Receiver", pad_serial, "ELRS status", "ELRS gamepad"};
const uint8_t *tud_hid_descriptor_report_cb(uint8_t i) { (void)i; return pad_desc; }
uint16_t tud_hid_get_report_cb(uint8_t i, uint8_t id, hid_report_type_t t, uint8_t *b, uint16_t n) { (void)i; (void)id; (void)t; if (n > sizeof pad_rep) n = sizeof pad_rep; memcpy(b, &pad_rep, n); return n; }
void tud_hid_set_report_cb(uint8_t i, uint8_t id, hid_report_type_t t, const uint8_t *b, uint16_t n) { (void)i; (void)id; (void)t; (void)b; (void)n; }
static void pad_kick(void) {
    if (!pad_dirty || !tud_hid_ready()) return;
    pad_report_t r; portENTER_CRITICAL(&pad_mux); r = pad_rep; pad_dirty = false; portEXIT_CRITICAL(&pad_mux);
    if (!tud_hid_report(0, &r, sizeof r)) pad_dirty = true;
}
void tud_hid_report_complete_cb(uint8_t i, const uint8_t *r, uint16_t n) { (void)i; (void)r; (void)n; pad_kick(); }
static volatile uint32_t pad_beat; static volatile bool session;
static volatile int8_t pad_temp = -128; static temperature_sensor_handle_t pad_tsens;
static void pad_watchdog(void *arg) { /* receiver loop stuck for 2 s: hard reset */
    static uint32_t last, same; (void)arg; same = pad_beat == last ? same + 1 : 0; last = pad_beat;
    if (same >= 8) esp_rom_software_reset_system();
    static uint32_t n; float c; /* chip temperature every 2 s */
    if (pad_tsens && !(n++ & 7) && temperature_sensor_get_celsius(pad_tsens, &c) == ESP_OK) pad_temp = (int8_t)(c + .5f);
}
static void pad_bootloader(void) {
    session = false; tud_disconnect(); vTaskDelay(pdMS_TO_TICKS(30)); /* let the second core go idle first */
#if CONFIG_IDF_TARGET_ESP32S3
    CLEAR_PERI_REG_MASK(RTC_CNTL_USB_CONF_REG, RTC_CNTL_SW_HW_USB_PHY_SEL | RTC_CNTL_SW_USB_PHY_SEL | RTC_CNTL_USB_PAD_ENABLE);
#else
    REG_SET_BIT(DPORT_PERIP_RST_EN0_REG, DPORT_USB_RST); REG_CLR_BIT(DPORT_PERIP_RST_EN0_REG, DPORT_USB_RST); /* S2: the ROM loader needs a clean USB block */
#endif
    REG_WRITE(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT); esp_restart();
}
static void pad_init(void) {
    uint8_t m[6]; esp_read_mac(m, ESP_MAC_WIFI_STA); snprintf(pad_serial, sizeof pad_serial, "%02X%02X%02X%02X%02X%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
    for (int k = 0; k < 4; k++) pad_rep.ax[k] = k == THROTTLE_CH ? 0 : 1024;
    pad_dirty = true;
    tinyusb_config_t c = {.port = TINYUSB_PORT_FULL_SPEED_0, .task = {.size = 4096, .priority = 6, .xCoreID = portNUM_PROCESSORS - 1},
        .descriptor = {.device = &pad_dev, .string = pad_str, .string_count = 6, .full_speed_config = pad_cfg}};
    ESP_ERROR_CHECK(tinyusb_driver_install(&c));
    temperature_sensor_config_t tc = TEMPERATURE_SENSOR_CONFIG_DEFAULT(20, 100);
    if (temperature_sensor_install(&tc, &pad_tsens) == ESP_OK && temperature_sensor_enable(pad_tsens) != ESP_OK) pad_tsens = NULL;
    esp_timer_handle_t t; const esp_timer_create_args_t a = {.callback = pad_watchdog, .name = "wd"};
    ESP_ERROR_CHECK(esp_timer_create(&a, &t)); ESP_ERROR_CHECK(esp_timer_start_periodic(t, 250000));
}
/* channels in permille; ok = a fresh good packet */
static void pad_update(const int16_t ch[16], uint16_t seen, bool ok) {
    pad_beat++; int64_t now = esp_timer_get_time(); if (ok) pad_last_ok = now;
    bool fs = !pad_last_ok || now - pad_last_ok > FAILSAFE_US; static bool was_fs;
    if (ok || (fs && !was_fs)) {
        pad_report_t r = {0}; int16_t v[16];
        for (int k = 0; k < 16; k++) v[k] = seen >> k & 1 ? ch[k] : k < 4 ? 0 : -1000;
        if (fs) { v[0] = v[1] = v[2] = v[3] = 0; v[THROTTLE_CH] = -1000; v[4] = -1000; }
        for (int k = 0; k < 8; k++) { int a = 1024 + v[k] * 1024 / 1000; r.ax[k] = a < 0 ? 0 : a > 2047 ? 2047 : a; }
        static uint16_t on; /* on above +30 %, off below +20 %: a 3-position switch in the middle is off and cannot flicker */
        for (int k = 4; k < 16; k++) if (v[k] > 300) on |= 1 << k; else if (v[k] < 200) on &= ~(1 << k);
        r.btn[0] = on >> 8; r.btn[1] = on >> 4 & 15;
        if (!fs) r.btn[1] |= 1 << 4;
        portENTER_CRITICAL(&pad_mux); pad_rep = r; pad_dirty = true; portEXIT_CRITICAL(&pad_mux);
    }
    was_fs = fs; pad_kick();
    if (tud_cdc_available() && tud_cdc_read_char() == 'B') pad_bootloader();
}
static void pad_frame(const void *f, unsigned n) { if (tud_cdc_connected() && tud_cdc_write_available() >= n) { tud_cdc_write(f, n); tud_cdc_write_flush(); } }
