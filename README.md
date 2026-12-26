# ESP32-S3 as an ExpressLRS receiver for simulators

This firmware turns an ESP32-S3 board into a wireless USB game controller for FPV simulators. It receives the 2.4 GHz ExpressLRS signal of your remote with the ESP32's own Wi-Fi radio. You do not need an ELRS receiver, a LoRa chip or any wiring.

The ESP32 has no LoRa support. [ESP-SDR](https://github.com/ESPARGOS/esp-sdr) from ESPARGOS makes it possible to record raw radio samples on the chip, and the firmware in this repo decodes the ELRS packets from them in software.

<img src="docs/photo.jpg" alt="ESP32-S3 Zero with a green LED held above a Jumper T-Pro S remote" width="450">

The small board on the USB cable is the whole receiver. Its green LED means it receives the remote well.

## What works

| Packet rate | Channels | Good packets | Stick updates per second | Added delay |
|---|---|---|---|---|
| 500Hz | 12 | up to 97% | up to 485 | about 3 ms |
| 333Hz Full (16ch) | 16 | up to 97% | about 320 | about 6 ms |

These numbers are from one remote and one board on the same desk. With a weaker signal, reception dropped to about 70% in the 333 Hz mode.

The added delay compares the receiver with the same remote connected by USB cable at the same time, median of 42 stick movements per mode. The slowest movement was 7 ms behind the cable at 500 Hz and 15 ms at 333 Hz. CH13 to CH16 are decoded but have not been tested with a moving switch.

Tested with a Jumper T-Pro S (internal ELRS module, 25 mW), an ESP32-S3 Zero board, Windows 11 and Uncrashed.

## Limits

- Other packet rates do not work. The slow LoRa modes do not fit in the sample buffer, and the F500/F1000 modes use FLRC instead of LoRa.
- It only receives. The remote gets no telemetry and shows no connection.
- There is no binding. The receiver follows the first ELRS remote it can decode, so another remote nearby can take over.
- The board gets hot. The chip sensor read 83 °C while receiving, and a thermal camera showed up to 73 °C on the board. Do not touch it while it runs and do not put it in a closed case.
- Use it for simulators only. Do not control a real aircraft or anything else that moves with it.

## Install

1. Download the file for the channel order of your remote from the `release` folder. In EdgeTX the order is on the mixer page: `elrs-gamepad-aetr.bin` if CH3 is throttle, `elrs-gamepad-ater.bin` if CH2 is throttle. The order only decides which channel goes to minimum when the signal is lost.
2. Hold BOOT while you plug in the board.
3. Flash the file to address 0x0:

   ```
   pip install esptool
   esptool --chip esp32s3 write-flash 0x0 elrs-gamepad-aetr.bin
   ```

4. Unplug the board and plug it in again.
5. Set the remote to 500Hz or 333Hz Full and turn it on. The board shows up as the game controller "ELRS SDR Receiver".

The board needs at least 2 MB of flash. The status LED uses GPIO21, as on the ESP32-S3 Zero. If red and green are swapped on your board, swap `r` and `g` in `led_rgb()` in `fw/elrs_cmd.h` and build it yourself.

## Controls

| Controller | Channel |
|---|---|
| 8 axes | CH1 to CH8 |
| Buttons 1 to 8 | CH9 to CH16 |
| Buttons 9 to 12 | CH5 to CH8, button 9 is arm |
| Button 13 | on while the signal is good |

If no valid packet arrives for 0.3 seconds, throttle goes to minimum, the other sticks go to the center and arm turns off.

A button turns on when its channel is above +30% and off again below +20%.

## LED

| Color | Meaning |
|---|---|
| Blinking blue | searching |
| Yellow | signal found, checking packets |
| Green to red | receiving, green is 95% good packets or more, red is 50% or less |
| Fast blinking red | signal just lost |

If the LED is not green, move the board away from the PC case and monitor, or point the remote at it.

`tools/viewer.py` shows all channels, the signal quality and the chip temperature. It needs `pip install pyserial`.

## Build

You need ESP-IDF at commit `25fe69f946311abdaf9ad56591f25fedbc20ac98`, installed for the ESP32-S3. Load its export script, then run:

```
python build.py          # throttle on CH2
python build.py --aetr   # throttle on CH3
```

The script downloads ESP-SDR and esp_tinyusb at fixed versions and applies `fw/esp-sdr.patch`. It has only been run on Windows.

To flash a new version without the BOOT button, send the letter `B` to the board's serial port. It restarts in flash mode.

## How it works

```mermaid
flowchart LR
    A["Remote<br/>ELRS 2.4 GHz"] -->|radio| B
    subgraph S3 ["ESP32-S3"]
        B["Wi-Fi radio<br/>raw samples, 16 MS/s"] --> C["Find and track<br/>packets"]
        C --> D["LoRa decoder<br/>on both cores"]
        D --> E["ELRS checksum<br/>and channels"]
        E --> F["USB game controller"]
    end
    F -->|USB| G["Simulator"]
```

The remote hops over 80 channels between 2400.4 and 2479.4 MHz. The receiver does not hop. It stays on 2440 MHz with its analog filter wide open and takes 16 million samples per second, so the whole band folds into one recording.

![The five 16 MHz parts of the band fold into one recording](docs/folding.svg)

The chip can record about 1 ms at a time. While it searches, it records at random times until it finds the start of a packet. After that it knows when the next packet is due, skips the preamble and records only the sync symbols and the data. That takes 0.7 ms at 500Hz and 1 ms at 333Hz Full. The error correction symbols at the end are not used. The ELRS checksum decides if a packet is valid.

![A packet is sent, recorded and decoded before the next one has to be recorded](docs/timing.svg)

The Wi-Fi radio's automatic gain changes in the middle of LoRa packets. With it, only about 72% of the packets were good, so the firmware sets the gain itself.

## Credits and license

GPL-3.0-or-later, see [LICENSE](LICENSE).

- [ESP-SDR](https://github.com/ESPARGOS/esp-sdr) by ESPARGOS (GPL-3.0)
- The long interleaving layout comes from [gr-lora_sdr PR #166](https://github.com/tapparelj/gr-lora_sdr/pull/166) by fipsi7 (GPL-3.0)
- [ExpressLRS](https://github.com/ExpressLRS/ExpressLRS), whose source code documents the packet format (GPL-3.0)
- [esp_tinyusb](https://github.com/espressif/esp-usb) (Apache-2.0) and [TinyUSB](https://github.com/hathach/tinyusb) (MIT)

This project is not affiliated with ExpressLRS, ESPARGOS or Espressif.
