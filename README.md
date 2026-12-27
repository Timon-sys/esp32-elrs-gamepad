# ESP32-S3 or ESP32-S2 as an ExpressLRS receiver for simulators

This firmware turns an ESP32-S3 or ESP32-S2 board into a wireless USB game controller for FPV simulators. It receives the 2.4 GHz ExpressLRS signal of your remote with the ESP32's own Wi-Fi radio. You do not need an ELRS receiver, a LoRa chip or any wiring.

The ESP32 has no LoRa support. [ESP-SDR](https://github.com/ESPARGOS/esp-sdr) from ESPARGOS makes it possible to record raw radio samples on the chip, and the firmware in this repo decodes the ELRS packets from them in software.

<img src="docs/photo.jpg" alt="ESP32-S3 Zero with a green LED held above a Jumper T-Pro S remote" width="450">

The small board on the USB cable is the whole receiver. Its green LED means it receives the remote well.

It also runs on this ESP32-S2 USB stick, which is labeled "ESP32-S2 KEY v1.0":

<img src="docs/s2-stick.jpg" alt="USB stick with an ESP32-S2 in a clear case" width="350">

## What works

| Board | Packet rate | Channels | Good packets | Stick updates per second | Added delay |
|---|---|---|---|---|---|
| ESP32-S3 | 500Hz | 12 | up to 97% | up to 485 | about 3 ms |
| ESP32-S3 | 333Hz Full (16ch) | 16 | up to 97% | about 320 | about 6 ms |
| ESP32-S2 | 500Hz | 12 | up to 97% | up to 485 | not measured |

These numbers are from one remote and one board of each type in the same room. With a weaker signal, reception dropped to about 70% on the S3 in the 333Hz mode and to about 65% on the S2.

The added delay compares the receiver with the same remote connected by USB cable at the same time, median of 42 stick movements per mode. The slowest movement was 7 ms behind the cable at 500Hz and 15 ms at 333Hz. CH13 to CH16 are decoded but have not been tested with a moving switch.

The S2 was also logged for 10 minutes with the sticks held still. 97% of the packets were good, the longest pause between two updates was 12 ms, and no wrong stick value reached the PC.

Tested with a Jumper T-Pro S (internal ELRS module, 25 mW), an ESP32-S3 Zero board, the ESP32-S2 stick, Windows 11 and Uncrashed. The S2 file for AETR remotes is built from the same code but has not been run.

## Limits

- The ESP32-S2 only works at 500Hz. Its sample buffer is too short for 333Hz Full.
- Other packet rates do not work. The slow LoRa modes do not fit in the sample buffer, and the F500/F1000 modes use FLRC instead of LoRa.
- It only receives. The remote gets no telemetry and shows no connection.
- There is no binding. The receiver follows the first ELRS remote it can decode, so another remote nearby can take over.
- The ESP32-S3 board gets hot. The chip sensor read 83 °C while receiving, and a thermal camera showed up to 73 °C on the board. Do not touch it while it runs and do not put it in a closed case. The chip sensor of the ESP32-S2 stick read about 45 °C.
- Use it for simulators only. Do not control a real aircraft or anything else that moves with it.

## Install

1. Download the file for your board and the channel order of your remote from the `release` folder. In EdgeTX the order is on the mixer page.

   | | CH3 is throttle (AETR) | CH2 is throttle (ATER) |
   |---|---|---|
   | ESP32-S3 | `elrs-gamepad-aetr.bin` | `elrs-gamepad-ater.bin` |
   | ESP32-S2 | `elrs-gamepad-s2-aetr.bin` | `elrs-gamepad-s2-ater.bin` |

   The order only decides which channel goes to minimum when the signal is lost.
2. Hold BOOT while you plug in the board. On the S2 stick it is the only button.
3. Flash the file to address 0x0:

   ```
   pip install esptool
   esptool --chip esp32s3 write-flash 0x0 elrs-gamepad-aetr.bin
   ```

   For the S2, use `--chip esp32s2` and the S2 file.

4. Unplug the board and plug it in again.
5. Set the remote to 500Hz (on the S3 also 333Hz Full) and turn it on. The board shows up as the game controller "ELRS SDR Receiver".

The ESP32-S3 needs at least 2 MB of flash, the ESP32-S2 4 MB. Plug in only one receiver at a time, because both show up under the same name.

The status LED of the S3 uses GPIO21, as on the ESP32-S3 Zero. If red and green are swapped on your board, swap `r` and `g` in `led_rgb()` in `fw/elrs_cmd.h` and build it yourself.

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

This applies to the ESP32-S3. The blue LED on the S2 stick is always on and shows nothing, so use the viewer there.

| Color | Meaning |
|---|---|
| Blinking blue | searching |
| Yellow | signal found, checking packets |
| Green to red | receiving, green is 95% good packets or more, red is 50% or less |
| Fast blinking red | signal just lost |

If the LED is not green, move the board away from the PC case and monitor, or point the remote at it.

`tools/viewer.py` shows all channels, the signal quality and the chip temperature. It needs `pip install pyserial`.

## Build

You need ESP-IDF at commit `25fe69f946311abdaf9ad56591f25fedbc20ac98`, installed for the chip you want to build for. Load its export script, then run:

```
python build.py               # ESP32-S3, throttle on CH2
python build.py --aetr        # ESP32-S3, throttle on CH3
python build.py --s2          # ESP32-S2, throttle on CH2
python build.py --s2 --aetr   # ESP32-S2, throttle on CH3
```

The script downloads ESP-SDR and esp_tinyusb at fixed versions and applies `fw/esp-sdr.patch`. It has only been run on Windows.

To flash a new version without the BOOT button, send the letter `B` to the board's serial port. It restarts in flash mode.

## How it works

```mermaid
flowchart LR
    A["Remote<br/>ELRS 2.4 GHz"] -->|radio| B
    subgraph S3 ["ESP32-S3 or ESP32-S2"]
        B["Wi-Fi radio<br/>raw samples, 16 MS/s"] --> C["Find and track<br/>packets"]
        C --> D["LoRa decoder"]
        D --> E["ELRS checksum<br/>and channels"]
        E --> F["USB game controller"]
    end
    F -->|USB| G["Simulator"]
```

The remote hops over 80 channels between 2400.4 and 2479.4 MHz. The receiver does not hop. It stays on 2440 MHz with its analog filter wide open and takes 16 million samples per second, so the whole band folds into one recording.

![The five 16 MHz parts of the band fold into one recording](docs/folding.svg)

The ESP32-S3 can record about 1 ms at a time, the ESP32-S2 about 0.77 ms. While it searches, it records at random times until it finds the start of a packet. After that it knows when the next packet is due, skips the preamble and records only the sync symbols and the data. That takes 0.7 ms at 500Hz and 1 ms at 333Hz Full. The error correction symbols at the end are not used. The ELRS checksum decides if a packet is valid. The drawing shows the timing on the ESP32-S3.

![A packet is sent, recorded and decoded before the next one has to be recorded](docs/timing.svg)

The ESP32-S3 decodes with floating point math on both cores. The ESP32-S2 has one core and no floating point unit, so it has its own decoder in `fw/elrs_int.c` that works mostly with integers and uses every second sample. This takes about 1 ms per packet. Together with the 0.7 ms recording it just fits into the 2 ms between two packets, so the USB work is done while the hardware records.

The Wi-Fi radio's automatic gain changes in the middle of LoRa packets. With it, only about 72% of the packets were good, so the firmware sets the gain itself.

## Credits and license

GPL-3.0-or-later, see [LICENSE](LICENSE).

- [ESP-SDR](https://github.com/ESPARGOS/esp-sdr) by ESPARGOS (GPL-3.0)
- The long interleaving layout comes from [gr-lora_sdr PR #166](https://github.com/tapparelj/gr-lora_sdr/pull/166) by fipsi7 (GPL-3.0)
- [ExpressLRS](https://github.com/ExpressLRS/ExpressLRS), whose source code documents the packet format (GPL-3.0)
- [esp_tinyusb](https://github.com/espressif/esp-usb) (Apache-2.0) and [TinyUSB](https://github.com/hathach/tinyusb) (MIT)

This project is not affiliated with ExpressLRS, ESPARGOS or Espressif.
