"""Shows channels and signal quality of the running receiver. Needs pyserial. Ctrl+C stops."""
# SPDX-License-Identifier: GPL-3.0-or-later
import os, struct, sys, time
import serial
from serial.tools import list_ports

FMT = '<2sH16hHBBbbhHHHIIBBBBbB'
SIZE = struct.calcsize(FMT)
STATE = ['SEARCHING', 'SYNCED, learning checksum', 'LOCKED']
MODE = ['500Hz', '333Hz Full']


def draw(f, first):
    ch, (seen, mode, lq, snr, level, df, rate, proc, lead, good, slots, armed, state, resync, gain, temp) = f[2:18], f[18:34]
    out = []
    for i, c in enumerate(ch):
        if seen >> i & 1:
            k = int((min(max(c / 10, -100), 100) + 100) * .15)
            out.append(f'CH{i + 1:<2} {c / 10:+6.1f}%  [{"-" * k}#{"-" * (30 - k)}]')
        else:
            out.append(f'CH{i + 1:<2} not received')
    out += ['', f'{STATE[state]:<26} {MODE[mode]}   updates {rate}/s   link quality {lq}%',
            f'SNR {snr} dB   level {level} dBFS   gain {gain}   armed {"yes" if armed else "no"}   decode {proc} us   chip {temp if temp > -128 else "?"} C']
    sys.stdout.write(('' if first else f'\x1b[{len(out)}A') + ''.join(l + '\x1b[K\n' for l in out))
    sys.stdout.flush()


def main():
    ports = [p.device for p in list_ports.comports() if (p.vid, p.pid) == (0x303A, 0x4005)]
    if not ports:
        sys.exit('Receiver not found. Is it plugged in and flashed?')
    port, buf, frame, last, first = serial.Serial(ports[0], timeout=.05), b'', None, 0, True
    os.system('')  # turns on ANSI codes in the Windows console
    while True:
        buf += port.read(max(1, port.in_waiting))
        while (i := buf.find(b'\xe1\x25')) >= 0 and len(buf) - i >= SIZE:
            raw = buf[i:i + SIZE]
            if sum(raw[:-1]) & 255 == raw[-1]:
                frame, buf = struct.unpack(FMT, raw), buf[i + SIZE:]
            else:
                buf = buf[i + 2:]
        if frame and time.time() - last > .04:
            draw(frame, first)
            last, first = time.time(), False


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
