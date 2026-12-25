#!/usr/bin/env python3
"""Bind the custom SOCD Snap Tap keycode (0x7F0B) to Fn+S (Layer 1 Win & Layer 3 Mac) over VIA HID."""
import argparse, glob, os, select, sys


def find_via_hidraw():
    for path in sorted(glob.glob('/dev/hidraw*')):
        name = os.path.basename(path)
        try:
            uevent = open(f'/sys/class/hidraw/{name}/device/uevent').read()
            if '320F' not in uevent.upper() or '5055' not in uevent.upper():
                continue
            rdesc = open(f'/sys/class/hidraw/{name}/device/report_descriptor', 'rb').read()
            # Usage Page 0xFF60 (VIA raw HID): 06 60 ff
            if b'\x06\x60\xff' in rdesc:
                return path
        except OSError:
            continue
    return None


def main():
    ap = argparse.ArgumentParser(description='Bind SOCD (0x7F0B) to Fn+S via VIA HID')
    ap.add_argument('--dev', default=None, help='Path to GMK87 VIA hidraw device (auto-detected if omitted)')
    args = ap.parse_args()

    dev = args.dev or find_via_hidraw()
    if not dev:
        sys.exit('GMK87 VIA HID device (VID=320F PID=5055 UsagePage=0xFF60) not found.')
    print(f'Using VIA HID device: {dev}')

    fd = os.open(dev, os.O_RDWR | os.O_NONBLOCK)
    try:
        def via(pkt):
            while select.select([fd], [], [], 0.02)[0]:
                os.read(fd, 64)
            buf = bytes(pkt) + bytes(32 - len(pkt))
            os.write(fd, b'\x00' + buf)
            if select.select([fd], [], [], 1.0)[0]:
                return os.read(fd, 32)
            return None

        # Row 3, Col 2 = S key on GMK87 (8x15 matrix)
        via([0x05, 1, 3, 2, 0x7f, 0x0b])  # Layer 1 (Win Fn+S)
        via([0x05, 3, 3, 2, 0x7f, 0x0b])  # Layer 3 (Mac Fn+S)

        for layer in (1, 3):
            off = layer * 240 + (3 * 15) * 2
            r = via([0x12, (off >> 8) & 0xff, off & 0xff, 16])
            data = r[4:20]
            kcs = [f'{(data[i] << 8) | data[i + 1]:04x}' for i in range(0, 16, 2)]
            print(f'Layer {layer} row 3 [Caps,A,S,D,F,G,H,J]: {" ".join(kcs)}')
        print('Done! Press Fn+S to cycle SOCD: Cyan (A+D) -> Magenta (A+D & W+S) -> White (Off).')
    finally:
        os.close(fd)


if __name__ == '__main__':
    main()
