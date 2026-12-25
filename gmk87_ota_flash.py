#!/usr/bin/env python3
"""
Exact 1-to-1 Linux /dev/hidraw Telink USB HID OTA flasher for ZUOYA GMK87 (320f:5055),
ported directly from ZUOYA GMK87-CS8175-V0112-20260123.exe (.NET IL: load_param, crc16, ota_write).
"""
import argparse, glob, os, select, struct, sys, time, zlib

REPORT_ID = 0x05
REPORT_LEN = 63  # OutputReportByteLength - 1 (excluding Report ID)

def crc16_modbus(buf: bytes) -> int:
    crc = 0xFFFF
    for b in buf:
        crc ^= b
        for _ in range(8):
            crc = ((crc >> 1) ^ 0xA001) if (crc & 1) else (crc >> 1)
    return crc & 0xFFFF

def find_ota_hidraw() -> str:
    for p in sorted(glob.glob('/sys/class/hidraw/hidraw*')):
        u = open(f'{p}/device/uevent').read()
        if '320F' in u.upper() and '5055' in u.upper():
            rd = open(f'{p}/device/report_descriptor', 'rb').read()
            # UsagePage 0xFFEF (06 ef ff) + Report ID 0x05 (85 05)
            if b'\x06\xef\xff' in rd and b'\x85\x05' in rd:
                return '/dev/' + os.path.basename(p)
    raise RuntimeError("GMK87 OTA hidraw interface (VID=320F PID=5055 UsagePage=0xFFEF ReportID=5) not found!")

def load_firmware(code_2m_path: str):
    raw = open(code_2m_path, 'rb').read()
    if len(raw) == 2097152 and raw[0x120:0x124] == b'KNLT':
        fw_size = struct.unpack_from('>I', raw, 0x30)[0]
        fw = raw[0x100 : 0x100 + fw_size]
    elif raw[0x20:0x24] == b'KNLT':
        fw = raw
        fw_size = len(fw)
    else:
        raise ValueError("Not a valid Telink KNLT firmware or code_2M.bin image")

    hdr_size = struct.unpack_from('<I', fw, 0x18)[0]
    if hdr_size != fw_size:
        raise ValueError(f"Size mismatch: wrapper={fw_size:#x}, KNLT header={hdr_size:#x}")
    tail_crc = struct.unpack_from('<I', fw, fw_size - 4)[0]
    calc_crc = (zlib.crc32(fw[:-4]) ^ 0xFFFFFFFF) & 0xFFFFFFFF
    if tail_crc != calc_crc:
        raise ValueError(f"Telink CRC-32 mismatch: tail={tail_crc:#010x}, calc={calc_crc:#010x}")
    return fw, fw_size, tail_crc

def build_packets(fw: bytes, fw_size: int):
    # Exact load_param padding: fw + 16 bytes of 0xFF
    src = fw + (b'\xFF' * 16)
    packets = []

    # 1. OTA START packet
    sen = bytearray([0xFF] * REPORT_LEN)
    sen[0] = 0x02
    sen[1] = 0x02
    sen[2] = 0x00
    sen[3] = 0x01
    sen[4] = 0xFF
    packets.append(("START", bytes([REPORT_ID]) + bytes(sen)))

    # 2. OTA DATA packets (exact ota_write loop)
    ota_index = 0
    while True:
        sen = bytearray([0xFF] * REPORT_LEN)
        sen[0] = 0x02
        sen[1] = 0x00
        sen[2] = 0x00
        tmp = bytearray(60)
        for j in range(3):
            blk_off = ota_index * 16
            hdr_data = struct.pack('<H', ota_index) + src[blk_off : blk_off + 16]
            c = crc16_modbus(hdr_data)
            tmp[j*20 : j*20 + 20] = hdr_data + struct.pack('<H', c)
            ota_index += 1
            if (ota_index * 16) >= (fw_size + 16):
                ota_index -= 1
                break
            sen[1] = (j + 1) * 20

        if sen[1] > 0:
            sen[3 : 3 + sen[1]] = tmp[:sen[1]]
            packets.append((f"DATA@{ota_index}", bytes([REPORT_ID]) + bytes(sen)))
        else:
            # 3. OTA COMMIT packet
            last_idx = (ota_index - 1) & 0xFFFF
            inv_idx = (0xFFFF - last_idx + 1) & 0xFFFF
            sen[0] = 0x02
            sen[1] = 0x06
            sen[2] = 0x00
            sen[3] = 0x02
            sen[4] = 0xFF
            sen[5] = last_idx & 0xFF
            sen[6] = (last_idx >> 8) & 0xFF
            sen[7] = inv_idx & 0xFF
            sen[8] = (inv_idx >> 8) & 0xFF
            packets.append(("COMMIT", bytes([REPORT_ID]) + bytes(sen)))
            break

    return packets

def xfer(fd: int, pkt: bytes, timeout: float = 3.0):
    os.write(fd, pkt)
    t_end = time.time() + timeout
    while time.time() < t_end:
        r, _, _ = select.select([fd], [], [], max(0.05, t_end - time.time()))
        if not r:
            continue
        resp = os.read(fd, 128)
        if resp and resp[0] == REPORT_ID:
            return resp
    raise TimeoutError("Timed out waiting for HID Report ID 0x05 ACK")

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('fw_path', help='Path to code_2M.bin or fw_clean.bin')
    ap.add_argument('--flash', action='store_true', help='Actually flash the keyboard')
    args = ap.parse_args()

    fw, fw_size, tail_crc = load_firmware(args.fw_path)
    packets = build_packets(fw, fw_size)
    print(f"Loaded firmware: size={fw_size} (0x{fw_size:x}), Telink CRC32=0x{tail_crc:08x}")
    print(f"Total OTA HID packets: {len(packets)} (1 START + {len(packets)-2} DATA + 1 COMMIT)")
    print(f"  START : {packets[0][1][:16].hex(' ')}")
    print(f"  DATA#1: {packets[1][1][:26].hex(' ')}")
    print(f"  DATA#N: {packets[-2][1][:26].hex(' ')}")
    print(f"  COMMIT: {packets[-1][1][:16].hex(' ')}")

    dev = find_ota_hidraw()
    print(f"Found GMK87 OTA device: {dev}")

    fd = os.open(dev, os.O_RDWR | os.O_NONBLOCK)
    try:
        # Drain any stale input reports
        while select.select([fd], [], [], 0.05)[0]:
            os.read(fd, 128)
        # Query live version/CRC first
        ver_pkt = bytes([REPORT_ID, 0x01, 0x00, 0x00]) + bytes(REPORT_LEN - 3)
        resp = xfer(fd, ver_pkt, timeout=2.0)
        live_ver, live_crc = struct.unpack_from('<II', resp, 4)
        print(f"Live device before flash: ver=0x{live_ver:08x}, crc=0x{live_crc:08x}")

        if not args.flash:
            print("DRY RUN OK! Re-run with --flash to perform OTA update.")
            return

        t0 = time.time()
        total = len(packets)
        for i, (tag, pkt) in enumerate(packets):
            resp = xfer(fd, pkt, timeout=5.0)
            # Check for explicit OTA result status packet: [05, 02, 03, 00, 06, ff, status]
            if len(resp) >= 7 and resp[0] == 5 and resp[1] == 2 and resp[2] == 3 and resp[3] == 0 and resp[4] == 6 and resp[5] == 0xFF:
                status = resp[6]
                print(f"[{time.time()-t0:5.2f}s] OTA RESULT after {tag} ({i+1}/{total}): status=0x{status:02x} raw={resp[:16].hex(' ')}")
                if status != 0:
                    raise RuntimeError(f"Keyboard reported OTA error status 0x{status:02x}!")
                break
            if i == 0 or i == total - 1 or (i % 500 == 0):
                print(f"[{time.time()-t0:5.2f}s] {i+1:4d}/{total} ({100*(i+1)/total:5.1f}%) {tag:12s} ack={resp[:12].hex(' ')}", flush=True)
        print(f"OTA transfer complete in {time.time()-t0:.2f}s! Waiting for keyboard reboot...")
    finally:
        os.close(fd)

if __name__ == '__main__':
    main()
