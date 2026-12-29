#!/usr/bin/env python3
import argparse, colorsys, json, os, re, struct, subprocess, tempfile, zlib

ap = argparse.ArgumentParser(description='Build ZUOYA GMK87 V0112 custom firmware (3-layer RGB + ASCII macros + Fast Safe Eager 12ms + Hardware SOCD)')
ap.add_argument('--src', required=True, help='Path to stock V0112 fw_clean.bin (0x22014 bytes, KNLT header)')
ap.add_argument('--out', default='build/gmk87_v0112_custom.bin', help='Output patched firmware path')
ap.add_argument('--via-dir', default='via', help='Directory containing GMK87_VIA_USB_V4.json')
args = ap.parse_args()

SRC_BIN = args.src
OUT_BIN = args.out
VIA_DIR = args.via_dir
os.makedirs(os.path.dirname(os.path.abspath(OUT_BIN)), exist_ok=True)
VMA_BASE = 0x20000000

S = 0x80
ASCII_TO_HID = {
    ' ':0x2c,'!':S|0x1e,'"':S|0x34,'#':S|0x20,'$':S|0x21,'%':S|0x22,'&':S|0x24,"'":0x34,
    '(':S|0x26,')':S|0x27,'*':S|0x25,'+':S|0x2e,',':0x36,'-':0x2d,'.':0x37,'/':0x38,
    '0':0x27,'1':0x1e,'2':0x1f,'3':0x20,'4':0x21,'5':0x22,'6':0x23,'7':0x24,'8':0x25,'9':0x26,
    ':':S|0x33,';':S|0x33,'<':S|0x36,'=':0x2e,'>':S|0x37,'?':S|0x38,'@':S|0x1f,
    'A':S|0x04,'B':S|0x05,'C':S|0x06,'D':S|0x07,'E':S|0x08,'F':S|0x09,'G':S|0x0a,'H':S|0x0b,
    'I':S|0x0c,'J':S|0x0d,'K':S|0x0e,'L':S|0x0f,'M':S|0x10,'N':S|0x11,'O':S|0x12,'P':S|0x13,
    'Q':S|0x14,'R':S|0x15,'S':S|0x16,'T':S|0x17,'U':S|0x18,'V':S|0x19,'W':S|0x1a,'X':S|0x1b,
    'Y':S|0x1c,'Z':S|0x1d,'[':0x2f,'\\':0x31,']':0x30,'^':S|0x23,'_':S|0x2d,'`':0x35,
    'a':0x04,'b':0x05,'c':0x06,'d':0x07,'e':0x08,'f':0x09,'g':0x0a,'h':0x0b,
    'i':0x0c,'j':0x0d,'k':0x0e,'l':0x0f,'m':0x10,'n':0x11,'o':0x12,'p':0x13,
    'q':0x14,'r':0x15,'s':0x16,'t':0x17,'u':0x18,'v':0x19,'w':0x1a,'x':0x1b,
    'y':0x1c,'z':0x1d,'{':S|0x2f,'|':S|0x31,'}':S|0x30,'~':S|0x35,
}
table = bytes(ASCII_TO_HID[chr(c)] for c in range(0x20, 0x7f))
assert len(table) == 95

def enc_j(pc, target):
    imm = target - pc
    assert (imm & 1) == 0 and -0x100000 <= imm < 0x100000, (hex(pc), hex(target))
    imm &= 0x1fffff
    b20 = (imm >> 20) & 1
    b10_1 = (imm >> 1) & 0x3ff
    b11 = (imm >> 11) & 1
    b19_12 = (imm >> 12) & 0xff
    return (b20 << 31) | (b10_1 << 21) | (b11 << 20) | (b19_12 << 12) | 0x6f

def enc_b(pc, target, rs1, rs2, f3):
    imm = target - pc
    assert (imm & 1) == 0 and -0x1000 <= imm < 0x1000, (hex(pc), hex(target))
    imm &= 0x1fff
    b12 = (imm >> 12) & 1
    b10_5 = (imm >> 5) & 0x3f
    b4_1 = (imm >> 1) & 0xf
    b11 = (imm >> 11) & 1
    return (b12 << 31) | (b10_5 << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | (b4_1 << 8) | (b11 << 7) | 0x63

def enc_i(rd, rs1, imm, f3, op=0x13):
    return ((imm & 0xfff) << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op

def enc_r(rd, rs1, rs2, f3, f7=0, op=0x33):
    return (f7 << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | op

ZERO, A1, A2, A4, A5 = 0, 11, 12, 14, 15
fw = bytearray(open(SRC_BIN, 'rb').read())
assert len(fw) == 0x22014
assert struct.unpack_from('<I', fw, 0x18)[0] == 0x22014 and fw[0x20:0x24] == b'KNLT'
assert fw[0x14360:0x14364] == bytes.fromhex('13 86 f7 fb')
assert fw[0x1b75e:0x1b762] == bytes.fromhex('5b ef 46 02')
assert fw[0x1ba2e:0x1ba32] == bytes.fromhex('5b 67 47 96')
assert fw[0x15ce8:0x15cec] == bytes.fromhex('03 48 0f 00')
assert fw[0x0b8fc:0x0b900] == bytes.fromhex('83 c5 1c 00')  # lbu a1, 0x1(s9)
assert fw[0x01da4:0x01da6] == bytes.fromhex('09 4d')  # c.li s10, 2 (Eager debounce cooldown)
assert fw[0x1d466:0x1d46a] == bytes.fromhex('8b 07 80 56')  # nds.lbgp a5, 0x568
assert fw[0x1d542:0x1d546] == bytes.fromhex('8b 97 1f d2')  # nds.addigp a5, -0x2e0 (Fn+] RGB_SAI)
assert fw[0x1d6e4:0x1d6e8] == bytes.fromhex('8b 97 1f d2')  # nds.addigp a5, -0x2e0 (Fn+[ RGB_SAD)
assert struct.unpack_from('<I', fw, 0x20e90)[0] == 0x2001e904  # customKeycode[9] (OLEDPOWER / Fn+X) slot
assert struct.unpack_from('<I', fw, 0x20e98)[0] == 0x2001e80c  # customKeycode[11] (0x7e4b) slot
assert fw[0x1b318:0x1b31c] == bytes.fromhex('37 07 14 80')  # lui a4, 0x80140 (PE1 LCD backlight ON)

# Extract exact 85-key (row, col) positions from stock 6x24 grid at 0x1f834
grid = fw[0x1f834:0x1f834 + 0x90]
led_pos = [0xff] * 85
for c in range(23):
    for r in range(6):
        idx = grid[c * 6 + r]
        if idx < 85:
            led_pos[idx] = (r << 5) | c
assert all(p != 0xff for p in led_pos), f"Missing LED pos: {[i for i,p in enumerate(led_pos) if p==0xff]}"

CAVE_OFF = 0x22010
CAVE_VMA = VMA_BASE + CAVE_OFF
RET_VMA = 0x200143a4
DONE_VMA = CAVE_VMA + 0x44
TBL_LOAD = CAVE_VMA + 0x30
TBL_VMA = CAVE_VMA + 0x50
insns = [
    enc_i(A1, ZERO, 0, 0), enc_i(A4, ZERO, 0x28, 0), enc_i(A2, ZERO, 0x0a, 0), enc_b(CAVE_VMA + 0x0c, DONE_VMA, A5, A2, 0),
    enc_i(A4, ZERO, 0x2b, 0), enc_i(A2, ZERO, 0x09, 0), enc_b(CAVE_VMA + 0x18, DONE_VMA, A5, A2, 0),
    enc_i(A2, A5, -0x20, 0), enc_i(A4, ZERO, 95, 0), enc_b(CAVE_VMA + 0x24, TBL_LOAD, A2, A4, 6),
    enc_i(A4, ZERO, 0, 0), enc_j(CAVE_VMA + 0x2c, DONE_VMA),
    (A4 << 7) | 0x17, enc_i(A4, A4, TBL_VMA - TBL_LOAD, 0), enc_r(A4, A4, A2, 0), enc_i(A4, A4, 0, 4, op=0x03),
    enc_i(A1, A4, 7, 5), enc_i(A4, A4, 0x7f, 7), 0x44b0370b, enc_j(CAVE_VMA + 0x4c, RET_VMA),
]
assert len(insns) * 4 == 0x50
cave1 = b''.join(struct.pack('<I', w) for w in insns) + table + b'\x00'
assert len(cave1) == 0xb0

# Flash-saved config struct at 0x80520..0x8055F (64 bytes, saved to flash 0x83000 when 0x80d69 |= 0x80):
#   +0x32: packed byte: low nibble (bits 0..3) = bg_speed (0..4, default 2),
#          high nibble (bits 4..7) = eager_debounce (1..15 ms, default 6 if 0 or raw==0xff)
#   +0x33: packed byte: low nibble (bits 0..3) = overlay_mode (0..3), high nibble (bits 4..6) = overlay_speed (0..4)
#          (if raw byte == 0xff -> default mode=0, speed=2)
#   +0x34: bg_brightness (0..9)
#   +0x35/+0x36: bg_hue / bg_sat
#   +0x37..+0x39: bg_r / bg_g / bg_b
#   +0x3a: bg_mode (0=Off, 1=Static, 2=Breathing, 3=Rainbow)
#   +0x3b: logo_mode (0=Stock, 1=Mirror, 2=FollowBg)
#   +0x3c: main_sat (for VIA GET id=4)
#   +0x3d/+0x3e: overlay_hue / overlay_sat
#
# Unused SRAM scratch at 0x00092800..0x00092823 (BSS ends at 0x926e8, stack at 0xa0000):
#   0x92800..0x92817: 6 wave slots x 4 bytes: [active, pos=(row<<5)|col, radius, subdiv]
#   0x92818: ring_idx (0..5)
#   0x9281a: bg_phase (u16)
#   0x9281c..0x9281e: ov_r, ov_g, ov_b (precomputed once per frame)
#   0x9281f: cur_led_idx (0..87)
#   0x92820: init_magic (u32 == 0x474d4b38)

ASM = r'''
.option norvc
.text
.global cave_set
cave_set:
    li t0, 4
    beq a3, t0, .Lset4
    li t0, 5
    beq a3, t0, .Lset5
    li t0, 6
    beq a3, t0, .Lset6
    li t0, 7
    beq a3, t0, .Lset7
    li t0, 8
    beq a3, t0, .Lset8
    li t0, 9
    beq a3, t0, .Lset9
    li t0, 10
    beq a3, t0, .Lset10
    li t0, 11
    beq a3, t0, .Lset11
    li t0, 12
    beq a3, t0, .Lset12
    li t0, 13
    beq a3, t0, .Lset13
    li t0, 14
    beq a3, t0, .Lset14
    li t0, 15
    beq a3, t0, .Lset15
    j T_TAIL
.Lset4:
    lbu t0, 3(s1)       # hue 0..255
    lbu t1, 4(s1)       # sat 0..255
    sb zero, 0x5(a5)    # single-color mode
    sb t0, 0x9(a5)
    sb t1, 0x3c(a5)     # remember sat for VIA GET id=4
    sb zero, 0x2f(a5)   # keep stock +0x2f washout OFF
    xori t2, t1, 0xff
    srli t0, t0, 2
    la t3, .Lhue_tbl
    slli t4, t0, 1
    add t4, t4, t0
    add t4, t3, t4
    lbu t3, 0(t4)
    lbu t5, 1(t4)
    lbu t4, 2(t4)
    li t0, 255
    sub t1, t0, t3
    mul t1, t1, t2
    srli t1, t1, 8
    add t3, t3, t1
    sub t1, t0, t5
    mul t1, t1, t2
    srli t1, t1, 8
    add t5, t5, t1
    sub t1, t0, t4
    mul t1, t1, t2
    srli t1, t1, 8
    add t4, t4, t1
    sb t3, 0x6(a5)
    sb t5, 0x7(a5)
    sb t4, 0x8(a5)
    j .Lset_dirty
.Lset5:
    lbu t0, 3(s1)
    li t1, 9
    bgeu t1, t0, .Lset5_st
    li t0, 9
.Lset5_st:
    sb t0, 0x34(a5)
    j .Lset_dirty
.Lset6:
    lbu t0, 3(s1)
    lbu t1, 4(s1)
    li t2, 0xff
    bne t0, t2, .Lset6_ok
    li t0, 0
    li t1, 255
.Lset6_ok:
    sb t0, 0x35(a5)
    sb t1, 0x36(a5)
    xori t2, t1, 0xff
    srli t0, t0, 2
    la t3, .Lhue_tbl
    slli t4, t0, 1
    add t4, t4, t0
    add t4, t3, t4
    lbu t3, 0(t4)
    lbu t5, 1(t4)
    lbu t4, 2(t4)
    li t0, 255
    sub t1, t0, t3
    mul t1, t1, t2
    srli t1, t1, 8
    add t3, t3, t1
    sub t1, t0, t5
    mul t1, t1, t2
    srli t1, t1, 8
    add t5, t5, t1
    sub t1, t0, t4
    mul t1, t1, t2
    srli t1, t1, 8
    add t4, t4, t1
    sb t3, 0x37(a5)
    sb t5, 0x38(a5)
    sb t4, 0x39(a5)
    j .Lset_dirty
.Lset7:
    lbu t0, 3(s1)
    li t1, 3
    bgeu t1, t0, .Lset7_st
    li t0, 0
.Lset7_st:
    sb t0, 0x3a(a5)
    j .Lset_dirty
.Lset8:
    # Logo Mode (0..2) -> low nibble of +0x3b, preserve high nibble (socd_mode)
    lbu t0, 3(s1)
    li t1, 2
    bgeu t1, t0, .Lset8_m_ok
    li t0, 0
.Lset8_m_ok:
    lbu t2, 0x3b(a5)
    li t1, 0xff
    bne t2, t1, .Lset8_keep
    li t2, 0
.Lset8_keep:
    andi t2, t2, 0x30
    or t0, t0, t2
    sb t0, 0x3b(a5)
    j .Lset_dirty
.Lset9:
    # Background Speed (0..4) -> low nibble of +0x32, preserve high nibble (eager_debounce)
    lbu t0, 3(s1)
    li t1, 4
    bgeu t1, t0, .Lset9_ok
    li t0, 4
.Lset9_ok:
    lbu t2, 0x32(a5)
    li t1, 0xff
    bne t2, t1, .Lset9_keep
    li t2, 0x60         # default eager_debounce=6ms in high nibble
.Lset9_keep:
    andi t2, t2, 0xf0
    or t0, t0, t2
    sb t0, 0x32(a5)
    j .Lset_dirty
.Lset10:
    # Reactive Overlay Mode (0..3) -> low nibble of +0x33, preserve high nibble (speed)
    lbu t0, 3(s1)
    li t1, 3
    bgeu t1, t0, .Lset10_m_ok
    li t0, 0
.Lset10_m_ok:
    lbu t2, 0x33(a5)
    li t1, 0xff
    bne t2, t1, .Lset10_keep
    li t2, 0x20         # default speed=2 in high nibble
.Lset10_keep:
    andi t2, t2, 0x70
    or t0, t0, t2
    sb t0, 0x33(a5)
    j .Lset_dirty
.Lset11:
    # Overlay Color (hue, sat) -> +0x3d, +0x3e
    lbu t0, 3(s1)
    lbu t1, 4(s1)
    li t2, 0xff
    bne t0, t2, .Lset11_ok
    li t0, 0
    li t1, 255
.Lset11_ok:
    sb t0, 0x3d(a5)
    sb t1, 0x3e(a5)
    j .Lset_dirty
.Lset12:
    # Overlay Speed (0..4) -> high nibble of +0x33, preserve low nibble (mode)
    lbu t0, 3(s1)
    li t1, 4
    bgeu t1, t0, .Lset12_s_ok
    li t0, 4
.Lset12_s_ok:
    lbu t2, 0x33(a5)
    li t1, 0xff
    bne t2, t1, .Lset12_keep
    li t2, 0            # default mode=0
.Lset12_keep:
    andi t2, t2, 0x0f
    slli t0, t0, 4
    or t0, t0, t2
    sb t0, 0x33(a5)
    j .Lset_dirty
.Lset13:
    # Key Scan Delay / Debounce Mode: 0=Safe(Defer, +0x30=0x00), 1=Fast(Eager, +0x30=0xFF)
    lbu t0, 3(s1)
    beqz t0, .Lset13_st
    li t0, 0xff
.Lset13_st:
    sb t0, 0x30(a5)
    j .Lset_dirty
.Lset14:
    # SOCD Mode (0=Off, 1=A+D, 2=A+D+W+S) -> bits 4..5 of +0x3b, preserve low nibble (logo_mode)
    lbu t0, 3(s1)
    li t1, 2
    bgeu t1, t0, .Lset14_ok
    li t0, 0
.Lset14_ok:
    lbu t2, 0x3b(a5)
    li t1, 0xff
    bne t2, t1, .Lset14_keep
    li t2, 0
.Lset14_keep:
    andi t2, t2, 0x0f
    slli t0, t0, 4
    or t0, t0, t2
    sb t0, 0x3b(a5)
    # Clear live SOCD phys/sent masks on mode change
    li t1, 0x92800
    sb zero, 0x28(t1)
    sb zero, 0x29(t1)
    j .Lset_dirty
.Lset15:
    # Eager Debounce (1..15 ms) -> high nibble of +0x32, preserve low nibble (bg_speed)
    lbu t0, 3(s1)
    bnez t0, .Lset15_nz
    li t0, 1
.Lset15_nz:
    li t1, 15
    bgeu t1, t0, .Lset15_ok
    li t0, 15
.Lset15_ok:
    lbu t2, 0x32(a5)
    li t1, 0xff
    bne t2, t1, .Lset15_keep
    li t2, 2            # default bg_speed=2 in low nibble
.Lset15_keep:
    andi t2, t2, 0x0f
    slli t0, t0, 4
    or t0, t0, t2
    sb t0, 0x32(a5)
    j .Lset_dirty
.Lset_dirty:
    li t0, 0x80d69
    lbu t1, 0(t0)
    ori t1, t1, 0x80
    sb t1, 0(t0)
    j T_TAIL

.global cave_get
cave_get:
    li t0, 4
    beq a4, t0, .Lget4
    li t0, 5
    beq a4, t0, .Lget5
    li t0, 6
    beq a4, t0, .Lget6
    li t0, 7
    beq a4, t0, .Lget7
    li t0, 8
    beq a4, t0, .Lget8
    li t0, 9
    beq a4, t0, .Lget9
    li t0, 10
    beq a4, t0, .Lget10
    li t0, 11
    beq a4, t0, .Lget11
    li t0, 12
    beq a4, t0, .Lget12
    li t0, 13
    beq a4, t0, .Lget13
    li t0, 14
    beq a4, t0, .Lget14
    li t0, 15
    beq a4, t0, .Lget15
    j T_TAIL
.Lget4:
    lbu t0, 0x9(a5)
    lbu t1, 0x3c(a5)
    sb t0, 3(s1)
    sb t1, 4(s1)
    j T_TAIL
.Lget5:
    lbu t0, 0x34(a5)
    li t1, 9
    bgeu t1, t0, .Lget5_st
    li t0, 0
.Lget5_st:
    sb t0, 3(s1)
    sb zero, 4(s1)
    j T_TAIL
.Lget6:
    lbu t0, 0x35(a5)
    lbu t1, 0x36(a5)
    li t2, 0xff
    bne t0, t2, .Lget6_st
    li t0, 0
    li t1, 255
.Lget6_st:
    sb t0, 3(s1)
    sb t1, 4(s1)
    j T_TAIL
.Lget7:
    lbu t0, 0x3a(a5)
    li t1, 3
    bgeu t1, t0, .Lget7_st
    li t0, 0
.Lget7_st:
    sb t0, 3(s1)
    sb zero, 4(s1)
    j T_TAIL
.Lget8:
    lbu t0, 0x3b(a5)
    li t1, 0xff
    beq t0, t1, .Lget8_zero
    andi t0, t0, 0x0f
    li t1, 2
    bgeu t1, t0, .Lget8_st
.Lget8_zero:
    li t0, 0
.Lget8_st:
    sb t0, 3(s1)
    sb zero, 4(s1)
    j T_TAIL
.Lget9:
    lbu t0, 0x32(a5)
    li t1, 0xff
    beq t0, t1, .Lget9_def
    andi t0, t0, 0x0f
    li t1, 4
    bgeu t1, t0, .Lget9_st
.Lget9_def:
    li t0, 2
.Lget9_st:
    sb t0, 3(s1)
    sb zero, 4(s1)
    j T_TAIL
.Lget10:
    lbu t0, 0x33(a5)
    li t1, 0xff
    beq t0, t1, .Lget10_zero
    andi t0, t0, 0x0f
    li t1, 3
    bgeu t1, t0, .Lget10_st
.Lget10_zero:
    li t0, 0
.Lget10_st:
    sb t0, 3(s1)
    sb zero, 4(s1)
    j T_TAIL
.Lget11:
    lbu t0, 0x3d(a5)
    lbu t1, 0x3e(a5)
    li t2, 0xff
    bne t0, t2, .Lget11_st
    li t0, 0
    li t1, 255
.Lget11_st:
    sb t0, 3(s1)
    sb t1, 4(s1)
    j T_TAIL
.Lget12:
    lbu t0, 0x33(a5)
    li t1, 0xff
    beq t0, t1, .Lget12_def
    srli t0, t0, 4
    andi t0, t0, 0x07
    li t1, 4
    bgeu t1, t0, .Lget12_st
.Lget12_def:
    li t0, 2
.Lget12_st:
    sb t0, 3(s1)
    sb zero, 4(s1)
    j T_TAIL
.Lget13:
    lbu t0, 0x30(a5)
    beqz t0, .Lget13_st
    li t0, 1
.Lget13_st:
    sb t0, 3(s1)
    sb zero, 4(s1)
    j T_TAIL
.Lget14:
    lbu t0, 0x3b(a5)
    li t1, 0xff
    beq t0, t1, .Lget14_zero
    srli t0, t0, 4
    andi t0, t0, 0x03
    li t1, 2
    bgeu t1, t0, .Lget14_st
.Lget14_zero:
    li t0, 0
.Lget14_st:
    sb t0, 3(s1)
    sb zero, 4(s1)
    j T_TAIL
.Lget15:
    lbu t0, 0x32(a5)
    li t1, 0xff
    beq t0, t1, .Lget15_def
    srli t0, t0, 4
    bnez t0, .Lget15_st
.Lget15_def:
    li t0, 6
.Lget15_st:
    sb t0, 3(s1)
    sb zero, 4(s1)
    j T_TAIL

# Physical Fn + ] (0x7825 RGB_SAI) / Fn + [ (0x7826 RGB_SAD):
# Replace stock +0x2f cyan/white washout with VIA Background Brightness (+0x34, 0..9)!
.global cave_bg_up
cave_bg_up:
    li a5, 0x80520
    sb zero, 0x2f(a5)
    lbu a4, 0x34(a5)
    li a3, 9
    bgeu a4, a3, .Lbgu_max
    addi a4, a4, 1
    j .Lbgu_st
.Lbgu_max:
    li a4, 9
.Lbgu_st:
    sb a4, 0x34(a5)
    j T_RGB_DIRTY

.global cave_bg_dn
cave_bg_dn:
    li a5, 0x80520
    sb zero, 0x2f(a5)
    lbu a4, 0x34(a5)
    li a3, 9
    bgeu a3, a4, .Lbgd_ok
    li a4, 9
.Lbgd_ok:
    beqz a4, .Lbgd_st
    addi a4, a4, -1
.Lbgd_st:
    sb a4, 0x34(a5)
    j T_RGB_DIRTY

# Custom keycode[11] (0x7e4b = SOCD TOGGLE) handler (replaces table entry at 0x20020e98)
# Cycles socd_mode: 0 (Off) -> 1 (A+D) -> 2 (A+D+W+S) -> 0 (Off)
.global cave_socd_btn
cave_socd_btn:
    li t0, 0x80e24      # gp+0x624 = key_down
    lbu t0, 0(t0)
    beqz t0, .Lsb_done
    li t1, 0x80520
    lbu t2, 0x3b(t1)
    li t3, 0xff
    bne t2, t3, .Lsb_valid
    li t2, 0
.Lsb_valid:
    srli t3, t2, 4
    andi t3, t3, 0x03   # current socd_mode
    addi t3, t3, 1
    li t0, 3
    bltu t3, t0, .Lsb_wrap_ok
    li t3, 0
.Lsb_wrap_ok:
    andi t2, t2, 0x0f   # preserve logo_mode
    slli t3, t3, 4
    or t2, t2, t3
    sb t2, 0x3b(t1)
    # Clear live SOCD masks
    li t0, 0x92800
    sb zero, 0x28(t0)
    sb zero, 0x29(t0)
    # Mark config dirty for flash save
    li t0, 0x80d69
    lbu t1, 0(t0)
    ori t1, t1, 0x80
    sb t1, 0(t0)
.Lsb_done:
    j T_CUSTOM_RET

# True hardware LCD power-off on Fn+X (customKeycode[9] OLEDPOWER, slot 0x20020e90):
# Stock 0x2001e904 only toggled bit 12 (0x1000) of 0x80e10 (drawing a black fill while PE1 backlight stayed ON).
# Here: OFF -> sets bits 12|13 (0x3000), clears dirty bit 4, calls lcd_sleep (0x2001d0fc: ST7789 SLPIN 0x10 + PE1=LOW).
#       ON  -> clears bits 12|13 (0x3000), calls lcd_wake (0x2001d0d0: ST7789 SLPOUT 0x11 + arm PE1), jumps to redraw 0x2001e9f8.
.global cave_oled_pwr
cave_oled_pwr:
    li t0, 0x80e24          # gp+0x624 = key_down
    lbu t0, 0(t0)
    beqz t0, .Loled_ret
    li a5, 0x80e10          # gp+0x610 = LCD state word
    lw a4, 0(a5)
    li a3, 0x1000           # bit 12 = OLEDPOWER OFF flag
    and t0, a4, a3
    bnez t0, .Loled_on
    # Currently ON -> turn completely OFF (SLPIN + PE1=LOW)
    li a3, 0x3000           # bit 12 (OFF) | bit 13 (black-fill done -> skip SPI LCD loop)
    or a4, a4, a3
    andi a4, a4, -0x11      # clear pending blit bit 4
    sw a4, 0(a5)
    call T_LCD_SLEEP        # 0x2001d0fc: wait DMA, ST7789 SLPIN (0x10), PE1=LOW
.Loled_ret:
    j T_CUSTOM_RET          # 0x2001eaa4
.Loled_on:
    # Currently OFF -> wake ST7789 (SLPOUT) + redraw + arm PE1=HIGH
    li a3, ~0x3000
    and a4, a4, a3
    sw a4, 0(a5)
    call T_LCD_WAKE         # 0x2001d0d0: wait DMA, ST7789 SLPOUT (0x11), arm PE1 timer
    j T_OLED_REDRAW         # 0x2001e9f8: redraw UI + return via 0x2001eaa4

# Guard at 0x2001b318 (the ONLY PE1=HIGH backlight-on site in V0112):
# Prevents idle sleep/wake from turning PE1 backlight back ON while user has screen OFF (0x80e11 & 0x10).
.global cave_bl_guard
cave_bl_guard:
    sb zero, 0(s0)          # clear pending-backlight-on flag (displaced from 0x2001b31c)
    li a4, 0x80e10
    lbu a5, 1(a4)           # byte 0x80e11, bit 4 (0x10) = OLEDPOWER OFF
    andi a5, a5, 0x10
    bnez a5, .Lbl_skip
    lui a4, 0x80140
    lbu a5, 0x323(a4)       # PE_OUT
    ori a5, a5, 0x2         # PE1 = HIGH (backlight ON)
    sb a5, 0x323(a4)
.Lbl_skip:
    j T_BL_RET              # 0x2001b1b8

# Hardware SOCD (Snap Tap / Last Input Priority) hook at 0x2001d466
# Replaces: nds.lbgp a5, 0x568; continues at T_HID_BODY = 0x2001d46a
# Input: a1 = USB HID keycode, *(u8*)0x80e24 = key_down (0=up, !=0=down)
.global cave_socd
cave_socd:
    li t0, 0x80520
    lbu t1, 0x3b(t0)
    li t2, 0xff
    beq t1, t2, .Lsocd_pass
    srli t1, t1, 4
    andi t1, t1, 0x03   # socd_mode: 0=Off, 1=A+D, 2=A+D+W+S
    beqz t1, .Lsocd_pass
    # Check if a1 is A(0x04), D(0x07), or (if mode>=2) W(0x1a), S(0x16)
    li t2, 0x04
    beq a1, t2, .Lsocd_is_a
    li t2, 0x07
    beq a1, t2, .Lsocd_is_d
    li t2, 2
    bltu t1, t2, .Lsocd_pass
    li t2, 0x1a
    beq a1, t2, .Lsocd_is_w
    li t2, 0x16
    beq a1, t2, .Lsocd_is_s
.Lsocd_pass:
    li t0, 0x80d68
    lb a5, 0(t0)        # displaced nds.lbgp a5, 0x568
    j T_HID_BODY
.Lsocd_is_a:
    li t2, 1            # my_bit
    li t3, 2            # opp_bit
    li t4, 0x07         # opp_key = D
    j .Lsocd_handle
.Lsocd_is_d:
    li t2, 2
    li t3, 1
    li t4, 0x04         # opp_key = A
    j .Lsocd_handle
.Lsocd_is_w:
    li t2, 4
    li t3, 8
    li t4, 0x16         # opp_key = S
    j .Lsocd_handle
.Lsocd_is_s:
    li t2, 8
    li t3, 4
    li t4, 0x1a         # opp_key = W
.Lsocd_handle:
    addi sp, sp, -28
    sw ra, 0(sp)
    sw s0, 4(sp)
    sw s1, 8(sp)
    sw s2, 12(sp)
    sw s3, 16(sp)
    sw s4, 20(sp)
    sw s5, 24(sp)
    mv s0, a1           # my_key
    mv s1, t2           # my_bit
    mv s2, t3           # opp_bit
    mv s3, t4           # opp_key
    li s4, 0x92800
    li t0, 0x80e24
    lbu s5, 0(t0)       # orig_kd
    beqz s5, .Lsocd_up
    # --- KEY DOWN ---
    lbu t0, 0x28(s4)    # phys_mask
    or t0, t0, s1
    sb t0, 0x28(s4)
    # If opp is currently sent -> release opp first!
    lbu t0, 0x29(s4)    # sent_mask
    and t1, t0, s2
    beqz t1, .Lsocd_dn_add
    not t1, s2
    and t0, t0, t1
    sb t0, 0x29(s4)
    mv a1, s3           # opp_key
    li a2, 0            # key_down = 0
    jal ra, .Lsocd_apply
.Lsocd_dn_add:
    # If my_key is not yet sent -> press my_key!
    lbu t0, 0x29(s4)
    and t1, t0, s1
    bnez t1, .Lsocd_ret
    or t0, t0, s1
    sb t0, 0x29(s4)
    mv a1, s0           # my_key
    li a2, 1            # key_down = 1
    jal ra, .Lsocd_apply
    j .Lsocd_ret
.Lsocd_up:
    # --- KEY UP ---
    lbu t0, 0x28(s4)    # phys_mask
    not t1, s1
    and t0, t0, t1
    sb t0, 0x28(s4)
    # If my_key is currently sent -> release my_key!
    lbu t0, 0x29(s4)    # sent_mask
    and t1, t0, s1
    beqz t1, .Lsocd_up_rest
    not t1, s1
    and t0, t0, t1
    sb t0, 0x29(s4)
    mv a1, s0           # my_key
    li a2, 0            # key_down = 0
    jal ra, .Lsocd_apply
.Lsocd_up_rest:
    # If opp is still physically held AND not currently sent -> re-press opp!
    lbu t0, 0x28(s4)    # phys_mask
    and t1, t0, s2
    beqz t1, .Lsocd_ret
    lbu t0, 0x29(s4)    # sent_mask
    and t1, t0, s2
    bnez t1, .Lsocd_ret
    or t0, t0, s2
    sb t0, 0x29(s4)
    mv a1, s3           # opp_key
    li a2, 1            # key_down = 1
    jal ra, .Lsocd_apply
.Lsocd_ret:
    li t0, 0x80e24
    sb s5, 0(t0)        # restore orig_kd
    lw s5, 24(sp)
    lw s4, 20(sp)
    lw s3, 16(sp)
    lw s2, 12(sp)
    lw s1, 8(sp)
    lw s0, 4(sp)
    lw ra, 0(sp)
    addi sp, sp, 28
    ret
.Lsocd_apply:
    # Calls displaced 0x2001d46a body with a1=keycode, a2=key_down
    li t0, 0x80e24
    sb a2, 0(t0)
    li t0, 0x80d68
    lb a5, 0(t0)
    j T_HID_BODY

# Hook at 0x2000b8fc (replaces: lbu a1, 0x1(s9); returns to 0x2000b900)
# a0 = led_idx (0..84), s9 = 0x80520
.global cave_key
cave_key:
    addi sp, sp, -24
    sw t0, 0(sp)
    sw t1, 4(sp)
    sw t2, 8(sp)
    sw t3, 12(sp)
    sw t4, 16(sp)
    li t0, 85
    bgeu a0, t0, .Lkey_out
    lbu t0, 0x33(s9)    # packed [speed<<4 | mode]
    li t1, 0xff
    beq t0, t1, .Lkey_out
    andi t0, t0, 0x0f   # overlay_mode
    beqz t0, .Lkey_out
    li t1, 3
    bltu t1, t0, .Lkey_out
    li t0, 0x80e24      # gp + 0x624 = key_down flag (1=press, 0=release)
    lbu t0, 0(t0)
    beqz t0, .Lkey_out
    li t2, 0x92800
    lw t0, 0x20(t2)     # check init_magic
    li t1, 0x474d4b38
    bne t0, t1, .Lkey_out
    la t3, .Lled_pos
    add t3, t3, a0
    lbu t3, 0(t3)       # pos = (row<<5)|col
    lbu t0, 0x18(t2)    # ring_idx
    li t1, 6
    bltu t0, t1, .Lkey_idx_ok
    li t0, 0
.Lkey_idx_ok:
    slli t4, t0, 2
    add t4, t2, t4
    li t1, 1
    sb t1, 0(t4)        # active = 1
    sb t3, 1(t4)        # pos
    sb zero, 2(t4)      # radius = 0
    sb zero, 3(t4)      # subdiv = 0
    addi t0, t0, 1
    li t1, 6
    bltu t0, t1, .Lkey_wrap_ok
    li t0, 0
.Lkey_wrap_ok:
    sb t0, 0x18(t2)
.Lkey_out:
    lw t4, 16(sp)
    lw t3, 12(sp)
    lw t2, 8(sp)
    lw t1, 4(sp)
    lw t0, 0(sp)
    addi sp, sp, 24
    lbu a1, 0x1(s9)     # displaced original instruction
    j T_KEY_RET

# Hook at 0x20015ce8 (replaces 3 lbu into a6/a1/a3; returns to 0x20015cf4)
# Must preserve t0..t6, s0..s2, a0, sp, gp!
.global cave_led
cave_led:
    addi sp, sp, -36
    sw s3, 0(sp)
    sw s4, 4(sp)
    sw s5, 8(sp)
    sw s6, 12(sp)
    sw s7, 16(sp)
    sw s8, 20(sp)
    sw s9, 24(sp)
    sw ra, 28(sp)
    lbu a6, 0(t5)
    lbu a1, 1(t5)
    lbu a3, 2(t5)
    li a4, 0x80520
    li s9, 0x92800
    # Once-per-frame update when t5 == s1 - 0x108 (LED 0)
    addi a5, s1, -0x108
    bne t5, a5, .Lnot_frame0
    # Check & lazy-init RAM state
    lw a5, 0x20(s9)
    li a2, 0x474d4b38
    beq a5, a2, .Lram_ok
    sw zero, 0x00(s9)
    sw zero, 0x04(s9)
    sw zero, 0x08(s9)
    sw zero, 0x0c(s9)
    sw zero, 0x10(s9)
    sw zero, 0x14(s9)
    sw zero, 0x18(s9)
    sw zero, 0x1c(s9)
    lbu a5, 0x30(a4)
    sb a5, 0x24(s9)     # prev_ks_del = current +0x30
    lbu a5, 0x3b(a4)
    li a2, 0xff
    bne a5, a2, .Linit_socd_ok
    li a5, 0
.Linit_socd_ok:
    srli a5, a5, 4
    andi a5, a5, 0x03
    sb a5, 0x25(s9)     # prev_socd_mode
    sh zero, 0x26(s9)   # flash_cnt = 0
    sw zero, 0x28(s9)   # clear phys_mask, sent_mask, flash_type
    li a2, 0x474d4b38
    sw a2, 0x20(s9)
.Lram_ok:
    sb zero, 0x1f(s9)   # cur_led_idx = 0
    # Detect KS DELAY (+0x30) toggle -> 300-frame (~1.5s) Green/Red logo indicator
    lbu a5, 0x30(a4)
    lbu a2, 0x24(s9)
    beq a5, a2, .Lchk_socd_chg
    sb a5, 0x24(s9)
    li a2, 0
    beqz a5, .Lks_set_ft
    li a2, 1
.Lks_set_ft:
    sb a2, 0x2a(s9)     # flash_type: 0=KS_RED, 1=KS_GREEN
    li a5, 300
    sh a5, 0x26(s9)
    j .Lks_done
.Lchk_socd_chg:
    # Detect SOCD (+0x3b >> 4) toggle -> 300-frame White/Cyan/Magenta logo indicator
    lbu a5, 0x3b(a4)
    li a2, 0xff
    bne a5, a2, .Lsocd_chg_ok
    li a5, 0
.Lsocd_chg_ok:
    srli a5, a5, 4
    andi a5, a5, 0x03
    lbu a2, 0x25(s9)
    beq a5, a2, .Lks_dec
    sb a5, 0x25(s9)
    addi a5, a5, 2      # flash_type: 2=SOCD_OFF(White), 3=A+D(Cyan), 4=A+D+W+S(Magenta)
    sb a5, 0x2a(s9)
    li a5, 300
    sh a5, 0x26(s9)
    j .Lks_done
.Lks_dec:
    lhu a5, 0x26(s9)
    beqz a5, .Lks_done
    addi a5, a5, -1
    sh a5, 0x26(s9)
.Lks_done:
    # Advance bg_phase (u16 at 0x9281a) by smooth speed_step[bg_speed] (low nibble of +0x32)
    lbu a5, 0x32(a4)
    li a2, 0xff
    beq a5, a2, .Lspd_def
    andi a5, a5, 0x0f
    li a2, 4
    bgeu a2, a5, .Lspd_ok
.Lspd_def:
    li a5, 2
.Lspd_ok:
    la a2, .Lbg_step_tbl
    add a2, a2, a5
    lbu a2, 0(a2)
    lhu a5, 0x1a(s9)
    add a5, a5, a2
    sh a5, 0x1a(s9)
    # Unpack overlay_mode (s7) & overlay_speed (s8) from +0x33
    lbu a5, 0x33(a4)
    li a2, 0xff
    beq a5, a2, .Lnot_frame0
    andi s7, a5, 0x0f
    beqz s7, .Lnot_frame0
    li a2, 3
    bltu a2, s7, .Lnot_frame0
    srli s8, a5, 4
    andi s8, s8, 0x07
    li a2, 4
    bgeu a2, s8, .Lov_spd_ok
    li s8, 2
.Lov_spd_ok:
    # Compute ov_r, ov_g, ov_b from +0x3d (hue), +0x3e (sat)
    lbu a5, 0x3d(a4)
    lbu a2, 0x3e(a4)
    li s6, 0xff
    bne a5, s6, .Lov_col_ok
    li a5, 0
    li a2, 255
.Lov_col_ok:
    xori s6, a2, 0xff   # inv_sat
    srli a5, a5, 2
    la s3, .Lhue_tbl
    slli s4, a5, 1
    add s4, s4, a5
    add s4, s3, s4
    lbu s3, 0(s4)       # R
    lbu s5, 1(s4)       # G
    lbu s4, 2(s4)       # B
    li a7, 255
    sub a2, a7, s3
    mul a2, a2, s6
    srli a2, a2, 8
    add s3, s3, a2
    sub a2, a7, s5
    mul a2, a2, s6
    srli a2, a2, 8
    add s5, s5, a2
    sub a2, a7, s4
    mul a2, a2, s6
    srli a2, a2, 8
    add s4, s4, a2
    sb s3, 0x1c(s9)
    sb s5, 0x1d(s9)
    sb s4, 0x1e(s9)
    # Lookup frame divider in s6 based on mode & overlay_speed (s8)
    li a7, 3
    beq s7, a7, .Ldiv_hit
    la s6, .Lov_wave_div
    j .Ldiv_load
.Ldiv_hit:
    la s6, .Lov_hit_div
.Ldiv_load:
    add s6, s6, s8
    lbu s6, 0(s6)       # s6 = frames per step
    # Advance all 6 wave slots
    mv s3, s9           # ptr = 0x92800
    addi s4, s9, 24     # end = 0x92818
.Ladv_loop:
    lbu a5, 0(s3)
    beqz a5, .Ladv_next
    lbu s5, 3(s3)       # subdiv
    addi s5, s5, 1
    bltu s5, s6, .Ladv_sub_st
    li s5, 0
    lbu a2, 2(s3)       # radius/age
    addi a2, a2, 1
    li a7, 3
    beq s7, a7, .Ladv_hit_chk
    li a7, 22           # Laser/Stone max radius (with 3-cell trail)
    bltu a2, a7, .Ladv_rad_st
    sb zero, 0(s3)      # expire
    j .Ladv_next
.Ladv_hit_chk:
    li a7, 32           # Key Hit Glow max age
    bltu a2, a7, .Ladv_rad_st
    sb zero, 0(s3)
    j .Ladv_next
.Ladv_rad_st:
    sb a2, 2(s3)
.Ladv_sub_st:
    sb s5, 3(s3)
.Ladv_next:
    addi s3, s3, 4
    bltu s3, s4, .Ladv_loop

.Lnot_frame0:
    # Check if this is one of the 3 logo LEDs (t5 >= s1 - 9)
    addi a5, s1, -9
    bgeu t5, a5, .Llogo

    # Main key (0..84): Layer 1 (effect) over Layer 2 (background)
    jal ra, .Lblend_over_bg_fn

    # Layer 3: Reactive Overlay (Laser / Stone / Key Hit Glow)
    lbu s7, 0x33(a4)
    li a5, 0xff
    beq s7, a5, .Linc_led_idx
    andi s7, s7, 0x0f
    beqz s7, .Linc_led_idx
    li a5, 3
    bltu a5, s7, .Linc_led_idx
    lbu a5, 0x1f(s9)    # cur_led_idx (0..84)
    li a2, 85
    bgeu a5, a2, .Linc_led_idx
    la a2, .Lled_pos
    add a2, a2, a5
    lbu a2, 0(a2)       # pos = (row<<5)|col
    srli s8, a2, 5      # cur_r
    andi s6, a2, 0x1f   # cur_c
    li a7, 0            # max ov_alpha = 0
    mv s3, s9           # slot ptr
    addi s4, s9, 24     # end
.Lov_slot_loop:
    lbu a5, 0(s3)
    beqz a5, .Lov_slot_next
    lbu a5, 1(s3)       # slot pos
    srli s5, a5, 5      # r0
    andi a2, a5, 0x1f   # c0
    lbu a5, 2(s3)       # radius/age
    # dr = abs(cur_r - r0) in s5
    sub s5, s8, s5
    bge s5, zero, .Ldr_pos
    sub s5, zero, s5
.Ldr_pos:
    # dc = abs(cur_c - c0) in a2
    sub a2, s6, a2
    bge a2, zero, .Ldc_pos
    sub a2, zero, a2
.Ldc_pos:
    li a4, 1
    beq s7, a4, .Lov_laser
    li a4, 2
    beq s7, a4, .Lov_stone
    # mode 3: Key Hit Glow (dr == 0 && dc == 0)
    or s5, s5, a2
    bnez s5, .Lov_slot_next
    li a2, 31
    sub a2, a2, a5
    slli a2, a2, 3      # alpha = (31 - age) * 8
    j .Lov_take_max
.Lov_laser:
    bnez s5, .Lov_slot_next
    j .Lov_ring_alpha
.Lov_stone:
    slli s5, s5, 1
    bgeu a2, s5, .Lov_ring_alpha
    mv a2, s5
.Lov_ring_alpha:
    # Soft 3-cell trailing fade: head=255, -1=165, -2=85, -3=32
    beq a2, a5, .Lov_a255
    addi a2, a2, 1
    beq a2, a5, .Lov_a165
    addi a2, a2, 1
    beq a2, a5, .Lov_a85
    addi a2, a2, 1
    beq a2, a5, .Lov_a32
    j .Lov_slot_next
.Lov_a255:
    li a2, 255
    j .Lov_take_max
.Lov_a165:
    li a2, 165
    j .Lov_take_max
.Lov_a85:
    li a2, 85
    j .Lov_take_max
.Lov_a32:
    li a2, 32
.Lov_take_max:
    bgeu a7, a2, .Lov_slot_next
    mv a7, a2
.Lov_slot_next:
    addi s3, s3, 4
    bltu s3, s4, .Lov_slot_loop

    # Restore a4 = 0x80520 and blend overlay pixel if a7 (ov_alpha) > 0
    li a4, 0x80520
    beqz a7, .Linc_led_idx
    li a5, 255
    sub a2, a5, a7      # inv_a = 255 - ov_alpha
    lbu s3, 0x1c(s9)
    mul s3, s3, a7
    srli s3, s3, 8
    mul a6, a6, a2
    srli a6, a6, 8
    add a6, a6, s3
    bgeu a5, a6, .Lov_rc
    mv a6, a5
.Lov_rc:
    lbu s4, 0x1d(s9)
    mul s4, s4, a7
    srli s4, s4, 8
    mul a1, a1, a2
    srli a1, a1, 8
    add a1, a1, s4
    bgeu a5, a1, .Lov_gc
    mv a1, a5
.Lov_gc:
    lbu s5, 0x1e(s9)
    mul s5, s5, a7
    srli s5, s5, 8
    mul a3, a3, a2
    srli a3, a3, 8
    add a3, a3, s5
    bgeu a5, a3, .Lov_bc
    mv a3, a5
.Lov_bc:

.Linc_led_idx:
    lbu a5, 0x1f(s9)
    addi a5, a5, 1
    sb a5, 0x1f(s9)
    j .Lled_done

.Llogo:
    # Override logo for ~1.5s after KS DELAY or SOCD toggle:
    #   flash_type 0 = Safe Defer (RED)
    #   flash_type 1 = Fast Eager 12ms (GREEN)
    #   flash_type 2 = SOCD Off (WHITE)
    #   flash_type 3 = SOCD A+D (CYAN)
    #   flash_type 4 = SOCD A+D+W+S (MAGENTA)
    lhu a2, 0x26(s9)
    beqz a2, .Llogo_normal
    andi a5, a2, 0x3f
    li a2, 24
    bltu a5, a2, .Llogo_ks_off
    lbu a5, 0x2a(s9)
    beqz a5, .Llogo_ft_red
    li a2, 1
    beq a5, a2, .Llogo_ft_green
    li a2, 2
    beq a5, a2, .Llogo_ft_white
    li a2, 3
    beq a5, a2, .Llogo_ft_cyan
    # 4 = Magenta (SOCD A+D+W+S)
    li a6, 255
    li a1, 0
    li a3, 255
    j .Lled_done
.Llogo_ft_red:
    li a6, 255
    li a1, 0
    li a3, 0
    j .Lled_done
.Llogo_ft_green:
    li a6, 0
    li a1, 255
    li a3, 0
    j .Lled_done
.Llogo_ft_white:
    li a6, 255
    li a1, 255
    li a3, 255
    j .Lled_done
.Llogo_ft_cyan:
    li a6, 0
    li a1, 255
    li a3, 255
    j .Lled_done
.Llogo_ks_off:
    li a6, 0
    li a1, 0
    li a3, 0
    j .Lled_done
.Llogo_normal:
    lbu a2, 0x3b(a4)
    li a5, 0xff
    beq a2, a5, .Llm_zero
    andi a2, a2, 0x0f
    li a5, 2
    bgeu a5, a2, .Llm_ok
.Llm_zero:
    li a2, 0
.Llm_ok:
    beqz a2, .Lled_done
    li a5, 1
    beq a2, a5, .Lmirror
    jal ra, .Lcompute_bg
    mv a6, s3
    mv a1, s4
    mv a3, s5
    j .Lled_done
.Lmirror:
    addi a2, s1, -0x108
    addi a5, s1, -9
    li s3, 0
    li s4, 0
    li s5, 0
.Lmirror_loop:
    lbu s6, 0(a2)
    add s3, s3, s6
    lbu s6, 1(a2)
    add s4, s4, s6
    lbu s6, 2(a2)
    add s5, s5, s6
    addi a2, a2, 3
    bltu a2, a5, .Lmirror_loop
    srli a6, s3, 4
    srli a1, s4, 4
    srli a3, s5, 4
    li a5, 255
    bgeu a5, a6, .LmcR
    mv a6, a5
.LmcR:
    bgeu a5, a1, .LmcG
    mv a1, a5
.LmcG:
    bgeu a5, a3, .LmcB
    mv a3, a5
.LmcB:
    jal ra, .Lblend_over_bg_fn
    j .Lled_done

.Lled_done:
    lw ra, 28(sp)
    lw s9, 24(sp)
    lw s8, 20(sp)
    lw s7, 16(sp)
    lw s6, 12(sp)
    lw s5, 8(sp)
    lw s4, 4(sp)
    lw s3, 0(sp)
    addi sp, sp, 36
    j T_LED_RET

# Alpha-over blend helper: blends (a6, a1, a3) over background
.Lblend_over_bg_fn:
    mv s8, ra
    jal ra, .Lcompute_bg
    mv a2, a6
    bgeu a2, a1, .Le1
    mv a2, a1
.Le1:
    bgeu a2, a3, .Le2
    mv a2, a3
.Le2:
    li a5, 255
    sub a2, a5, a2
    mul s3, s3, a2
    srli s3, s3, 8
    add a6, a6, s3
    bgeu a5, a6, .Lrc
    mv a6, a5
.Lrc:
    mul s4, s4, a2
    srli s4, s4, 8
    add a1, a1, s4
    bgeu a5, a1, .Lgc
    mv a1, a5
.Lgc:
    mul s5, s5, a2
    srli s5, s5, 8
    add a3, a3, s5
    bgeu a5, a3, .Lbc
    mv a3, a5
.Lbc:
    jr s8

.Lcompute_bg:
    li s3, 0
    li s4, 0
    li s5, 0
    lbu a2, 0x3a(a4)
    li a5, 3
    bgeu a5, a2, .Lcb_mok
    li a2, 0
.Lcb_mok:
    beqz a2, .Lcb_ret
    lbu a5, 0x34(a4)
    li s6, 9
    bgeu s6, a5, .Lcb_bok
    li a5, 0
.Lcb_bok:
    beqz a5, .Lcb_ret
    li s6, 3
    beq a2, s6, .Lcb_rainbow
    lbu s6, 0x35(a4)
    li a7, 0xff
    bne s6, a7, .Lcb_stored
    li s3, 0xff
    li s4, 0
    li s5, 0
    j .Lcb_bright
.Lcb_stored:
    lbu s3, 0x37(a4)
    lbu s4, 0x38(a4)
    lbu s5, 0x39(a4)
    j .Lcb_bright
.Lcb_rainbow:
    # Silky 1024-step interpolated rainbow from bg_phase (u16 at 0x9281a):
    # idx0 = (phase >> 10) & 63, idx1 = (idx0 + 1) & 63, frac = (phase >> 2) & 0xff
    lhu s6, 0x1a(s9)
    srli a7, s6, 2
    andi a7, a7, 0xff   # frac 0..255
    srli s6, s6, 10
    andi s6, s6, 63     # idx0 0..63
    addi s7, s6, 1
    andi s7, s7, 63     # idx1 0..63
    la s3, .Lhue_tbl
    slli s4, s6, 1
    add s6, s6, s4
    add s6, s3, s6      # ptr0
    slli s4, s7, 1
    add s7, s7, s4
    add s7, s3, s7      # ptr1
    # R = r0 + (((r1 - r0) * frac) >> 8)
    lbu s3, 0(s6)
    lbu s4, 0(s7)
    sub s4, s4, s3
    mul s4, s4, a7
    srai s4, s4, 8
    add s3, s3, s4
    # G
    lbu s4, 1(s6)
    lbu s5, 1(s7)
    sub s5, s5, s4
    mul s5, s5, a7
    srai s5, s5, 8
    add s4, s4, s5
    # B
    lbu s5, 2(s6)
    lbu s7, 2(s7)
    sub s7, s7, s5
    mul s7, s7, a7
    srai s7, s7, 8
    add s5, s5, s7
    j .Lcb_bright
.Lcb_bright:
    # First get 8-bit gamma-2.2 base brightness (0..255)
    la a7, .Lgamma_tbl
    add a7, a7, a5
    lbu a7, 0(a7)
    li s6, 2
    bne a2, s6, .Lcb_scale
    # Silky 8-bit quadratic breathing curve (zero stair-stepping!):
    # p = (bg_phase >> 7) & 0xff -> tri = 0..254 -> smooth = (tri*tri)>>8 (0..252)
    lhu s6, 0x1a(s9)
    srli s6, s6, 7
    andi s6, s6, 0xff
    li a5, 128
    bltu s6, a5, .Lcb_tri_up
    li a5, 255
    sub s6, a5, s6
.Lcb_tri_up:
    slli s6, s6, 1      # 0..254
    mul s6, s6, s6
    srli s6, s6, 8      # smooth 0..252
    mul a7, a7, s6
    srli a7, a7, 8
.Lcb_scale:
    mul s3, s3, a7
    srli s3, s3, 8
    mul s4, s4, a7
    srli s4, s4, 8
    mul s5, s5, a7
    srli s5, s5, 8
.Lcb_ret:
    ret

.Lgamma_tbl:
    .byte 0, 4, 10, 20, 36, 58, 90, 132, 188, 255
.Lbg_step_tbl:
    # Phase increment per frame for bg_speed 0..4 (for ~200 FPS WS2812 loop)
    .byte 16, 32, 64, 128, 255
.Lov_wave_div:
    # Frames per 1-column wave step for overlay_speed 0..4 (slow -> fast)
    .byte 20, 13, 8, 5, 3
.Lov_hit_div:
    # Frames per 1-tick key-hit fade step (32 ticks total) for overlay_speed 0..4
    .byte 12, 8, 5, 3, 2
.Lled_pos:
'''
ASM += '    .byte ' + ','.join(str(x) for x in led_pos) + '\n'
ASM += '.Lhue_tbl:\n'
hue_bytes = []
for _i in range(64):
    _r, _g, _b = colorsys.hsv_to_rgb(_i / 64.0, 1.0, 1.0)
    hue_bytes.extend([int(round(_r * 255)), int(round(_g * 255)), int(round(_b * 255))])
ASM += '    .byte ' + ','.join(str(x) for x in hue_bytes) + '\n'

work = tempfile.mkdtemp(prefix='gmk87_build_')
open(f'{work}/cave2.S', 'w').write(ASM)
open(f'{work}/cave2.ld', 'w').write(
    'SECTIONS { . = 0x200220c0; .text : { *(.text*) } }\n'
    'PROVIDE(T_TAIL = 0x2001b79c);\n'
    'PROVIDE(T_LED_RET = 0x20015cf4);\n'
    'PROVIDE(T_KEY_RET = 0x2000b900);\n'
    'PROVIDE(T_HID_BODY = 0x2001d46a);\n'
    'PROVIDE(T_CUSTOM_RET = 0x2001eaa4);\n'
    'PROVIDE(T_RGB_DIRTY = 0x2001d558);\n'
    'PROVIDE(T_LCD_WAKE = 0x2001d0d0);\n'
    'PROVIDE(T_LCD_SLEEP = 0x2001d0fc);\n'
    'PROVIDE(T_OLED_REDRAW = 0x2001e9f8);\n'
    'PROVIDE(T_BL_RET = 0x2001b1b8);\n'
)
subprocess.check_call(['llvm-mc', '-triple=riscv32', '-mattr=+m,+a,+c', '-filetype=obj', '-o', f'{work}/cave2.o', f'{work}/cave2.S'])
subprocess.check_call(['ld.lld', '-T', f'{work}/cave2.ld', '-o', f'{work}/cave2.elf', f'{work}/cave2.o'])
subprocess.check_call(['llvm-objcopy', '-O', 'binary', '--only-section=.text', f'{work}/cave2.elf', f'{work}/cave2.bin'])
cave2 = open(f'{work}/cave2.bin', 'rb').read()
symout = subprocess.check_output(['llvm-objdump', '-t', f'{work}/cave2.elf']).decode()
syms = {}
for l in symout.splitlines():
    m = re.match(r'^([0-9a-f]{8,16})\s+\S+\s+\S+\s+\S+\s+([A-Za-z_][\w.]*)$', l.strip())
    if m:
        syms[m.group(2)] = int(m.group(1), 16)
print('Cave2 symbols:', {k: hex(v) for k, v in syms.items() if k in ('cave_set', 'cave_get', 'cave_key', 'cave_led', 'cave_socd', 'cave_socd_btn', 'cave_bg_up', 'cave_bg_dn', 'cave_oled_pwr', 'cave_bl_guard')})
assert syms['cave_set'] == 0x200220c0

CAVE2_OFF = 0x220c0
fw = bytearray(fw[:CAVE_OFF]) + bytearray(cave1) + bytearray(cave2)
assert len(fw) == CAVE2_OFF + len(cave2)

# Patch hooks
struct.pack_into('<I', fw, 0x14360, enc_j(VMA_BASE + 0x14360, CAVE_VMA))
for off in range(0x14364, 0x143a4, 4):
    struct.pack_into('<I', fw, off, 0x00000013)
struct.pack_into('<I', fw, 0x1b75e, enc_j(VMA_BASE + 0x1b75e, syms['cave_set']))
struct.pack_into('<I', fw, 0x1ba2e, enc_j(VMA_BASE + 0x1ba2e, syms['cave_get']))
struct.pack_into('<I', fw, 0x0b8fc, enc_j(VMA_BASE + 0x0b8fc, syms['cave_key']))
struct.pack_into('<I', fw, 0x15ce8, enc_j(VMA_BASE + 0x15ce8, syms['cave_led']))
struct.pack_into('<I', fw, 0x1d466, enc_j(VMA_BASE + 0x1d466, syms['cave_socd']))
struct.pack_into('<I', fw, 0x1d542, enc_j(VMA_BASE + 0x1d542, syms['cave_bg_up']))
struct.pack_into('<I', fw, 0x1d6e4, enc_j(VMA_BASE + 0x1d6e4, syms['cave_bg_dn']))
struct.pack_into('<I', fw, 0x20e90, syms['cave_oled_pwr'])  # customKeycode[9] = OLEDPOWER (Fn+X true LCD sleep + PE1 OFF)
struct.pack_into('<I', fw, 0x20e98, syms['cave_socd_btn'])  # customKeycode[11] = 0x7e4b (SOCD TOGGLE)
struct.pack_into('<I', fw, 0x1b318, enc_j(VMA_BASE + 0x1b318, syms['cave_bl_guard']))  # guard PE1 backlight ON
# Live Eager Debounce (1..15 ms) directly inside ram_code (0x001dc0..0x001e10, ZERO Flash jumps!).
# Compresses 5 redundant (lb + zext.b) GPIO MMIO pairs -> lbu (saving 20 bytes inside 0x1dc0..0x1e0f,
# with ZERO jump-table or loop-branch targets inside 0x1dc0..0x1e0f) and loads s10 from high nibble of cfg[0x32]
# (s5 = gp - 0x2e0 = 0x80520), falling back to 6 ms if uninitialized (0x00 or 0xFF).
RAM_DEB_ASM = r'''
.option rvc
.text
    lbu    a4, 0x30b(s0)
    ori    a4, a4, 0x7
    sb     a4, 0x30b(s0)
    lb     a4, 0x323(s0)
    ori    a4, a4, -0x10
    sb     a4, 0x323(s0)
    lbu    a4, 0x30b(s0)
    ori    a4, a4, 0x20
    sb     a4, 0x30b(s0)
    lbu    a4, 0x30b(s0)
    ori    a4, a4, 0x10
    sb     a4, 0x30b(s0)
    lbu    a4, 0x30b(s0)
    ori    a4, a4, 0x8
    sb     a4, 0x30b(s0)
    lbu    a4, 0x32(s5)
    addi   s10, a4, -0xff
    srli   a4, a4, 4
    beqz   s10, .Ldeb_def
    mv     s10, a4
    bnez   a4, .Ldeb_done
.Ldeb_def:
    li     s10, 6
.Ldeb_done:
'''
open(f'{work}/ram_deb.S', 'w').write(RAM_DEB_ASM)
subprocess.check_call(['llvm-mc', '-triple=riscv32', '-mattr=+m,+a,+c', '-filetype=obj', '-o', f'{work}/ram_deb.o', f'{work}/ram_deb.S'])
subprocess.check_call(['ld.lld', '--image-base', '0x0', '-Ttext', '0x1dc0', '-o', f'{work}/ram_deb.elf', f'{work}/ram_deb.o'])
subprocess.check_call(['llvm-objcopy', '-O', 'binary', '--only-section=.text', f'{work}/ram_deb.elf', f'{work}/ram_deb.bin'])
ram_deb = open(f'{work}/ram_deb.bin', 'rb').read()
assert len(ram_deb) == 0x50, f'Expected 0x50 bytes for ram_deb, got 0x{len(ram_deb):x}'
# Verify original stock bytes at 0x1dc0..0x1e10 before patching
assert fw[0x1dc0:0x1dc4] == bytes.fromhex('03 07 b4 30') and fw[0x1e0c:0x1e10] == bytes.fromhex('a3 05 e4 30')
struct.pack_into('<H', fw, 0x01da4, 0x4d19)  # default c.li s10, 6 (overwritten live at 0x1dfc)
fw[0x1dc0:0x1e10] = ram_deb

# Telink OTA requires body padded to 16-byte multiple -> total size = 16*n + 4
while len(fw) % 16 != 0:
    fw.append(0xff)
new_size = len(fw) + 4
struct.pack_into('<I', fw, 0x18, new_size)
new_crc = (zlib.crc32(fw) ^ 0xFFFFFFFF) & 0xFFFFFFFF
fw += struct.pack('<I', new_crc)
assert len(fw) == new_size and new_size % 16 == 4
open(OUT_BIN, 'wb').write(fw)
print(f'Wrote {OUT_BIN}: size=0x{new_size:x} (mod16={new_size%16}) CRC=0x{new_crc:08x} cave2_len=0x{len(cave2):x}')

# Update VIA V3 JSON
src_json = os.path.join(VIA_DIR, 'GMK87_VIA_USB_V4.json')
data = json.load(open(src_json))
lighting = data['menus'][0]['content'][0]
assert lighting['label'] == 'Backlight'
lighting['content'].extend([
    {"label": "Background Brightness", "type": "range", "options": [0, 9], "content": ["id_gmk87_bg_brightness", 3, 5]},
    {"label": "Background Color", "type": "color", "content": ["id_gmk87_bg_color", 3, 6]},
    {"label": "Background Mode", "type": "dropdown", "content": ["id_gmk87_bg_mode", 3, 7], "options": [
        ["Off", 0], ["Static Background", 1], ["Breathing Background", 2], ["Rainbow Background", 3]
    ]},
    {"label": "Background Speed", "type": "range", "options": [0, 4], "content": ["id_gmk87_bg_speed", 3, 9]},
    {"label": "Logo / Secondary LEDs", "type": "dropdown", "content": ["id_gmk87_logo_mode", 3, 8], "options": [
        ["Stock", 0], ["Mirror Main Matrix & Keypress Reactions", 1], ["Follow Background Color & Brightness", 2]
    ]},
    {"label": "Reactive Overlay", "type": "dropdown", "content": ["id_gmk87_overlay_mode", 3, 10], "options": [
        ["Off", 0], ["Laser", 1], ["Stone (Ripple)", 2], ["Key Hit Glow", 3]
    ]},
    {"label": "Overlay Speed", "type": "range", "options": [0, 4], "content": ["id_gmk87_overlay_speed", 3, 12]},
    {"label": "Overlay Color", "type": "color", "content": ["id_gmk87_overlay_color", 3, 11]},
    {"label": "Key Scan Delay (Debounce)", "type": "dropdown", "content": ["id_gmk87_ks_delay", 3, 13], "options": [
        ["Safe (Defer 3-scan)", 0], ["Fast (Eager)", 1]
    ]},
    {"label": "Eager Debounce (ms)", "type": "range", "options": [1, 15], "content": ["id_gmk87_eager_debounce", 3, 15]},
    {"label": "SOCD (Snap Tap)", "type": "dropdown", "content": ["id_gmk87_socd_mode", 3, 14], "options": [
        ["Off", 0], ["A + D (Last Input)", 1], ["A + D & W + S (Last Input)", 2]
    ]},
])
data['customKeycodes'].append({
    "name": "SOCD SNAP TAP",
    "title": "Toggle SOCD: Off (White) / A+D (Cyan) / A+D+W+S (Magenta)",
    "shortName": "SOCD"
})
out_json = os.path.join(VIA_DIR, 'GMK87_VIA_USB_V4_MOD.json')
s = json.dumps(data, indent='\t', ensure_ascii=False)
open(out_json, 'w').write(s + '\n')
json.loads(open(out_json).read())
print('Wrote JSON:', out_json)
print('size/CRC verify:', len(fw), hex(struct.unpack_from('<I', fw, 0x18)[0]), hex(struct.unpack_from('<I', fw, len(fw) - 4)[0]), hex((zlib.crc32(fw[:-4]) ^ 0xffffffff) & 0xffffffff))
