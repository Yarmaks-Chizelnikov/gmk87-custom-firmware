# ZUOYA GMK87 Custom Firmware Mod (`V0112` Binary Patch + Linux USB HID OTA Flasher)

A binary-level RISC-V (`RV32IMAC + XAndesPerf`) firmware modification and native Linux USB HID OTA flasher for the **ZUOYA GMK87** (`VID=0x320F`, `PID=0x5055`, Telink TLSR9 MCU), built on top of official `V0112` (`CS8175`, VIA Protocol V11).

> **Safety Note:** The GMK87 uses a dual-bank (A/B) Telink OTA bootloader that verifies `16n + 4` alignment and Telink CRC-32 before switching banks, so a corrupted transfer will not brick the keyboard. Still, **flash at your own risk** and keep a copy of stock `V0112` (or `V0104`) handy for instant 21-second rollback. If you ever need hardware SWIRE recovery without a Telink EVK, see [telink-b91-nano-swire](https://github.com/Yarmaks-Chizelnikov/telink-b91-nano-swire).

---

## Features

1. **Hardware SOCD / Snap Tap (Last Input Priority)**
   - Modes: `Off` / `A + D` / `A + D & W + S` (stored in flash, works across USB / 2.4G / BT, 6KRO + NKRO).
   - Zero duplicate keycodes and zero stuck keys (tracks physical vs. sent masks independently).
   - Dedicated **VIA Lighting dropdown** (`SOCD (Snap Tap)`) **and** a **Custom Keycode (`SOCD`, `0x7F0B`)** you can bind to any key (helper script binds it to `Fn + S` on Win & Mac layers).
   - *(Note: Valve kicks for SOCD on official CS2 servers — switch to White / `Off` before CS2!)*

2. **Live Adjustable Gaming Debounce (`Eager 1..15 ms` in VIA) + Logo Indicator**
   - Stock `KS DELAY` (`Fn + H`) switches between **Defer (3-scan)** and **Eager (2ms cooldown)**, where 2ms caused chatter/double-clicks on standard mechanical switches.
   - Replaced the hardcoded Eager cooldown directly inside `ram_code` (`0x1dc0..0x1e0f`, zero Flash jumps) with a **live VIA slider (`Eager Debounce (ms)`, `1..15 ms`, default `6 ms`)** stored in flash: keeps the **instant first-edge response (0ms added input lag)** while letting you dial in the exact chatter-free minimum for your switches without reflashing.
   - Exposed in VIA (`Key Scan Delay (Debounce)` + `Eager Debounce (ms)`) + clear ~1.5s color-coded logo blink on every toggle.

3. **3-Layer RGB Lighting Engine (All Persistent in Flash, Controlled via VIA V3 & `Fn` Hotkeys)**
   - **Fixed Stock VIA Color (`id=4`):** Replaced Zuoya's broken 26-entry palette lookup with a true 64-step 360° HSV wheel + smooth linear saturation, and cleared multicolor/washout flags so `Color` works on `RAIN_MODE`, `LASER_MODE`, `STONE_MODE`, etc.
   - **Layer 2 — Background Layer:** `Background Brightness` (gamma-2.2 `0..9`), `Background Color`, `Background Mode` (`Off` / `Static` / silky 256-level quadratic `Breathing` / 1024-step interpolated `Rainbow`), and `Background Speed` (`0..4`). Blended non-destructively via true alpha-over so main effect trails stay crisp.
   - **Physical `Fn + [` / `Fn + ]` → Background Brightness (`0..9`):** Rewired stock `RGB_SAD` / `RGB_SAI` (which previously OR'd `+0x2f` into all channels causing cyan/white washout) to smoothly adjust your VIA `Background Brightness` (`0..9`) and keep `+0x2f` cleared.
   - **Layer 3 — Reactive Overlay on Top of ANY Main Effect:** `Off` / `Laser` / `Stone (Ripple)` / `Key Hit Glow` (up to 6 simultaneous waves with soft 3-cell trailing fade), with independent `Overlay Speed` (`0..4`) and `Overlay Color`.
   - **Logo / Secondary LEDs (`id=8`):** `Stock`, `Mirror Main Matrix & Keypress Reactions` (proportional matrix energy crossfaded into background), or `Follow Background Color & Brightness`.

4. **Full US-ASCII Macro Support**
   - Replaced Zuoya's incomplete ASCII-to-HID table (which dropped `/`, `.`, `-`, `_`, etc.) with a complete 95-character printable US-ASCII (`0x20..0x7E`) + `\n` + `\t` table with proper Shift handling.

5. **True Hardware LCD Power-Off (`Fn + X` / `OLEDPOWER`)**
   - Stock `Fn + X` only painted a black 240×135 fill while leaving the ST7789 panel and backlight LED (`PE1`) powered on.
   - Replaced custom keycode `[9]` (`0x20020e90`) to call `lcd_sleep()` (`0x2001d0fc`: ST7789 `SLPIN 0x10` + `PE1 = LOW`) on OFF and `lcd_wake()` (`0x2001d0d0`: ST7789 `SLPOUT 0x11` + clean redraw before raising `PE1`) on ON, plus guarded the sole backlight-on site (`0x2001b318`) so idle sleep/wake will not turn the backlight back on while toggled off.

6. **Native Linux USB HID OTA Flasher (`gmk87_ota_flash.py`)**
   - Pure Python, zero Wine required. Flashes over `/dev/hidraw*` (Usage Page `0xFFEF`, Report ID `0x05`) in ~21.5 seconds with live CRC verification and dry-run mode.

---

## Logo LED Status Indicator (~1.5s on Toggle)

| Hotkey / Control | Logo Blink Color | Active Mode |
|---|---|---|
| `Fn + H` (`KS DELAY`) | **Green** | `Fast (Eager 1..15ms)` — instant press, live VIA debounce |
| `Fn + H` (`KS DELAY`) | **Red** | `Safe (Defer 3-scan)` — maximum chatter protection |
| `Fn + S` (`SOCD`) | **Cyan** | `SOCD A + D` (Last Input Priority) |
| `Fn + S` (`SOCD`) | **Magenta** | `SOCD A + D & W + S` (Last Input Priority) |
| `Fn + S` (`SOCD`) | **White** | `SOCD Off` (safe for official CS2 servers) |

---

## Requirements

- Linux with `python3`, `llvm-mc`, `ld.lld`, `llvm-objcopy`, `llvm-objdump` (LLVM / LLD toolchain)
- Stock **ZUOYA GMK87 `V0112`** firmware binary (`fw_clean.bin`, `0x22014` bytes, header magic `KNLT`, extracted from the official `V0112` updater — not bundled here for copyright reasons)
- Read/write access to the keyboard's `/dev/hidraw*` nodes (via `udev` rule or `sudo`)

---

## Build & Flash

### 1. Build the patched firmware & VIA V3 JSON
```bash
python3 patch_gmk87.py --src /path/to/stock_v0112_fw_clean.bin --out build/gmk87_v0112_custom.bin
```
This outputs:
- `build/gmk87_v0112_custom.bin` (Telink `16n + 4` padded with valid CRC-32)
- `via/GMK87_VIA_USB_V4_MOD.json`

### 2. Dry-run & Flash over USB HID (Linux, no Wine)
```bash
# Dry run first (verifies device, size, CRC):
python3 gmk87_ota_flash.py build/gmk87_v0112_custom.bin

# Flash (~21.5s, keyboard reboots automatically):
python3 gmk87_ota_flash.py build/gmk87_v0112_custom.bin --flash
```
*(Note: OTA flashing clears the VIA macro flash sector, so click **Save** on your macros in VIA afterward if you use them.)*

### 3. Load Custom Definition in VIA
1. Open [usevia.app](https://usevia.app) → **Settings** → enable **Show Design tab**.
2. Go to **Design** → remove any old GMK87 definition → load `via/GMK87_VIA_USB_V4_MOD.json`.
3. Configure lighting, debounce, and SOCD in **Configure → Lighting**, and assign the **`SOCD`** keycode from **Custom** (or run the helper script below to bind it to `Fn + S` automatically):
```bash
python3 scripts/bind_fn_s_socd.py
```

---

## Technical Overview (`V0112` Memory Map)

- **VMA Base:** `0x20000000`, `GP = 0x00080800`, Flash-saved config struct: `0x00080520..0x0008055F` (`0x40` bytes saved to flash `0x83000` when `0x80d69 |= 0x80`).
- **RGB Framebuffer:** `0x00081BD4` (`gp + 0x13d4`), 88 LEDs × 3 bytes (85 keys + 3 logo LEDs).
- **Unused Scratch SRAM:** `0x00092800..0x0009282B` (BSS ends at `0x000926E8`, stack top at `0x000A0000`).
- **Patched Hooks:**
  - `0x20001da4` — Eager debounce cooldown (`c.li s10, 2` → `c.li s10, 12`)
  - `0x2000b8fc` — Per-keypress LED trigger (`cave_key`)
  - `0x20014360` — Full US-ASCII macro converter (`cave1`)
  - `0x20015ce8` — WS2812 SPI output 3-layer compositor & logo indicator (`cave_led`)
  - `0x2001b318` — LCD backlight `PE1 = HIGH` guard (`cave_bl_guard`)
  - `0x2001b75e` / `0x2001ba2e` — VIA V3 `ch=3` `id=4..14` SET/GET handlers (`cave_set` / `cave_get`)
  - `0x2001d466` — USB HID 6KRO/NKRO report builder (`cave_socd`)
  - `0x20020e90` — Custom keycode `[9]` (`OLEDPOWER` / `Fn + X`) jump table entry (`cave_oled_pwr`)
  - `0x20020e98` — Custom keycode `[11]` (`0x7F0B`) jump table entry (`cave_socd_btn`)
