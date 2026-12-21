# IC-705 / IC-9700 Combo ICAP App Suite (`ABI v3` / `v1rc`)

Standalone `.APP` decoders and a Wi-Fi HTTP OTA updater built on **[Dawid SQ6EMM's MIT-licensed ICAP SDK](https://github.com/sq6emm/icap-sdk)** — running right inside **genuine stock Icom OG firmware** (IC-705 E/J 1.40/1.41 & IC-9700 E 1.50).

Zero changes to stock menus, memories, CTCSS/offsets, power, or off-state charging.

## Included Apps (`dist/`)

| App | Mode Button | Description |
|---|---|---|
| `RTTW.APP` | `RTTW` (`USB-D`) | DWD Pinneberg 50 bd / 450 Hz HF RTTY Weather (live onto OG `DECODE` screen) |
| `NAVT.APP` | `NAVT` (`USB-D`) | 518 / 490 kHz NAVTEX SITOR-B (100 bd, 170 Hz shift, FEC) |
| `POCS.APP` | `POCS` (`keep` FM) | 3-Baud Auto-Detect POCSAG (`512/1200/2400`) for amateur DAPNET `439.9875 MHz` |
| `CWDC.APP` | `CWDC` (`USB-D`) | Adaptive Morse CW Auto-Decoder (700 Hz, adaptive WPM) |
| `PSK3.APP` | `PSK3` (`USB-D`) | BPSK31 Varicode Decoder (1500 Hz, 31.25 bps) |
| `WFAX.APP` | `WFAX` (`USB-D`) | HF WEFAX 120 LPM -> saves `400x240` greyscale `WEFAX.BMP` in `Apps\` |
| `WEB.APP` | `Apps → WEBOTA` | Wi-Fi HTTP OTA pull updater (reads `Apps\WEBOTA.CFG`) |

### `WEBOTA.CFG` Example
```ini
host=192.168.1.100
port=8080
path=/apps/
files=RTTW.APP,NAVT.APP,POCS.APP,CWDC.APP,PSK3.APP,WFAX.APP,WEB.APP
```
Serve `dist/` on your PC with:
```sh
python3 -m http.server 8080 --directory dist
```
Then open **`MENU → SET → Apps → WEBOTA`** on the radio to pull all updated `.APP` files over Wi-Fi!

## Building
```sh
python3 build_apps.py
```
Requires `arm-none-eabi-gcc` and a sibling clone of `https://github.com/sq6emm/icap-sdk`.

## How to Combine All 3 Firmwares on One microSD Card (IC-705)

1. **Stock Slot A — [SQ6EMM `icom-custom-firmware`](https://github.com/sq6emm/icom-custom-firmware) (`20261119v14` / `20261204v17`)**
   - Install via `MENU → SET → SD Card → Firmware Update`.
   - Copy SQ6EMM's `ICAP-apps-705E-*.zip` **plus** all `.APP` files from `dist/` into `\IC-705\Apps\`.
   - Same `.APP` files drop straight into `\IC-9700\Apps\` for the IC-9700!
2. **Stock Slot B — [BI1BIF `IC-705-Firmware`](https://github.com/BI1BIF/IC-705-Firmware) (`v1.10.0`)**
   - Optional dual-boot slot for offline `BJVEC.MAP` APRS vector maps, APRS-IS, 23-mode SSTV RX/TX, ACARS, and DMR/YSF/P25 RX.
   - Hold **`POWER` ~3 s** at power-on (until the LED blinks) to flip between **Slot A (SQ6EMM)** and **Slot B (BI1BIF)**.
3. **SD Card Boot — [Open705](https://github.com/va3bpf/Open705) / [Xyleneuk/Open705](https://github.com/Xyleneuk/Open705)**
   - Place Open705's `BOOT.BIN`, `APP.BIN`, `DSPPROG.BIN`, `FPGA.BIN` in `\IC-705\` alongside the stock `Apps\` folder.
   - Normal `POWER` press boots **Open705** (full DMR/YSF/P25/M17/NXDN TX+RX, 24 kHz complex I/Q **VDL Mode 2**, **NBTV 32-line Colour**, **Web UI + OTA**).
   - Remove the SD card (or use a hardware-reset `Boot Stock` button) to boot straight back into **Stock Slot A (SQ6EMM) / Slot B (BI1BIF)**.

## Credits & Licenses
- **Dawid SQ6EMM** — [icap-sdk](https://github.com/sq6emm/icap-sdk) & [icom-custom-firmware](https://github.com/sq6emm/icom-custom-firmware) (MIT)
- **VA3BPF** — [Open705](https://github.com/va3bpf/Open705) (open-source clean-room IC-705 firmware)
- **BI1BIF** — [IC-705-Firmware](https://github.com/BI1BIF/IC-705-Firmware) (credited; no BI1BIF binaries or patches are redistributed here)
- **Chertsey Radio Club** — custom ICAP decoder apps & OTA pull updater (MIT)
