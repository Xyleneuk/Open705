# Open705 — Chertsey Radio Club Community Fork

![Open705 Community Fork Modes Showcase on IC-705E](docs/images/open705_modes_showcase.png)

> **Huge thanks and full credit to [VA3BPF](https://github.com/va3bpf/Open705)** for creating **Open705** — the open-source IC-705 firmware, SHARC ADSP-21478 toolchain, ARM Cortex-A9 RTOS, LVGL UI, and digital voice stack that make all of this possible!

> **Disclaimer:** This is an **experimental community fork** provided **AS-IS**, with **no warranty, no guarantee, and no liability** of any kind. Use at your own risk and always operate within your local amateur radio licence conditions.

## Getting Started (Personalising on Your Radio)
No personal callsign or local repeaters are hardcoded in this branch:
1. Open **`MENU → SET → My Station`** to enter your own callsign, D-STAR note, and DMR / P25 / NXDN IDs.
2. Open **`MENU → Page 1 → MEMORY`** to tune, add, edit, or delete up to **128 channels** (persisted to `\IC-705\MEMS.BIN` on your SD card), including TX offset, FM `TONE` / `TSQL` + CTCSS, D-STAR (`RPT1`/`RPT2`/`UR`), and DMR (`TG`/`CC`/`TS`).
3. Drop `.JPG` or `.BIN` images (up to 8 KB) into **`\IC-705\Picture\`** on your SD card to scroll and send them via D-STAR Picture / SSDV.

## Dual-Boot Single microSD Card Philosophy (2 Active + 3rd Ready to Swap)
Because **Open705**, **BI1BIF**, and **SQ6EMM** all hook the same 64 KiB IC-705 bootstrap (`0x4944` / `0x5000`), **only two firmwares can be live-booted at a time** — Open705 sits on the microSD card alongside **either** BI1BIF **or** SQ6EMM (not both simultaneously), while the third `.dat` stays on the same card for a ~2-minute swap via `Firmware Update`:

- **Open705 (SD boot — this fork):** Focused on **wide-discriminator / 24 kHz Complex I/Q RX decoders** that stock firmware cannot run natively — **`ACARS` + `VDL Mode 2`** (5-channel cycler + CRT radar), **`HF WEFAX`** (120 LPM, upward scroll, APT `300/450 Hz` auto-sync, numbered `WEFAXnnn.BMP` auto-save & Wi-Fi `/wefax.bmp` pull), **`POCSAG` (`512/1200/2400`) + `Motorola FLEX 1600/2-FSK`**, **`DWD RTTY WX`**, and **`NAVTEX 518 kHz`** — **plus full digital voice TX & RX** for **`DMR`, `YSF (C4FM)`, `P25`, `M17`, and `NXDN`**.
- **Partner in Flash (pick one — 3rd stays on SD to swap):**
  - **BI1BIF (`v1.10.0`, Icom `1.40`):** **full-auto FT8/FT4 QSOs**, **CW Decode**, **23-mode SSTV RX/TX**, **APRS 1200 bd** with offline `BJVEC.MAP` vector maps & APRS-IS, and native **D-STAR**.
  - **SQ6EMM (`20261204v17`, Icom `1.41`):** **weak-signal ICAP apps** (clean 8-app cap: `FT8`, `JT4`, `PI4`, `Q65`, `WSPR`, `APRS` v6, `PSK3`, `WEB`), **PSKReporter** spotting, `ICAPQSO.ADI` logging, **transverters** (`TRV1–TRV8` up to 122 GHz), and native **D-STAR**.

**How switching works:**
- **Short press `POWER`** (SD card in) → boots **Open705** (RX decoders + DMR/YSF/P25/M17/NXDN).
- **Hold `POWER` (~0.5 s)** → yields to the active internal flash firmware (**BI1BIF** or **SQ6EMM**).
- To swap to the third firmware, flash its `.dat` from `\IC-705\` via `MENU → SET → SD Card → Firmware Update`.

> Credits: **[VA3BPF/Open705](https://github.com/va3bpf/Open705)** · **[BI1BIF/IC-705-Firmware](https://github.com/BI1BIF/IC-705-Firmware)** · **[sq6emm/icom-custom-firmware](https://github.com/sq6emm/icom-custom-firmware)** & **[sq6emm/icap-sdk](https://github.com/sq6emm/icap-sdk)**.

## Community Additions Built on Open705 v0.4.0
- **SHARC DSP (`DSPPROG.BIN`):**
  - Programmable FM **CTCSS TX (`0x71`)** and noise-ratio-gated **FM TSQL RX** (`nfm.c`).
  - Phase-continuous millihertz **TX NCO (`0x70`)** for digital modes (`tx.c`).
- **128-Channel Programmable Memory & Repeater Bank (`MENU → Page 1 → MEMORY`):**
  - On-radio `EDIT CH`, `ADD NEW`, `GRAB VFO`, `DELETE`, FM `OFF / TONE / TSQL` + CTCSS, duplex offsets, D-STAR and DMR fields, persisted in `\IC-705\MEMS.BIN`.
- **Docked Digital & Image Apps (`MENU → Page 2`, docked right below the main frequency display):**
  - **ACARS + Live GPS Radar:** 2400 bd AM-MSK decoder, GPS-centered range rings (`50/150/300 km`), country flags, airline lookup, and tap-for-message-history.
  - **APRS (1200 bd VHF / 300 bd HF):** AX.25 RX decoder + live GPS TX Beacon.
  - **FT8 / FT4 / JS8Call:** Real **174-bit LDPC multi-signal RX & WSJT-X-compatible TX** powered by MIT-licensed [kgoba/ft8_lib](https://github.com/kgoba/ft8_lib) (NEON FPU KissFFT waterfall + Costas sync + LDPC soft-decision decoder on a dedicated FreeRTOS task), Slot A/B UTC progress bar, country-flag decode rows, TX CQ / Auto-QSO, and **automatic ADIF QSO logging** to `\IC-705\QSOLOG.ADI`.
  - **SSTV RX & TX:** Side-by-side live RX canvas + scrollable TX test card preview, 6 modes (`Robot 36`, `Martin M1/M2`, `Scottie S1/S2`, `PD 120`), and 1900 Hz VIS leader auto-start.
  - **D-STAR Picture / SSDV:** Side-by-side RX/TX preview with `< PREV` / `NEXT >` scrolling over `\IC-705\Picture\`.
  - **CW Auto-Decoder / PSK31 RX & TX / RTTY 50bd 425Hz Weather + WMO SYNOP / NAVTEX:** Slim bottom dock directly underneath the **live Band Scope**, with narrowband-vs-wideband SNR gating on CW and automatic WMO FM-12 SYNOP plain-English weather decoding (`4583 / 7646 / 10100.8 kHz` DWD Pinneberg quick-tune).
  - **HF WEFAX (120 LPM)** & **POCSAG (DAPNET)**.
- **Quality of Life & External Web UI:**
  - AF volume knob works inside every menu and decoder screen.
  - Main dial live-tunes while inside decoder screens.
  - External Wi-Fi web UI adds one-click decoder shortcuts, `/qsolog.adi` download, and **QRZ.com Logbook API** upload (API key stored locally in your browser).

## Building from Source
Clone the MIT-licensed FT8/FT4 library into `src/third_party/ft8_lib` (gitignored by upstream) before compiling:
```bash
git clone https://github.com/kgoba/ft8_lib src/third_party/ft8_lib
```
