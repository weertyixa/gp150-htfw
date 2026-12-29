# gp150-htfw v2.0.0

Reverse-engineering toolkit, **GP-150 Studio** firmware editor, and **60 FPS live NXP i.MX RT1064 emulator** for the Valeton **GP-150** (and shared HTFW container family: GP-5 / GP-50 / GP-150).

> **No vendor firmware is distributed in this repository.** Download official `.bin` images directly from [valeton.net](https://www.valeton.net/) and drop them into `firmware/` (or select them via `--fw` / the built-in file picker).

---

## What's New in `v2.0.0`

- **Full MUZLO GP-150 Studio Update** (`studio/server.py`, `studio/index.html`, `studio/pedal.html`):
  - **Live `/pedal` Interactive Screen Preview** powered by `tools/lv_emu.py` (executes real firmware LVGL v8 code in Unicorn).
  - **Footswitch Banks Mod** (`tools/lv_bank.py`) — patches `FS1`/`FS2` with single-tap intra-bank stepping and double-tap bank switching.
  - **Custom Widget Injection** (`tools/lv_inject.py`) — safely replaces descriptor slots or injects new `lv_img` widgets via verified Thumb stubs.
  - **Real `__scatterload` Runtime** (`tools/lv_runtime.py`) — executes ARM scatter-load to dump exact palettes, fonts, and localized strings.
  - **1-Click `▶ Test in Emulator`** button inside Studio (`POST /api/launch_emu`, desktop mode) — builds current edits into a temp `.bin` and boots them immediately in the live RT1064 emulator.
- **Standalone Windows `tools/minilzo/minilzo.dll`** — LZO1X repacking works out of the box with **zero Valeton Suite installation required** (`MINILZO_DLL` override supported; Linux uses `libminilzo.so` via `MINILZO_SO`).
- **Self-Contained 60 FPS Live RT1064 Emulator** (`emu/`):
  - Executes unmodified ARM Cortex-M7 `GP-150 Firmware V1.1.1.bin` inside an isolated Unicorn worker process (`multiprocessing.shared_memory`) with warm-boot snapshots (`warm_boot_gp150_*.snap`).
  - **Native Steinberg ASIO 2.3 COM x64 + WASAPI Audio** (`emu/audio/universal_asio.dll`, `asio_audio.py`) with input channel routing (`AUTO / IN1 / IN2 / ST`) and built-in guitar **Test DI** generator.
  - **Native 48 kHz C++ DSP Engine** (`emu/dsp/ampero2_dsp.dll`) covering 9-block signal chain (`NR`, `PRE`, `DST`, `AMP`, `CAB`, `EQ`, `MOD`, `DLY`, `RVB`).
  - **Live 48 kHz Stereo WAV Recorder** (`F9` or `REC WAV` button → `recordings/gp150_*.wav`).
  - **Instant PNG Screenshots** (`F12` = native `320×240` LCD, `Shift+F12` = full chassis → `screenshots/`).
  - **Custom `.wav` Cabinet IR Loader** (`I` or `LOAD IR .WAV` button).
  - **Preset JSON Export / Import** (`Ctrl+S` / `Ctrl+O` → `presets/*.gp150.json`).
  - **USB-MIDI Controller Support** (`--midi-in auto` or port substring, requires optional `mido` + `python-rtmidi`: PC → preset, CC#11 → EXP, CC#64/65 → FS2/FS1).
  - **`--list-asio` CLI flag** & auto firmware picker when `firmware/` is empty.
- **Firmware Diff & Inspector CLI** (`tools/fw_diff.py`) — compares two HTFW images: headers/CRCs, per-section byte diffs, ITCM/SDRAM code ranges, changed LVGL image descriptors, and string changes.

---

## Quick Start (Windows)

```powershell
pip install -r requirements.txt
```

### Launch GP-150 Studio
```powershell
.\run_studio.bat
# or pass a firmware image directly:
python studio\server.py "path\to\GP-150 Firmware V1.1.1.bin"
```
Opens Studio on `http://127.0.0.1:8765` (loopback only). Use **`▶ Test in Emulator`** to preview unsaved edits live.

### Launch the Live RT1064 Emulator
```powershell
.\run_emulator.bat
# or with explicit options:
python emu\gp150_host.py --fw "path\to\GP-150 Firmware V1.1.1.bin" --audio asio --test-di
python emu\gp150_host.py --list-asio
```

### Controls (Emulator)
| Input | Action |
|---|---|
| Drag / Wheel on `PARA` / `K1–K3` / `MASTER` | Smooth parameter adjustment (`Shift` = fine mode) |
| Left-click `PARA` / `Enter` | Push `PARA` (select / enter param page) |
| Right-click `PARA` / `MANAGE CHAIN` | Long-press `PARA` (manage effect chain) |
| `[` / `]` or `FS1` / `FS2` | Previous / next preset |
| `Esc` / `Backspace` | Exit / Back |
| `D` | Toggle built-in guitar Test DI riff |
| `F9` / `REC WAV` | Toggle 48 kHz stereo WAV recording |
| `F12` / `Shift+F12` | Save `320×240` LCD / full chassis PNG screenshot |
| `I` / `LOAD IR .WAV` | Load custom `.wav` cabinet IR |
| `Ctrl+S` / `Ctrl+O` | Export / import preset JSON |
| `Ctrl+Q` | Quit |

---

## CLI Tools

```powershell
# Full self-test suite (container, round-trip SHA-256, image index, boot GIF, LVGL emulator)
python tools\selftest.py "path\to\GP-150 Firmware V1.1.1.bin"

# Compare two HTFW firmware images (stock vs modded or version diff)
python tools\fw_diff.py "stock.bin" "modded.bin" --json diff.json
```

---

## Repository Layout

- `studio/` — GP-150 Studio web UI (`server.py`, `index.html`, `pedal.html`)
- `emu/` — Live RT1064 emulator (`gp150_rt1064.py`, `gp150_host.py`, `gp150_engine.py`, `gp150_fw.py`)
  - `emu/audio/` — Universal native Steinberg ASIO 2.3 COM x64 + WASAPI bridge (`universal_asio.dll`)
  - `emu/dsp/` — Native 48 kHz C++ DSP library (`ampero2_dsp.dll`, `dsp_wrapper.py`)
- `tools/` — HTFW container, LZO1X (`minilzo/minilzo.dll`), LVGL analysis/patching (`lv_*.py`), `fw_diff.py`, `selftest.py`, Ghidra scripts (`tools/ghidra/`), USB/MIDI spy (`tools/spy/`)
- `FINDINGS.md` / `CREDITS.md` — Reverse-engineering notes and attributions

## License & Legal

Code in this repository is licensed under [LICENSE](LICENSE). All vendor firmware images, trademarks, and binaries remain the property of their respective owners. Provided strictly for research, preservation, and educational use.
