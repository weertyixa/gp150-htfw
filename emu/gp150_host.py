#!/usr/bin/env python3
"""Valeton GP-150 — REAL Live LVGL v8 Firmware GUI (Unicorn RT1064) + 60 FPS Native Host.

Executes the REAL unmodified `GP-150 Firmware V1.1.1.bin` ARM Cortex-M7 binary
inside an isolated worker process (`multiprocessing.shared_memory`), blitting
its actual live 320x240 RGB565 LVGL v8 framebuffer into the interactive GP-150
pedalboard chassis at 30-60 FPS.

Verified native firmware event protocol (0x0002A770):
  - Encoders (type=3): id=0 PARA, id=1..3 Quick Knobs K1..K3 (extra=+1 / 0xFFFFFFFF)
  - Buttons  (type=2): state=3 short click, state=4 long press
      id=0   -> DRUM (3=toggle, 4=Drum menu page 9)
      id=2   -> GLOBAL (page 6)
      id=3   -> SAVE (page 8)
      id=4   -> CHAIN / EDIT (page 2)
      id=5   -> EXIT / BACK (page 1)
      id=8   -> FS1 (via 1->3->5 click)
      id=9   -> FS2 (via 1->3->5 click)
      id=10  -> PARA PUSH (3=enter/select/param page, 4=Manage effect chain page 5)
      id=136 -> TUNER (FS1+FS2 combo)
  - Analog   (type=4): id=0 EXP pedal

Usage:
  python emu/gp150_host.py
  python emu/gp150_host.py --asio
  python emu/gp150_host.py --smoke-out docs/gp150_host_live.png --smoke-edit docs/gp150_host_interact.png
"""
from __future__ import annotations

import argparse
import collections
import math
import multiprocessing as mp
import queue
import sys
import threading
import time
import wave
from multiprocessing import shared_memory
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np
import pygame

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
AUDIO_DIR = Path(__file__).resolve().parent / "audio"
if str(AUDIO_DIR) not in sys.path:
    sys.path.insert(0, str(AUDIO_DIR))
from asio_audio import INPUT_MODE_LABELS, UniversalAudioHost, list_asio_drivers
from gp150_engine import GP150State
from gp150_fw import GP150FirmwareInfo, discover_firmware
from gp150_rt1064 import LCD_HEIGHT, LCD_WIDTH

WIN_W, WIN_H = 1180, 760
LCD_X, LCD_Y, LCD_W, LCD_H = 44, 42, 720, 540  # 320x240 scaled crisp 2.25x
FB_BYTES = LCD_WIDTH * LCD_HEIGHT * 3


def _mcu_worker(
    shm_name: str,
    cmd_q: mp.Queue,
    stop_ev: mp.Event,
    stat_val: mp.Value,
    fw_path_str: Optional[str],
) -> None:
    """Isolated Unicorn RT1064 worker process — zero GIL contention with 60 FPS UI."""
    from gp150_rt1064 import GP150RT1064Emulator

    shm = shared_memory.SharedMemory(name=shm_name)
    fb_view = np.ndarray((LCD_HEIGHT, LCD_WIDTH, 3), dtype=np.uint8, buffer=shm.buf[:FB_BYTES])

    fw_p = Path(fw_path_str) if fw_path_str else None
    emu = GP150RT1064Emulator(fw_path=fw_p, use_snapshot=True)
    fb_view[:] = emu.framebuffer

    t0 = time.perf_counter()
    ticks = 0
    total_steps = 0
    auto_saved = emu.loaded_from_snapshot
    try:
        while not stop_ev.is_set():
            had_evt = False
            while True:
                try:
                    kind, args = cmd_q.get_nowait()
                except queue.Empty:
                    break
                had_evt = True
                if kind == "EVT":
                    emu.post_ui_event(*args)
                elif kind == "CLICK":
                    btn_id = int(args[0])
                    emu.post_ui_event(2, btn_id, 1, 0)
                    emu.step(150_000)
                    emu.post_ui_event(2, btn_id, 3, 0)
                    emu.step(150_000)
                    emu.post_ui_event(2, btn_id, 5, 0)

            if had_evt:
                # Burst-step cleanly on input events so LVGL flushes immediately
                for _ in range(3):
                    emu.step(250_000)
                    fb_view[:] = emu.framebuffer
            else:
                emu.step(500_000)
                fb_view[:] = emu.framebuffer
            total_steps += 1
            if not auto_saved and emu.frame_count >= 60 and total_steps >= 1450:
                try:
                    emu.save_snapshot()
                except Exception:
                    pass
                auto_saved = True
            ticks += 1
            now = time.perf_counter()
            if now - t0 >= 0.4:
                stat_val.value = ticks / (now - t0)
                ticks = 0
                t0 = now
    finally:
        shm.close()


class GP150Host:
    def __init__(
        self,
        fw_path: Optional[Path] = None,
        use_asio: bool = False,
        audio_mode: str = "auto",
        asio_driver: str = "",
        asio_input_mode: int = 0,
        wasapi_in: Optional[int] = None,
        wasapi_out: Optional[int] = None,
        test_di: bool = False,
        enable_audio: bool = True,
        midi_in: str = "",
    ) -> None:
        self.fw_path = fw_path
        self.fw_info = GP150FirmwareInfo(fw_path)
        self.state = GP150State(self.fw_info)
        if test_di:
            self.state.dsp.test_di = True
        self.audio_mode = "asio" if use_asio else (audio_mode or "auto").lower()
        self.asio_driver = str(asio_driver or "")
        self.asio_input_mode = max(0, min(3, int(asio_input_mode)))
        self.wasapi_in = wasapi_in
        self.wasapi_out = wasapi_out
        self.enable_audio = bool(enable_audio)
        self.midi_in_name = str(midi_in or "")
        self._midi_port = None
        self.audio_host: Optional[UniversalAudioHost] = None
        self.audio_status = "AUDIO: OFF"

        # WAV Recorder state (ring-buffered from audio callback, flushed on stop)
        self._rec_active = False
        self._rec_lock = threading.Lock()
        self._rec_chunks: collections.deque[np.ndarray] = collections.deque()
        self._rec_frames = 0
        self._rec_sr = int(self.state.dsp.sample_rate)
        self._rec_start_ts = 0.0
        self._toast_msg = ""
        self._toast_until = 0.0
        self._ir_label = ""

        pygame.init()
        self.screen = pygame.display.set_mode((WIN_W, WIN_H))
        pygame.display.set_caption(
            f"Valeton GP-150 [{self.fw_info.version} | {self.fw_info.path.name}] — REAL Live RT1064 LVGL v8 Firmware"
        )
        self.clock = pygame.time.Clock()

        self.f_big = pygame.font.SysFont("Consolas", 20, bold=True)
        self.f_sm = pygame.font.SysFont("Consolas", 12, bold=True)
        self.f_xs = pygame.font.SysFont("Consolas", 10, bold=True)

        self.shm = shared_memory.SharedMemory(create=True, size=FB_BYTES)
        self.fb_view = np.ndarray((LCD_HEIGHT, LCD_WIDTH, 3), dtype=np.uint8, buffer=self.shm.buf[:FB_BYTES])
        self.cmd_q: mp.Queue = mp.Queue()
        self.stop_ev = mp.Event()
        self.mcu_fps = mp.Value("d", 0.0)
        self.mcu_proc = mp.Process(
            target=_mcu_worker,
            args=(self.shm.name, self.cmd_q, self.stop_ev, self.mcu_fps, str(fw_path) if fw_path else None),
            daemon=True,
        )
        self.mcu_proc.start()

        self.hit_rects: List[Tuple[pygame.Rect, str, int]] = []
        self.qk_rects: List[pygame.Rect] = []
        self.knob_rects: List[Tuple[pygame.Rect, str, int]] = []
        self.drag_target: Optional[Tuple[str, int]] = None
        self.drag_last_xy: Tuple[int, int] = (0, 0)
        self.drag_step_accum: float = 0.0
        self.drag_move_dist: int = 0
        self.drag_moved = False
        self.fs_flash = [0.0, 0.0]
        self.knob_vals = [0.5, 0.5, 0.5]
        self.para_val = 0.5
        self.master_val = self.state.master_vol
        self.exp_val = self.state.exp_val
        self.toe_wah = self.state.toe_wah
        self.fps_history: List[float] = []

        if self.enable_audio:
            self._start_audio()
        if self.midi_in_name:
            self._start_midi(self.midi_in_name)

    def _notify(self, msg: str, dur: float = 2.4) -> None:
        self._toast_msg = msg
        self._toast_until = time.time() + dur
        print(f"[gp150-host] {msg}")

    def _start_midi(self, port_query: str) -> None:
        try:
            import mido  # type: ignore
        except Exception:
            self._notify("MIDI unavailable (install mido + python-rtmidi)")
            return
        try:
            names = mido.get_input_names()
            if not names:
                self._notify("MIDI: no input ports found")
                return
            if port_query.lower() in ("auto", "default", "first"):
                chosen = names[0]
            else:
                matches = [n for n in names if port_query.lower() in n.lower()]
                chosen = matches[0] if matches else names[0]

            def _on_msg(msg) -> None:
                if msg.type == "program_change":
                    self.state.select_preset(int(msg.program))
                    self.cmd_q.put(("CLICK", (9 if msg.program % 2 else 8,)))
                elif msg.type == "control_change":
                    if msg.control == 11:
                        v = max(0.0, min(1.0, float(msg.value) / 127.0))
                        self.exp_val = v
                        self.state.set_exp(v)
                        self.cmd_q.put(("EVT", (4, 0, 0, int(v * 255))))
                    elif msg.control == 64 and msg.value >= 64:
                        self.fs_flash[1] = time.time() + 0.18
                        self.state.select_preset(self.state.preset_idx + 1)
                        self.cmd_q.put(("CLICK", (9,)))
                    elif msg.control == 65 and msg.value >= 64:
                        self.fs_flash[0] = time.time() + 0.18
                        self.state.select_preset(self.state.preset_idx - 1)
                        self.cmd_q.put(("CLICK", (8,)))

            self._midi_port = mido.open_input(chosen, callback=_on_msg)
            self._notify(f"MIDI IN: {chosen}")
        except Exception as e:
            self._notify(f"MIDI error: {e}")

    def _start_audio(self) -> None:
        def _audio_process(in_stereo: np.ndarray) -> np.ndarray:
            inp = np.ascontiguousarray(in_stereo, dtype=np.float32)
            out = self.state.dsp.process_block(inp)
            if not np.all(np.isfinite(out)):
                out = np.nan_to_num(out, nan=0.0, posinf=0.0, neginf=0.0)
            if self._rec_active:
                pcm = (np.clip(out, -1.0, 1.0) * 32767.0).astype(np.int16)
                with self._rec_lock:
                    if self._rec_active:
                        self._rec_chunks.append(pcm)
                        self._rec_frames += pcm.shape[0]
            return out

        self.audio_host = UniversalAudioHost(
            process_fn=_audio_process,
            sample_rate=int(self.state.dsp.sample_rate),
            block_size=128,
            audio_mode=self.audio_mode,
            asio_driver=self.asio_driver,
            input_mode=self.asio_input_mode,
            wasapi_in=self.wasapi_in,
            wasapi_out=self.wasapi_out,
        )
        ok, msg = self.audio_host.start()
        self.audio_status = self.audio_host.status_text
        if ok:
            sr = float(self.audio_host.active_sample_rate)
            if abs(sr - float(self.state.dsp.sample_rate)) > 1.0:
                self.state.dsp.sample_rate = int(sr)
                if self.state.dsp.engine is not None:
                    self.state.dsp.engine.set_sample_rate(sr)
            print(f"[gp150-audio] {msg}")
        else:
            print(f"[gp150-audio] Audio start failed: {msg}")

    def _cycle_input_mode(self, delta: int = 1) -> None:
        self.asio_input_mode = (self.asio_input_mode + delta) % 4
        if self.audio_host is not None:
            self.audio_host.set_input_mode(self.asio_input_mode)
            self.audio_status = self.audio_host.status_text

    def _toggle_recording(self) -> None:
        if not self._rec_active:
            with self._rec_lock:
                self._rec_chunks.clear()
                self._rec_frames = 0
                self._rec_sr = int(self.state.dsp.sample_rate)
                self._rec_start_ts = time.time()
                self._rec_active = True
            self._notify(f"REC started ({self._rec_sr} Hz stereo WAV)")
            return
        with self._rec_lock:
            self._rec_active = False
            chunks = list(self._rec_chunks)
            self._rec_chunks.clear()
            sr = self._rec_sr
            frames = self._rec_frames
            self._rec_frames = 0
        if not chunks:
            self._notify("REC stopped (no audio frames captured)")
            return
        out_dir = ROOT / "recordings"
        out_dir.mkdir(parents=True, exist_ok=True)
        out_path = out_dir / f"gp150_{time.strftime('%Y%m%d_%H%M%S')}.wav"
        data = np.concatenate(chunks, axis=0)
        with wave.open(str(out_path), "wb") as wf:
            wf.setnchannels(2)
            wf.setsampwidth(2)
            wf.setframerate(sr)
            wf.writeframes(data.tobytes())
        dur = frames / float(max(1, sr))
        self._notify(f"Saved WAV ({dur:.1f}s): {out_path.name}")

    def _save_screenshot(self, full_chassis: bool = False) -> None:
        out_dir = ROOT / "screenshots"
        out_dir.mkdir(parents=True, exist_ok=True)
        ts = time.strftime("%Y%m%d_%H%M%S")
        if full_chassis:
            out_path = out_dir / f"gp150_chassis_{ts}.png"
            pygame.image.save(self.screen, str(out_path))
        else:
            out_path = out_dir / f"gp150_lcd_{ts}.png"
            surf = pygame.surfarray.make_surface(np.transpose(self.fb_view, (1, 0, 2)))
            pygame.image.save(surf, str(out_path))
        self._notify(f"Screenshot saved: {out_path.name}")

    def _load_custom_ir_dialog(self) -> None:
        try:
            import tkinter as tk
            from tkinter import filedialog
            root = tk.Tk()
            root.withdraw()
            root.attributes("-topmost", True)
            p = filedialog.askopenfilename(
                title="Load Custom Cabinet IR (.wav)",
                filetypes=[("WAV audio", "*.wav"), ("All files", "*.*")],
            )
            root.destroy()
            if not p:
                return
            ok, msg = self.state.dsp.load_custom_ir_wav(Path(p))
            if ok:
                self._ir_label = Path(p).stem[:14]
                self._notify(f"Custom IR loaded: {Path(p).name}")
            else:
                self._notify(f"IR load failed: {msg}")
        except Exception as e:
            self._notify(f"IR dialog error: {e}")

    def _save_preset_dialog(self) -> None:
        try:
            import tkinter as tk
            from tkinter import filedialog
            out_dir = ROOT / "presets"
            out_dir.mkdir(parents=True, exist_ok=True)
            safe_name = "".join(c if c.isalnum() or c in "-_ " else "_" for c in self.state.current_preset.name).strip() or "preset"
            root = tk.Tk()
            root.withdraw()
            root.attributes("-topmost", True)
            p = filedialog.asksaveasfilename(
                title="Export GP-150 Preset JSON",
                initialdir=str(out_dir),
                initialfile=f"{safe_name}.gp150.json",
                defaultextension=".json",
                filetypes=[("GP-150 Preset JSON", "*.json"), ("All files", "*.*")],
            )
            root.destroy()
            if not p:
                return
            saved = self.state.save_preset_json(Path(p))
            self._notify(f"Exported preset: {saved.name}")
        except Exception as e:
            self._notify(f"Export failed: {e}")

    def _load_preset_dialog(self) -> None:
        try:
            import tkinter as tk
            from tkinter import filedialog
            out_dir = ROOT / "presets"
            out_dir.mkdir(parents=True, exist_ok=True)
            root = tk.Tk()
            root.withdraw()
            root.attributes("-topmost", True)
            p = filedialog.askopenfilename(
                title="Import GP-150 Preset JSON",
                initialdir=str(out_dir),
                filetypes=[("GP-150 Preset JSON", "*.json"), ("All files", "*.*")],
            )
            root.destroy()
            if not p:
                return
            pr = self.state.load_preset_json(Path(p))
            self.master_val = self.state.master_vol
            self.toe_wah = self.state.toe_wah
            self._notify(f"Imported preset: {pr.name}")
        except Exception as e:
            self._notify(f"Import failed: {e}")

    def close(self) -> None:
        if self._rec_active:
            try:
                self._toggle_recording()
            except Exception:
                pass
        if self._midi_port is not None:
            try:
                self._midi_port.close()
            except Exception:
                pass
            self._midi_port = None
        if self.audio_host is not None:
            try:
                self.audio_host.stop()
            except Exception:
                pass
            self.audio_host = None
        self.audio_status = "AUDIO: OFF"
        self.stop_ev.set()
        if self.mcu_proc.is_alive():
            self.mcu_proc.join(timeout=2.0)
            if self.mcu_proc.is_alive():
                self.mcu_proc.terminate()
        try:
            self.shm.close()
            self.shm.unlink()
        except Exception:
            pass
        pygame.quit()

    def _draw_knob(self, cx: int, cy: int, r: int, norm: float, label: str, val_txt: str, accent: Tuple[int, int, int]) -> pygame.Rect:
        pygame.draw.circle(self.screen, (14, 15, 20), (cx, cy + 3), r + 4)
        pygame.draw.circle(self.screen, (48, 52, 64), (cx, cy), r + 3)
        pygame.draw.circle(self.screen, (28, 30, 38), (cx, cy), r - 2)
        arc_rect = pygame.Rect(cx - r - 6, cy - r - 6, (r + 6) * 2, (r + 6) * 2)
        start_ang = math.radians(225)
        span = math.radians(270) * max(0.0, min(1.0, norm))
        pygame.draw.arc(self.screen, (62, 66, 80), arc_rect, math.radians(-45), math.radians(225), 3)
        if span > 0.02:
            pygame.draw.arc(self.screen, accent, arc_rect, start_ang - span, start_ang, 4)
        ang = math.radians(225 - 270 * max(0.0, min(1.0, norm)))
        pygame.draw.line(self.screen, (245, 248, 255), (cx, cy), (int(cx + math.cos(ang) * (r - 6)), int(cy - math.sin(ang) * (r - 6))), 3)
        pygame.draw.circle(self.screen, (20, 22, 28), (cx, cy), 4)
        lb = self.f_xs.render(label, True, (186, 194, 212))
        self.screen.blit(lb, (cx - lb.get_width() // 2, cy + r + 8))
        vl = self.f_xs.render(val_txt, True, accent)
        self.screen.blit(vl, (cx - vl.get_width() // 2, cy + r + 20))
        return pygame.Rect(cx - r - 8, cy - r - 8, (r + 8) * 2, (r + 8) * 2 + 24)

    def _draw_button(self, rect: pygame.Rect, label: str, active: bool = False, color: Tuple[int, int, int] = (36, 120, 252)) -> None:
        bg = (30, 52, 86) if active else (42, 46, 58)
        border = color if active else (72, 78, 96)
        pygame.draw.rect(self.screen, bg, rect, border_radius=6)
        pygame.draw.rect(self.screen, border, rect, 2, border_radius=6)
        led_col = color if active else (32, 36, 46)
        pygame.draw.rect(self.screen, led_col, (rect.x + 12, rect.y + 5, rect.w - 24, 4), border_radius=2)
        tx = self.f_xs.render(label, True, (240, 244, 252) if active else (188, 196, 214))
        self.screen.blit(tx, (rect.centerx - tx.get_width() // 2, rect.centery - tx.get_height() // 2 + 3))

    def _draw_footswitch(self, cx: int, cy: int, idx: int, label: str, sub: str, led_col: Tuple[int, int, int]) -> pygame.Rect:
        flashing = time.time() < self.fs_flash[idx]
        ring = (255, 255, 255) if flashing else led_col
        pygame.draw.circle(self.screen, (10, 12, 16), (cx, cy + 4), 32)
        pygame.draw.circle(self.screen, ring, (cx, cy), 30, 5)
        pygame.draw.circle(self.screen, (48, 52, 62), (cx, cy), 23)
        pygame.draw.circle(self.screen, (192, 200, 216), (cx, cy), 16)
        pygame.draw.circle(self.screen, (118, 126, 142), (cx, cy), 9)
        pygame.draw.circle(self.screen, (232, 238, 248), (cx - 3, cy - 3), 4)
        lb = self.f_sm.render(label, True, (236, 240, 250))
        self.screen.blit(lb, (cx - lb.get_width() // 2, cy - 48))
        sb = self.f_xs.render(sub, True, (152, 164, 186))
        self.screen.blit(sb, (cx - sb.get_width() // 2, cy + 35))
        return pygame.Rect(cx - 34, cy - 34, 68, 68)

    def render(self) -> None:
        self.hit_rects.clear()
        self.qk_rects.clear()
        self.knob_rects.clear()
        self.screen.fill((18, 20, 26))

        # Bezel + REAL LIVE 320x240 GP-150 LVGL v8 FRAMEBUFFER
        lcd = pygame.Rect(LCD_X, LCD_Y, LCD_W, LCD_H)
        pygame.draw.rect(self.screen, (8, 10, 14), lcd.inflate(14, 14), border_radius=12)
        pygame.draw.rect(self.screen, (52, 58, 74), lcd.inflate(14, 14), 2, border_radius=12)
        surf = pygame.surfarray.make_surface(np.transpose(self.fb_view, (1, 0, 2)))
        scaled = pygame.transform.scale(surf, (LCD_W, LCD_H))
        self.screen.blit(scaled, (LCD_X, LCD_Y))

        cur_fps = self.fps_history[-1] if self.fps_history else 0.0
        audio_lbl = self.audio_host.status_text if self.audio_host is not None else self.audio_status
        audio_col = (130, 210, 160) if (self.audio_host is not None and self.audio_host.is_running) else (
            (244, 166, 52) if "ERR" in audio_lbl else (150, 162, 182)
        )
        st_tx = self.f_xs.render(
            f"GP-150 {self.fw_info.version} | UI:{cur_fps:.0f} MCU:{self.mcu_fps.value:.0f} FPS | {audio_lbl} | "
            f"F9=REC | F12=Shot | I=IR | Ctrl+S/O=Preset",
            True, audio_col,
        )
        self.screen.blit(st_tx, (LCD_X, 15))

        rec_btn = pygame.Rect(804, 8, 92, 22)
        if self._rec_active:
            el = int(max(0.0, time.time() - self._rec_start_ts))
            rec_lbl = f"REC {el // 60:02d}:{el % 60:02d}"
        else:
            rec_lbl = "REC WAV"
        self._draw_button(rec_btn, rec_lbl, active=self._rec_active, color=(235, 58, 72))
        self.hit_rects.append((rec_btn, "BTN_REC", 0))

        ir_btn = pygame.Rect(904, 8, 138, 22)
        ir_lbl = f"IR: {self._ir_label}" if self._ir_label else "LOAD IR .WAV"
        self._draw_button(ir_btn, ir_lbl, active=bool(self._ir_label), color=(244, 166, 52))
        self.hit_rects.append((ir_btn, "BTN_IR", 0))

        in_mode_lbl = INPUT_MODE_LABELS.get(self.asio_input_mode, "AUTO")
        in_btn = pygame.Rect(1050, 8, 108, 22)
        self._draw_button(
            in_btn,
            f"IN: {in_mode_lbl}",
            active=(self.audio_host is not None and self.audio_host.is_running),
            color=(78, 242, 161),
        )
        self.hit_rects.append((in_btn, "BTN_IN_MODE", 0))

        # Right panel: controls
        rx = 804
        pygame.draw.rect(self.screen, (24, 27, 36), (rx, 38, 224, 594), border_radius=12)
        pygame.draw.rect(self.screen, (54, 60, 76), (rx, 38, 224, 594), 2, border_radius=12)
        self.screen.blit(self.f_big.render("VALETON GP-150", True, (244, 166, 52)), (rx + 18, 54))
        self.screen.blit(self.f_xs.render("REAL CORTEX-M7 LVGL v8", True, (152, 164, 186)), (rx + 18, 80))

        pr = self._draw_knob(rx + 66, 150, 30, self.para_val, "PARA (PUSH)", "WHEEL/R=CHAIN", (244, 166, 52))
        self.hit_rects.append((pr, "KNOB_PARA", 0))
        self.knob_rects.append((pr, "KNOB_PARA", 0))
        mr = self._draw_knob(rx + 162, 150, 30, self.master_val, "MASTER", f"{int(self.master_val*100)}", (78, 242, 161))
        self.hit_rects.append((mr, "KNOB_MASTER", 0))
        self.knob_rects.append((mr, "KNOB_MASTER", 0))

        for i in range(3):
            kr = self._draw_knob(rx + 42 + i * 70, 268, 22, self.knob_vals[i], f"K{i+1}", "WHEEL/DRAG", (36, 120, 252))
            self.hit_rects.append((kr, "KNOB_QK", i))
            self.qk_rects.append(kr)
            self.knob_rects.append((kr, "KNOB_QK", i))

        # Verified button IDs: CHAIN=4, EXIT=5, GLOBAL=2, DRUM=0 (L=toggle, R=menu), SAVE=3, TUNER=136
        btns = [
            ("CHAIN / EDIT", "BTN_CHAIN", (244, 166, 52)),
            ("EXIT / BACK", "BTN_EXIT", (160, 175, 200)),
            ("GLOBAL", "BTN_GLOBAL", (36, 120, 252)),
            ("DRUM (R=MENU)", "BTN_DRUM", (78, 242, 161)),
            ("SAVE", "BTN_SAVE", (220, 56, 72)),
            ("TUNER", "BTN_TUNER", (130, 100, 255)),
            ("MANAGE CHAIN", "BTN_MCHAIN", (244, 166, 52)),
            ("TEST DI", "BTN_TEST_DI", (78, 242, 161)),
        ]
        for i, (lb, kind, col) in enumerate(btns):
            c, r = i % 2, i // 2
            br = pygame.Rect(rx + 16 + c * 98, 356 + r * 54, 94, 44)
            is_act = (kind == "BTN_TEST_DI" and self.state.dsp.test_di) or kind == "BTN_CHAIN"
            self._draw_button(br, lb, active=is_act, color=col)
            self.hit_rects.append((br, kind, i))

        # FS1 & FS2 below LCD (exact firmware IDs 8 & 9)
        f1 = self._draw_footswitch(240, 678, 0, "FS1 (PREV)", "[", (36, 120, 252))
        f2 = self._draw_footswitch(560, 678, 1, "FS2 (NEXT)", "]", (36, 120, 252))
        self.hit_rects.append((f1, "FS", 0))
        self.hit_rects.append((f2, "FS", 1))

        # Expression Pedal on far right
        ped = pygame.Rect(1050, 114, 108, 518)
        pygame.draw.rect(self.screen, (14, 16, 22), ped, border_radius=12)
        pygame.draw.rect(self.screen, (68, 74, 92), ped, 2, border_radius=12)
        fh = int((ped.h - 24) * self.exp_val)
        pygame.draw.rect(self.screen, (244, 166, 52) if self.toe_wah else (36, 120, 252),
                         (ped.x + 12, ped.bottom - 12 - fh, ped.w - 24, fh), border_radius=8)
        pt_tx = self.f_sm.render(f"EXP {int(self.exp_val*100)}%", True, (245, 248, 255))
        self.screen.blit(pt_tx, (ped.centerx - pt_tx.get_width() // 2, ped.y - 24))
        self.hit_rects.append((ped, "EXP", 0))
        toe = pygame.Rect(1050, 650, 108, 46)
        self._draw_button(toe, "TOE: WAH" if self.toe_wah else "TOE: VOL", self.toe_wah, (244, 166, 52))
        self.hit_rects.append((toe, "TOE", 0))

        # Status toast overlay inside bottom of chassis
        if self._toast_msg and time.time() < self._toast_until:
            tsurf = self.f_sm.render(self._toast_msg, True, (245, 248, 255))
            tw = tsurf.get_width() + 24
            tx = LCD_X + (LCD_W - tw) // 2
            ty = LCD_Y + LCD_H - 42
            trect = pygame.Rect(tx, ty, tw, 28)
            pygame.draw.rect(self.screen, (18, 24, 34), trect, border_radius=8)
            pygame.draw.rect(self.screen, (78, 242, 161), trect, 2, border_radius=8)
            self.screen.blit(tsurf, (tx + 12, ty + 7))

    def _send_enc(self, enc_id: int, delta: int) -> None:
        if delta == 0:
            return
        step = 1 if delta > 0 else 0xFFFFFFFF
        for _ in range(min(abs(delta), 8)):
            self.cmd_q.put(("EVT", (3, enc_id, 0, step)))

    def _send_para(self, delta: int) -> None:
        # Exact firmware ID for PARA encoder is 0 (NOT 1!)
        if delta != 0:
            self.para_val = (self.para_val + 0.04 * delta) % 1.0
        self._send_enc(0, delta)

    def _send_qk(self, idx: int, delta: int) -> None:
        if delta == 0:
            return
        self.knob_vals[idx] = max(0.0, min(1.0, self.knob_vals[idx] + 0.04 * delta))
        # Exact firmware event for Quick Knobs K1..K3 is type=3, id=1..3
        self._send_enc(1 + idx, delta)

    def handle_click(self, pos: Tuple[int, int], button: int) -> None:
        for rect, kind, arg in reversed(self.hit_rects):
            if not rect.collidepoint(pos):
                continue
            if kind == "KNOB_PARA":
                if button == 1:
                    self.drag_target = ("PARA", 0)
                    self.drag_last_xy = pos
                    self.drag_step_accum = 0.0
                    self.drag_move_dist = 0
                    self.drag_moved = False
                else:
                    # Right click on PARA = PARA LONG PRESS (Manage effect chain!)
                    self.cmd_q.put(("EVT", (2, 10, 4, 0)))
            elif kind == "KNOB_QK":
                idx = int(arg)
                if button == 1:
                    self.drag_target = ("QK", idx)
                    self.drag_last_xy = pos
                    self.drag_step_accum = 0.0
                    self.drag_move_dist = 0
                    self.drag_moved = False
            elif kind == "KNOB_MASTER":
                if button == 1:
                    self.drag_target = ("MASTER", 0)
                    self.drag_last_xy = pos
                    self.drag_step_accum = 0.0
            elif kind == "EXP":
                self.drag_target = ("EXP", 0)
                self.exp_val = max(0.0, min(1.0, 1.0 - (pos[1] - 114) / 518.0))
                self.state.set_exp(self.exp_val)
                self.cmd_q.put(("EVT", (4, 0, 0, int(self.exp_val * 255))))
            elif kind == "TOE":
                self.toe_wah = not self.toe_wah
                self.state.set_toe_wah(self.toe_wah)
            elif kind == "BTN_TEST_DI":
                self.state.dsp.test_di = not self.state.dsp.test_di
            elif kind == "BTN_IN_MODE":
                self._cycle_input_mode(1 if button == 1 else -1)
            elif kind == "BTN_REC":
                self._toggle_recording()
            elif kind == "BTN_IR":
                self._load_custom_ir_dialog()
            elif kind == "BTN_CHAIN":
                self.cmd_q.put(("EVT", (2, 4, 3, 0)))
            elif kind == "BTN_EXIT":
                self.cmd_q.put(("EVT", (2, 5, 3, 0)))
            elif kind == "BTN_GLOBAL":
                self.cmd_q.put(("EVT", (2, 2, 3, 0)))
            elif kind == "BTN_DRUM":
                self.cmd_q.put(("EVT", (2, 0, 3 if button == 1 else 4, 0)))
            elif kind == "BTN_SAVE":
                self.cmd_q.put(("EVT", (2, 3, 3, 0)))
            elif kind == "BTN_TUNER":
                self.cmd_q.put(("CLICK", (136,)))
            elif kind == "BTN_MCHAIN":
                self.cmd_q.put(("EVT", (2, 10, 4, 0)))
            elif kind == "FS":
                self.fs_flash[arg] = time.time() + 0.18
                self.state.select_preset(self.state.preset_idx + (-1 if arg == 0 else 1))
                self.cmd_q.put(("CLICK", (8 + arg,)))
            return

    def handle_drag(self, pos: Tuple[int, int]) -> None:
        if not self.drag_target:
            return
        kind, arg = self.drag_target
        dx = pos[0] - self.drag_last_xy[0]
        dy = pos[1] - self.drag_last_xy[1]
        self.drag_last_xy = pos
        shift = bool(pygame.key.get_mods() & pygame.KMOD_SHIFT)
        if kind == "EXP":
            self.exp_val = max(0.0, min(1.0, 1.0 - (pos[1] - 114) / 518.0))
            self.state.set_exp(self.exp_val)
            self.cmd_q.put(("EVT", (4, 0, 0, int(self.exp_val * 255))))
        elif kind == "MASTER":
            delta = (dx - dy) / (280.0 if shift else 140.0)
            self.master_val = max(0.0, min(1.0, self.master_val + delta))
            self.state.set_master_vol(self.master_val)
        elif kind in ("QK", "PARA"):
            self.drag_move_dist += abs(dx) + abs(dy)
            if self.drag_move_dist > 4:
                self.drag_moved = True
            self.drag_step_accum += (dx - dy) / (24.0 if shift else 10.0)
            steps = int(self.drag_step_accum)
            if steps != 0:
                self.drag_step_accum -= steps
                self.drag_moved = True
                if kind == "QK":
                    self._send_qk(int(arg), steps)
                else:
                    self._send_para(steps)

    def handle_release(self) -> None:
        if self.drag_target and not self.drag_moved:
            kind, _arg = self.drag_target
            if kind == "PARA":
                # Short click on PARA = PARA PUSH (enter Chain / select module / param page)
                self.cmd_q.put(("EVT", (2, 10, 3, 0)))
        self.drag_target = None
        self.drag_step_accum = 0.0
        self.drag_move_dist = 0
        self.drag_moved = False

    def handle_wheel(self, y: int) -> None:
        if y == 0:
            return
        mx, my = pygame.mouse.get_pos()
        shift = bool(pygame.key.get_mods() & pygame.KMOD_SHIFT)
        for r, kind, idx in reversed(self.knob_rects):
            if not r.collidepoint((mx, my)):
                continue
            if kind == "KNOB_QK":
                self._send_qk(idx, y)
            elif kind == "KNOB_PARA":
                self._send_para(y)
            elif kind == "KNOB_MASTER":
                step = (0.01 if shift else 0.04) * y
                self.master_val = max(0.0, min(1.0, self.master_val + step))
                self.state.set_master_vol(self.master_val)
            return
        self._send_para(y)

    def run(self, smoke_out: Optional[Path] = None, smoke_edit: Optional[Path] = None) -> int:
        running = True
        frames = 0
        t0 = time.time()
        try:
            while running:
                for ev in pygame.event.get():
                    if ev.type == pygame.QUIT:
                        running = False
                    elif ev.type == pygame.KEYDOWN:
                        mods = pygame.key.get_mods()
                        if ev.key == pygame.K_q and (mods & pygame.KMOD_CTRL):
                            running = False
                        elif ev.key in (pygame.K_ESCAPE, pygame.K_BACKSPACE):
                            self.cmd_q.put(("EVT", (2, 5, 3, 0)))
                        elif ev.key == pygame.K_LEFT:
                            self._send_para(-1)
                        elif ev.key == pygame.K_RIGHT:
                            self._send_para(1)
                        elif ev.key == pygame.K_RETURN:
                            self.cmd_q.put(("EVT", (2, 10, 3, 0)))
                        elif ev.key == pygame.K_LEFTBRACKET:
                            self.fs_flash[0] = time.time() + 0.18
                            self.state.select_preset(self.state.preset_idx - 1)
                            self.cmd_q.put(("CLICK", (8,)))
                        elif ev.key == pygame.K_RIGHTBRACKET:
                            self.fs_flash[1] = time.time() + 0.18
                            self.state.select_preset(self.state.preset_idx + 1)
                            self.cmd_q.put(("CLICK", (9,)))
                        elif ev.key == pygame.K_d:
                            self.state.dsp.test_di = not self.state.dsp.test_di
                        elif ev.key == pygame.K_F9:
                            self._toggle_recording()
                        elif ev.key == pygame.K_F12:
                            self._save_screenshot(full_chassis=bool(mods & pygame.KMOD_SHIFT))
                        elif ev.key == pygame.K_i:
                            self._load_custom_ir_dialog()
                        elif ev.key == pygame.K_s and (mods & pygame.KMOD_CTRL):
                            self._save_preset_dialog()
                        elif ev.key == pygame.K_o and (mods & pygame.KMOD_CTRL):
                            self._load_preset_dialog()
                    elif ev.type == pygame.MOUSEBUTTONDOWN and ev.button in (1, 3):
                        self.handle_click(ev.pos, ev.button)
                    elif ev.type == pygame.MOUSEMOTION:
                        self.handle_drag(ev.pos)
                    elif ev.type == pygame.MOUSEBUTTONUP and ev.button in (1, 3):
                        self.handle_release()
                    elif ev.type == pygame.MOUSEWHEEL:
                        self.handle_wheel(ev.y)

                self.render()
                pygame.display.flip()
                dt = self.clock.tick(60)
                if dt > 0:
                    self.fps_history.append(1000.0 / dt)
                frames += 1

                if smoke_out and frames == 30:
                    smoke_out.parent.mkdir(parents=True, exist_ok=True)
                    pygame.image.save(self.screen, str(smoke_out))
                    print(f"[gp150-host] Saved LIVE native LVGL screenshot -> {smoke_out} (ui_fps={frames/(time.time()-t0):.1f}, mcu_fps={self.mcu_fps.value:.1f})")
                    if not smoke_edit:
                        break
                if smoke_edit and frames == 42:
                    # Enter Chain (id=4, state=3)
                    self.cmd_q.put(("EVT", (2, 4, 3, 0)))
                if smoke_edit and frames == 56:
                    # Scroll PARA onto NR module
                    self._send_para(1)
                if smoke_edit and frames == 68:
                    # Push PARA to select NR parameters
                    self.cmd_q.put(("EVT", (2, 10, 3, 0)))
                if smoke_edit and frames == 80:
                    # Turn K1 to verify live parameter edit
                    self._send_qk(0, 1)
                if smoke_edit and frames == 96:
                    self.render()
                    pygame.display.flip()
                    smoke_edit.parent.mkdir(parents=True, exist_ok=True)
                    pygame.image.save(self.screen, str(smoke_edit))
                    print(f"[gp150-host] Saved FX EDIT screenshot -> {smoke_edit} (ui_fps={frames/(time.time()-t0):.1f}, mcu_fps={self.mcu_fps.value:.1f})")
                    break
            return 0
        finally:
            self.close()


def _pick_firmware_dialog() -> Optional[Path]:
    try:
        import tkinter as tk
        from tkinter import filedialog
        root = tk.Tk()
        root.withdraw()
        root.attributes("-topmost", True)
        p = filedialog.askopenfilename(
            title="Select Valeton GP-150 Firmware (.bin)",
            filetypes=[("HTFW Firmware", "*.bin"), ("All files", "*.*")],
        )
        root.destroy()
        return Path(p) if p else None
    except Exception:
        return None


def main() -> int:
    ap = argparse.ArgumentParser(description="Valeton GP-150 REAL Live RT1064 LVGL v8 Emulator")
    ap.add_argument("--fw", type=Path, default=None)
    ap.add_argument("--audio", choices=("auto", "asio", "wasapi"), default="auto")
    ap.add_argument("--asio", action="store_true", help="Legacy alias for --audio asio")
    ap.add_argument("--asio-driver", type=str, default="")
    ap.add_argument("--asio-input-mode", type=int, choices=(0, 1, 2, 3), default=0)
    ap.add_argument("--list-asio", action="store_true", help="List available ASIO drivers and exit")
    ap.add_argument("--midi-in", type=str, default="", help="Optional USB-MIDI input port name (or 'auto')")
    ap.add_argument("--wasapi-in", type=int, default=None)
    ap.add_argument("--wasapi-out", type=int, default=None)
    ap.add_argument("--test-di", action="store_true")
    ap.add_argument("--smoke-out", type=Path, default=None)
    ap.add_argument("--smoke-edit", type=Path, default=None)
    args = ap.parse_args()
    if args.list_asio:
        drivers = list_asio_drivers()
        if drivers:
            for d in drivers:
                print(d)
        else:
            print("(no ASIO drivers detected)")
        return 0
    is_smoke = bool(args.smoke_out or args.smoke_edit)
    fw_path = args.fw or discover_firmware(ROOT)
    if (fw_path is None or not Path(fw_path).is_file()) and not is_smoke:
        picked = _pick_firmware_dialog()
        if picked is None:
            print(
                f"No GP-150 firmware selected. Place GP-150 Firmware V1.1.1.bin into {ROOT / 'firmware'} "
                "or pass --fw <path.bin>.",
                file=sys.stderr,
            )
            return 1
        fw_path = picked
    audio_mode = "asio" if args.asio else args.audio
    enable_audio = not is_smoke
    host = GP150Host(
        fw_path=fw_path,
        audio_mode=audio_mode,
        asio_driver=args.asio_driver,
        asio_input_mode=args.asio_input_mode,
        wasapi_in=args.wasapi_in,
        wasapi_out=args.wasapi_out,
        test_di=args.test_di,
        enable_audio=enable_audio,
        midi_in=args.midi_in,
    )
    return host.run(smoke_out=args.smoke_out, smoke_edit=args.smoke_edit)


if __name__ == "__main__":
    mp.freeze_support()
    raise SystemExit(main())
