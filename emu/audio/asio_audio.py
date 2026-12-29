#!/usr/bin/env python3
"""Universal Native Steinberg ASIO 2.3 COM + WASAPI Audio Host for EMU DECK.

Provides true zero-overhead Windows x64 COM ASIO support (via universal_asio.dll)
for all Python-based emulators (NUX MG-50Li, BOSS GT-1000, Valeton GP-200/GP-150),
plus proper split-device WASAPI fallback (handling Behringer's separate IN/OUT
WASAPI endpoints) and input channel routing:
  0 = Auto (detect active channel)
  1 = IN 1 (Left mono -> stereo)
  2 = IN 2 (Right mono -> stereo)
  3 = Stereo (1+2)

Usage:
  python asio_audio.py --self-test
"""

from __future__ import annotations

import argparse
import ctypes
import sys
import threading
import time
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np

try:
    import sounddevice as sd
except Exception:
    sd = None  # type: ignore

AUDIO_DIR = Path(__file__).resolve().parent
DLL_PATH = AUDIO_DIR / "universal_asio.dll"

INPUT_MODE_LABELS = {
    0: "AUTO",
    1: "IN1",
    2: "IN2",
    3: "ST",
}

UASIO_CB = ctypes.CFUNCTYPE(
    None,
    ctypes.POINTER(ctypes.c_float),
    ctypes.POINTER(ctypes.c_float),
    ctypes.c_int,
    ctypes.c_void_p,
)

_lib_lock = threading.Lock()
_lib_cache: Optional[ctypes.CDLL] = None
_lib_err: str = ""


def _load_lib() -> Optional[ctypes.CDLL]:
    global _lib_cache, _lib_err
    with _lib_lock:
        if _lib_cache is not None:
            return _lib_cache
        if sys.platform != "win32":
            _lib_err = "ASIO is Windows-only"
            return None
        cand = DLL_PATH
        if not cand.is_file():
            alt = AUDIO_DIR / "build" / "Release" / "universal_asio.dll"
            if alt.is_file():
                cand = alt
            else:
                _lib_err = f"Missing {DLL_PATH}"
                return None
        try:
            lib = ctypes.CDLL(str(cand))
            lib.uasio_get_driver_count.argtypes = []
            lib.uasio_get_driver_count.restype = ctypes.c_int

            lib.uasio_get_driver_name.argtypes = [ctypes.c_int, ctypes.c_char_p, ctypes.c_int]
            lib.uasio_get_driver_name.restype = ctypes.c_int

            lib.uasio_start.argtypes = [
                ctypes.c_char_p,
                ctypes.c_int,
                UASIO_CB,
                ctypes.c_void_p,
                ctypes.c_char_p,
                ctypes.c_int,
            ]
            lib.uasio_start.restype = ctypes.c_int

            lib.uasio_stop.argtypes = []
            lib.uasio_stop.restype = None

            lib.uasio_is_running.argtypes = []
            lib.uasio_is_running.restype = ctypes.c_int

            lib.uasio_open_control_panel.argtypes = []
            lib.uasio_open_control_panel.restype = ctypes.c_int

            lib.uasio_open_control_panel_for_driver.argtypes = [
                ctypes.c_char_p,
                ctypes.c_char_p,
                ctypes.c_int,
            ]
            lib.uasio_open_control_panel_for_driver.restype = ctypes.c_int

            lib.uasio_get_info.argtypes = [
                ctypes.c_char_p,
                ctypes.c_int,
                ctypes.POINTER(ctypes.c_double),
                ctypes.POINTER(ctypes.c_int),
                ctypes.POINTER(ctypes.c_int),
                ctypes.POINTER(ctypes.c_int),
                ctypes.POINTER(ctypes.c_int),
                ctypes.POINTER(ctypes.c_int),
            ]
            lib.uasio_get_info.restype = ctypes.c_int

            lib.uasio_set_input_mode.argtypes = [ctypes.c_int]
            lib.uasio_set_input_mode.restype = None

            lib.uasio_get_meters.argtypes = [
                ctypes.POINTER(ctypes.c_float),
                ctypes.POINTER(ctypes.c_float),
                ctypes.POINTER(ctypes.c_float),
                ctypes.POINTER(ctypes.c_float),
            ]
            lib.uasio_get_meters.restype = None

            _lib_cache = lib
            _lib_err = ""
            return lib
        except Exception as exc:
            _lib_err = str(exc)
            return None


def list_asio_drivers() -> List[str]:
    lib = _load_lib()
    if lib is None:
        return []
    n = int(lib.uasio_get_driver_count())
    out: List[str] = []
    buf = ctypes.create_string_buffer(256)
    for i in range(n):
        if lib.uasio_get_driver_name(i, buf, 256):
            out.append(buf.value.decode("utf-8", errors="replace"))
    return out


def list_wasapi_devices() -> Dict[str, List[Dict[str, Any]]]:
    ins: List[Dict[str, Any]] = []
    outs: List[Dict[str, Any]] = []
    if sd is None:
        return {"inputs": ins, "outputs": outs}
    try:
        hostapis = sd.query_hostapis()
        devs = sd.query_devices()
        for idx, d in enumerate(devs):
            api_name = hostapis[d["hostapi"]]["name"]
            entry = {
                "id": int(idx),
                "name": str(d["name"]),
                "hostapi": str(api_name),
                "max_in": int(d.get("max_input_channels", 0)),
                "max_out": int(d.get("max_output_channels", 0)),
                "default_sr": float(d.get("default_samplerate", 48000.0)),
            }
            if entry["max_in"] > 0:
                ins.append(entry)
            if entry["max_out"] > 0:
                outs.append(entry)
    except Exception:
        pass
    return {"inputs": ins, "outputs": outs}


def open_asio_control_panel(driver_name: str = "") -> Tuple[bool, str]:
    lib = _load_lib()
    if lib is None:
        return False, _lib_err or "universal_asio.dll unavailable"
    err = ctypes.create_string_buffer(512)
    drv_b = driver_name.encode("utf-8") if driver_name else b""
    ok = bool(lib.uasio_open_control_panel_for_driver(drv_b, err, 512))
    if not ok:
        return False, err.value.decode("utf-8", errors="replace") or "Failed to open ASIO panel"
    return True, f"Opened ASIO Control Panel: {driver_name or 'default'}"


def _pick_wasapi_pair(wasapi_in: Optional[int], wasapi_out: Optional[int]) -> Tuple[Optional[int], Optional[int]]:
    if sd is None:
        return None, None
    devs = list_wasapi_devices()
    in_idx = wasapi_in
    out_idx = wasapi_out

    def find_best(items: List[Dict[str, Any]]) -> Optional[int]:
        for kw in ("behringer", "umc", "usb audio"):
            for api_kw in ("wasapi", "wdm-ks", "directsound", "mme"):
                for d in items:
                    if kw in d["name"].lower() and api_kw in d["hostapi"].lower():
                        return d["id"]
        for api_kw in ("wasapi", "directsound", "mme"):
            for d in items:
                if api_kw in d["hostapi"].lower():
                    return d["id"]
        return items[0]["id"] if items else None

    if in_idx is None:
        in_idx = find_best(devs["inputs"])
    if out_idx is None:
        out_idx = find_best(devs["outputs"])
    return in_idx, out_idx


def _apply_input_mode(in_stereo: np.ndarray, mode: int, auto_env: List[float]) -> np.ndarray:
    out = np.array(in_stereo, dtype=np.float32, copy=True)
    if out.ndim == 1:
        out = np.column_stack([out, out])
    if out.shape[1] == 1:
        return np.column_stack([out[:, 0], out[:, 0]])
    if mode == 1:
        out[:, 1] = out[:, 0]
    elif mode == 2:
        out[:, 0] = out[:, 1]
    elif mode == 0:
        ml = float(np.max(np.abs(out[:, 0]))) if out.size else 0.0
        mr = float(np.max(np.abs(out[:, 1]))) if out.size else 0.0
        auto_env[0] = max(ml, auto_env[0] * 0.995)
        auto_env[1] = max(mr, auto_env[1] * 0.995)
        if auto_env[0] >= 1e-4 and auto_env[1] < 1e-4:
            out[:, 1] = out[:, 0]
        elif auto_env[1] >= 1e-4 and auto_env[0] < 1e-4:
            out[:, 0] = out[:, 1]
    return out


class UniversalAudioHost:
    """Unified ASIO (native COM DLL) + WASAPI (split IN/OUT safe) audio host.

    `process_fn(in_stereo_f32) -> out_stereo_f32` receives shape `(N, 2)` float32
    already routed according to `input_mode` (0=Auto, 1=IN1, 2=IN2, 3=Stereo).
    """

    def __init__(
        self,
        process_fn: Callable[[np.ndarray], np.ndarray],
        sample_rate: int = 48000,
        block_size: int = 128,
        audio_mode: str = "auto",
        asio_driver: str = "",
        input_mode: int = 0,
        wasapi_in: Optional[int] = None,
        wasapi_out: Optional[int] = None,
    ) -> None:
        self._process_fn = process_fn
        self.sample_rate = int(sample_rate)
        self.block_size = int(block_size)
        self.audio_mode = (audio_mode or "auto").lower()
        self.asio_driver = str(asio_driver or "")
        self.input_mode = max(0, min(3, int(input_mode)))
        self.wasapi_in = wasapi_in
        self.wasapi_out = wasapi_out

        self._backend: str = "stopped"
        self._status_text: str = "AUDIO: OFF"
        self._active_driver: str = ""
        self._active_sr: float = float(sample_rate)
        self._active_buf: int = int(block_size)
        self._running = False
        self._asio_cb_ref: Optional[UASIO_CB] = None
        self._sd_stream: Any = None
        self._auto_env = [0.0, 0.0]
        self._meters = {"in_l": 0.0, "in_r": 0.0, "out_l": 0.0, "out_r": 0.0}
        self._callback_count = 0

    @property
    def backend(self) -> str:
        return self._backend

    @property
    def is_running(self) -> bool:
        return self._running

    @property
    def status_text(self) -> str:
        return self._status_text

    @property
    def active_sample_rate(self) -> float:
        return self._active_sr

    @property
    def active_buffer_size(self) -> int:
        return self._active_buf

    @property
    def callback_count(self) -> int:
        return self._callback_count

    def _update_meters(self, inp: np.ndarray, out: np.ndarray) -> None:
        pil = float(np.max(np.abs(inp[:, 0]))) if inp.size else 0.0
        pir = float(np.max(np.abs(inp[:, 1]))) if inp.size else 0.0
        pol = float(np.max(np.abs(out[:, 0]))) if out.size else 0.0
        por = float(np.max(np.abs(out[:, 1]))) if out.size else 0.0
        m = self._meters
        m["in_l"] = max(pil, m["in_l"] * 0.88)
        m["in_r"] = max(pir, m["in_r"] * 0.88)
        m["out_l"] = max(pol, m["out_l"] * 0.88)
        m["out_r"] = max(por, m["out_r"] * 0.88)

    def _make_asio_cb(self) -> UASIO_CB:
        def _cb(in_ptr, out_ptr, num_frames, _user_data):  # type: ignore[no-untyped-def]
            n = int(num_frames)
            if n <= 0:
                return
            try:
                in_arr = np.ctypeslib.as_array(in_ptr, shape=(n, 2))
                out_arr = np.ctypeslib.as_array(out_ptr, shape=(n, 2))
                res = self._process_fn(in_arr)
                if res is None:
                    out_arr[:] = 0.0
                else:
                    r = np.asarray(res, dtype=np.float32)
                    if r.ndim == 1:
                        out_arr[:, 0] = r[:n]
                        out_arr[:, 1] = r[:n]
                    elif r.shape[0] >= n and r.shape[1] >= 2:
                        np.copyto(out_arr, r[:n, :2])
                    elif r.shape[0] >= n and r.shape[1] == 1:
                        out_arr[:, 0] = r[:n, 0]
                        out_arr[:, 1] = r[:n, 0]
                    else:
                        out_arr[:] = 0.0
                np.clip(out_arr, -1.0, 1.0, out=out_arr)
                self._callback_count += 1
            except Exception:
                try:
                    out_arr = np.ctypeslib.as_array(out_ptr, shape=(n, 2))
                    out_arr[:] = 0.0
                except Exception:
                    pass

        return UASIO_CB(_cb)

    def _start_asio(self) -> Tuple[bool, str]:
        lib = _load_lib()
        if lib is None:
            return False, _lib_err or "universal_asio.dll not available"
        if not list_asio_drivers():
            return False, "No 64-bit ASIO drivers found"
        self._asio_cb_ref = self._make_asio_cb()
        err = ctypes.create_string_buffer(512)
        drv_b = self.asio_driver.encode("utf-8") if self.asio_driver else b""
        self._callback_count = 0
        ok = bool(lib.uasio_start(drv_b, self.input_mode, self._asio_cb_ref, None, err, 512))
        if not ok:
            self._asio_cb_ref = None
            return False, err.value.decode("utf-8", errors="replace") or "ASIO start failed"

        nbuf = ctypes.create_string_buffer(256)
        sr = ctypes.c_double(0.0)
        bsz = ctypes.c_int(0)
        ilat = ctypes.c_int(0)
        olat = ctypes.c_int(0)
        ich = ctypes.c_int(0)
        och = ctypes.c_int(0)
        lib.uasio_get_info(
            nbuf, 256, ctypes.byref(sr), ctypes.byref(bsz),
            ctypes.byref(ilat), ctypes.byref(olat),
            ctypes.byref(ich), ctypes.byref(och),
        )
        self._active_driver = nbuf.value.decode("utf-8", errors="replace")
        self._active_sr = float(sr.value or self.sample_rate)
        self._active_buf = int(bsz.value or self.block_size)
        self._backend = "asio"
        self._running = True
        ml = INPUT_MODE_LABELS.get(self.input_mode, "AUTO")
        self._status_text = f"ASIO: {self._active_driver} @ {int(self._active_sr)//1000}k/{self._active_buf} | {ml}"
        return True, self._status_text

    def _start_wasapi(self) -> Tuple[bool, str]:
        if sd is None:
            return False, "sounddevice not installed"
        in_idx, out_idx = _pick_wasapi_pair(self.wasapi_in, self.wasapi_out)
        if in_idx is None and out_idx is None:
            return False, "No audio devices available"

        def _sd_cb(indata, outdata, frames, _time_info, _status):  # type: ignore[no-untyped-def]
            try:
                routed = _apply_input_mode(indata, self.input_mode, self._auto_env)
                res = self._process_fn(routed)
                if res is None:
                    outdata[:] = 0.0
                else:
                    r = np.asarray(res, dtype=np.float32)
                    if r.ndim == 1:
                        outdata[:, 0] = r[:frames]
                        outdata[:, 1] = r[:frames]
                    elif r.shape[0] >= frames and r.shape[1] >= 2:
                        outdata[:, :2] = r[:frames, :2]
                    elif r.shape[0] >= frames and r.shape[1] == 1:
                        outdata[:, 0] = r[:frames, 0]
                        outdata[:, 1] = r[:frames, 0]
                    else:
                        outdata[:] = 0.0
                np.clip(outdata, -1.0, 1.0, out=outdata)
                self._update_meters(routed, outdata)
                self._callback_count += 1
            except Exception:
                outdata[:] = 0.0

        last_err = ""
        sr_cands = [self.sample_rate] + ([44100] if self.sample_rate != 44100 else [48000])
        for sr in sr_cands:
            try:
                if in_idx is not None and out_idx is not None:
                    st = sd.Stream(
                        device=(in_idx, out_idx),
                        samplerate=sr,
                        blocksize=self.block_size,
                        channels=(2, 2),
                        dtype="float32",
                        callback=_sd_cb,
                    )
                else:
                    dev_out = out_idx
                    st = sd.OutputStream(
                        device=dev_out,
                        samplerate=sr,
                        blocksize=self.block_size,
                        channels=2,
                        dtype="float32",
                        callback=lambda outdata, frames, ti, st_: _sd_cb(
                            np.zeros((frames, 2), dtype=np.float32), outdata, frames, ti, st_
                        ),
                    )
                st.start()
                self._sd_stream = st
                self._active_sr = float(sr)
                self._active_buf = self.block_size
                dev_info = sd.query_devices(out_idx if out_idx is not None else in_idx)
                self._active_driver = str(dev_info.get("name", "WASAPI"))[:28]
                self._backend = "wasapi"
                self._running = True
                ml = INPUT_MODE_LABELS.get(self.input_mode, "AUTO")
                self._status_text = f"WASAPI: {self._active_driver} @ {int(sr)//1000}k/{self.block_size} | {ml}"
                return True, self._status_text
            except Exception as exc:
                last_err = str(exc)
        return False, f"WASAPI failed: {last_err}"

    def start(self) -> Tuple[bool, str]:
        self.stop()
        if self.audio_mode == "asio":
            ok, msg = self._start_asio()
            if ok:
                return True, msg
            # Graceful fallback to WASAPI if ASIO busy/unplugged, preserving error info
            wok, wmsg = self._start_wasapi()
            if wok:
                self._status_text = f"{wmsg} (ASIO err: {msg[:32]})"
                return True, self._status_text
            self._status_text = f"AUDIO ERR: {msg}"
            return False, msg

        if self.audio_mode == "auto":
            if list_asio_drivers():
                ok, msg = self._start_asio()
                if ok:
                    return True, msg
            ok, msg = self._start_wasapi()
            if ok:
                return True, msg
            self._status_text = f"AUDIO ERR: {msg}"
            return False, msg

        # explicit wasapi
        ok, msg = self._start_wasapi()
        if not ok:
            self._status_text = f"AUDIO ERR: {msg}"
        return ok, msg

    def stop(self) -> None:
        if self._backend == "asio":
            lib = _load_lib()
            if lib is not None:
                try:
                    lib.uasio_stop()
                except Exception:
                    pass
            self._asio_cb_ref = None
        if self._sd_stream is not None:
            try:
                self._sd_stream.stop()
                self._sd_stream.close()
            except Exception:
                pass
            self._sd_stream = None
        self._running = False
        self._backend = "stopped"
        self._status_text = "AUDIO: OFF"

    def set_input_mode(self, mode: int) -> None:
        self.input_mode = max(0, min(3, int(mode)))
        if self._backend == "asio":
            lib = _load_lib()
            if lib is not None:
                lib.uasio_set_input_mode(self.input_mode)
        ml = INPUT_MODE_LABELS.get(self.input_mode, "AUTO")
        if self._running:
            prefix = "ASIO" if self._backend == "asio" else "WASAPI"
            self._status_text = f"{prefix}: {self._active_driver} @ {int(self._active_sr)//1000}k/{self._active_buf} | {ml}"

    def get_meters(self) -> Dict[str, float]:
        if self._backend == "asio":
            lib = _load_lib()
            if lib is not None:
                il = ctypes.c_float(0.0)
                ir = ctypes.c_float(0.0)
                ol = ctypes.c_float(0.0)
                or_ = ctypes.c_float(0.0)
                lib.uasio_get_meters(
                    ctypes.byref(il), ctypes.byref(ir),
                    ctypes.byref(ol), ctypes.byref(or_),
                )
                return {
                    "in_l": float(il.value),
                    "in_r": float(ir.value),
                    "out_l": float(ol.value),
                    "out_r": float(or_.value),
                }
        return dict(self._meters)


def _run_self_test() -> int:
    drvs = list_asio_drivers()
    print(f"[asio-selftest] ASIO drivers: {drvs}")
    assert drvs, f"No ASIO drivers found (err={_lib_err})"

    def silence_cb(in_st: np.ndarray) -> np.ndarray:
        return np.zeros_like(in_st)

    host = UniversalAudioHost(
        process_fn=silence_cb,
        audio_mode="asio",
        asio_driver=drvs[0],
        input_mode=2,
    )
    ok, msg = host.start()
    print(f"[asio-selftest] start() -> ok={ok} | {msg}")
    assert ok, f"ASIO start failed: {msg}"
    try:
        time.sleep(0.4)
        cb_cnt = host.callback_count
        meters = host.get_meters()
        print(
            f"[asio-selftest] backend={host.backend} | sr={host.active_sample_rate} | "
            f"buf={host.active_buffer_size} | callbacks={cb_cnt} | meters={meters}"
        )
        assert host.backend == "asio", f"Expected native ASIO backend, got {host.backend}"
        assert cb_cnt > 0, "Expected > 0 ASIO callbacks in 0.4s"
    finally:
        host.stop()
    print("[asio-selftest] PASS")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Universal ASIO/WASAPI Audio Bridge")
    ap.add_argument("--self-test", action="store_true")
    args = ap.parse_args()
    if args.self_test:
        return _run_self_test()
    print("ASIO drivers:", list_asio_drivers())
    devs = list_wasapi_devices()
    print(f"WASAPI/PortAudio inputs={len(devs['inputs'])}, outputs={len(devs['outputs'])}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
