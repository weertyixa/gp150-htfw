"""Python ctypes wrapper for the native Ampero II / II Stage C++ DSP engine (ampero2_dsp.dll)."""

from __future__ import annotations

import ctypes
import math
import os
import struct
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

import numpy as np

AMPERO_NUM_SLOTS = 12
AMPERO_MAX_PARAMS = 25
AMPERO_BLOCK_SIZE = 32

# Routing modes matching dsp_api.h
ROUTE_SERIES = 0
ROUTE_PARALLEL_AB = 1
ROUTE_SPLIT_A_B = 2
ROUTE_MIX = 3

# Looper actions matching dsp_api.h
LOOPER_STOP = 0
LOOPER_RECORD = 1
LOOPER_PLAY = 2
LOOPER_OVERDUB = 3
LOOPER_CLEAR = 4
LOOPER_UNDO = 5


def _default_dll_path() -> Path:
    here = Path(__file__).resolve().parent
    candidates = [
        here / "build" / "Release" / "ampero2_dsp.dll",
        here / "build" / "ampero2_dsp.dll",
        here / "ampero2_dsp.dll",
        here / "build" / "libampero2_dsp.so",
        here / "build" / "libampero2_dsp.dylib",
    ]
    for c in candidates:
        if c.exists():
            return c
    return candidates[0]


def _default_assets_dir() -> Path:
    return Path(__file__).resolve().parent / "assets"


def _parse_eff_id(val: Any) -> int:
    if val is None:
        return 0xFFFFFFFF
    if isinstance(val, int):
        return val & 0xFFFFFFFF
    if isinstance(val, str):
        s = val.strip()
        if not s:
            return 0xFFFFFFFF
        return int(s, 0) & 0xFFFFFFFF
    return 0xFFFFFFFF


class AmperoDSPEngine:
    """High-level Python interface to ampero2_dsp.dll."""

    def __init__(
        self,
        sample_rate: float = 48000.0,
        assets_dir: Optional[Union[str, Path]] = None,
        dll_path: Optional[Union[str, Path]] = None,
    ) -> None:
        self._dll_path = Path(dll_path) if dll_path else _default_dll_path()
        if not self._dll_path.exists():
            raise FileNotFoundError(f"Native DSP library not found: {self._dll_path}")

        self._assets_dir = Path(assets_dir) if assets_dir else _default_assets_dir()
        self._lib = ctypes.CDLL(str(self._dll_path))
        self._bind_signatures()

        self._sample_rate = float(sample_rate)
        self._ipc_slot_sigs: List[Optional[Tuple[int, int, int]]] = [None] * AMPERO_NUM_SLOTS
        self._ipc_split_mode: int = 6
        self._ipc_split_flag: int = 0
        self._ipc_mix_mode: int = -1
        self._ipc_mix_a: float = 1.0
        self._ipc_mix_b: float = 1.0
        self._ipc_pan_a: float = 0.0
        self._ipc_pan_b: float = 0.0
        self._ipc_level_a: float = 1.0
        self._ipc_level_b: float = 1.0
        assets_bytes = str(self._assets_dir).encode("utf-8") if self._assets_dir.exists() else b""
        self._handle = self._lib.ampero_dsp_create(ctypes.c_float(self._sample_rate), assets_bytes)
        if not self._handle:
            raise RuntimeError("ampero_dsp_create returned NULL")

    def _bind_signatures(self) -> None:
        lib = self._lib
        c_void_p = ctypes.c_void_p
        c_int = ctypes.c_int
        c_uint32 = ctypes.c_uint32
        c_float = ctypes.c_float
        c_char_p = ctypes.c_char_p
        p_float = ctypes.POINTER(c_float)
        p_int = ctypes.POINTER(c_int)
        p_u32 = ctypes.POINTER(c_uint32)

        lib.ampero_dsp_create.argtypes = [c_float, c_char_p]
        lib.ampero_dsp_create.restype = c_void_p

        lib.ampero_dsp_destroy.argtypes = [c_void_p]
        lib.ampero_dsp_destroy.restype = None

        lib.ampero_dsp_reset.argtypes = [c_void_p]
        lib.ampero_dsp_reset.restype = None

        lib.ampero_dsp_set_sample_rate.argtypes = [c_void_p, c_float]
        lib.ampero_dsp_set_sample_rate.restype = None

        lib.ampero_dsp_process.argtypes = [c_void_p, p_float, p_float, c_int]
        lib.ampero_dsp_process.restype = None

        lib.ampero_dsp_set_routing.argtypes = [
            c_void_p, c_int, c_int,
            c_float, c_float, c_float, c_float, c_float, c_float,
        ]
        lib.ampero_dsp_set_routing.restype = None

        lib.ampero_dsp_set_slot_order.argtypes = [c_void_p, p_int, c_int]
        lib.ampero_dsp_set_slot_order.restype = None

        lib.ampero_dsp_set_slot_chain.argtypes = [c_void_p, c_int, c_int]
        lib.ampero_dsp_set_slot_chain.restype = None

        lib.ampero_dsp_set_slot_effect.argtypes = [c_void_p, c_int, c_uint32]
        lib.ampero_dsp_set_slot_effect.restype = None

        lib.ampero_dsp_set_slot_bypass.argtypes = [c_void_p, c_int, c_int]
        lib.ampero_dsp_set_slot_bypass.restype = None

        lib.ampero_dsp_set_slot_param.argtypes = [c_void_p, c_int, c_int, c_float]
        lib.ampero_dsp_set_slot_param.restype = None

        lib.ampero_dsp_set_slot_params.argtypes = [c_void_p, c_int, p_float, c_int]
        lib.ampero_dsp_set_slot_params.restype = None

        lib.ampero_dsp_set_master_volume.argtypes = [c_void_p, c_float]
        lib.ampero_dsp_set_master_volume.restype = None

        lib.ampero_dsp_set_bpm.argtypes = [c_void_p, c_float]
        lib.ampero_dsp_set_bpm.restype = None

        lib.ampero_dsp_set_tuner_enabled.argtypes = [c_void_p, c_int]
        lib.ampero_dsp_set_tuner_enabled.restype = None

        lib.ampero_dsp_set_tuner_mute.argtypes = [c_void_p, c_int]
        lib.ampero_dsp_set_tuner_mute.restype = None

        lib.ampero_dsp_load_sharc_cab_ir.argtypes = [c_void_p, c_int, c_int]
        lib.ampero_dsp_load_sharc_cab_ir.restype = c_int

        lib.ampero_dsp_load_ir_wav.argtypes = [c_void_p, c_char_p, c_int, c_char_p, c_int]
        lib.ampero_dsp_load_ir_wav.restype = c_int

        lib.ampero_dsp_load_ir_samples.argtypes = [c_void_p, p_float, c_int, c_float, c_int]
        lib.ampero_dsp_load_ir_samples.restype = c_int

        lib.ampero_dsp_load_nam.argtypes = [c_void_p, c_char_p, c_int, c_char_p, c_int]
        lib.ampero_dsp_load_nam.restype = c_int

        lib.ampero_dsp_get_sharc_ir_count.argtypes = [c_void_p]
        lib.ampero_dsp_get_sharc_ir_count.restype = c_int

        lib.ampero_dsp_get_drum_sample_count.argtypes = [c_void_p]
        lib.ampero_dsp_get_drum_sample_count.restype = c_int

        lib.ampero_dsp_set_drum.argtypes = [c_void_p, c_int, c_int, c_float, c_float]
        lib.ampero_dsp_set_drum.restype = None

        lib.ampero_dsp_set_looper.argtypes = [c_void_p, c_int, c_float]
        lib.ampero_dsp_set_looper.restype = None

        lib.ampero_dsp_get_looper_state.argtypes = [c_void_p, p_int, p_float, p_float]
        lib.ampero_dsp_get_looper_state.restype = None

        lib.ampero_dsp_get_meters.argtypes = [
            c_void_p,
            p_float, p_float, p_float, p_float,
            p_float, p_float, p_float, p_float,
        ]
        lib.ampero_dsp_get_meters.restype = None

        lib.ampero_dsp_get_tuner.argtypes = [c_void_p, p_float, c_char_p, c_int, p_float, p_float]
        lib.ampero_dsp_get_tuner.restype = None

        lib.ampero_dsp_get_cpu_load.argtypes = [c_void_p]
        lib.ampero_dsp_get_cpu_load.restype = c_float

        lib.ampero_dsp_get_dubshift_module_count.argtypes = []
        lib.ampero_dsp_get_dubshift_module_count.restype = c_int

        lib.ampero_dsp_get_dubshift_module_name.argtypes = [
            c_int, c_char_p, c_int, c_char_p, c_int, p_int, p_int,
        ]
        lib.ampero_dsp_get_dubshift_module_name.restype = c_int

        lib.ampero_dsp_get_slot_info.argtypes = [c_void_p, c_int, p_u32, p_int, c_char_p, c_int]
        lib.ampero_dsp_get_slot_info.restype = None

        lib.ampero_dsp_get_last_error.argtypes = [c_void_p]
        lib.ampero_dsp_get_last_error.restype = c_char_p

        # Native 64-bit Windows ASIO host exports (optional on non-Windows)
        if hasattr(lib, "ampero_asio_get_driver_count"):
            lib.ampero_asio_get_driver_count.argtypes = []
            lib.ampero_asio_get_driver_count.restype = c_int
            lib.ampero_asio_get_driver_name.argtypes = [c_int, c_char_p, c_int]
            lib.ampero_asio_get_driver_name.restype = c_int
            lib.ampero_asio_start.argtypes = [c_void_p, c_char_p, c_int, c_char_p, c_int]
            lib.ampero_asio_start.restype = c_int
            lib.ampero_asio_stop.argtypes = []
            lib.ampero_asio_stop.restype = None
            lib.ampero_asio_is_running.argtypes = []
            lib.ampero_asio_is_running.restype = c_int
            lib.ampero_asio_open_control_panel.argtypes = []
            lib.ampero_asio_open_control_panel.restype = c_int
            lib.ampero_asio_get_info.argtypes = [
                c_char_p, c_int, ctypes.POINTER(ctypes.c_double),
                p_int, p_int, p_int, p_int, p_int,
            ]
            lib.ampero_asio_get_info.restype = c_int
            lib.ampero_asio_set_input_mode.argtypes = [c_int]
            lib.ampero_asio_set_input_mode.restype = None
            lib.ampero_asio_set_test_di.argtypes = [c_int, p_float, c_int]
            lib.ampero_asio_set_test_di.restype = None
            lib.ampero_asio_get_meters.argtypes = [p_float, p_float, p_float, p_float]
            lib.ampero_asio_get_meters.restype = None

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------
    def close(self) -> None:
        if getattr(self, "_handle", None):
            try:
                self.asio_stop()
            except Exception:
                pass
            self._lib.ampero_dsp_destroy(self._handle)
            self._handle = None

    def __del__(self) -> None:
        self.close()

    def __enter__(self) -> "AmperoDSPEngine":
        return self

    def __exit__(self, *_: Any) -> None:
        self.close()

    def reset(self) -> None:
        self._lib.ampero_dsp_reset(self._handle)

    def set_sample_rate(self, sample_rate: float) -> None:
        self._sample_rate = float(sample_rate)
        self._lib.ampero_dsp_set_sample_rate(self._handle, ctypes.c_float(self._sample_rate))

    @property
    def sample_rate(self) -> float:
        return self._sample_rate

    # ------------------------------------------------------------------
    # Real-time audio processing
    # ------------------------------------------------------------------
    def process(self, in_stereo: np.ndarray) -> np.ndarray:
        """Process stereo float32 frames (N, 2) -> returns float32 (N, 2).

        Also accepts mono (N,) arrays (duplicated to L/R).
        """
        arr = np.asarray(in_stereo, dtype=np.float32)
        if arr.ndim == 1:
            num_frames = arr.shape[0]
            stereo = np.empty((num_frames, 2), dtype=np.float32)
            stereo[:, 0] = arr
            stereo[:, 1] = arr
            arr = stereo
        elif arr.ndim == 2 and arr.shape[1] == 2:
            num_frames = arr.shape[0]
            arr = np.ascontiguousarray(arr, dtype=np.float32)
        else:
            raise ValueError(f"Expected (N, 2) or (N,) audio array, got shape {arr.shape}")

        if num_frames == 0:
            return np.zeros((0, 2), dtype=np.float32)

        out = np.empty((num_frames, 2), dtype=np.float32)
        in_ptr = arr.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        out_ptr = out.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        self._lib.ampero_dsp_process(self._handle, in_ptr, out_ptr, ctypes.c_int(num_frames))
        return out

    # ------------------------------------------------------------------
    # Routing / Slots / Parameters
    # ------------------------------------------------------------------
    def set_routing(
        self,
        mode: int = ROUTE_SERIES,
        split_point: int = 6,
        mix_a: float = 1.0,
        mix_b: float = 1.0,
        pan_a: float = 0.0,
        pan_b: float = 0.0,
        level_a: float = 1.0,
        level_b: float = 1.0,
    ) -> None:
        self._lib.ampero_dsp_set_routing(
            self._handle,
            ctypes.c_int(int(mode)),
            ctypes.c_int(int(split_point)),
            ctypes.c_float(float(mix_a)),
            ctypes.c_float(float(mix_b)),
            ctypes.c_float(float(pan_a)),
            ctypes.c_float(float(pan_b)),
            ctypes.c_float(float(level_a)),
            ctypes.c_float(float(level_b)),
        )

    def set_slot_order(self, order: Sequence[int]) -> None:
        n = min(len(order), AMPERO_NUM_SLOTS)
        arr = (ctypes.c_int * n)(*[int(x) for x in order[:n]])
        self._lib.ampero_dsp_set_slot_order(self._handle, arr, ctypes.c_int(n))

    def set_slot_chain(self, slot_idx: int, chain_id: int) -> None:
        self._lib.ampero_dsp_set_slot_chain(self._handle, int(slot_idx), int(chain_id))

    def set_slot_effect(self, slot_idx: int, eff_id: Union[int, str]) -> None:
        self._lib.ampero_dsp_set_slot_effect(self._handle, int(slot_idx), ctypes.c_uint32(_parse_eff_id(eff_id)))

    def set_slot_bypass(self, slot_idx: int, bypassed: Union[bool, int]) -> None:
        self._lib.ampero_dsp_set_slot_bypass(self._handle, int(slot_idx), ctypes.c_int(1 if bypassed else 0))

    def set_slot_param(self, slot_idx: int, param_idx: int, value: float) -> None:
        self._lib.ampero_dsp_set_slot_param(
            self._handle,
            int(slot_idx),
            int(param_idx),
            ctypes.c_float(float(value)),
        )

    def set_slot_params(self, slot_idx: int, values: Sequence[float]) -> None:
        n = min(len(values), AMPERO_MAX_PARAMS)
        if n <= 0:
            return
        clean = [float(v) if (v is not None and math.isfinite(float(v))) else 0.0 for v in values[:n]]
        arr = (ctypes.c_float * n)(*clean)
        self._lib.ampero_dsp_set_slot_params(self._handle, int(slot_idx), arr, ctypes.c_int(n))

    def set_master_volume(self, vol: float) -> None:
        self._lib.ampero_dsp_set_master_volume(self._handle, ctypes.c_float(float(vol)))

    def set_bpm(self, bpm: float) -> None:
        self._lib.ampero_dsp_set_bpm(self._handle, ctypes.c_float(float(bpm)))

    def set_tuner_enabled(self, enabled: bool) -> None:
        self._lib.ampero_dsp_set_tuner_enabled(self._handle, 1 if enabled else 0)

    def set_tuner_mute(self, mute: bool) -> None:
        self._lib.ampero_dsp_set_tuner_mute(self._handle, 1 if mute else 0)

    # ------------------------------------------------------------------
    # Preset & SHARC+ IPC loading
    # ------------------------------------------------------------------
    def load_preset_dict(self, preset: Dict[str, Any], scene_index: int = 0) -> None:
        """Load an extracted MP-350 or MP-380 factory preset dictionary."""
        routing = preset.get("routing") or {}
        slot_order = routing.get("slot_order_0x83_0x8e")
        if slot_order:
            self.set_slot_order(slot_order)

        topo = routing.get("topology_mode_0x1c92_0x1c96") or []
        if len(topo) >= 5 and topo[0] == 6 and topo[4] == 3:
            self.set_routing(ROUTE_PARALLEL_AB, split_point=6, mix_a=0.75, mix_b=0.75,
                             pan_a=-0.15, pan_b=0.15, level_a=1.0, level_b=1.0)
        else:
            self.set_routing(ROUTE_SERIES, split_point=6, mix_a=1.0, mix_b=1.0,
                             pan_a=0.0, pan_b=0.0, level_a=1.0, level_b=1.0)

        # Assign chain A/B based on slot_position_map when available
        pos_map = routing.get("slot_position_map_0x91_0x9c") or []
        for idx in range(AMPERO_NUM_SLOTS):
            if idx < len(pos_map) and pos_map[idx] in (6, 7, 8, 9, 10, 11):
                self.set_slot_chain(idx, 1 if (len(topo) >= 5 and topo[0] == 6) else 0)
            else:
                self.set_slot_chain(idx, 0)

        slots = preset.get("slots") or []
        scenes = preset.get("scenes") or []
        scene = scenes[min(scene_index, len(scenes) - 1)] if scenes else {}
        scene_slots_by_idx = {
            int(ss.get("slot", i)): ss for i, ss in enumerate(scene.get("slots") or [])
        }

        if scene.get("bpm"):
            self.set_bpm(float(scene["bpm"]))
        if scene.get("patch_volume") is not None:
            pv = float(scene["patch_volume"])
            self.set_master_volume(max(0.1, min(1.5, pv / 70.0)))

        # Reset all slots first
        seen_slots = set()
        for entry in slots:
            s_idx = int(entry.get("slot", -1))
            if not (0 <= s_idx < AMPERO_NUM_SLOTS):
                continue
            seen_slots.add(s_idx)
            if entry.get("empty", False):
                self.set_slot_effect(s_idx, 0xFFFFFFFF)
                self.set_slot_bypass(s_idx, True)
                continue

            eff_id = _parse_eff_id(entry.get("raw_effect_id"))
            if eff_id == 0xFFFFFFFF and entry.get("category_id") is not None and entry.get("algorithm_id") is not None:
                eff_id = ((int(entry["category_id"]) & 0xFF) << 24) | (int(entry["algorithm_id"]) & 0x00FFFFFF)
            self.set_slot_effect(s_idx, eff_id)

            ss = scene_slots_by_idx.get(s_idx, {})
            params = ss.get("params") or []
            if params:
                self.set_slot_params(s_idx, params)
            enabled = bool(ss.get("enabled", True))
            self.set_slot_bypass(s_idx, not enabled)

        for s_idx in range(AMPERO_NUM_SLOTS):
            if s_idx not in seen_slots:
                self.set_slot_effect(s_idx, 0xFFFFFFFF)
                self.set_slot_bypass(s_idx, True)
        self._ipc_slot_sigs = [None] * AMPERO_NUM_SLOTS

    @staticmethod
    def _map_ipc_effect_id(w1: int, w2: int, w3: int) -> int:
        """Map SHARC+ 0x30010002 (w1=cat, w2=model, w3=sub) to ampero2_dsp 32-bit eff_id."""
        _ = w3
        if w1 == 0xFFFF:
            return 0xFFFFFFFF
        m = w2 & 0xFF
        if w1 == 0:   # DYN
            return 0x0000001D if w2 >= 0x0F else (0x00000000 | m)
        if w1 == 1:   # FREQ / EQ
            return 0x01000000 | m
        if w1 == 2:   # WAH
            return 0x05000000 | m
        if w1 == 3:   # DRV
            return 0x03000000 | m
        if w1 == 4:   # AMP
            return 0x07000000 | m
        if w1 == 5:   # PREAMP
            return 0x08000000 | m
        if w1 == 6:   # CAB / IR (3,728 SHARC+ IRs, zero latency)
            return 0x09000000 | m
        if w1 == 7:   # CAB
            return 0x09000000 | m
        if w1 == 8:   # EQ
            return 0x01000043 if (w2 & 1) == 0 else 0x01000035
        if w1 == 9:   # MOD
            return 0x04000000 | m
        if w1 == 10:  # DLY -> canonical Hotone 0x0B0000xx codes from v1.0.9_alg_data.json
            _dly_catalog_to_code = (
                0x1A, 0x1B, 0x1C, 0x1D, 0x1E, 0x1F, 0x35, 0x20,
                0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28,
                0x29, 0x2A, 0x2E, 0x2F, 0x30, 0x0D, 0x0E, 0x10,
                0x11, 0x12, 0x2C, 0x2D, 0x31, 0x32, 0x33, 0x34,
            )
            if 0 <= w2 < len(_dly_catalog_to_code):
                return 0x0B000000 | _dly_catalog_to_code[w2]
            return 0x0B000000 | m
        if w1 == 11:  # RVB
            return 0x0C000000 | m
        if w1 == 12:  # PITCH / FREQ
            return 0x01000028 | (w2 % 10)
        if w1 == 13:  # SPECIAL
            return 0x0D000000 | m
        if w1 == 14:  # VOCAL / CATCH / NAM
            return 0x0F000000 | m
        if w1 == 15:  # VOL / FXLOOP
            return 0x06000003
        return 0xFFFFFFFF

    def _apply_ipc_routing(self) -> None:
        """Apply current MP-380 split/mixer shadow routing state to the DSP engine."""
        split_mode = int(self._ipc_split_mode)
        mix_mode = int(self._ipc_mix_mode)
        if 0 <= split_mode < AMPERO_NUM_SLOTS and mix_mode >= 0:
            # Parallel A/B or Split A/B routing is active
            mode = ROUTE_PARALLEL_AB if split_mode == 0 else ROUTE_SPLIT_A_B
            split_pt = max(0, min(split_mode, AMPERO_NUM_SLOTS))
            # Split slots cleanly: pre-split=A, post-split even/odd -> A/B fallback
            for i in range(AMPERO_NUM_SLOTS):
                self.set_slot_chain(i, 1 if i >= max(split_pt, 6) else 0)
            self.set_routing(
                mode=mode,
                split_point=split_pt,
                mix_a=max(0.0, min(2.0, self._ipc_mix_a)),
                mix_b=max(0.0, min(2.0, self._ipc_mix_b)),
                pan_a=max(-1.0, min(1.0, self._ipc_pan_a)),
                pan_b=max(-1.0, min(1.0, self._ipc_pan_b)),
                level_a=max(0.0, min(2.0, self._ipc_level_a)),
                level_b=max(0.0, min(2.0, self._ipc_level_b)),
            )
        else:
            for i in range(AMPERO_NUM_SLOTS):
                self.set_slot_chain(i, 0)
            self.set_routing(ROUTE_SERIES, split_point=6, mix_a=1.0, mix_b=1.0,
                             pan_a=0.0, pan_b=0.0, level_a=1.0, level_b=1.0)

    def _update_ipc_split(self, raw: bytes) -> None:
        if len(raw) < 4:
            return
        split_mode, split_flag = struct.unpack_from("<hh", raw, 0)
        self._ipc_split_mode = int(split_mode)
        self._ipc_split_flag = int(split_flag)
        if len(raw) >= 24:
            vals = struct.unpack_from("<5f", raw, 4)
            clean = [float(x) if math.isfinite(x) else 0.0 for x in vals]
            # Firmware stores 0..100 mix percentages around +0x0C/+0x10 when parallel
            if 0.0 <= clean[2] <= 200.0 and clean[2] > 0.0:
                self._ipc_mix_a = clean[2] * 0.01
            if 0.0 <= clean[3] <= 200.0 and clean[3] > 0.0:
                self._ipc_mix_b = clean[3] * 0.01

    def _update_ipc_mixer(self, raw: bytes) -> None:
        if len(raw) < 4:
            return
        mix_mode = struct.unpack_from("<h", raw, 0)[0]
        self._ipc_mix_mode = int(mix_mode)
        if len(raw) >= 36:
            vals = struct.unpack_from("<8f", raw, 4)
            clean = [float(x) if math.isfinite(x) else 0.0 for x in vals]
            # Shadow layout observed on MP-380: [0..3]=vols/pans, [4]=level_a(100), [5]=level_b(100), [6]=pan_a(0), [7]=pan_b(50)
            if 1.0 <= clean[4] <= 200.0:
                self._ipc_level_a = clean[4] * 0.01
            if 1.0 <= clean[5] <= 200.0:
                self._ipc_level_b = clean[5] * 0.01
            if -100.0 <= clean[6] <= 100.0:
                self._ipc_pan_a = max(-1.0, min(1.0, clean[6] * 0.01))
            if 0.0 <= clean[7] <= 100.0 and mix_mode >= 0:
                self._ipc_pan_b = max(-1.0, min(1.0, (clean[7] - 50.0) * 0.02))

    def apply_dsp_ipc(self, cmd_id: int, payload: bytes = b"") -> bool:
        """Apply a decoded Hotone SHARC+ LPSPI1 IPC command (0x300xxxxx)."""
        cmd = int(cmd_id) & 0xFFFFFFFF
        data = bytes(payload) if payload else b""

        if cmd == 0x30010002 and len(data) >= 0x0C + 12 * 0x7C:
            # Full preset/scene/effect-chain block (1,608 B verified from MP-380 ITCM 0x005944):
            #   0x00: f32 patch_vol, 0x04: u16 tempo_ms, 0x06: u16 zero, 0x08: u16 sync_flag
            #   0x0C + pos * 0x7C (124 B per chain position, pos=0..11):
            #     +0x00: u16 chain_pos, u16 enabled (1=on, 0=bypass)
            #     +0x04: u16 w1_cat (0xFFFF=empty), u16 pad
            #     +0x08: u32 w2_model, +0x0C: u32 w3_sub
            #     +0x10: float32 params[25]
            #   0x5DC..0x648: input/output/split(0x604)/mixer(0x620) routing tail
            pv = struct.unpack_from("<f", data, 0)[0]
            if math.isfinite(pv) and 0.0 <= pv <= 200.0:
                self.set_master_volume(max(0.0, min(1.5, pv / 50.0)))
            tempo_ms, _z0, _sf = struct.unpack_from("<HHH", data, 4)
            if 150 <= tempo_ms <= 3000:
                self.set_bpm(max(40.0, min(260.0, 60000.0 / float(tempo_ms))))
            # 0x30010002 already packs slots in exact signal-chain order 0..11!
            self.set_slot_order(list(range(AMPERO_NUM_SLOTS)))
            for s in range(AMPERO_NUM_SLOTS):
                off = 0x0C + s * 0x7C
                slot_idx, enabled, w1_cat, _pad = struct.unpack_from("<HHHH", data, off)
                w2_model, w3_sub = struct.unpack_from("<II", data, off + 8)
                pos = slot_idx if 0 <= slot_idx < AMPERO_NUM_SLOTS else s
                sig = (w1_cat, w2_model, w3_sub)
                eff_id = self._map_ipc_effect_id(w1_cat, w2_model, w3_sub)
                if sig != self._ipc_slot_sigs[pos]:
                    self.set_slot_effect(pos, eff_id)
                    self._ipc_slot_sigs[pos] = sig
                if eff_id == 0xFFFFFFFF:
                    self.set_slot_bypass(pos, True)
                    continue
                self.set_slot_bypass(pos, not bool(enabled))
                raw_params = struct.unpack_from(f"<{AMPERO_MAX_PARAMS}f", data, off + 0x10)
                clean_p = [float(x) if (math.isfinite(x) and -1e4 < x < 1e5) else 0.0 for x in raw_params]
                if w1_cat == 15 and abs(clean_p[0]) < 1e-4:
                    clean_p[0] = 100.0  # Keep fx:vol unity when firmware sends 0
                self.set_slot_params(pos, clean_p)
            if len(data) >= 0x648:
                self._update_ipc_split(data[0x604:0x620])
                self._update_ipc_mixer(data[0x620:0x648])
                self._apply_ipc_routing()
            return True

        if cmd == 0x30010004 and len(data) >= 4:
            # Verified from MP-380 ITCM 0x0058FC: float32 patch_vol (0..100)
            pv = struct.unpack_from("<f", data, 0)[0]
            if math.isfinite(pv) and 0.0 <= pv <= 200.0:
                self.set_master_volume(max(0.0, min(1.5, pv / 50.0)))
            return True

        if cmd == 0x30010006 and len(data) >= 6:
            # Verified from MP-380 ITCM 0x005D24: <HHH (tempo_ms, zero, sync_flag)
            tempo_ms, _z0, _sf = struct.unpack_from("<HHH", data, 0)
            if 150 <= tempo_ms <= 3000:
                self.set_bpm(max(40.0, min(260.0, 60000.0 / float(tempo_ms))))
            return True

        if cmd == 0x30010009 and len(data) >= 24:
            # Verified from MP-380 ITCM 0x005C24: 12 x int16_t block ON/OFF states
            flags = struct.unpack_from("<12h", data, 0)
            for pos in range(AMPERO_NUM_SLOTS):
                sig = self._ipc_slot_sigs[pos]
                if sig is not None and sig[0] == 0xFFFF:
                    self.set_slot_bypass(pos, True)
                else:
                    self.set_slot_bypass(pos, not bool(flags[pos]))
            return True

        if cmd == 0x3001000A and len(data) >= 0x14:
            # Verified 124-byte live knob/parameter update (ITCM 0x005B8C):
            #   +0x00: uint16 chain_pos (NEVER read +0x02 as enabled — it is always 0!)
            #   +0x10: float32 params[0..24]
            slot_idx = struct.unpack_from("<H", data, 0)[0]
            if 0 <= slot_idx < AMPERO_NUM_SLOTS:
                n_p = min(AMPERO_MAX_PARAMS, (len(data) - 0x10) // 4)
                if n_p > 0:
                    raw_params = struct.unpack_from(f"<{n_p}f", data, 0x10)
                    clean_p = [float(x) if (math.isfinite(x) and -1e4 < x < 1e5) else 0.0 for x in raw_params]
                    cur = self.get_slot_info(slot_idx)
                    if cur["backend"] == "fx:vol" and abs(clean_p[0]) < 1e-4:
                        return True
                    self.set_slot_params(slot_idx, clean_p)
            return True

        if cmd in (0x3001000C, 0x3001000E):
            # Input (16 B) / Output (24 B) routing block — acknowledged cleanly
            return True

        if cmd == 0x30010010 and len(data) >= 4:
            # Split routing block (28 B, ITCM 0x005C90)
            self._update_ipc_split(data)
            self._apply_ipc_routing()
            return True

        if cmd == 0x30010012 and len(data) >= 4:
            # Mixer routing block (40 B, ITCM 0x0057BC)
            self._update_ipc_mixer(data)
            self._apply_ipc_routing()
            return True

        if cmd in (0x30010013, 0x30010015, 0x30010016) and len(data) >= 4 + 2048 * 4:
            # User / Cab IR float32[2048] upload (0x3004 B, ITCM 0x005060..0x00514C)
            slot_idx = struct.unpack_from("<H", data, 0)[0]
            if 0 <= slot_idx < AMPERO_NUM_SLOTS:
                ir = np.frombuffer(data, dtype="<f4", count=2048, offset=4)
                if np.all(np.isfinite(ir)) and float(np.max(np.abs(ir))) > 1e-6:
                    self.load_ir_samples(ir.copy(), 48000.0, slot_idx=slot_idx)
            return True

        if cmd == 0x30030002 and len(data) >= 2:
            # Tuner enable/mute toggle u16
            val = struct.unpack_from("<H", data, 0)[0]
            self.set_tuner_mute(bool(val & 1))
            return True

        if cmd == 0x30030007 and len(data) >= 1:
            # DSP Bypass / mute toggle
            muted = bool(data[0] & 1)
            self.set_tuner_mute(muted)
            return True

        if cmd in (0x30030003, 0x30030004, 0x30030008) and len(data) >= 4:
            # Master volume / float level
            val = struct.unpack_from("<f", data, 0)[0]
            if math.isfinite(val):
                if val > 2.0:
                    val *= 0.01
                self.set_master_volume(max(0.0, min(2.0, val)))
            return True

        if cmd == 0x30040004 and len(data) >= 2:
            # Short looper/drum trigger
            val = struct.unpack_from("<H", data, 0)[0]
            action = val & 0x0F
            if action <= LOOPER_UNDO:
                self.set_looper(action)
            return True

        if cmd == 0x30040005 and len(data) >= 8:
            # Looper/drum state block
            playing = bool(data[0])
            pattern = int(data[1])
            bpm = float(struct.unpack_from("<H", data, 2)[0] or 120)
            level = float(struct.unpack_from("<f", data, 4)[0])
            if not math.isfinite(level):
                level = 0.7
            self.set_drum(playing, pattern=pattern, bpm=bpm, level=max(0.0, min(2.0, level)))
            return True

        if cmd in (0x30050001, 0x30050002, 0x3003000F):
            # Handshake / alive ping — acknowledged
            return True

        return False

    # ------------------------------------------------------------------
    # Assets / IR / NAM Loading
    # ------------------------------------------------------------------
    def load_sharc_cab_ir(self, ir_index: int, slot_idx: int = -1) -> bool:
        return bool(self._lib.ampero_dsp_load_sharc_cab_ir(self._handle, int(ir_index), int(slot_idx)))

    def load_ir_wav(self, path: Union[str, Path], slot_idx: int = -1) -> Tuple[bool, str]:
        err_buf = ctypes.create_string_buffer(256)
        ok = self._lib.ampero_dsp_load_ir_wav(
            self._handle,
            str(path).encode("utf-8"),
            int(slot_idx),
            err_buf,
            len(err_buf),
        )
        return bool(ok), err_buf.value.decode("utf-8", errors="replace")

    def load_ir_samples(self, samples: np.ndarray, ir_sr: float, slot_idx: int = -1) -> bool:
        arr = np.ascontiguousarray(samples, dtype=np.float32)
        ptr = arr.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        return bool(self._lib.ampero_dsp_load_ir_samples(self._handle, ptr, arr.size, ctypes.c_float(ir_sr), int(slot_idx)))

    def load_nam(self, path: Union[str, Path], slot_idx: int = -1) -> Tuple[bool, str]:
        err_buf = ctypes.create_string_buffer(256)
        ok = self._lib.ampero_dsp_load_nam(
            self._handle,
            str(path).encode("utf-8"),
            int(slot_idx),
            err_buf,
            len(err_buf),
        )
        return bool(ok), err_buf.value.decode("utf-8", errors="replace")

    def get_sharc_ir_count(self) -> int:
        return int(self._lib.ampero_dsp_get_sharc_ir_count(self._handle))

    def get_drum_sample_count(self) -> int:
        return int(self._lib.ampero_dsp_get_drum_sample_count(self._handle))

    # ------------------------------------------------------------------
    # Drum Machine & Looper
    # ------------------------------------------------------------------
    def set_drum(self, playing: bool, pattern: int = 0, bpm: float = 120.0, level: float = 0.7) -> None:
        self._lib.ampero_dsp_set_drum(
            self._handle,
            ctypes.c_int(1 if playing else 0),
            ctypes.c_int(int(pattern)),
            ctypes.c_float(float(bpm)),
            ctypes.c_float(float(level)),
        )

    def set_looper(self, action: int, level: float = 0.8) -> None:
        self._lib.ampero_dsp_set_looper(
            self._handle,
            ctypes.c_int(int(action)),
            ctypes.c_float(float(level)),
        )

    def get_looper_state(self) -> Dict[str, Any]:
        st = ctypes.c_int(0)
        ln = ctypes.c_float(0.0)
        ps = ctypes.c_float(0.0)
        self._lib.ampero_dsp_get_looper_state(self._handle, ctypes.byref(st), ctypes.byref(ln), ctypes.byref(ps))
        return {"state": st.value, "loop_len_sec": ln.value, "pos_sec": ps.value}

    # ------------------------------------------------------------------
    # Telemetry & Inspection
    # ------------------------------------------------------------------
    def get_meters(self) -> Dict[str, float]:
        irl, irr, ipl, ipr = ctypes.c_float(), ctypes.c_float(), ctypes.c_float(), ctypes.c_float()
        orl, orr, opl, opr = ctypes.c_float(), ctypes.c_float(), ctypes.c_float(), ctypes.c_float()
        self._lib.ampero_dsp_get_meters(
            self._handle,
            ctypes.byref(irl), ctypes.byref(irr), ctypes.byref(ipl), ctypes.byref(ipr),
            ctypes.byref(orl), ctypes.byref(orr), ctypes.byref(opl), ctypes.byref(opr),
        )
        return {
            "in_rms_l": irl.value,
            "in_rms_r": irr.value,
            "in_pk_l": ipl.value,
            "in_pk_r": ipr.value,
            "out_rms_l": orl.value,
            "out_rms_r": orr.value,
            "out_pk_l": opl.value,
            "out_pk_r": opr.value,
            "in_rms": max(irl.value, irr.value),
            "in_peak": max(ipl.value, ipr.value),
            "out_rms": max(orl.value, orr.value),
            "out_peak": max(opl.value, opr.value),
        }

    def get_tuner(self) -> Dict[str, Any]:
        freq = ctypes.c_float(0.0)
        cents = ctypes.c_float(0.0)
        conf = ctypes.c_float(0.0)
        note_buf = ctypes.create_string_buffer(16)
        self._lib.ampero_dsp_get_tuner(
            self._handle,
            ctypes.byref(freq),
            note_buf,
            len(note_buf),
            ctypes.byref(cents),
            ctypes.byref(conf),
        )
        return {
            "freq_hz": freq.value,
            "note": note_buf.value.decode("utf-8", errors="replace"),
            "cents": cents.value,
            "confidence": conf.value,
        }

    def get_cpu_load(self) -> float:
        return float(self._lib.ampero_dsp_get_cpu_load(self._handle))

    def get_dubshift_modules(self) -> List[Dict[str, Any]]:
        count = int(self._lib.ampero_dsp_get_dubshift_module_count())
        mods: List[Dict[str, Any]] = []
        name_buf = ctypes.create_string_buffer(64)
        tag_buf = ctypes.create_string_buffer(32)
        cat = ctypes.c_int(0)
        nparam = ctypes.c_int(0)
        for i in range(count):
            ok = self._lib.ampero_dsp_get_dubshift_module_name(
                i, name_buf, len(name_buf), tag_buf, len(tag_buf), ctypes.byref(cat), ctypes.byref(nparam)
            )
            if ok:
                mods.append({
                    "id": i,
                    "name": name_buf.value.decode("utf-8", errors="replace"),
                    "tag": tag_buf.value.decode("utf-8", errors="replace"),
                    "cat": cat.value,
                    "nparam": nparam.value,
                })
        return mods

    def get_slot_info(self, slot_idx: int) -> Dict[str, Any]:
        eff_id = ctypes.c_uint32(0)
        bypassed = ctypes.c_int(0)
        backend_buf = ctypes.create_string_buffer(128)
        self._lib.ampero_dsp_get_slot_info(
            self._handle,
            int(slot_idx),
            ctypes.byref(eff_id),
            ctypes.byref(bypassed),
            backend_buf,
            len(backend_buf),
        )
        return {
            "slot": int(slot_idx),
            "eff_id": eff_id.value,
            "bypassed": bool(bypassed.value),
            "backend": backend_buf.value.decode("utf-8", errors="replace"),
        }

    # ------------------------------------------------------------------
    # Native 64-bit Windows ASIO Host (zero Python in audio callback!)
    # ------------------------------------------------------------------
    def asio_list_drivers(self) -> List[str]:
        if not hasattr(self._lib, "ampero_asio_get_driver_count"):
            return []
        cnt = int(self._lib.ampero_asio_get_driver_count())
        out: List[str] = []
        buf = ctypes.create_string_buffer(256)
        for i in range(cnt):
            if self._lib.ampero_asio_get_driver_name(i, buf, len(buf)):
                out.append(buf.value.decode("utf-8", errors="replace"))
        return out

    def asio_start(self, driver_name: str = "", input_mode: int = 0) -> Tuple[bool, str]:
        if not hasattr(self._lib, "ampero_asio_start"):
            return False, "ASIO not compiled into DLL"
        err = ctypes.create_string_buffer(512)
        d_arg = driver_name.encode("utf-8") if driver_name else None
        ok = int(self._lib.ampero_asio_start(self._handle, d_arg, int(input_mode), err, len(err)))
        return bool(ok), err.value.decode("utf-8", errors="replace")

    def asio_stop(self) -> None:
        if hasattr(self._lib, "ampero_asio_stop"):
            self._lib.ampero_asio_stop()

    def asio_is_running(self) -> bool:
        if not hasattr(self._lib, "ampero_asio_is_running"):
            return False
        return bool(self._lib.ampero_asio_is_running())

    def asio_open_control_panel(self) -> bool:
        if not hasattr(self._lib, "ampero_asio_open_control_panel"):
            return False
        return bool(self._lib.ampero_asio_open_control_panel())

    def asio_get_info(self) -> Optional[Dict[str, Any]]:
        if not hasattr(self._lib, "ampero_asio_get_info"):
            return None
        name_buf = ctypes.create_string_buffer(256)
        sr = ctypes.c_double(0.0)
        bs = ctypes.c_int(0)
        il = ctypes.c_int(0)
        ol = ctypes.c_int(0)
        ic = ctypes.c_int(0)
        oc = ctypes.c_int(0)
        if not self._lib.ampero_asio_get_info(
            name_buf, len(name_buf), ctypes.byref(sr),
            ctypes.byref(bs), ctypes.byref(il), ctypes.byref(ol),
            ctypes.byref(ic), ctypes.byref(oc),
        ):
            return None
        rt_ms = ((il.value + ol.value) / sr.value * 1000.0) if sr.value > 0 else 0.0
        return {
            "name": name_buf.value.decode("utf-8", errors="replace"),
            "sample_rate": float(sr.value),
            "buffer_size": int(bs.value),
            "in_latency": int(il.value),
            "out_latency": int(ol.value),
            "rt_latency_ms": rt_ms,
            "in_channels": int(ic.value),
            "out_channels": int(oc.value),
        }

    def asio_set_input_mode(self, mode: int) -> None:
        if hasattr(self._lib, "ampero_asio_set_input_mode"):
            self._lib.ampero_asio_set_input_mode(int(mode))

    def asio_set_test_di(self, enabled: bool, mono_buf: Optional[np.ndarray] = None) -> None:
        if not hasattr(self._lib, "ampero_asio_set_test_di"):
            return
        if enabled and mono_buf is not None and mono_buf.size > 0:
            arr = np.ascontiguousarray(mono_buf, dtype=np.float32)
            self._lib.ampero_asio_set_test_di(
                1, arr.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), int(arr.size)
            )
        else:
            self._lib.ampero_asio_set_test_di(0, None, 0)

    def asio_get_meters(self) -> Tuple[float, float, float, float]:
        if not hasattr(self._lib, "ampero_asio_get_meters"):
            return 0.0, 0.0, 0.0, 0.0
        il = ctypes.c_float(0.0)
        ir = ctypes.c_float(0.0)
        ol = ctypes.c_float(0.0)
        or_ = ctypes.c_float(0.0)
        self._lib.ampero_asio_get_meters(ctypes.byref(il), ctypes.byref(ir), ctypes.byref(ol), ctypes.byref(or_))
        return float(il.value), float(ir.value), float(ol.value), float(or_.value)
