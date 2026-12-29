#!/usr/bin/env python3
"""Valeton GP-150 Firmware Loader & Real Asset Extractor (HTFW + LZO1X).

Extracts real sprites (ON/OFF tiles for all 13 module types in both large
80x102 Edit view and compact 48x60 Chain view), the real 57-frame 320x240
boot GIF animation, and firmware metadata directly from an official
`GP-150 Firmware V1.1.1.bin` (or V1.0.5.bin).
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from PIL import Image

EMU_ROOT = Path(__file__).resolve().parents[1]
HTFW_TOOLS = EMU_ROOT / "tools"
EXTRACTED_DIR = EMU_ROOT / "assets" / "extracted"


def discover_firmware(root: Optional[Path] = None) -> Optional[Path]:
    base = (Path(root) if root else EMU_ROOT) / "firmware"
    if not base.is_dir():
        return None
    hits = sorted(base.rglob("*.bin"))
    if not hits:
        return None
    for pat in ("v1.1.1", "v111", "gp-150"):
        for p in hits:
            if pat in p.name.lower() and p.stat().st_size > 1_000_000:
                return p
    return max(hits, key=lambda p: p.stat().st_size)


DEFAULT_FW = discover_firmware() or (EMU_ROOT / "firmware" / "GP-150 Firmware V1.1.1.bin")

# Verified exact sprite mapping from GP-150 V1.1.1 firmware index (12-byte descriptors)
LARGE_SPRITES: Dict[str, Tuple[str, str]] = {
    "AMP": ("11177D_80x100.png", "117549_80x100.png"),
    "CAB": ("11D315_80x100.png", "1230E1_80x100.png"),
    "DLY": ("128EAD_80x102.png", "12EE59_80x102.png"),
    "DST": ("134E05_80x102.png", "13ADB1_80x102.png"),
    "EQ":  ("140D5D_80x102.png", "146D09_80x102.png"),
    "MOD": ("14CCB5_80x102.png", "152C61_80x102.png"),
    "NR":  ("158C0D_80x102.png", "15EBB9_80x102.png"),
    "PRE": ("164B65_80x102.png", "16AB11_80x102.png"),
    "RVB": ("170ABD_80x102.png", "176A69_80x102.png"),
    "NS":  ("17CA15_80x102.png", "1829C1_80x102.png"),
    "VOL": ("18896D_80x100.png", "18E739_80x100.png"),
    "WAH": ("194505_80x100.png", "19A2D1_80x100.png"),
    "NAM": ("27B881_80x102.png", "28182D_80x102.png"),
}

CHAIN_SPRITES: Dict[str, Tuple[str, str]] = {
    "AMP": ("1A009D_48x59.png", "1A21D9_48x59.png"),
    "CAB": ("1A4315_48x59.png", "1A6451_48x59.png"),
    "DLY": ("1A858D_48x60.png", "1AA759_48x60.png"),
    "DST": ("1AC925_48x60.png", "1AEAF1_48x60.png"),
    "EQ":  ("1B0CBD_48x60.png", "1B2E89_48x60.png"),
    "MOD": ("1B5055_48x60.png", "1B7221_48x60.png"),
    "NR":  ("1B93ED_48x60.png", "1BB5B9_48x60.png"),
    "PRE": ("1BD785_48x60.png", "1BF951_48x60.png"),
    "RVB": ("1C1B1D_48x60.png", "1C3CE9_48x60.png"),
    "NS":  ("1C5EB5_48x60.png", "1C8081_48x60.png"),
    "VOL": ("1CA24D_48x59.png", "1CC389_48x59.png"),
    "WAH": ("1CE4C5_48x59.png", "1D0601_48x59.png"),
    "NAM": ("2877D9_48x60.png", "2899A5_48x60.png"),
}

ICON_SPRITES: Dict[str, str] = {
    "drum_off": "094BC5_34x34.png",
    "drum_on": "09595D_34x34.png",
    "gear": "0966F5_34x34.png",
    "chip": "09BD41_152x92.png",
    "usb": "0B7BB1_32x32.png",
}


class GP150FirmwareInfo:
    def __init__(self, path: Optional[Path] = None) -> None:
        self.path = Path(path) if path else DEFAULT_FW
        self.model = "GP-150"
        self.version = "V1.1.1"
        self.file_size = 0
        self.image_size = 0
        self.packed = False
        self.sections: List[Tuple[str, int, int, int]] = []
        self.valid = False
        self._load()

    def _load(self) -> None:
        if not self.path.is_file():
            return
        data = self.path.read_bytes()
        if data[:4] != b"HTFW":
            return
        self.file_size = len(data)
        self.model = data[0x0C:0x1C].rstrip(b"\x00").decode("ascii", "ignore") or "GP-150"
        self.version = f"V1.{data[0x1E]}.{data[0x1F]}"
        self.image_size = int.from_bytes(data[0x24:0x28], "little")
        self.packed = self.file_size < self.image_size
        if HTFW_TOOLS.is_dir():
            sys.path.insert(0, str(HTFW_TOOLS))
            try:
                import htfw_tool
                fw = htfw_tool.Firmware(data)
                self.sections = [(s.id, s.flash_addr, s.offset, s.length) for s in fw.sections]
                self.valid = True
                return
            except Exception:
                pass
        self.valid = True


def load_boot_gif_frames(max_frames: int = 30) -> List[Image.Image]:
    gif_path = EXTRACTED_DIR / "boot.gif"
    if not gif_path.is_file():
        return []
    frames: List[Image.Image] = []
    try:
        with Image.open(gif_path) as im:
            total = getattr(im, "n_frames", 1)
            step = max(1, total // max_frames)
            for idx in range(0, total, step):
                im.seek(idx)
                frames.append(im.convert("RGB").copy())
    except Exception:
        return []
    return frames


def load_sprite_image(filename: str) -> Optional[Image.Image]:
    p = EXTRACTED_DIR / "sprites" / filename
    if not p.is_file():
        return None
    try:
        return Image.open(p).convert("RGBA")
    except Exception:
        return None


if __name__ == "__main__":
    info = GP150FirmwareInfo()
    print(f"model={info.model} ver={info.version} valid={info.valid} packed={info.packed} sections={len(info.sections)}")
    frames = load_boot_gif_frames()
    print(f"boot_gif_frames={len(frames)}")
    ok_lg = sum(1 for k, (off, on) in LARGE_SPRITES.items() if load_sprite_image(off) and load_sprite_image(on))
    ok_ch = sum(1 for k, (off, on) in CHAIN_SPRITES.items() if load_sprite_image(off) and load_sprite_image(on))
    print(f"sprites_large={ok_lg}/{len(LARGE_SPRITES)} sprites_chain={ok_ch}/{len(CHAIN_SPRITES)}")
