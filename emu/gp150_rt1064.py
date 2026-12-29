#!/usr/bin/env python3
"""Native Unicorn Cortex-M7 emulator for Valeton GP-150 Firmware V1.1.1 (NXP i.MX RT1064).

Executes the REAL unmodified ARM Cortex-M7 GP-150 firmware code (ITCM 0x00000000 +
SDRAM 0x80000000 + FlexSPI1/2 Flash 0x60000000/0x70000000), captures the live
320x240 RGB565 LVGL v8 framebuffer drawn by the firmware itself, supports instant
warm-boot snapshots, and exposes hardware input hooks.
"""
from __future__ import annotations

import hashlib
import struct
import sys
import time
import zlib
from collections import deque
from pathlib import Path
from typing import Callable, Optional

import numpy as np
from unicorn import (
    UC_ARCH_ARM,
    UC_HOOK_CODE,
    UC_HOOK_MEM_READ,
    UC_HOOK_MEM_READ_UNMAPPED,
    UC_HOOK_MEM_WRITE,
    UC_HOOK_MEM_WRITE_UNMAPPED,
    UC_MODE_THUMB,
    UC_PROT_ALL,
    Uc,
    UcError,
)
from unicorn.arm_const import (
    UC_ARM_REG_C1_C0_2,
    UC_ARM_REG_CPSR,
    UC_ARM_REG_FPEXC,
    UC_ARM_REG_LR,
    UC_ARM_REG_PC,
    UC_ARM_REG_PRIMASK,
    UC_ARM_REG_R0,
    UC_ARM_REG_R1,
    UC_ARM_REG_R2,
    UC_ARM_REG_R3,
    UC_ARM_REG_R4,
    UC_ARM_REG_R5,
    UC_ARM_REG_R6,
    UC_ARM_REG_R7,
    UC_ARM_REG_R8,
    UC_ARM_REG_R9,
    UC_ARM_REG_R10,
    UC_ARM_REG_R11,
    UC_ARM_REG_R12,
    UC_ARM_REG_SP,
)

ROOT = Path(__file__).resolve().parents[1]
HTFW_TOOLS_DIR = ROOT / "tools"


def _discover_default_fw() -> Optional[Path]:
    fw_root = ROOT / "firmware"
    if not fw_root.is_dir():
        return None
    candidates = [
        p for p in sorted(fw_root.rglob("*.bin"))
        if "unpacked_" not in str(p) and p.stat().st_size > 1_000_000
    ]
    if not candidates:
        return None
    for key in ("v1.1.1", "v111", "gp-150"):
        for p in candidates:
            if key in p.name.lower():
                return p
    return candidates[0]


DEFAULT_FW = _discover_default_fw() or (ROOT / "firmware" / "GP-150 Firmware V1.1.1.bin")
UNPACKED_DIR = ROOT / "firmware" / "unpacked_v111"
DEFAULT_SNAP = ROOT / "firmware" / "warm_boot_gp150.snap"

LCD_WIDTH = 320
LCD_HEIGHT = 240

ITCM_BASE, ITCM_SIZE = 0x00000000, 0x00080000
DTCM_BASE, DTCM_SIZE = 0x20000000, 0x00080000
OCRAM_BASE, OCRAM_SIZE = 0x20200000, 0x00100000
SDRAM_BASE, SDRAM_SIZE = 0x80000000, 0x04000000
FLASH1_BASE, FLASH1_SIZE = 0x60000000, 0x01000000  # FlexSPI1 external QSPI
FLASH2_BASE, FLASH2_SIZE = 0x70000000, 0x00400000  # FlexSPI2 internal 4MB flash
MMIO_BASE, MMIO_SIZE = 0x40000000, 0x00400000
PPB_BASE, PPB_SIZE = 0xE0000000, 0x00100000

IRQ_TRAP_ADDR = 0x0007FFF0
SYSTICK_EXC_NUM = 15

# MMIO addresses
CCM_ANALOG_BASE = 0x400D8000
PLL_REGS = {0x400D8000, 0x400D8010, 0x400D8030, 0x400D80A0, 0x400D8070, 0x400D80E0}
CCM_CDHIPR = 0x400FC048
DCDC_REG0 = 0x40080000
LPUART_BASES = (0x40184000, 0x40188000, 0x4018C000, 0x40190000, 0x40194000, 0x40198000, 0x4019C000, 0x401A0000)
LPUART_STAT_ADDRS = {b + 0x14 for b in LPUART_BASES}
GPIO_BASES = {1: 0x401B8000, 2: 0x401BC000, 3: 0x401C0000, 4: 0x401C4000}
GPIO_ADDR_TO_PORT = {v: k for k, v in GPIO_BASES.items()}
ADC1_BASE, ADC2_BASE = 0x400C4000, 0x400C8000
GPT1_BASE, GPT2_BASE = 0x401EC000, 0x401F0000
TMR_BASES = (0x401E0000, 0x401E4000, 0x401E8000)
FLEXIO1_BASE, FLEXIO2_BASE = 0x401AC000, 0x401B0000
FLEXSPI2_BASE, FLEXSPI1_BASE = 0x402A4000, 0x402A8000
USB1_USBCMD = 0x402E0140
SAI1_BASE, SAI3_BASE = 0x40384000, 0x4038C000
LPI2C1_BASE = 0x403F0000
LPSPI1_BASE, LPSPI4_BASE = 0x40394000, 0x403A0000

# Verified __aeabi_* addresses in GP-150 V1.1.1 ITCM
AEABI_GP150_V111 = {
    "memcpy": 0x00001004,
    "memmove": 0x0000108E,
    "memcpy4": 0x00001112,
    "aeabi_memset": 0x000011F0,
    "memclr": 0x00001200,
    "memclr4": 0x00001244,
}

# Fast RGB565 LUT
_IDX = np.arange(65536, dtype=np.uint32)
_R = ((_IDX >> 11) & 0x1F).astype(np.uint8)
_G = ((_IDX >> 5) & 0x3F).astype(np.uint8)
_B = (_IDX & 0x1F).astype(np.uint8)
_RGB565_LUT = np.stack(((_R << 3) | (_R >> 2), (_G << 2) | (_G >> 4), (_B << 3) | (_B >> 2)), axis=-1)

_CORE_REGS = (
    UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3,
    UC_ARM_REG_R4, UC_ARM_REG_R5, UC_ARM_REG_R6, UC_ARM_REG_R7,
    UC_ARM_REG_R8, UC_ARM_REG_R9, UC_ARM_REG_R10, UC_ARM_REG_R11,
    UC_ARM_REG_R12, UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC,
    UC_ARM_REG_CPSR, UC_ARM_REG_PRIMASK,
)
_IRQ_SAVE_CORE_REGS = (
    UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3,
    UC_ARM_REG_R12, UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_CPSR,
    UC_ARM_REG_SP,
)
_IRQ_PC_IDX, _IRQ_CPSR_IDX = 6, 7
SNAP_MAGIC = b"GP150SN2"
SNAP_MAGIC_V1 = b"GP150SN1"


# Verified GP-150 V1.1.1 hook byte signatures
_GP150_ITCM_SIGS = {
    "memcpy": bytes.fromhex("032a40f2308010f0030c00f0158011f8"),
    "memmove": bytes.fromhex("431a28bf9a427ff6b6af032a10441144"),
    "memcpy4": bytes.fromhex("10b5203ac0f00b80b1e81850203aa0e8"),
    "aeabi_memset": bytes.fromhex("02f0ff0343ea032242ea024200f002b8"),
    "memclr": bytes.fromhex("4ff000020429c0f0128010f0030c00f0"),
    "memclr4": bytes.fromhex("4ff0000200b5134694469646203922bf"),
    "flash_read": bytes.fromhex("2de9f04f1d0090468bb00e46074619bf"),
    "flash_write": bytes.fromhex("2de9f04f1e0091468db00f4605461cbf"),
    "flash_erase": bytes.fromhex("f0b58bb00446007900270d468df80400"),
    "delay_skip": bytes.fromhex("0c68a042fcd1b2eb0302dcf8"),
    "lcd_commit": bytes.fromhex("fff713fd054801210170c0f8"),
    "lcd_full_clear": bytes.fromhex("62684ff4163111489047e169"),
    "lcd_ready": bytes.fromhex("0170c0f80480029803b0bde8"),
    "post_ui_event": bytes.fromhex("4df804ed83b08df800008df8"),
}
_GP150_SDRAM_SIGS = {
    "lv_tick_get": bytes.fromhex("0349012248680a700b78002b"),
    "lv_flush_done": bytes.fromhex("28690028f6d160680027eff7"),
}
_GP150_V111_DEFAULTS = {
    "memcpy": 0x00001004,
    "memmove": 0x0000108E,
    "memcpy4": 0x00001112,
    "aeabi_memset": 0x000011F0,
    "memclr": 0x00001200,
    "memclr4": 0x00001244,
    "flash_read": 0x00010B5C,
    "flash_write": 0x00010A98,
    "flash_erase": 0x00010978,
    "delay_skip": 0x00022986,
    "lv_tick_get": 0x8002F6D4,
    "lv_flush_done": 0x8003058C,
    "lcd_commit": 0x0002FEFE,
    "lcd_full_clear": 0x0002FDF0,
    "lcd_ready": 0x0002FF06,
    "post_ui_event": 0x0002A770,
}


def _resolve_gp150_hooks(itcm: bytes, sdram: bytes) -> dict[str, int]:
    hooks: dict[str, int] = {}
    for name, sig in _GP150_ITCM_SIGS.items():
        pos = itcm.find(sig)
        if pos >= 0:
            hooks[name] = pos
        elif name in _GP150_V111_DEFAULTS and itcm[(_GP150_V111_DEFAULTS[name]):(_GP150_V111_DEFAULTS[name]) + 4] == sig[:4]:
            hooks[name] = _GP150_V111_DEFAULTS[name]
    for name, sig in _GP150_SDRAM_SIGS.items():
        pos = sdram.find(sig)
        if pos >= 0:
            hooks[name] = SDRAM_BASE + pos
        else:
            d = _GP150_V111_DEFAULTS[name] - SDRAM_BASE
            if sdram[d : d + 4] == sig[:4]:
                hooks[name] = _GP150_V111_DEFAULTS[name]
    return hooks


def _unpack_gp150_fw(fw_path: Path) -> tuple[Path, str]:
    raw = fw_path.read_bytes()
    if raw[:4] != b"HTFW":
        raise ValueError(f"Expected HTFW container in {fw_path}, got {raw[:4]!r}")
    fw_hash = hashlib.sha256(raw).hexdigest()[:12]
    out_dir = ROOT / "firmware" / f"unpacked_{fw_hash}"
    if (out_dir / "itcm_00000000.bin").is_file() and (out_dir / "sdram_80000000.bin").is_file():
        return out_dir, fw_hash
    if str(HTFW_TOOLS_DIR) not in sys.path:
        sys.path.insert(0, str(HTFW_TOOLS_DIR))
    import htfw_tool
    fw = htfw_tool.Firmware(raw)
    out_dir.mkdir(parents=True, exist_ok=True)
    for s in fw.sections:
        (out_dir / f"sec_{s.tag}_{s.flash:08x}.bin").write_bytes(fw.data(s))
    sec_b = fw.data(fw.sections[0])
    _, l1, _, _, l2, _ = struct.unpack_from("<6I", sec_b, 0x10)
    itcm = sec_b[0x28 : 0x28 + l1]
    sdram = sec_b[0x28 + l1 : 0x28 + l1 + l2]
    (out_dir / "itcm_00000000.bin").write_bytes(itcm)
    (out_dir / "sdram_80000000.bin").write_bytes(sdram)
    return out_dir, fw_hash


class GP150RT1064Emulator:
    """Real Unicorn Cortex-M7 emulator for Valeton GP-150 (V1.1.1+ HTFW)."""

    def __init__(
        self,
        unpacked_dir: Path | None = None,
        use_snapshot: bool = True,
        snapshot_path: Path | None = None,
        systick_interval: int = 40_000,
        trace_mmio: bool = False,
        on_frame: Optional[Callable[[np.ndarray], None]] = None,
        fw_path: Path | None = None,
    ) -> None:
        self.fw_path = Path(fw_path) if fw_path else _discover_default_fw()
        self.fw_hash = ""
        self.fell_back_to_v111 = False
        if unpacked_dir is not None:
            self.unpacked_dir = Path(unpacked_dir)
            self.snap_path = Path(snapshot_path) if snapshot_path else DEFAULT_SNAP
        elif self.fw_path is not None and self.fw_path.is_file():
            self.unpacked_dir, self.fw_hash = _unpack_gp150_fw(self.fw_path)
            self.snap_path = (
                Path(snapshot_path)
                if snapshot_path
                else (ROOT / "firmware" / f"warm_boot_gp150_{self.fw_hash}.snap")
            )
        elif (UNPACKED_DIR / "itcm_00000000.bin").is_file() and (UNPACKED_DIR / "sdram_80000000.bin").is_file():
            self.fw_path = DEFAULT_FW
            self.unpacked_dir = UNPACKED_DIR
            self.snap_path = Path(snapshot_path) if snapshot_path else DEFAULT_SNAP
        else:
            raise FileNotFoundError(
                "No GP-150 firmware (.bin) found.\n"
                f"Place an official GP-150 Firmware V1.1.1.bin into: {ROOT / 'firmware'}\n"
                "or pass --fw <path/to/GP-150 Firmware V1.1.1.bin>.\n"
                "Download official firmware from https://www.valeton.net/"
            )
        self.systick_interval = systick_interval
        self.trace_mmio = trace_mmio
        self.on_frame = on_frame
        self.loaded_from_snapshot = False

        self.part_itcm = (self.unpacked_dir / "itcm_00000000.bin").read_bytes()
        self.part_sdram = (self.unpacked_dir / "sdram_80000000.bin").read_bytes()
        self.hooks = _resolve_gp150_hooks(self.part_itcm, self.part_sdram)
        if len(self.hooks) < 8 and self.unpacked_dir.resolve() != UNPACKED_DIR.resolve() and (UNPACKED_DIR / "itcm_00000000.bin").is_file():
            print(
                f"[gp150] WARNING: Firmware '{self.fw_path.name}' only matched {len(self.hooks)}/16 hooks "
                f"(< 8 minimum for live LVGL GUI). Falling back to built-in V1.1.1 "
                f"({UNPACKED_DIR.name}, 16/16 hooks + warm snapshot).",
                flush=True,
            )
            self.fell_back_to_v111 = True
            self.fw_path = DEFAULT_FW
            self.fw_hash = ""
            self.unpacked_dir = UNPACKED_DIR
            self.snap_path = DEFAULT_SNAP
            self.part_itcm = (self.unpacked_dir / "itcm_00000000.bin").read_bytes()
            self.part_sdram = (self.unpacked_dir / "sdram_80000000.bin").read_bytes()
            self.hooks = _resolve_gp150_hooks(self.part_itcm, self.part_sdram)
        self.addr_post_ui_event: Optional[int] = self.hooks.get("post_ui_event")

        # Build 16 MB virtual flash from unpacked HTFW sections
        self.flash = bytearray(b"\xFF" * FLASH1_SIZE)
        for fn in sorted(self.unpacked_dir.glob("sec_*_*.bin")):
            parts = fn.stem.split("_")
            if len(parts) == 3:
                faddr = int(parts[2], 16)
                if faddr > 0:
                    blob = fn.read_bytes()
                    end = min(len(self.flash), faddr + len(blob))
                    if end > faddr:
                        self.flash[faddr:end] = blob[: end - faddr]

        self.instructions = 0
        self._systick_accum = 0
        self._tick_count = 0
        self.irq_queue: deque[int] = deque()
        self._nvic_iser = [0] * 8
        self._in_irq = False
        self.faults: list[str] = []
        self._unmapped_n = 0

        self.regs: dict[int, int] = {}
        self.gpio_dr: dict[int, int] = {1: 0, 2: 0, 3: 0, 4: 0}
        self.gpio_inputs: dict[int, dict[int, int]] = {1: {}, 2: {}, 3: {}, 4: {}}
        self.adc_values: dict[int, int] = {1: 2048, 2: 2048}
        self._gpt_cnt = {GPT1_BASE: 0, GPT2_BASE: 0}
        self._tmr_cnt = {b: 0 for b in TMR_BASES}
        self._mmio_seen: set[int] = set()
        self._semihost_buf = bytearray()

        for pll in PLL_REGS:
            self.regs[pll] = 0x80000000
        self.regs[CCM_CDHIPR] = 0
        self.regs[DCDC_REG0] = 0x80000000
        for st in LPUART_STAT_ADDRS:
            self.regs[st] = 0x00C00000
        self.regs[FLEXSPI1_BASE + 0xE0] = 0x00000003
        self.regs[FLEXSPI2_BASE + 0xE0] = 0x00000003

        self.framebuffer = np.zeros((LCD_HEIGHT, LCD_WIDTH, 3), dtype=np.uint8)
        self.frame_count = 0

        self.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
        try:
            from unicorn.arm_const import UC_CPU_ARM_CORTEX_M7
            self.uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M7)
        except Exception:
            pass

        for base, size in (
            (ITCM_BASE, ITCM_SIZE),
            (DTCM_BASE, DTCM_SIZE),
            (OCRAM_BASE, OCRAM_SIZE),
            (SDRAM_BASE, SDRAM_SIZE),
            (FLASH1_BASE, FLASH1_SIZE),
            (FLASH2_BASE, FLASH2_SIZE),
            (MMIO_BASE, MMIO_SIZE),
            (PPB_BASE, PPB_SIZE),
        ):
            self.uc.mem_map(base, size, UC_PROT_ALL)

        self.uc.mem_write(ITCM_BASE, self.part_itcm)
        self.uc.mem_write(SDRAM_BASE, self.part_sdram)
        self.uc.mem_write(FLASH1_BASE, bytes(self.flash))
        self.uc.mem_write(FLASH2_BASE, bytes(self.flash[:FLASH2_SIZE]))

        init_sp, reset_vec = struct.unpack_from("<II", self.part_itcm, 0)
        self.vector_table = list(struct.unpack_from("<176I", self.part_itcm, 0))
        self.uc.reg_write(UC_ARM_REG_SP, init_sp)
        self.uc.reg_write(UC_ARM_REG_PC, reset_vec | 1)
        self.uc.reg_write(UC_ARM_REG_LR, 0xFFFFFFFF)

        try:
            self.uc.reg_write(UC_ARM_REG_C1_C0_2, 0x00F00000)
            self.uc.reg_write(UC_ARM_REG_FPEXC, 0x40000000)
        except UcError:
            pass
        self.uc.mem_write(0xE000ED88, struct.pack("<I", 0x00F00000))

        self._install_hooks()
        if use_snapshot and self.snap_path.is_file():
            self.load_snapshot(self.snap_path)
        print(
            f"[gp150] Loaded firmware: {self.fw_path.name} (dir={self.unpacked_dir.name}, "
            f"snap={self.loaded_from_snapshot}, hooks={len(self.hooks)})",
            flush=True,
        )

    def _force_return(self, r0: int = 0) -> None:
        self.uc.reg_write(UC_ARM_REG_R0, r0 & 0xFFFFFFFF)
        lr = self.uc.reg_read(UC_ARM_REG_LR)
        self.uc.reg_write(UC_ARM_REG_PC, lr | 1)

    def _install_hooks(self) -> None:
        uc = self.uc
        # Scope MMIO hooks strictly to active peripherals (avoids Unicorn 2.1.4 IT-block CPSR bug!)
        for b, e in (
            (0x40080000, 0x40080FFF),  # DCDC
            (0x400C4000, 0x400CBFFF),  # ADC1/2
            (0x400D8000, 0x400D8FFF),  # CCM_ANALOG
            (0x400FC000, 0x400FCFFF),  # CCM
            (0x40184000, 0x401A3FFF),  # LPUART
            (0x401AC000, 0x401B3FFF),  # FLEXIO
            (0x401B8000, 0x401C7FFF),  # GPIO1..4
            (0x401E0000, 0x401F3FFF),  # TMR / GPT
            (0x402A4000, 0x402A8FFF),  # FLEXSPI1/2
            (0x402E0000, 0x402E0FFF),  # USB1
            (0x40384000, 0x4038FFFF),  # SAI
            (0x40394000, 0x403A3FFF),  # LPSPI1..4
            (0x403F0000, 0x403FFFFF),  # LPI2C1..4
        ):
            uc.hook_add(UC_HOOK_MEM_READ, self._hook_mmio_read, begin=b, end=e)
            uc.hook_add(UC_HOOK_MEM_WRITE, self._hook_mmio_write, begin=b, end=e)
        uc.hook_add(UC_HOOK_MEM_READ, self._hook_ppb_read, begin=PPB_BASE, end=PPB_BASE + PPB_SIZE - 1)
        uc.hook_add(UC_HOOK_MEM_WRITE, self._hook_ppb_write, begin=PPB_BASE, end=PPB_BASE + PPB_SIZE - 1)
        uc.hook_add(UC_HOOK_MEM_READ_UNMAPPED | UC_HOOK_MEM_WRITE_UNMAPPED, self._hook_unmapped)

        # Auto-resolved hooks (exact matches on V1.1.1 and compatible HTFW builds)
        self._lv_tick_ms = 0
        hook_map = (
            ("memcpy", self._hook_memcpy),
            ("memmove", self._hook_memcpy),
            ("memcpy4", self._hook_memcpy),
            ("aeabi_memset", self._hook_aeabi_memset),
            ("memclr", self._hook_memclr),
            ("memclr4", self._hook_memclr),
            ("delay_skip", self._hook_delay_skip),
            ("flash_read", self._hook_flash_read),
            ("flash_write", self._hook_flash_write),
            ("flash_erase", self._hook_flash_erase),
            ("lv_tick_get", self._hook_lv_tick_get),
            ("lcd_commit", self._hook_lcd_commit),
            ("lcd_full_clear", self._hook_lcd_full_clear),
            ("lcd_ready", self._hook_lcd_ready),
            ("lv_flush_done", self._hook_lv_flush_done),
        )
        for name, cb in hook_map:
            haddr = self.hooks.get(name)
            if haddr is not None:
                uc.hook_add(UC_HOOK_CODE, cb, begin=haddr, end=haddr)
        self._delay_skip_ret = (self.hooks.get("delay_skip", 0x00022986) + 6) | 1
        self._lv_flush_done_ret = (self.hooks.get("lv_flush_done", 0x8003058C) + 6) | 1
        self._lv_flush_ready_addr = struct.unpack_from("<I", self.part_itcm, 0x2FF18)[0] if len(self.part_itcm) > 0x2FF1C else 0

    def _hook_lv_flush_done(self, uc: Uc, addr: int, size: int, user_data) -> None:
        r5 = uc.reg_read(UC_ARM_REG_R5)
        if 0x20000000 <= r5 < 0x84000000:
            uc.mem_write(r5 + 0x10, b"\x00\x00\x00\x00")
            uc.reg_write(UC_ARM_REG_R0, 0)
            uc.reg_write(UC_ARM_REG_PC, self._lv_flush_done_ret)

    def _hook_lcd_ready(self, uc: Uc, addr: int, size: int, user_data) -> None:
        # Leave lcd_busy = 0 (ready) immediately after we captured the frame in _hook_lcd_commit!
        uc.reg_write(UC_ARM_REG_R1, 0)

    def _hook_lv_tick_get(self, uc: Uc, addr: int, size: int, user_data) -> None:
        self._lv_tick_ms = (self._lv_tick_ms + 80) & 0xFFFFFFFF
        self._force_return(self._lv_tick_ms)

    def _capture_fb(self, addr: int = 0x81E00000) -> None:
        raw = bytes(self.uc.mem_read(addr, LCD_WIDTH * LCD_HEIGHT * 2))
        if len(raw) == LCD_WIDTH * LCD_HEIGHT * 2:
            # ST7789 portrait-transposed LE RGB565: reshape (W, H) and transpose to upright (H, W)
            px = np.frombuffer(raw, dtype="<u2", count=LCD_WIDTH * LCD_HEIGHT).reshape((LCD_WIDTH, LCD_HEIGHT)).T
            self.framebuffer = _RGB565_LUT[px].copy()
            self.frame_count += 1
            if self.on_frame is not None:
                self.on_frame(self.framebuffer)

    def _hook_lcd_full_clear(self, uc: Uc, addr: int, size: int, user_data) -> None:
        self._capture_fb(0x81E00000)
        if self.frame_count <= 5:
            print(f"[gp150-lcd] full #{self.frame_count} @ {addr:#x} mean={self.framebuffer.mean():.1f} max={self.framebuffer.max()}", flush=True)

    def _hook_lcd_commit(self, uc: Uc, addr: int, size: int, user_data) -> None:
        # At 0x0002FEFE (bl #0x2f928): r0=y1, r1=x1, r2=y2, r3=x2, r5=w, r11=h
        y1 = uc.reg_read(UC_ARM_REG_R0) & 0xFFFF
        x1 = uc.reg_read(UC_ARM_REG_R1) & 0xFFFF
        y2 = uc.reg_read(UC_ARM_REG_R2) & 0xFFFF
        x2 = uc.reg_read(UC_ARM_REG_R3) & 0xFFFF
        if x2 < x1 or y2 < y1 or x2 >= LCD_WIDTH or y2 >= LCD_HEIGHT:
            return
        w = x2 - x1 + 1
        h = y2 - y1 + 1
        nbytes = w * h * 2
        if nbytes <= 0 or nbytes > LCD_WIDTH * LCD_HEIGHT * 2:
            return
        raw = bytes(uc.mem_read(0x81E00000, nbytes))
        if len(raw) != nbytes:
            return
        # 0x02FE40 packs the dirty rect transposed into 0x81E00000 with shape (w, h); .T restores LVGL (h, w)
        px = np.frombuffer(raw, dtype="<u2", count=w * h).reshape((w, h)).T
        self.framebuffer[y1 : y1 + h, x1 : x1 + w] = _RGB565_LUT[px]
        self.frame_count += 1
        if self.on_frame is not None:
            self.on_frame(self.framebuffer)
        if self.frame_count <= 5:
            print(f"[gp150-lcd] commit #{self.frame_count} @ {addr:#x} rect=({x1},{y1})-({x2},{y2}) mean={self.framebuffer.mean():.1f} max={self.framebuffer.max()}", flush=True)

    def post_ui_event(self, ev_type: int, ev_id: int, ev_state: int, ev_extra: int = 0) -> None:
        """Inject a native UI/encoder/knob/button event into GP-150 firmware."""
        target = self.addr_post_ui_event
        if target is None:
            return
        uc = self.uc
        saved = list(uc.reg_read_batch(_IRQ_SAVE_CORE_REGS))
        self._in_irq = True
        try:
            uc.reg_write(UC_ARM_REG_R0, int(ev_type) & 0xFFFFFFFF)
            uc.reg_write(UC_ARM_REG_R1, int(ev_id) & 0xFFFFFFFF)
            uc.reg_write(UC_ARM_REG_R2, int(ev_state) & 0xFFFFFFFF)
            uc.reg_write(UC_ARM_REG_R3, int(ev_extra) & 0xFFFFFFFF)
            uc.reg_write(UC_ARM_REG_LR, IRQ_TRAP_ADDR | 1)
            uc.emu_start(target | 1, IRQ_TRAP_ADDR, count=50_000)
        except UcError as exc:
            self.faults.append(f"ui_evt err={exc}")
        finally:
            self._in_irq = False
            if saved[_IRQ_CPSR_IDX] & (1 << 5):
                saved[_IRQ_PC_IDX] |= 1
            uc.reg_write_batch(list(zip(_IRQ_SAVE_CORE_REGS, saved)))

    def _hook_flash_read(self, uc: Uc, addr: int, size: int, user_data) -> None:
        faddr = uc.reg_read(UC_ARM_REG_R1) & (FLASH1_SIZE - 1)
        dst = uc.reg_read(UC_ARM_REG_R2)
        n = uc.reg_read(UC_ARM_REG_R3)
        if n > 0 and faddr + n <= FLASH1_SIZE:
            uc.mem_write(dst, bytes(self.flash[faddr : faddr + n]))
        elif n > 0:
            uc.mem_write(dst, b"\xFF" * n)
        self._force_return(0)

    def _hook_flash_write(self, uc: Uc, addr: int, size: int, user_data) -> None:
        faddr = uc.reg_read(UC_ARM_REG_R1) & (FLASH1_SIZE - 1)
        src = uc.reg_read(UC_ARM_REG_R2)
        n = uc.reg_read(UC_ARM_REG_R3)
        if n > 0 and faddr + n <= FLASH1_SIZE:
            blob = bytes(uc.mem_read(src, n))
            self.flash[faddr : faddr + n] = blob
            uc.mem_write(FLASH1_BASE + faddr, blob)
        self._force_return(0)

    def _hook_flash_erase(self, uc: Uc, addr: int, size: int, user_data) -> None:
        faddr = uc.reg_read(UC_ARM_REG_R1) & ~0xFFF & (FLASH1_SIZE - 1)
        blank = b"\xFF" * 0x1000
        self.flash[faddr : faddr + 0x1000] = blank
        uc.mem_write(FLASH1_BASE + faddr, blank)
        self._force_return(0)

    def save_snapshot(self, path: Path | None = None) -> None:
        out = Path(path) if path else self.snap_path
        regs = [int(self.uc.reg_read(r)) for r in _CORE_REGS]
        chunks = [
            SNAP_MAGIC,
            struct.pack("<18I", *regs),
            struct.pack("<III", self.instructions, self._tick_count, self._lv_tick_ms),
        ]
        for base, size in ((ITCM_BASE, ITCM_SIZE), (DTCM_BASE, DTCM_SIZE), (OCRAM_BASE, OCRAM_SIZE), (SDRAM_BASE, SDRAM_SIZE)):
            chunks.append(bytes(self.uc.mem_read(base, size)))
        chunks.append(self.framebuffer.tobytes())
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_bytes(zlib.compress(b"".join(chunks), level=1))
        print(f"[gp150-snap] Saved warm snapshot -> {out} ({out.stat().st_size / 1024:.0f} KB)", flush=True)

    def load_snapshot(self, path: Path | None = None) -> None:
        p = Path(path) if path else self.snap_path
        raw = zlib.decompress(p.read_bytes())
        magic = raw[:8]
        if magic not in (SNAP_MAGIC, SNAP_MAGIC_V1):
            raise ValueError("Invalid GP-150 snapshot magic")
        off = 8
        regs = struct.unpack_from("<18I", raw, off)
        off += 72
        self.instructions, self._tick_count, self._lv_tick_ms = struct.unpack_from("<III", raw, off)
        off += 12
        for base, size in ((ITCM_BASE, ITCM_SIZE), (DTCM_BASE, DTCM_SIZE), (OCRAM_BASE, OCRAM_SIZE), (SDRAM_BASE, SDRAM_SIZE)):
            self.uc.mem_write(base, raw[off : off + size])
            off += size
        for reg, val in zip(_CORE_REGS, regs):
            self.uc.reg_write(reg, val)
        self.loaded_from_snapshot = True
        fb_bytes = LCD_WIDTH * LCD_HEIGHT * 3
        if magic == SNAP_MAGIC and off + fb_bytes <= len(raw):
            self.framebuffer = np.frombuffer(raw[off : off + fb_bytes], dtype=np.uint8).reshape((LCD_HEIGHT, LCD_WIDTH, 3)).copy()
            self.frame_count += 1
            if self.on_frame is not None:
                self.on_frame(self.framebuffer)
        else:
            self._capture_fb(0x81E00000)

    def _hook_delay_skip(self, uc: Uc, addr: int, size: int, user_data) -> None:
        r0 = uc.reg_read(UC_ARM_REG_R0)
        r1 = uc.reg_read(UC_ARM_REG_R1)
        if 0x20000000 <= r1 < 0x84000000:
            uc.mem_write(r1, struct.pack("<I", r0 & 0xFFFFFFFF))
            uc.reg_write(UC_ARM_REG_R4, r0 & 0xFFFFFFFF)
        uc.reg_write(UC_ARM_REG_PC, self._delay_skip_ret)

    def _hook_memcpy(self, uc: Uc, addr: int, size: int, user_data) -> None:
        dst = uc.reg_read(UC_ARM_REG_R0)
        src = uc.reg_read(UC_ARM_REG_R1)
        n = uc.reg_read(UC_ARM_REG_R2)
        if n > 0:
            uc.mem_write(dst, bytes(uc.mem_read(src, n)))
        self._force_return(dst)

    def _hook_aeabi_memset(self, uc: Uc, addr: int, size: int, user_data) -> None:
        dst = uc.reg_read(UC_ARM_REG_R0)
        n = uc.reg_read(UC_ARM_REG_R1)
        val = uc.reg_read(UC_ARM_REG_R2) & 0xFF
        if n > 0:
            uc.mem_write(dst, bytes([val]) * n)
        self._force_return(dst)

    def _hook_memclr(self, uc: Uc, addr: int, size: int, user_data) -> None:
        dst = uc.reg_read(UC_ARM_REG_R0)
        n = uc.reg_read(UC_ARM_REG_R1)
        if n > 0:
            uc.mem_write(dst, b"\x00" * n)
        self._force_return(dst)

    def _hook_mmio_read(self, uc: Uc, access: int, addr: int, size: int, value: int, user_data) -> None:
        a32 = addr & ~3
        if self.trace_mmio and a32 not in self._mmio_seen:
            self._mmio_seen.add(a32)
            print(f"[gp150-mmio] R {a32:#010x} (pc={uc.reg_read(UC_ARM_REG_PC):#010x})", flush=True)

        val: Optional[int] = None
        if a32 in PLL_REGS:
            val = self.regs.get(a32, 0) | 0x80000000
        elif a32 == 0x400D8270:  # CCM_ANALOG->MISC0 (XTAL24M/XTAL_OK bit 16)
            val = self.regs.get(a32, 0) | 0x00010000
        elif a32 == 0x400D8150:  # CCM_ANALOG->MISC0 (bit 15 XTAL_OK on RT1064)
            val = self.regs.get(a32, 0) | 0x00008000
        elif a32 == CCM_CDHIPR:
            val = 0
        elif a32 == DCDC_REG0:
            val = self.regs.get(DCDC_REG0, 0) | 0x80000000
        elif a32 in LPUART_STAT_ADDRS:
            val = 0x00C00000
        elif a32 == USB1_USBCMD:
            val = self.regs.get(a32, 0) & ~0x02
            self.regs[a32] = val
        elif a32 in (GPT1_BASE, GPT2_BASE):
            val = self.regs.get(a32, 0) & ~0x8000
        elif a32 in (GPT1_BASE + 0x24, GPT2_BASE + 0x24):
            b = a32 - 0x24
            self._gpt_cnt[b] = (self._gpt_cnt[b] + 200) & 0xFFFFFFFF
            val = self._gpt_cnt[b]
        elif a32 in (ADC1_BASE + 0x08, ADC2_BASE + 0x08):
            val = 0x01
        elif a32 == ADC1_BASE + 0x10:
            val = self.adc_values[1]
        elif a32 == ADC2_BASE + 0x10:
            val = self.adc_values[2]
        elif a32 in (ADC1_BASE + 0x44, ADC2_BASE + 0x44):
            val = self.regs.get(a32, 0) & ~0x80
        elif a32 in (ADC1_BASE + 0x48, ADC2_BASE + 0x48):
            val = 0
        elif (a32 & 0xFFFFF000) in GPIO_ADDR_TO_PORT and (a32 & 0xFFF) in (0x00, 0x08):
            base = a32 & 0xFFFFF000
            port = GPIO_ADDR_TO_PORT[base]
            gdir = self.regs.get(base + 0x04, 0)
            v = (self.gpio_dr[port] & gdir) | (~gdir & 0xFFFFFFFF)
            for pin, lvl in self.gpio_inputs[port].items():
                if lvl:
                    v |= 1 << pin
                else:
                    v &= ~(1 << pin)
            val = v & 0xFFFFFFFF
        elif a32 in (FLEXIO1_BASE, FLEXIO2_BASE):
            val = self.regs.get(a32, 0) & ~0x02
        elif a32 in (FLEXIO1_BASE + 0x10, FLEXIO2_BASE + 0x10):
            val = 0x0000000F
        elif FLEXSPI2_BASE <= a32 < FLEXSPI1_BASE + 0x200:
            off = a32 & 0xFFF
            if off == 0x00:
                val = self.regs.get(a32, 0) & ~0x01
            elif off == 0xE0:
                val = 0x00000003
            elif off == 0x14:
                val = 0x00000061
            elif off == 0xF0:
                val = 0x000000FF
            elif off == 0xF4:
                val = 0x00000000
        elif SAI1_BASE <= a32 < SAI3_BASE + 0x4000 and (a32 & 0xFFF) in (0x00, 0x80):
            val = self.regs.get(a32, 0) & ~0x03000000
        elif LPI2C1_BASE <= a32 < LPI2C1_BASE + 0x10000:
            off = a32 & 0xFFF
            if off == 0x10:
                val = self.regs.get(a32, 0) & ~0x02
            elif off == 0x14:
                val = 0x00000001
        elif LPSPI1_BASE <= a32 < LPSPI4_BASE + 0x4000:
            off = a32 & 0xFFF
            if off == 0x10:
                val = self.regs.get(a32, 0) & ~0x02
            elif off == 0x14:
                val = 0x00000401  # TCF | TDF (transfer complete + TX ready)
        else:
            for tb in TMR_BASES:
                if tb <= addr < tb + 0x80 and (addr & 0x1E) == 0x0A:
                    self._tmr_cnt[tb] = (self._tmr_cnt[tb] + 16) & 0xFFFF
                    val = self._tmr_cnt[tb]
                    break
            if val is None:
                val = self.regs.get(a32, 0)

        if val is not None:
            shift = (addr & 3) * 8
            masked = (val >> shift) & ((1 << (size * 8)) - 1)
            uc.mem_write(addr, masked.to_bytes(size, "little"))

    def _hook_mmio_write(self, uc: Uc, access: int, addr: int, size: int, value: int, user_data) -> None:
        a32 = addr & ~3
        if self.trace_mmio and a32 not in self._mmio_seen:
            self._mmio_seen.add(a32)
            print(f"[gp150-mmio] W {a32:#010x} = {value:#010x} (pc={uc.reg_read(UC_ARM_REG_PC):#010x})", flush=True)

        if CCM_ANALOG_BASE <= a32 < CCM_ANALOG_BASE + 0x200:
            off = a32 - CCM_ANALOG_BASE
            base_reg = CCM_ANALOG_BASE + (off & ~0xF)
            op = off & 0xF
            if base_reg in PLL_REGS:
                cur = self.regs.get(base_reg, 0x80000000)
                if op == 0x00:
                    cur = value
                elif op == 0x04:
                    cur |= value
                elif op == 0x08:
                    cur &= ~value
                elif op == 0x0C:
                    cur ^= value
                self.regs[base_reg] = cur | 0x80000000
                return

        if a32 == USB1_USBCMD:
            self.regs[a32] = value & ~0x02
            return
        if a32 == DCDC_REG0:
            self.regs[DCDC_REG0] = (value & 0xFFFFFFFF) | 0x80000000
            return
        if a32 in (GPT1_BASE, GPT2_BASE):
            self.regs[a32] = value & ~0x8000
            return
        if (a32 - 0x08) in LPUART_BASES:
            self.regs[a32] = value & ~0x02
            return
        if a32 in (FLEXIO1_BASE, FLEXIO2_BASE):
            self.regs[a32] = value & ~0x02
            return
        if a32 in (FLEXSPI1_BASE, FLEXSPI2_BASE):
            self.regs[a32] = value & ~0x01
            return
        if a32 in (ADC1_BASE + 0x44, ADC2_BASE + 0x44):
            self.regs[a32] = value & ~0x80
            return
        if SAI1_BASE <= a32 < SAI3_BASE + 0x4000 and (a32 & 0xFFF) in (0x00, 0x80):
            self.regs[a32] = value & ~0x03000000
            return
        if LPI2C1_BASE <= a32 < LPI2C1_BASE + 0x10000 and (a32 & 0xFFF) == 0x10:
            self.regs[a32] = value & ~0x02
            return
        if LPSPI1_BASE <= a32 < LPSPI4_BASE + 0x4000 and (a32 & 0xFFF) == 0x10:
            self.regs[a32] = value & ~0x02
            return
        base = a32 & 0xFFFFF000
        if base in GPIO_ADDR_TO_PORT:
            port = GPIO_ADDR_TO_PORT[base]
            off = a32 - base
            if off == 0x00:
                self.gpio_dr[port] = value & 0xFFFFFFFF
                return
            elif off == 0x84:
                self.gpio_dr[port] |= value & 0xFFFFFFFF
                return
            elif off == 0x88:
                self.gpio_dr[port] &= ~(value & 0xFFFFFFFF)
                return
            elif off == 0x8C:
                self.gpio_dr[port] ^= value & 0xFFFFFFFF
                return
        self.regs[a32] = value & 0xFFFFFFFF

    def _hook_ppb_read(self, uc: Uc, access: int, addr: int, size: int, value: int, user_data) -> None:
        a32 = addr & ~3
        if a32 == 0xE000ED88:
            uc.mem_write(addr, struct.pack("<I", 0x00F00000)[:size])
        elif a32 == 0xE000E018:  # SysTick->VAL (decrement so delay_us finishes cleanly!)
            self._systick_val = (getattr(self, "_systick_val", 0x00FFFFFF) - 10_000) & 0x00FFFFFF
            uc.mem_write(addr, struct.pack("<I", self._systick_val)[:size])
        elif 0xE000E100 <= a32 <= 0xE000E11C:
            uc.mem_write(addr, struct.pack("<I", self._nvic_iser[(a32 - 0xE000E100) >> 2])[:size])
        elif 0xE000E180 <= a32 <= 0xE000E19C:
            uc.mem_write(addr, struct.pack("<I", self._nvic_iser[(a32 - 0xE000E180) >> 2])[:size])

    def _hook_ppb_write(self, uc: Uc, access: int, addr: int, size: int, value: int, user_data) -> None:
        a32 = addr & ~3
        if a32 == 0xE000ED88:
            try:
                uc.reg_write(UC_ARM_REG_C1_C0_2, 0x00F00000)
                uc.reg_write(UC_ARM_REG_FPEXC, 0x40000000)
            except UcError:
                pass
            uc.mem_write(addr, struct.pack("<I", 0x00F00000)[:size])
        elif 0xE000E100 <= a32 <= 0xE000E11C:
            self._nvic_iser[(a32 - 0xE000E100) >> 2] |= value & 0xFFFFFFFF
        elif 0xE000E180 <= a32 <= 0xE000E19C:
            self._nvic_iser[(a32 - 0xE000E180) >> 2] &= ~(value & 0xFFFFFFFF)

    def _hook_unmapped(self, uc: Uc, access: int, addr: int, size: int, value: int, user_data) -> bool:
        pc = uc.reg_read(UC_ARM_REG_PC)
        if self._unmapped_n < 12:
            self.faults.append(f"unmapped addr={addr:#010x} sz={size} pc={pc:#010x}")
            print(f"[gp150-fault] {self.faults[-1]}", flush=True)
            self._unmapped_n += 1
        return False

    def _deliver_irq(self, exc_num: int) -> None:
        if exc_num < 0 or exc_num >= len(self.vector_table):
            return
        handler = self.vector_table[exc_num]
        if not handler or not (handler & ~1):
            return
        uc = self.uc
        saved = list(uc.reg_read_batch(_IRQ_SAVE_CORE_REGS))
        self._in_irq = True
        try:
            uc.reg_write(UC_ARM_REG_LR, IRQ_TRAP_ADDR | 1)
            uc.emu_start(handler | 1, IRQ_TRAP_ADDR, count=50_000)
        except UcError as exc:
            self.faults.append(f"irq={exc_num} handler={handler:#x} err={exc}")
        finally:
            self._in_irq = False
            if saved[_IRQ_CPSR_IDX] & (1 << 5):
                saved[_IRQ_PC_IDX] |= 1
            uc.reg_write_batch(list(zip(_IRQ_SAVE_CORE_REGS, saved)))

    def step(self, max_instructions: int = 200_000) -> int:
        remaining = max(1, int(max_instructions))
        executed = 0
        uc = self.uc
        while remaining > 0:
            while self.irq_queue:
                if uc.reg_read(UC_ARM_REG_PRIMASK) & 1:
                    break
                self._deliver_irq(self.irq_queue.popleft())
            chunk = min(remaining, max(1, self.systick_interval - self._systick_accum))
            pc = uc.reg_read(UC_ARM_REG_PC)
            try:
                uc.emu_start(pc | 1, 0x0007FFFF, count=chunk)
            except UcError as exc:
                epc = uc.reg_read(UC_ARM_REG_PC)
                msg = f"step_err pc={epc:#010x} err={exc}"
                self.faults.append(msg)
                print(f"[gp150-fault] {msg}", flush=True)
                break
            executed += chunk
            remaining -= chunk
            self.instructions += chunk
            self._systick_accum += chunk
            if self._systick_accum >= self.systick_interval:
                self._systick_accum = 0
                self._tick_count += 1
                if SYSTICK_EXC_NUM not in self.irq_queue:
                    self.irq_queue.append(SYSTICK_EXC_NUM)
        return executed


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=120)
    ap.add_argument("--chunk", type=int, default=200_000)
    ap.add_argument("--trace-mmio", action="store_true")
    ap.add_argument("--out", type=Path, default=ROOT / "docs" / "gp150_native_boot.png")
    ap.add_argument("--save-snap", action="store_true")
    args = ap.parse_args()

    t0 = time.perf_counter()
    emu = GP150RT1064Emulator(use_snapshot=False, trace_mmio=args.trace_mmio)
    print(f"[gp150] Initialized in {time.perf_counter()-t0:.2f}s", flush=True)
    for i in range(args.steps):
        emu.step(args.chunk)
        if emu.faults:
            pc = emu.uc.reg_read(UC_ARM_REG_PC)
            lr = emu.uc.reg_read(UC_ARM_REG_LR)
            print(f"[gp150] Stopped at step {i} pc={pc:#010x} lr={lr:#010x} faults={emu.faults[:4]}", flush=True)
            break
        if (i + 1) % 25 == 0:
            pc = emu.uc.reg_read(UC_ARM_REG_PC)
            print(f"[gp150] step={i+1} insn={emu.instructions:,} pc={pc:#010x} frames={emu.frame_count} dt={time.perf_counter()-t0:.1f}s", flush=True)
    if emu.frame_count > 0:
        from PIL import Image
        args.out.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(emu.framebuffer, mode="RGB").save(args.out)
        print(f"[gp150] Saved native LVGL frame -> {args.out} (mean={emu.framebuffer.mean():.1f}, max={emu.framebuffer.max()})", flush=True)
        if args.save_snap:
            emu.save_snapshot()
