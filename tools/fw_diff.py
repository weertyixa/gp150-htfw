#!/usr/bin/env python3
"""fw_diff.py - Compare two Valeton HTFW firmware images (e.g. stock vs modded).

Usage:
    python tools/fw_diff.py <base.bin> <mod.bin>
    python tools/fw_diff.py <base.bin> <mod.bin> --json report.json
"""
from __future__ import annotations

import argparse
import json
import os
import re
import struct
import sys
from pathlib import Path
from typing import Any, Dict, List, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import htfw_tool  # noqa: E402

try:
    import gfx_index  # noqa: E402
except Exception:
    gfx_index = None  # type: ignore

_PRINT_RE = re.compile(rb"[\x20-\x7e]{5,64}")


def _extract_strings(blob: bytes) -> Dict[int, str]:
    out: Dict[int, str] = {}
    for m in _PRINT_RE.finditer(blob):
        out[m.start()] = m.group(0).decode("ascii", "ignore")
    return out


def _diff_ranges(a: bytes, b: bytes, max_ranges: int = 32, merge_gap: int = 4) -> Tuple[int, List[Tuple[int, int]]]:
    n = min(len(a), len(b))
    total = abs(len(a) - len(b))
    ranges: List[Tuple[int, int]] = []
    start = -1
    last = -1
    # Fast chunk scan using memoryview slices
    step = 4096
    for off in range(0, n, step):
        sa = a[off : off + step]
        sb = b[off : off + step]
        if sa == sb:
            continue
        for i in range(min(len(sa), len(sb))):
            if sa[i] != sb[i]:
                total += 1
                pos = off + i
                if start < 0:
                    start = last = pos
                elif pos - last <= merge_gap:
                    last = pos
                else:
                    ranges.append((start, last + 1))
                    start = last = pos
    if start >= 0:
        ranges.append((start, last + 1))
    return total, ranges[:max_ranges]


def _load_images(fw: htfw_tool.Firmware) -> Dict[int, Tuple[int, int, int]]:
    out: Dict[int, Tuple[int, int, int]] = {}
    if gfx_index is None or not fw.body:
        return out
    try:
        entries = gfx_index.find(fw.body)
        for e in entries:
            # Handle dict or object entries cleanly
            if isinstance(e, dict):
                off = int(e.get("pix_off", e.get("off", 0)))
                w = int(e.get("w", 0))
                h = int(e.get("h", 0))
                sz = int(e.get("nbytes", w * h * 3))
            else:
                off = int(getattr(e, "pix_off", getattr(e, "off", 0)))
                w = int(getattr(e, "w", 0))
                h = int(getattr(e, "h", 0))
                sz = int(getattr(e, "nbytes", w * h * 3))
            out[off] = (w, h, sz)
    except Exception:
        pass
    return out


def compare_firmwares(path_a: Path, path_b: Path) -> Dict[str, Any]:
    raw_a = path_a.read_bytes()
    raw_b = path_b.read_bytes()
    fw_a = htfw_tool.Firmware(raw_a)
    fw_b = htfw_tool.Firmware(raw_b)

    report: Dict[str, Any] = {
        "base": {
            "path": str(path_a),
            "model": fw_a.model,
            "version": "V%d.%d.%d" % fw_a.ver if fw_a.ver else "?",
            "size": len(raw_a),
            "payload_size": len(fw_a.body or b""),
            "packed": bool(fw_a.packed),
            "file_crc_ok": bool(htfw_tool.verify_file_crc(raw_a)) if hasattr(htfw_tool, "verify_file_crc") else (struct.unpack_from(">H", raw_a, 4)[0] == htfw_tool.crc16_modbus(raw_a[6:])),
        },
        "mod": {
            "path": str(path_b),
            "model": fw_b.model,
            "version": "V%d.%d.%d" % fw_b.ver if fw_b.ver else "?",
            "size": len(raw_b),
            "payload_size": len(fw_b.body or b""),
            "packed": bool(fw_b.packed),
            "file_crc_ok": bool(htfw_tool.verify_file_crc(raw_b)) if hasattr(htfw_tool, "verify_file_crc") else (struct.unpack_from(">H", raw_b, 4)[0] == htfw_tool.crc16_modbus(raw_b[6:])),
        },
        "sections": [],
        "code_ranges": {},
        "changed_images": [],
        "changed_strings": [],
    }

    body_a = fw_a.body or b""
    body_b = fw_b.body or b""
    sec_a = {s.tag: s for s in fw_a.sections}
    sec_b = {s.tag: s for s in fw_b.sections}
    for tag in sorted(set(sec_a) | set(sec_b)):
        sa = sec_a.get(tag)
        sb = sec_b.get(tag)
        if sa and sb:
            da = body_a[sa.off : sa.off + sa.len]
            db = body_b[sb.off : sb.off + sb.len]
            diff_bytes, ranges = _diff_ranges(da, db, max_ranges=16)
            report["sections"].append({
                "tag": tag,
                "flash_a": f"0x{sa.flash:08X}",
                "flash_b": f"0x{sb.flash:08X}",
                "len_a": sa.len,
                "len_b": sb.len,
                "diff_bytes": diff_bytes,
                "ranges": [[f"0x{r0:X}", f"0x{r1:X}"] for r0, r1 in ranges],
            })
        else:
            report["sections"].append({
                "tag": tag,
                "only_in": "base" if sa else "mod",
                "len_a": sa.len if sa else 0,
                "len_b": sb.len if sb else 0,
            })

    # Inspect ITCM/SDRAM splits inside section 'b'
    if "b" in sec_a and "b" in sec_b:
        ba = body_a[sec_a["b"].off : sec_a["b"].off + sec_a["b"].len]
        bb = body_b[sec_b["b"].off : sec_b["b"].off + sec_b["b"].len]
        if len(ba) >= 0x28 and len(bb) >= 0x28:
            _, l1a, _, _, l2a, _ = struct.unpack_from("<6I", ba, 0x10)
            _, l1b, _, _, l2b, _ = struct.unpack_from("<6I", bb, 0x10)
            if 0x28 + l1a + l2a <= len(ba) and 0x28 + l1b + l2b <= len(bb):
                itcm_n, itcm_r = _diff_ranges(ba[0x28 : 0x28 + l1a], bb[0x28 : 0x28 + l1b], max_ranges=20)
                sd_n, sd_r = _diff_ranges(
                    ba[0x28 + l1a : 0x28 + l1a + l2a],
                    bb[0x28 + l1b : 0x28 + l1b + l2b],
                    max_ranges=20,
                )
                report["code_ranges"] = {
                    "itcm_diff_bytes": itcm_n,
                    "itcm_ranges": [[f"0x{r0:08X}", f"0x{r1:08X}"] for r0, r1 in itcm_r],
                    "sdram_diff_bytes": sd_n,
                    "sdram_ranges": [[f"0x{0x80000000 + r0:08X}", f"0x{0x80000000 + r1:08X}"] for r0, r1 in sd_r],
                }

    # Changed LVGL image descriptors (when payload sizes match)
    if len(body_a) == len(body_b):
        imgs = _load_images(fw_a)
        for off, (w, h, sz) in sorted(imgs.items()):
            if off + sz <= len(body_a) and body_a[off : off + sz] != body_b[off : off + sz]:
                report["changed_images"].append({"off": f"0x{off:X}", "w": w, "h": h, "bytes": sz})

    # Changed strings (only sample first 40 for readability)
    if len(body_a) == len(body_b):
        sa_map = _extract_strings(body_a)
        sb_map = _extract_strings(body_b)
        for off, txt_a in sa_map.items():
            txt_b = sb_map.get(off)
            if txt_b is not None and txt_a != txt_b:
                report["changed_strings"].append({"off": f"0x{off:X}", "base": txt_a, "mod": txt_b})
                if len(report["changed_strings"]) >= 40:
                    break
    else:
        set_a = set(_extract_strings(body_a).values())
        set_b = set(_extract_strings(body_b).values())
        only_b = sorted(set_b - set_a)[:25]
        report["changed_strings"] = [{"added": s} for s in only_b]

    return report


def print_report(rep: Dict[str, Any]) -> None:
    a, b = rep["base"], rep["mod"]
    print("=== HTFW Firmware Diff ===")
    print(f"Base: {a['model']} {a['version']} | {a['size']:,} B (payload {a['payload_size']:,} B, packed={a['packed']}, crc_ok={a['file_crc_ok']})")
    print(f"Mod : {b['model']} {b['version']} | {b['size']:,} B (payload {b['payload_size']:,} B, packed={b['packed']}, crc_ok={b['file_crc_ok']})")
    print("\n--- Sections ---")
    for s in rep["sections"]:
        if "only_in" in s:
            print(f"  [{s['tag']}] ONLY IN {s['only_in'].upper()} ({s['len_a']} / {s['len_b']} B)")
        else:
            status = "IDENTICAL" if s["diff_bytes"] == 0 else f"{s['diff_bytes']:,} diff bytes"
            print(f"  [{s['tag']}] {s['len_a']:,} -> {s['len_b']:,} B | {status}")
            for r0, r1 in s["ranges"][:4]:
                print(f"       {r0}..{r1}")
    cr = rep.get("code_ranges") or {}
    if cr:
        print("\n--- Code / Load-Table Splits (sec b) ---")
        print(f"  ITCM  (0x00000000): {cr['itcm_diff_bytes']:,} diff bytes")
        for r0, r1 in cr["itcm_ranges"][:6]:
            print(f"       {r0}..{r1}")
        print(f"  SDRAM (0x80000000): {cr['sdram_diff_bytes']:,} diff bytes")
        for r0, r1 in cr["sdram_ranges"][:6]:
            print(f"       {r0}..{r1}")
    imgs = rep.get("changed_images") or []
    print(f"\n--- Changed Images: {len(imgs)} ---")
    for im in imgs[:12]:
        print(f"  {im['off']} ({im['w']}x{im['h']}, {im['bytes']} B)")
    strs = rep.get("changed_strings") or []
    print(f"\n--- String Changes (showing {len(strs)}) ---")
    for st in strs[:15]:
        if "added" in st:
            print(f"  + {st['added']!r}")
        else:
            print(f"  {st['off']}: {st['base']!r} -> {st['mod']!r}")


def main() -> int:
    ap = argparse.ArgumentParser(description="Diff two Valeton HTFW firmware images")
    ap.add_argument("base", type=Path, help="Base/stock firmware .bin")
    ap.add_argument("mod", type=Path, help="Modified/target firmware .bin")
    ap.add_argument("--json", type=Path, default=None, help="Optional JSON report path")
    args = ap.parse_args()
    if not args.base.is_file() or not args.mod.is_file():
        print("Error: both firmware files must exist", file=sys.stderr)
        return 1
    rep = compare_firmwares(args.base, args.mod)
    print_report(rep)
    if args.json:
        args.json.write_text(json.dumps(rep, indent=2), encoding="utf-8")
        print(f"\nWrote JSON report -> {args.json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
