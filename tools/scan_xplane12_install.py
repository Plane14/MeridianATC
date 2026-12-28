"""Static X-Plane 12 installation inventory for MeridianATC debugging.

Reads files only. Writes a plain-text inventory to `OUT`.
"""
from __future__ import annotations

import hashlib
import os
import re
import time
from collections import defaultdict
from datetime import UTC, datetime
from pathlib import Path

ROOT = Path(r"G:\X-Plane 12")
OUT = Path(r"D:\MeridianATC\logs\xplane12_install_scan.txt")

SCAN_CONTENT_ROOTS = [
    ROOT / "Aircraft",
    ROOT / "Resources" / "plugins",
    ROOT / "ClassicJetSimUtils",
]
TEXT_EXTENSIONS = {
    ".acf", ".cfg", ".csv", ".fxml", ".ini", ".json", ".lua", ".md",
    ".py", ".txt", ".xml", ".yaml", ".yml",
}
MAX_TEXT_BYTES = 64 * 1024 * 1024
TOKEN_RE = re.compile(rb"(?<![A-Za-z0-9_])((?:sim|laminar)/[A-Za-z0-9_./%+\-\[\]]{2,240})")
ACF_KEY_RE = re.compile(rb"^P\s+(acf/[^\s]+)\s+([^\r\n]+)", re.M)

started = time.time()
warnings = []
core_datarefs = []
core_commands = []
aircraft_rows = []
plugin_rows = []
root_file_rows = []
ref_hits = defaultdict(lambda: {"count": 0, "files": set()})
scanned_files = 0
scanned_bytes = 0
skipped_large = 0
all_file_count = 0
all_file_bytes = 0


def sha256_head(path: Path, limit: int = 8 * 1024 * 1024) -> str:
    h = hashlib.sha256()
    try:
        with path.open("rb") as fh:
            remaining = limit
            while remaining > 0:
                block = fh.read(min(1024 * 1024, remaining))
                if not block:
                    break
                h.update(block)
                remaining -= len(block)
        return h.hexdigest()[:16]
    except OSError as exc:
        warnings.append(f"hash failed: {path}: {exc}")
        return "-"


def rel(path: Path) -> str:
    try:
        return str(path.relative_to(ROOT)).replace("/", "\\")
    except ValueError:
        return str(path)


def scan_reference_file(path: Path):
    global scanned_files, scanned_bytes, skipped_large
    try:
        size = path.stat().st_size
    except OSError as exc:
        warnings.append(f"stat failed: {path}: {exc}")
        return
    if size > MAX_TEXT_BYTES:
        skipped_large += 1
        return
    try:
        data = path.read_bytes()
    except OSError as exc:
        warnings.append(f"read failed: {path}: {exc}")
        return
    scanned_files += 1
    scanned_bytes += size
    seen_in_file = defaultdict(int)
    for match in TOKEN_RE.finditer(data):
        token = match.group(1).decode("ascii", "replace").rstrip(".,;)\"'")
        seen_in_file[token] += 1
    for token, count in seen_in_file.items():
        hit = ref_hits[token]
        hit["count"] += count
        if len(hit["files"]) < 12:
            hit["files"].add(rel(path))


def parse_acf(path: Path):
    try:
        data = path.read_bytes()
    except OSError as exc:
        warnings.append(f"acf read failed: {path}: {exc}")
        return {}
    values = {}
    for key, value in ACF_KEY_RE.findall(data[:12 * 1024 * 1024]):
        k = key.decode("ascii", "replace")
        if k in {
            "acf/_ICAO", "acf/_tailnum", "acf/_name", "acf/_manufacturer",
            "acf/_author", "acf/_descr", "acf/_studio", "acf/_max_atc_alt_ft",
        }:
            values[k] = value.decode("utf-8", "replace").strip()
    return values


for child in sorted(ROOT.iterdir(), key=lambda p: p.name.lower()):
    try:
        if child.is_file():
            st = child.stat()
            root_file_rows.append((child.name, st.st_size, datetime.fromtimestamp(st.st_mtime).isoformat(timespec="seconds")))
    except OSError as exc:
        warnings.append(f"root stat failed: {child}: {exc}")

# Enumerate targeted installation content. This intentionally skips multi-GB
# scenery payloads for content scanning, while still inventorying their file counts.
for base in SCAN_CONTENT_ROOTS:
    if not base.exists():
        warnings.append(f"missing scan root: {base}")
        continue
    for dirpath, dirnames, filenames in os.walk(base):
        dirnames.sort()
        for filename in sorted(filenames):
            path = Path(dirpath) / filename
            all_file_count += 1
            try:
                size = path.stat().st_size
                all_file_bytes += size
            except OSError:
                size = 0
            suffix = path.suffix.lower()
            if suffix == ".acf":
                meta = parse_acf(path)
                aircraft_rows.append((rel(path), size, meta))
            if suffix in TEXT_EXTENSIONS:
                scan_reference_file(path)

# Find core reference files under Resources only; these are X-Plane's own lists.
resources = ROOT / "Resources"
if resources.exists():
    for dirpath, dirnames, filenames in os.walk(resources):
        dirnames.sort()
        for filename in sorted(filenames):
            lower = filename.lower()
            path = Path(dirpath) / filename
            if lower == "datarefs.txt":
                try:
                    lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
                except OSError as exc:
                    warnings.append(f"datarefs read failed: {path}: {exc}")
                    lines = []
                core_datarefs.append((rel(path), len(lines), sha256_head(path), lines[:]))
            elif lower == "commands.txt":
                try:
                    lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
                except OSError as exc:
                    warnings.append(f"commands read failed: {path}: {exc}")
                    lines = []
                core_commands.append((rel(path), len(lines), sha256_head(path), lines[:]))

plugins_root = ROOT / "Resources" / "plugins"
if plugins_root.exists():
    for path in sorted(plugins_root.rglob("*"), key=lambda p: str(p).lower()):
        if not path.is_file():
            continue
        if path.suffix.lower() in {".xpl", ".dll", ".exe", ".lua", ".py", ".txt", ".json", ".xml", ".ini", ".cfg"}:
            try:
                st = path.stat()
                plugin_rows.append((rel(path), st.st_size, datetime.fromtimestamp(st.st_mtime).isoformat(timespec="seconds")))
            except OSError as exc:
                warnings.append(f"plugin stat failed: {path}: {exc}")

lines = []
add = lines.append
add("X-PLANE 12 STATIC INSTALL SCAN")
add("=" * 80)
add(f"Scan UTC: {datetime.now(UTC).isoformat(timespec='seconds')}")
add(f"Install root: {ROOT}")
add("Mode: static/read-only filesystem scan; simulator was not queried live")
add("Scope: Aircraft, Resources/plugins, ClassicJetSimUtils content scan; core DataRefs/Commands under Resources")
add("")
add("SUMMARY")
add("-" * 80)
add(f"Targeted files enumerated: {all_file_count}")
add(f"Targeted payload size: {all_file_bytes / (1024**3):.2f} GiB")
add(f"Text files content-scanned: {scanned_files} ({scanned_bytes / (1024**2):.1f} MiB)")
add(f"Large text-like files skipped above {MAX_TEXT_BYTES // (1024**2)} MiB: {skipped_large}")
add(f"Aircraft .acf files found: {len(aircraft_rows)}")
add(f"Plugin/support files inventoried: {len(plugin_rows)}")
add(f"Unique sim/laminar reference tokens found: {len(ref_hits)}")
add(f"Core DataRefs.txt files found: {len(core_datarefs)}")
add(f"Core Commands.txt files found: {len(core_commands)}")
add(f"Elapsed seconds: {time.time() - started:.1f}")
add("")
add("CORE DATAREF FILES")
add("-" * 80)
for path, count, digest, _sample in core_datarefs:
    add(f"{path} | lines={count} | sha256-head={digest}")
if not core_datarefs:
    add("NONE FOUND")
add("")
add("CORE COMMAND FILES")
add("-" * 80)
for path, count, digest, _sample in core_commands:
    add(f"{path} | lines={count} | sha256-head={digest}")
if not core_commands:
    add("NONE FOUND")
add("")
add("ROOT FILES")
add("-" * 80)
for name, size, mtime in root_file_rows:
    add(f"{name} | {size} bytes | modified {mtime}")
add("")
add("AIRCRAFT INVENTORY (.acf)")
add("-" * 80)
for path, size, meta in aircraft_rows:
    add(
        f"{path} | {size} bytes | ICAO={meta.get('acf/_ICAO','')} | "
        f"name={meta.get('acf/_name','')} | manufacturer={meta.get('acf/_manufacturer','')} | "
        f"tail={meta.get('acf/_tailnum','')} | author={meta.get('acf/_author','')}"
    )
if not aircraft_rows:
    add("NONE FOUND")
add("")
add("PLUGIN/SUPPORT FILE INVENTORY")
add("-" * 80)
for path, size, mtime in plugin_rows:
    add(f"{path} | {size} bytes | modified {mtime}")
if not plugin_rows:
    add("NONE FOUND")
add("")
add("SIM/LAMINAR REFERENCE TOKENS EXTRACTED FROM TEXT CONTENT")
add("-" * 80)
add("token | occurrences | example files")
for token in sorted(ref_hits):
    hit = ref_hits[token]
    files = "; ".join(sorted(hit["files"]))
    add(f"{token} | {hit['count']} | {files}")
add("")
add("SCAN WARNINGS")
add("-" * 80)
if warnings:
    lines.extend(warnings)
else:
    add("none")
add("")
add("END OF SCAN")

OUT.parent.mkdir(parents=True, exist_ok=True)
OUT.write_text("\n".join(lines) + "\n", encoding="utf-8")
print(str(OUT))
print(f"lines={len(lines)} refs={len(ref_hits)} aircraft={len(aircraft_rows)} warnings={len(warnings)}")
