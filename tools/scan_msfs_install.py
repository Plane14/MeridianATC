"""Static MSFS aircraft-package inventory for the no-sim campaign.

Read-only scanner intended for the user's Windows installation once the machine
is reachable. It inventories aircraft.cfg / flight_model.cfg / engines.cfg data
without launching MSFS and emits JSON that can replace the conservative fleet
calibrations in tools/nosim_fleet.py.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import time
from datetime import UTC, datetime
from pathlib import Path

SECTION_RE = re.compile(r"^\s*\[([^\]]+)\]")
KEY_RE = re.compile(r"^\s*([A-Za-z0-9_. -]+?)\s*=\s*(.*?)\s*$")

ENGINE_TYPES = {
    0: "piston",
    1: "jet",
    2: "glider",
    3: "turboshaft",
    4: "turboprop",
}


def strip_comment(line: str) -> str:
    # MSFS configuration comments are semicolon-led. Values in this file format
    # do not use quoted semicolons in the fields consumed here.
    return line.split(";", 1)[0].strip()


def parse_cfg(path: Path) -> dict[str, list[dict[str, str]]]:
    sections: dict[str, list[dict[str, str]]] = {}
    current_name = ""
    current: dict[str, str] | None = None
    try:
        lines = path.read_text(encoding="utf-8-sig", errors="replace").splitlines()
    except OSError:
        return sections
    for raw in lines:
        line = strip_comment(raw)
        if not line:
            continue
        sec = SECTION_RE.match(line)
        if sec:
            current_name = sec.group(1).strip().lower()
            current = {}
            sections.setdefault(current_name, []).append(current)
            continue
        key = KEY_RE.match(line)
        if key and current is not None:
            current[key.group(1).strip().lower()] = key.group(2).strip().strip('"')
    return sections


def first(sections: dict[str, list[dict[str, str]]], name: str) -> dict[str, str]:
    rows = sections.get(name.lower(), [])
    return rows[0] if rows else {}


def number(value, default=0.0) -> float:
    try:
        return float(str(value).replace(",", "").strip())
    except (TypeError, ValueError):
        return default


def integer(value, default=0) -> int:
    try:
        return int(round(float(str(value).replace(",", "").strip())))
    except (TypeError, ValueError):
        return default


def choose(*values: str) -> str:
    for value in values:
        if str(value or "").strip():
            return str(value).strip()
    return ""


def package_hint(path: Path, roots: list[Path]) -> str:
    text = str(path).replace("/", "\\").lower()
    for root in roots:
        try:
            return str(path.relative_to(root))
        except ValueError:
            continue
    return text


def scan_one(aircraft_cfg: Path, roots: list[Path]) -> dict:
    folder = aircraft_cfg.parent
    aircraft = parse_cfg(aircraft_cfg)
    flight_model = parse_cfg(folder / "flight_model.cfg")
    engines = parse_cfg(folder / "engines.cfg")
    fltsim = first(aircraft, "fltsim.0")
    general = first(aircraft, "general")
    fm_general = first(flight_model, "general")
    fm_engine = first(flight_model, "engine")
    reference = first(flight_model, "reference speeds")
    fuel = first(flight_model, "fuel")
    eng_general = first(engines, "general")

    # Different generations put the same facts in different sections. Prefer
    # the aircraft cfg identity and the flight model/engine model calibration.
    title = choose(fltsim.get("title"), general.get("title"), folder.name)
    atc_model = choose(fltsim.get("atc_model"), fltsim.get("icao_type_designator"),
                       fltsim.get("atc_type"), fltsim.get("atc_id"))
    category = choose(fltsim.get("category"), general.get("category"))
    engine_type_raw = integer(choose(fm_engine.get("engine_type"), fm_general.get("engine_type"),
                                     eng_general.get("engine_type"), general.get("engine_type")), -1)
    propulsion = ENGINE_TYPES.get(engine_type_raw, "unknown")
    engines_count = integer(choose(fm_general.get("number_of_engines"), fm_engine.get("number_of_engines"),
                                   eng_general.get("number_of_engines"), general.get("number_of_engines")), 0)
    helicopter = "heli" in category.lower() or engine_type_raw == 3 or (folder / "rotorcraft.cfg").exists()
    fuel_capacity = number(choose(fuel.get("total_capacity"), fuel.get("fuel_capacity"),
                                  fm_general.get("fuel_capacity")), 0.0)
    if not fuel_capacity:
        # Many MSFS files model individual tanks instead of one total.
        fuel_capacity = sum(number(v) for sec in flight_model.values() for row in sec
                            for k, v in row.items() if k.startswith("tank") and k.endswith("capacity"))
    entry = {
        "title": title,
        "icao": atc_model.upper(),
        "atc_type": fltsim.get("atc_type", ""),
        "atc_model": fltsim.get("atc_model", ""),
        "atc_id": fltsim.get("atc_id", ""),
        "category": category,
        "mode": "rotorcraft" if helicopter else "fixed",
        "propulsion": propulsion,
        "engines": engines_count,
        "cruise_kt": integer(choose(general.get("cruise_speed"), fm_general.get("cruise_speed"),
                                    reference.get("cruise_speed")), 0),
        "ceiling_ft": integer(choose(reference.get("max_altitude"), general.get("max_altitude"),
                                     fm_general.get("max_altitude")), 0),
        "stall_kt": number(choose(reference.get("stall_speed_clean"), reference.get("stall_speed"),
                                  fm_general.get("stall_speed_clean")), 0.0),
        "vref_kt": number(choose(reference.get("reference_approach_speed"),
                                 reference.get("approach_speed")), 0.0),
        "fuel_gal": fuel_capacity,
        "aircraft_cfg": str(aircraft_cfg),
        "package_relative_path": package_hint(aircraft_cfg, roots),
        "first_party_hint": ("\\official\\" in str(aircraft_cfg).replace("/", "\\").lower()
                             or "\\microsoft" in str(aircraft_cfg).replace("/", "\\").lower()
                             or "\\asobo" in str(aircraft_cfg).replace("/", "\\").lower()),
    }
    return entry


def default_roots() -> list[Path]:
    local = os.environ.get("LOCALAPPDATA", "")
    candidates = []
    if local:
        packages = Path(local) / "Packages"
        for pattern in (
            "Microsoft.Limitless_8wekyb3d8bbwe/LocalCache/Packages",
            "Microsoft.FlightSimulator2024_8wekyb3d8bbwe/LocalCache/Packages",
            "Microsoft.FlightSimulator_8wekyb3d8bbwe/LocalCache/Packages",
        ):
            candidates.append(packages / pattern)
    candidates.extend([
        Path(r"C:\Program Files (x86)\Steam\steamapps\common\MicrosoftFlightSimulator2024\Packages"),
        Path(r"C:\Program Files (x86)\Steam\steamapps\common\MicrosoftFlightSimulator\Packages"),
        Path(r"C:\MSFS2024\Packages"),
        Path(r"D:\MSFS2024\Packages"),
    ])
    return candidates


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("roots", nargs="*", type=Path,
                        help="MSFS Packages roots; default probes common Store/Steam locations")
    parser.add_argument("--out", type=Path, default=Path("reports/msfs_install_scan.json"))
    parser.add_argument("--include-third-party", action="store_true",
                        help="include community/add-on packages instead of only first-party hints")
    args = parser.parse_args()
    roots = [p.expanduser() for p in (args.roots or default_roots())]
    existing = [p for p in roots if p.exists()]
    started = time.time()
    rows = []
    warnings = []
    for root in existing:
        try:
            files = sorted(root.rglob("aircraft.cfg"), key=lambda p: str(p).lower())
        except OSError as exc:
            warnings.append(f"scan failed under {root}: {exc}")
            continue
        for path in files:
            row = scan_one(path, existing)
            if args.include_third_party or row["first_party_hint"]:
                rows.append(row)
    payload = {
        "scan_utc": datetime.now(UTC).isoformat(timespec="seconds"),
        "mode": "static/read-only filesystem scan; simulator was not queried live",
        "roots_requested": [str(x) for x in roots],
        "roots_found": [str(x) for x in existing],
        "aircraft_count": len(rows),
        "elapsed_seconds": round(time.time() - started, 3),
        "warnings": warnings,
        "aircraft": sorted(rows, key=lambda x: (x["title"].lower(), x["aircraft_cfg"])),
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8")
    print(json.dumps({k: payload[k] for k in ("scan_utc", "roots_found", "aircraft_count", "warnings")},
                     indent=2))
    return 0 if existing else 2


if __name__ == "__main__":
    raise SystemExit(main())
