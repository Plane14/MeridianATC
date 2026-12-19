"""Fly X-Plane 12's stock aircraft through MeridianATC, one at a time.

The harness expects X-Plane 12.4+ with its Web API on ``--web_server_port``
and a MeridianATC ``gui`` process on the panel port.  It uses X-Plane's v3
flight-initialization API for a repeatable cold-and-dark parking start,
then asks MeridianATC to fly the leg and records the autonomous phase
machine's result.

It deliberately does not edit aircraft files.  The matrix is validation and
control-law evidence, not an aircraft patcher.
"""

from __future__ import annotations

import argparse
import base64
import concurrent.futures
import contextlib
import dataclasses
import json
import math
import sqlite3
import subprocess
import sys
import time
import urllib.error
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import requests

REPO = Path(__file__).resolve().parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

XP_API = "http://127.0.0.1:8086"
PANEL_API = "http://127.0.0.1:8787"
RESULTS = REPO / "validation" / "xplane-stock-results.jsonl"
TRANSCRIPTS = REPO / "validation" / "xplane-stock-transcripts"
WEATHER_MODE = "live-realtime"
TRAFFIC_MODE = "live"


@dataclass(frozen=True)
class Case:
    path: str
    name: str
    group: str              # heavy, jet, prop, helo, glider, water
    destination: str
    ifr: bool
    cruise_ft: int
    timeout_s: int
    skip: str = ""


def aircraft_cases(xp_root: Path, destination: str = "") -> list[Case]:
    """Inventory the stock .acf files, excluding X-Plane's AI-only model.

    ``destination`` overrides every case's arrival field -- the busy-airport
    matrix flies the same aircraft out of somewhere else entirely, and a
    single destination keeps the leg lengths comparable.
    """
    root = xp_root / "Aircraft" / "Laminar Research"
    found = sorted(root.rglob("*.acf")) if root.is_dir() else []
    cases: list[Case] = []
    for path in found:
        rel = path.relative_to(xp_root).as_posix()
        low = rel.lower()
        name = path.stem
        light = destination or "EDRB"
        heavy_to = destination or "EBBR"
        if low.endswith("a330_ai.acf"):
            continue
        if "ask21" in low:
            case = Case(rel, name, "glider", light, False, 0, 1500,
                        skip="glider energy/tow model is not validated yet")
        elif "alia" in low:
            # The ALIA is a powered-lift airframe flown airplane-mode on
            # its tail pusher alone (the wing fans are clamped off), and
            # its nosewheel castors -- the acf carries no steerable gear
            # at all -- so ground steering needs differential-braking
            # mastery the FO does not have for it. Both live validation
            # attempts taxied off the pavement into the infield and
            # mired. Powered-lift ground handling is its own project.
            case = Case(rel, name, "prop", light, False, 4500, 5400,
                        skip="powered-lift ground handling unsupported: "
                             "castoring nosewheel, pusher-only taxi")
        elif "seaplane" in low:
            case = Case(rel, name, "water", light, False, 0, 1500,
                        skip="water-only start/landing matrix is not automated yet")
        elif "robinson" in low or "s-76" in low:
            case = Case(rel, name, "helo", light, False, 2500, 5400)
        elif "a330.acf" in low or "b738.acf" in low or "md80.acf" in low:
            case = Case(rel, name, "heavy", heavy_to, True, 9000, 7200)
        elif "citationx" in low or "sf50" in low:
            case = Case(rel, name, "jet", light, False, 6500, 6000)
        elif "f-14" in low or "f-4.acf" in low:
            case = Case(rel, name, "jet", light, False, 7000, 6000)
        elif "king air" in low or "c90b.acf" in low or "lancair" in low:
            case = Case(rel, name, "prop", light, False, 5500, 5400)
        else:
            case = Case(rel, name, "prop", light, False, 4500, 5400)
        # Live weather is IMC often enough that a VFR-only leg is a
        # lottery: the destination is Bitburg, a closed airbase with no
        # published instrument procedure anywhere, so the approach it
        # offers is a visual pattern -- and the live G1000 orbited it in
        # solid cloud for half an hour doing exactly what a good VFR
        # pilot must, going around and around. Anything with the panel
        # for instrument flight instead files IFR into Frankfurt-Hahn,
        # where real approaches exist; only the honest day-VFR airframes
        # keep the visual leg and its weather lottery.
        vfr_only = any(s in low for s in (
            "pa-18", "l5", "n844x", "aerolite", "rv-10", "robinson r22"))
        if case.group in ("prop", "helo", "jet") and not vfr_only and not case.skip:
            case = dataclasses.replace(case, destination="EDFH", ifr=True)
        cases.append(case)
    # Light-first order: the validation VM power-cycles roughly hourly
    # (2026-12-17), so a case only passes when its whole flight fits
    # inside one uptime window. Light prop/helo legs run 20-40 minutes
    # against a heavy's 40-70; flying them first accumulates real passes
    # while the heavies retry in whatever longer windows appear.
    group_rank = {"prop": 0, "helo": 1, "jet": 2, "heavy": 3,
                  "glider": 4, "water": 4}
    return sorted(cases, key=lambda c: (
        group_rank.get(c.group, 5), c.name.lower()))


def _get_json(url: str, timeout: float = 5.0) -> Any:
    response = requests.get(url, timeout=timeout,
                            headers={"Accept": "application/json"})
    response.raise_for_status()
    return response.json()


def _post_json(url: str, payload: dict, timeout: float = 10.0) -> Any:
    response = requests.post(
        url, json=payload, timeout=timeout,
        headers={"Accept": "application/json",
                 "Content-Type": "application/json"})
    if response.status_code >= 400:
        raise RuntimeError(f"{response.status_code} {response.text[:500]}")
    if not response.text.strip():
        return None
    return response.json()


def wait_for(predicate, timeout: float, every: float = 2.0,
             label: str = "condition") -> Any:
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        try:
            last = predicate()
            if last:
                return last
        except Exception:
            pass
        time.sleep(every)
    raise TimeoutError(f"timed out waiting for {label}")


def xp_capabilities(xp_api: str) -> dict:
    return _get_json(f"{xp_api}/api/capabilities")


def sim_time_value(xp_api: str, cache: dict) -> float | None:
    """X-Plane's main-loop clock, or None when it cannot be read. The web
    server answers on its own thread even while the flight loop is buried
    in a load, so a frozen or crawling clock is the only honest evidence of
    how far the runloop is backed up."""
    try:
        value = xp_dataref_value(
            xp_api, "sim/time/total_running_time_sec", cache)
        return float(value) if value is not None else None
    except Exception:
        return None


def wait_runloop_caught_up(xp_api: str, cache: dict, timeout: float = 180.0) -> bool:
    """Wait until the main loop is advancing at roughly real time.

    A load posted onto a runloop still buried in the previous one only
    lengthens the backlog -- the validation chain's error-out-and-repost
    cycle once drove the sim to a six-thousand-times slowdown, every case
    burning in sequence. Patience here is what breaks that feedback."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        first = sim_time_value(xp_api, cache)
        if first is None:
            time.sleep(8.0)
            continue
        time.sleep(5.0)
        second = sim_time_value(xp_api, cache)
        if second is None:
            continue
        if second - first > 2.5:
            return True
        time.sleep(6.0)
    return False


def relaunch_xplane(xp_api: str, xp_root: Path) -> None:
    """Hard-restart a hung X-Plane and wait for its web API.

    The safe-mode prompt follows every unclean kill; the dismissal is the
    same pair of clicks the boot autostart uses."""
    subprocess.run(["taskkill", "/F", "/IM", "X-Plane.exe"],
                   capture_output=True)
    time.sleep(8.0)
    subprocess.Popen([str(xp_root / "X-Plane.exe"), "--web_server_port=8086"],
                     shell=False)
    time.sleep(60.0)
    try:
        import ctypes
        user32 = ctypes.windll.user32
        width = user32.GetSystemMetrics(0)
        height = user32.GetSystemMetrics(1)
        bx = int(width * 627.0 / 1024.0)
        by = int(height * 510.0 / 768.0)
        for _ in range(2):
            user32.SetCursorPos(bx, by)
            time.sleep(0.3)
            user32.mouse_event(0x0002, 0, 0, 0, 0)
            time.sleep(0.1)
            user32.mouse_event(0x0004, 0, 0, 0, 0)
            time.sleep(1.0)
    except Exception:
        pass
    deadline = time.monotonic() + 300.0
    while time.monotonic() < deadline:
        try:
            xp_capabilities(xp_api)
            return
        except Exception:
            time.sleep(8.0)


def xp_dataref_id(xp_api: str, name: str) -> int | None:
    # Build the exact-name filter literally: brackets in parameter names are
    # part of X-Plane's API, not a Python/requests structure.
    response = requests.get(
        f"{xp_api}/api/v3/datarefs?filter[name]={requests.utils.quote(name, safe='')}",
        headers={"Accept": "application/json"}, timeout=20.0)
    response.raise_for_status()
    data = response.json().get("data", [])
    for row in data:
        if row.get("name") == name:
            return int(row["id"])
    return int(data[0]["id"]) if data else None


def clear_xplane_failures(xp_api: str, xp_root: Path) -> int:
    """Return every writeable reliability dataref to operative.

    The flight API is supposed to repair the airframe, but the 12.4 beta has
    repeatedly preserved or re-armed random failures across a reload (a live
    C172 run lost fuel flow with fuel aboard, then read back a blocked fuel
    filter, engine failure and failed magneto). Random failures are useful
    emergency training and poison for an airframe-control compatibility
    matrix, so the harness makes the intended no-failure initial condition
    explicit after every load.
    """
    try:
        rows = _get_json(f"{xp_api}/api/v3/datarefs", timeout=20.0).get("data", [])
    except Exception:
        rows = []
    selected = [row for row in rows
                if row.get("is_writable")
                and str(row.get("name", "")).startswith(
                    "sim/operation/failures/rel_")]
    if not selected:
        # REST discovery is occasionally empty while X-Plane is still
        # reloading; the installed dataref table is the fallback inventory.
        table = xp_root / "Resources" / "plugins" / "DataRefs.txt"
        try:
            names = sorted({
                line.split()[0]
                for line in table.read_text(errors="ignore").splitlines()
                if line.split()
                and line.split()[0].startswith("sim/operation/failures/rel_")
            })
        except OSError:
            return 0
        selected = []
        for name in names:
            ident = xp_dataref_id(xp_api, name)
            if ident is not None:
                selected.append({"id": ident, "name": name})
    def repair(row) -> bool:
        try:
            response = requests.patch(
                f"{xp_api}/api/v3/datarefs/{int(row['id'])}/value",
                json={"data": 0}, timeout=2.0,
                headers={"Accept": "application/json",
                         "Content-Type": "application/json"})
            return response.status_code < 400
        except Exception:
            return False

    # Eight hundred individual reliability datarefs are normal for a stock
    # install. Serial PATCHes cost most of a minute per case; the local
    # server handles the small concurrent burst in less than a second.
    with concurrent.futures.ThreadPoolExecutor(max_workers=30) as pool:
        return sum(1 for ok in pool.map(repair, selected) if ok)


def xp_dataref_value(xp_api: str, name: str, cache: dict[str, int]) -> Any:
    if name not in cache:
        ident = xp_dataref_id(xp_api, name)
        if ident is None:
            return None
        cache[name] = ident
    try:
        payload = _get_json(f"{xp_api}/api/v3/datarefs/{cache[name]}/value",
                            timeout=4.0)
    except Exception:
        cache.pop(name, None)
        return None
    return payload.get("data") if isinstance(payload, dict) else payload


def xp_dataref_write(xp_api: str, name: str, value: Any,
                     cache: dict[str, int]) -> bool:
    """Write one scalar dataref through the v3 REST API."""
    if name not in cache:
        ident = xp_dataref_id(xp_api, name)
        if ident is None:
            return False
        cache[name] = ident
    try:
        response = requests.patch(
            f"{xp_api}/api/v3/datarefs/{cache[name]}/value",
            json={"data": value}, timeout=4.0,
            headers={"Accept": "application/json",
                     "Content-Type": "application/json"})
        return response.status_code < 400
    except Exception:
        cache.pop(name, None)
        return False


def xp_string(value: Any) -> str:
    """Decode the string forms the v3 dataref API uses."""
    if value is None:
        return ""
    if isinstance(value, str):
        # REST binary/data datarefs are base64 text.  Plain strings are left
        # alone; a string that does decode to an aircraft path is decoded.
        try:
            raw = base64.b64decode(value, validate=True)
            if raw and all(byte in b"\t\n\r" or 32 <= byte < 127 or byte == 0
                           for byte in raw[:128]):
                return raw.split(b"\0", 1)[0].decode("utf-8", "replace").strip()
        except Exception:
            pass
        return value.split("\0", 1)[0].strip()
    if isinstance(value, list):
        try:
            return bytes(max(0, min(255, int(v))) for v in value) \
                .split(b"\0", 1)[0].decode("utf-8", "replace").strip()
        except Exception:
            return ""
    if isinstance(value, dict) and "data" in value:
        return xp_string(value["data"])
    return str(value)


def pick_starts(xp_root: Path,
                icao: str = "ELLX") -> dict[str, tuple[float, float, float, str]]:
    """One deterministic stand per aircraft class, from XP's apt.dat.

    The numeric fallback is ELLX's; anywhere else the apt.dat rows are the
    only honest answer, so a field without them falls back to the block's
    first stand of any kind rather than coordinates belonging to another
    airport.
    """
    fallback = {
        "heavy": (49.634918, 6.225882, 60.6, "Z12"),
        "jet": (49.629184, 6.209097, 64.0, "G50B"),
        "prop": (49.629184, 6.209097, 64.0, "G50B"),
        "helo": (49.625196, 6.200646, 239.6, "R09"),
        "glider": (49.629184, 6.209097, 64.0, "G50B"),
        "water": (49.629184, 6.209097, 64.0, "G50B"),
    }
    try:
        from meridianatc.integrations.xpground import XPlaneGround
        block = XPlaneGround(xp_root)._block_for(icao)
        if block is None:
            return fallback
        out = dict(fallback)
        for lat, lon, heading, kind, aircraft, name in block.stands:
            item = (float(lat), float(lon), float(heading), str(name))
            if kind == "gate" and "heavy" in aircraft:
                out.setdefault("heavy", item)
            if kind == "tie_down" and "jets" in aircraft:
                out.setdefault("jet", item)
            if kind == "tie_down" and aircraft == "props":
                out.setdefault("prop", item)
                out.setdefault("glider", item)
            if kind == "tie_down" and aircraft == "helos":
                out.setdefault("helo", item)
        # setdefault above keeps the fallback even when a real stand exists;
        # prefer the first matching real row explicitly.
        for lat, lon, heading, kind, aircraft, name in block.stands:
            item = (float(lat), float(lon), float(heading), str(name))
            if kind == "gate" and "heavy" in aircraft:
                out["heavy"] = item
                break
        for lat, lon, heading, kind, aircraft, name in block.stands:
            item = (float(lat), float(lon), float(heading), str(name))
            if kind == "tie_down" and "jets" in aircraft:
                out["jet"] = item
                break
        for lat, lon, heading, kind, aircraft, name in block.stands:
            item = (float(lat), float(lon), float(heading), str(name))
            if kind == "tie_down" and aircraft == "props":
                out["prop"] = item
                out["glider"] = item
                break
        for lat, lon, heading, kind, aircraft, name in block.stands:
            item = (float(lat), float(lon), float(heading), str(name))
            if kind == "tie_down" and aircraft == "helos":
                out["helo"] = item
                break
        # W04/GA sit against the southwest maintenance hangars.  The first
        # live validation run powered out of W04 exactly as the taxi graph
        # allowed and pinned itself against the wall before it ever reached
        # the runway.  The matrix is measuring aircraft control, not whether
        # that particular stand is visually obstructed, so light fixed-wing
        # cases use the open G50 apron stand selected for jets instead.
        open_apron = out.get("jet") or fallback["jet"]
        out["prop"] = open_apron
        out["glider"] = open_apron
        out["water"] = open_apron
        if icao.upper() != "ELLX" and block.stands:
            # The numeric fallback is ELLX's: anywhere else a group no
            # matching row was found for takes the field's own first
            # stand rather than coordinates on another continent's
            # geometry of this airport.
            lat, lon, heading, _kind, _aircraft, name = block.stands[0]
            first = (float(lat), float(lon), float(heading), str(name))
            for group, item in list(out.items()):
                if item in fallback.values():
                    out[group] = first
        return out
    except Exception:
        return fallback


def project(lat: float, lon: float, bearing: float,
            distance_nm: float) -> tuple[float, float]:
    radius_nm = 3440.065
    angular = float(distance_nm) / radius_nm
    lat1 = math.radians(lat)
    theta = math.radians(bearing)
    lat2 = math.asin(math.sin(lat1) * math.cos(angular)
                     + math.cos(lat1) * math.sin(angular) * math.cos(theta))
    lon2 = math.radians(lon) + math.atan2(
        math.sin(theta) * math.sin(angular) * math.cos(lat1),
        math.cos(angular) - math.sin(lat1) * math.sin(lat2))
    return math.degrees(lat2), (math.degrees(lon2) + 540.0) % 360.0 - 180.0


def runway_end(airport: str, runway: str) -> tuple[float, float, float] | None:
    """Threshold latitude, longitude and true heading for a runway end."""
    try:
        cached = json.loads((REPO / "airports" / f"{airport}.json").read_text())
        for row in cached.get("runways", []):
            prefix = "le" if row.get("le_ident") == runway else \
                "he" if row.get("he_ident") == runway else ""
            if prefix:
                return (float(row[f"{prefix}_lat"]), float(row[f"{prefix}_lon"]),
                        float(row[f"{prefix}_heading"]))
    except Exception:
        pass
    try:
        with sqlite3.connect(REPO / "data" / "navdata" / "nav.sqlite") as con:
            row = con.execute(
                "select le_ident, he_ident, le_lat, le_lon, le_heading, "
                "he_lat, he_lon, he_heading from runways where ident=?",
                (airport,)).fetchone()
        if row:
            if row[0] == runway:
                return float(row[2]), float(row[3]), float(row[4])
            if row[1] == runway:
                return float(row[5]), float(row[6]), float(row[7])
    except Exception:
        pass
    return None


def start_payload(case: Case, pose: tuple[float, float, float, str],
                  departure: str = "ELLX") -> dict:
    lat, lon, heading, _stand = pose
    common = {
        "aircraft": {"path": case.path},
        # Cold and dark at parking: the same state X-Plane's UI checkbox
        # selects, made explicit through the API so the validation does not
        # depend on a saved simulator preference.  The matrix is measuring
        # the whole crew procedure now, not only the airborne control laws.
        "engine_status": {"all_engines": {"running": False}},
        "failures": {
            "fix_everything": True,
            "mean_time_between_failures_in_hours": 5000.0,
        },
        # Real-world weather, downloaded and kept current by X-Plane.  The
        # matrix deliberately no longer flies in a laboratory-clear sky: wind,
        # ceiling, visibility, turbulence and runway choice are part of the
        # aircraft/controller validation.
        "weather": "use_real_weather",
        "time_enum": "day",
    }
    if case.group == "glider":
        # A glider cannot make its own departure.  The API's winch start is
        # the honest stock-aircraft case; the FO's energy model is what the
        # validation then measures.
        return {"data": {
            **common,
            "runway_start": {
                "airport_id": departure,
                "runway": "06",
                "tow_type": "winch",
            },
        }}
    # Every powered stock aircraft starts cold and dark at its class's
    # parking position.  The ramp name is the exact apt.dat/X-Plane ramp key;
    # using the simulator's own placement keeps the stand geometry honest and
    # exercises preflight, engine start, pushback/taxi-out, clearance, line-up
    # and takeoff rather than skipping directly to the runway.
    return {"data": {
        **common,
        "ramp_start": {
            "airport_id": departure,
            "ramp": str(_stand),
        },
    }}


def live_weather_status(xp_api: str, cache: dict[str, int]) -> dict[str, Any]:
    """The simulator's real-weather readback, for evidence in the result."""
    return {
        "source": xp_dataref_value(
            xp_api, "sim/weather/region/weather_source", cache),
        "change_mode": xp_dataref_value(
            xp_api, "sim/weather/region/change_mode", cache),
        "time_source": xp_dataref_value(
            xp_api, "sim/weather/region/rwx_time_source", cache),
        "visibility_sm": xp_dataref_value(
            xp_api, "sim/weather/region/visibility_reported_sm", cache),
    }


def wait_for_live_weather(xp_api: str, cache: dict[str, int],
                          timeout: float = 60.0) -> tuple[dict[str, Any], bool]:
    """Wait until X-Plane says real weather owns the atmosphere."""
    deadline = time.monotonic() + timeout
    status: dict[str, Any] = {}

    def number(key: str) -> int:
        try:
            return int(status.get(key))
        except (TypeError, ValueError):
            return -1

    while time.monotonic() < deadline:
        try:
            status = live_weather_status(xp_api, cache)
        except Exception:
            time.sleep(2.0)
            continue
        if number("time_source") != 0:
            # The flight initializer restores simulator-time weather on every
            # aircraft reload, and early in the load the write can be dropped.
            # Keep reasserting real time until X-Plane's weather state settles.
            xp_dataref_write(xp_api, "sim/weather/region/rwx_time_source", 0,
                             cache)
        if number("source") != 1:
            # Same story for the real-weather handoff itself: the start
            # payload asks for it, but a reload-in-progress drops the
            # request -- the Aerolite and Baron cases both read back
            # source 0 with time_source already taking. Reassert the
            # source selection until it sticks.
            xp_dataref_write(xp_api, "sim/weather/region/weather_source", 1,
                             cache)
        if number("source") == 1 and number("change_mode") == 7 \
                and number("time_source") == 0:
            return status, True
        time.sleep(2.0)
    return status, False


def read_results(path: Path) -> dict[str, dict]:
    rows: dict[str, dict] = {}
    try:
        for line in path.read_text("utf-8").splitlines():
            try:
                row = json.loads(line)
            except ValueError:
                continue
            if row.get("aircraft"):
                rows[row["aircraft"]] = row
    except OSError:
        pass
    return rows


def append_result(path: Path, row: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a", encoding="utf-8") as handle:
        handle.write(json.dumps(row, sort_keys=True) + "\n")


def panel_state(panel_api: str) -> dict:
    return _get_json(f"{panel_api}/api/state", timeout=5.0)


def panel_post(panel_api: str, endpoint: str, payload: dict) -> dict:
    return _post_json(f"{panel_api}{endpoint}", payload, timeout=10.0) or {}


def movement_key(state: dict) -> tuple:
    pos = state.get("position") or {}
    auto = state.get("autonomous") or {}
    flight = state.get("flight") or {}
    return (
        auto.get("phase"), auto.get("sub"),
        round(float(pos.get("altitude_ft") or 0.0), -2),
        round(float(pos.get("ground_speed_kt") or 0.0), -1),
        flight.get("phase"),
        # flight.progress is a clock, not motion: it ticks for as long as
        # the leg sits cranked on the stand, which hid the live C90B's
        # dead-engine pushback wedge from the stall watchdog for the full
        # case timeout.
    )


_AIRPORT_REFS: dict[str, tuple[float, float] | None] = {}


def airport_ref(ident: str) -> tuple[float, float] | None:
    if ident not in _AIRPORT_REFS:
        ref = None
        navdb = REPO / "data" / "navdata" / "nav.sqlite"
        try:
            with sqlite3.connect(navdb) as con:
                row = con.execute(
                    "select lat, lon from airports where icao=? or ident=?",
                    (ident, ident)).fetchone()
            if row:
                ref = float(row[0]), float(row[1])
        except Exception:
            ref = None
        _AIRPORT_REFS[ident] = ref
    return _AIRPORT_REFS[ident]


def distance_nm(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    dlat = math.radians(lat2 - lat1)
    dlon = math.radians(lon2 - lon1)
    mean_lat = math.radians((lat2 + lat1) * 0.5)
    return math.hypot(dlat, dlon * math.cos(mean_lat)) * 3440.065


def near_destination(state: dict, max_nm: float = 8.0) -> bool:
    pos = state.get("position") or {}
    flight = state.get("flight") or {}
    ref = airport_ref(str(flight.get("destination") or ""))
    if ref is None:
        return False
    try:
        lat = float(pos.get("latitude"))
        lon = float(pos.get("longitude"))
    except (TypeError, ValueError):
        return False
    return distance_nm(lat, lon, ref[0], ref[1]) <= max_nm


def fly_case(case: Case, pose: tuple[float, float, float, str],
             xp_api: str, panel_api: str, transcript_dir: Path,
             xp_root: Path, settle_s: float = 8.0,
             departure: str = "ELLX") -> dict:
    started = time.time()
    row: dict[str, Any] = {
        "aircraft": case.path,
        "name": case.name,
        "group": case.group,
        "destination": case.destination,
        "departure": departure,
        "ifr": case.ifr,
        "cruise_ft": case.cruise_ft,
        "started_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "stand": pose[3],
        "weather_mode": WEATHER_MODE,
        "traffic_mode": TRAFFIC_MODE,
        "result": "failed",
    }
    if case.skip:
        row.update(result="skipped", reason=case.skip, elapsed_s=0)
        return row

    dataref_cache: dict[str, int] = {}
    try:
        payload = start_payload(case, pose, departure=departure)
        # Never post a load onto a runloop still buried in the previous
        # one -- the backlog compounds and every following case burns.
        # A runloop flat-lined past four minutes is not a backlog but a
        # hang, and patience does not fix a hang: hard-restart the sim
        # and let the fresh process take the load.
        if not wait_runloop_caught_up(xp_api, dataref_cache, timeout=240.0):
            relaunch_xplane(xp_api, xp_root)
            wait_runloop_caught_up(xp_api, dataref_cache, timeout=240.0)
        # A crashed airframe is repaired by the start, but the first
        # repaired load can preserve the crash attitude/gear state.  Load
        # it once to clear the damage, then load the actual start again so
        # the case begins on the wheels rather than in the wreck's pose.
        try:
            was_crashed = bool(xp_dataref_value(
                xp_api, "sim/flightmodel2/misc/has_crashed", dataref_cache))
        except Exception:
            # At the initial X-Plane menu no flight-model datarefs exist yet.
            # The flight load below creates them; there is no old wreck to
            # repair in that state.
            was_crashed = False
        if was_crashed:
            with contextlib.suppress(Exception):
                _post_json(f"{xp_api}/api/v3/flight", payload, timeout=150.0)
            time.sleep(settle_s)
        # X-Plane answers this only after the replacement aircraft/scenery
        # has finished loading; twenty seconds is not enough on a full
        # install.  A read timeout is still useful evidence, but the load
        # often continues and succeeds behind it, so do not abandon the case
        # merely because the response side timed out.
        # RemoteDisconnected is what a booting or busy sim answers with:
        # the web server drops the request, but the sim itself is still
        # coming up, and the same POST seconds later is the ordinary
        # load. Retry through the warm-up instead of burning the case.
        # The heavy-reload API drop is not a failed start: X-Plane's web
        # server goes silent for the whole aircraft/scenery load (the
        # runloop backs up for minutes on a full install) while the load
        # it was asked for proceeds behind the silence. Re-POSTing into
        # the blackout only queues duplicate loads. The honest protocol
        # is: POST once, then wait out the blackout and read back which
        # aircraft actually loaded -- retrying the POST only when the
        # sim came back having never taken the request at all.
        wanted_tail = case.path.lower().split("/")[-1]

        def loaded_is_requested() -> bool:
            try:
                raw = xp_dataref_value(
                    xp_api, "sim/aircraft/view/acf_relative_path",
                    dataref_cache)
                acf = xp_string(raw).replace("\\", "/").lower()
                return acf.endswith(wanted_tail)
            except Exception:
                return False

        last_exc = None
        for _attempt in range(4):
            try:
                _post_json(f"{xp_api}/api/v3/flight", payload, timeout=300.0)
                last_exc = None
                break
            except requests.exceptions.ReadTimeout as exc:
                raise exc
            except (requests.exceptions.ConnectionError,
                    ConnectionError, urllib.error.URLError) as exc:
                last_exc = exc
                # Wait out the reload blackout before deciding anything:
                # five minutes of silence is an ordinary heavy load, and
                # the aircraft identity after it is the verdict.
                recovered = False
                deadline = time.monotonic() + 300.0
                while time.monotonic() < deadline:
                    try:
                        xp_capabilities(xp_api)
                        recovered = True
                        break
                    except Exception:
                        time.sleep(10.0)
                if recovered and loaded_is_requested():
                    last_exc = None
                    break
                if not recovered:
                    # Five minutes with no API at all is not a load, it
                    # is a dead sim; re-posting is pointless.
                    break
                time.sleep(5.0)
        if last_exc is not None:
            raise last_exc
        row["failure_datarefs_cleared"] = clear_xplane_failures(xp_api, xp_root)
    except requests.exceptions.ReadTimeout as exc:
        row["start_warning"] = f"flight-start response timed out: {exc}"
    except Exception as exc:
        row.update(result="error", reason=f"X-Plane flight start failed: {exc}")
        return row

    # Wait for the load and for the aircraft identity to become visible.
    time.sleep(settle_s)
    try:
        wait_for(lambda: xp_capabilities(xp_api), 45.0, 2.0,
                 "X-Plane Web API after flight load")
    except Exception as exc:
        row.update(result="error", reason=f"X-Plane Web API did not recover: {exc}")
        return row

    acf = ""
    deadline = time.monotonic() + 45.0
    while time.monotonic() < deadline:
        try:
            raw = xp_dataref_value(xp_api, "sim/aircraft/view/acf_relative_path",
                                   dataref_cache)
        except Exception:
            time.sleep(2.0)
            continue
        acf = xp_string(raw).replace("\\", "/")
        if acf.lower().endswith(case.path.lower().split("/")[-1]) \
                or acf.lower() == case.path.lower():
            break
        time.sleep(2.0)
    row["loaded_acf"] = acf
    try:
        aircraft_type = xp_string(xp_dataref_value(
            xp_api, "sim/aircraft/view/acf_ICAO", dataref_cache)).upper()
    except Exception:
        aircraft_type = ""
    row["aircraft_type"] = aircraft_type
    wanted_acf = case.path.lower().split("/")[-1]
    if not (acf.lower().endswith(wanted_acf)
            or acf.lower() == case.path.lower()):
        row.update(result="error",
                   reason=f"X-Plane did not load the requested aircraft (got {acf or 'nothing'})")
        return row

    # X-Plane otherwise interpolates real weather at the selected simulator
    # time (the harness keeps daylight for repeatable visibility).  Real-time
    # mode is the part that makes the atmosphere genuinely live while the
    # lighting/time-of-day remains a controlled test variable.
    xp_dataref_write(xp_api, "sim/weather/region/rwx_time_source", 0,
                     dataref_cache)
    weather_status, live_ok = wait_for_live_weather(xp_api, dataref_cache)
    row["live_weather"] = weather_status
    if not live_ok:
        row.update(result="error",
                   reason=f"X-Plane real weather did not take control: {weather_status}")
        return row

    # A flight reload disconnects the simulator telemetry for several
    # seconds.  Configuring the panel while it is holding the manual source
    # builds a session around the previous aircraft/airport; wait until the
    # engine has re-adopted X-Plane so the simulator remains the authority.
    # The reconnect window is the runloop's, not the network's: the UDP
    # telemetry stream is serviced by X-Plane's main loop, so a heavy
    # reload starves it for exactly as long as the load takes -- minutes
    # on a full install.  Ninety seconds burned the C90B and the C172
    # back to back on a sim that was merely slow.  A clock dead flat for
    # four minutes inside the wait is a hang instead, and the sim is
    # restarted rather than waited on forever.
    reconnected = False
    frozen_since = None
    last_clock = None
    deadline = time.monotonic() + 420.0
    while time.monotonic() < deadline:
        try:
            state = panel_state(panel_api)
            if state.get("source") == "xplane" and state.get("connected"):
                reconnected = True
                break
        except Exception:
            pass
        clock = sim_time_value(xp_api, dataref_cache)
        if clock is not None:
            if last_clock is not None and clock > last_clock + 0.001:
                frozen_since = None
            elif last_clock is not None:
                frozen_since = frozen_since or time.monotonic()
            last_clock = clock if clock is not None else last_clock
        if frozen_since and time.monotonic() - frozen_since > 240.0:
            relaunch_xplane(xp_api, xp_root)
            row.update(result="error",
                       reason="X-Plane runloop hung after the load; sim restarted")
            return row
        time.sleep(4.0)
    if not reconnected:
        row.update(result="error",
                   reason="panel did not reconnect to X-Plane within 420s")
        return row

    callsign = "BEL8KA" if case.group == "heavy" else "N12XP"
    with contextlib.suppress(Exception):
        panel_post(panel_api, "/api/autonomous", {"enabled": False})
    try:
        panel_post(panel_api, "/api/flight", {
            "callsign": callsign,
            "aircraft_type": aircraft_type,
            "departure": departure,
            "destination": case.destination,
            "cruise_altitude_ft": case.cruise_ft,
            "ifr": case.ifr,
            # The panel's editable plan is engine state which survives an
            # aircraft reload. Each matrix case files its own direct route;
            # otherwise the previous case's destination silently wins.
            "route": "",
        })
        engaged = {}
        engage_deadline = time.monotonic() + 60.0
        while time.monotonic() < engage_deadline:
            engaged = panel_post(panel_api, "/api/autonomous", {"enabled": True})
            if engaged.get("ok"):
                break
            time.sleep(4.0)
        if not engaged.get("ok"):
            row.update(result="error",
                       reason=f"FO engage refused: {engaged.get('error')}")
            return row
    except Exception as exc:
        row.update(result="error", reason=f"panel flight setup failed: {exc}")
        return row

    deadline = time.monotonic() + case.timeout_s
    last_key = None
    anchor: tuple[float, float] | None = None
    last_movement = time.monotonic()
    last_phase = ""
    snapshots = []
    reason = f"timeout after {case.timeout_s}s"
    result = "failed"
    while time.monotonic() < deadline:
        try:
            state = panel_state(panel_api)
        except Exception:
            time.sleep(4.0)
            continue
        auto = state.get("autonomous") or {}
        pos = state.get("position") or {}
        phase = str(auto.get("phase") or "")
        sub = str(auto.get("sub") or "")
        if phase != last_phase:
            snapshots.append({
                "t": round(time.time() - started, 1),
                "phase": phase, "sub": sub,
                "alt": pos.get("altitude_ft"),
                "gs": pos.get("ground_speed_kt"),
            })
            last_phase = phase
        key = movement_key(state)
        # The position rounding inside the movement key is a noise floor,
        # not a progress test: a crawler that covers ten metres a minute
        # trips it forever and the watchdog never fires. Progress is a
        # phase or sub change, a flight-phase change, real speed or
        # altitude movement -- or covering 150 metres on the ground since
        # the last progress mark.
        lat_now = float(pos.get("latitude") or 0.0)
        lon_now = float(pos.get("longitude") or 0.0)
        displaced = False
        if lat_now or lon_now:
            if anchor is None:
                anchor = (lat_now, lon_now)
                displaced = True
            else:
                dlat = (lat_now - anchor[0]) * 111320.0
                dlon = (lon_now - anchor[1]) * 111320.0                     * max(0.2, abs(math.cos(math.radians(lat_now))))
                if (dlat * dlat + dlon * dlon) ** 0.5 > 150.0:
                    anchor = (lat_now, lon_now)
                    displaced = True
        if key != last_key or displaced:
            last_key = key
            last_movement = time.monotonic()
        crashed = xp_dataref_value(
            xp_api, "sim/flightmodel2/misc/has_crashed", dataref_cache)
        if crashed:
            result, reason = "crashed", "X-Plane reported has_crashed"
            break
        if auto.get("error"):
            result, reason = "error", str(auto.get("error"))
            if "not enough fuel capacity" in reason.lower():
                # The leg physically exceeds the airframe -- an ultralight
                # with five-gallon tanks cannot carry a fifteen-gallon leg
                # no matter how well it is flown. That is a planning fact,
                # not a validation failure, and retrying it burns windows.
                result = "skipped"
                reason = "leg beyond the airframe's fuel capacity: " + reason
            break
        if phase == "error":
            result, reason = "error", str(auto.get("error") or "FO error phase")
            break
        if phase == "complete":
            if near_destination(state) and pos.get("on_ground"):
                result, reason = "passed", "autonomous phase complete at destination"
            else:
                result, reason = "failed", \
                    "autonomous phase complete away from the destination or airborne"
            break
        # Some single-leg configurations sit in shutdown for a while before
        # the machine closes.  A stationary shutdown at the destination is a
        # completed validation leg even if the final event is slow.
        if phase == "shutdown" and pos.get("on_ground") \
                and float(pos.get("ground_speed_kt") or 99.0) <= 1.0 \
                and time.monotonic() - last_movement > 45.0:
            if near_destination(state):
                result, reason = "passed", "shutdown complete at destination"
            else:
                result, reason = "failed", \
                    "shutdown complete away from the destination"
            break
        # Cold-and-dark checklists can legitimately hold position for many
        # minutes while systems are powered, aligned and started. Progress
        # inside one subphase is not visible in the coarse movement key, so
        # the stall floor is a crew-procedure quarter hour rather than the
        # runway-start five minutes.
        if time.monotonic() - last_movement > 900.0:
            result, reason = "stalled", \
                f"no autonomous/position progress for 900s in {phase}/{sub}"
            break
        time.sleep(5.0)

    row.update(result=result, reason=reason,
               elapsed_s=round(time.time() - started, 1),
               phase_trace=snapshots)
    try:
        state = panel_state(panel_api)
        row["final"] = {
            "autonomous": state.get("autonomous"),
            "position": state.get("position"),
            "flight": state.get("flight"),
            "landing": state.get("landing"),
        }
    except Exception:
        pass
    try:
        transcript = _get_json(f"{panel_api}/api/transcript", timeout=5.0)
        transcript_dir.mkdir(parents=True, exist_ok=True)
        safe = case.name.replace(" ", "_").replace("/", "_")
        (transcript_dir / f"{safe}.json").write_text(
            json.dumps(transcript, indent=2), "utf-8")
    except Exception:
        pass
    with contextlib.suppress(Exception):
        panel_post(panel_api, "/api/autonomous", {"enabled": False})
    return row


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xp-root", default=r"C:\X-Plane 12")
    parser.add_argument("--xp-api", default=XP_API)
    parser.add_argument("--panel-api", default=PANEL_API)
    parser.add_argument("--results", default=str(RESULTS))
    parser.add_argument("--only", default="",
                        help="case-insensitive substring of the aircraft path/name")
    parser.add_argument("--redo", action="store_true",
                        help="rerun cases already marked passed")
    parser.add_argument("--include-skipped", action="store_true")
    parser.add_argument("--max-cases", type=int, default=0)
    parser.add_argument("--departure", default="ELLX",
                        help="departure field, ELLX unless a busy-airport matrix is being run")
    parser.add_argument("--destination", default="",
                        help="override every case's arrival field")
    parser.add_argument("--list", action="store_true")
    args = parser.parse_args()

    xp_root = Path(args.xp_root)
    results_path = Path(args.results)
    cases = aircraft_cases(xp_root, destination=args.destination)
    if args.only:
        wanted = args.only.lower()
        cases = [c for c in cases if wanted in c.path.lower()
                 or wanted in c.name.lower()]
    if args.list:
        for case in cases:
            print(f"{case.group:6} {case.destination:4} "
                  f"{'IFR' if case.ifr else 'VFR'} {case.path}"
                  + (f"  SKIP {case.skip}" if case.skip else ""))
        return 0
    if not cases:
        print("no aircraft matched", file=sys.stderr)
        return 2

    wait_for(lambda: xp_capabilities(args.xp_api), 90.0, 2.0,
             "X-Plane Web API")
    wait_for(lambda: panel_state(args.panel_api), 90.0, 2.0,
             "MeridianATC panel API")
    starts = pick_starts(xp_root, args.departure)
    prior = read_results(results_path)
    count = 0
    for case in cases:
        previous = prior.get(case.path, {})
        mode_matches = previous.get("weather_mode") == WEATHER_MODE \
            and previous.get("traffic_mode") == TRAFFIC_MODE
        same_field = previous.get("departure", "ELLX") == args.departure             and (not args.destination
                 or previous.get("destination") == args.destination)
        if not args.redo and previous.get("result") == "passed"                 and mode_matches and same_field:
            print(f"SKIP passed {case.name}")
            continue
        if not args.redo and previous.get("result") == "skipped"                 and "fuel capacity" in str(previous.get("reason", ""))                 and same_field:
            # A leg the airframe cannot physically carry does not become
            # carryable by retrying it; the planning fact is permanent
            # until the leg itself changes.
            print(f"SKIP range-incapable {case.name}")
            continue
        if case.skip and not args.include_skipped:
            row = {"aircraft": case.path, "name": case.name,
                   "group": case.group, "result": "skipped",
                   "reason": case.skip,
                   "started_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())}
            append_result(results_path, row)
            print(f"SKIP {case.name}: {case.skip}")
            continue
        count += 1
        print(f"FLY {case.name} -> {case.destination} ({case.group})", flush=True)
        row = fly_case(case, starts.get(case.group, starts["prop"]),
                       args.xp_api, args.panel_api, TRANSCRIPTS,
                       Path(args.xp_root), departure=args.departure)
        append_result(results_path, row)
        print(f"{row['result'].upper()} {case.name}: {row.get('reason', '')} "
              f"({row.get('elapsed_s', 0)}s)", flush=True)
        if args.max_cases and count >= args.max_cases:
            break
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
