"""X-Plane airport layout parsing: runways, frequencies, the taxi network, gates
and stands, read from apt.dat (format 1200) files or X-Plane Scenery Gateway
packages.

Ported from LocalTC (github.com/duckiest428/LocalTC, AGPLv3 -- same license as
MeridianATC), sim_bridge/xplane/aptdat.py, adapted to plain dataclasses and
MeridianATC's geo helpers. The Gateway fetcher downloads per-airport scenery
packs on demand into a local cache; nothing is committed to the repo.
"""

import base64
import io
import json
import logging
import math
import os
import re
import sys
import time
import urllib.request
import zipfile
from dataclasses import dataclass, field
from pathlib import Path

log = logging.getLogger(__name__)

M_PER_NM = 1852.0
FEET_PER_METER = 3.28084
EARTH_RADIUS_NM = 3440.065


def haversine_nm(lat1, lon1, lat2, lon2):
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    h = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * EARTH_RADIUS_NM * math.asin(math.sqrt(min(1.0, h)))


def bearing_deg(lat1, lon1, lat2, lon2):
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    x = math.sin(dl) * math.cos(p2)
    y = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return math.degrees(math.atan2(x, y)) % 360


WATER_SURFACES = frozenset({2, 26, 27, 28, 29, 30, 31})


@dataclass(frozen=True)
class RunwayEnd:
    number: int
    designator: str = ""
    ils_ident: str = ""

    @property
    def ident(self):
        return f"{self.number:02d}{self.designator}" if self.number else self.designator


@dataclass(frozen=True)
class LayoutRunway:
    lat: float
    lon: float
    elev_ft: float
    heading_true: float
    length_m: float
    width_m: float
    primary: RunwayEnd
    secondary: RunwayEnd
    surface: int = 0

    @property
    def water(self):
        return self.surface in WATER_SURFACES or "W" in (
            self.primary.designator, self.secondary.designator)

    @property
    def idents(self):
        return self.primary.ident, self.secondary.ident

    @property
    def name(self):
        return f"{self.primary.ident}/{self.secondary.ident}"


@dataclass(frozen=True)
class AptFrequency:
    kind: str
    mhz: float
    name: str = ""


@dataclass(frozen=True)
class TaxiPoint:
    index: int
    kind: str  # normal, hold_short, ils_hold_short, other
    lat: float
    lon: float

    @property
    def is_hold_short(self):
        return "hold_short" in self.kind


@dataclass(frozen=True)
class TaxiPath:
    kind: str  # taxi, runway, parking, path, closed, vehicle, road, other
    start: int
    end: int
    name: str = ""
    runway: str = ""
    width_m: float = 0.0


@dataclass(frozen=True)
class ParkingSpot:
    index: int
    name: str
    kind: str
    lat: float
    lon: float
    heading_true: float = 0.0
    radius_m: float = 0.0


@dataclass(frozen=True)
class AirportLayout:
    icao: str
    name: str = ""
    region: str = ""
    lat: float = 0.0
    lon: float = 0.0
    elev_ft: float = 0.0
    magvar: float = 0.0
    runways: tuple = ()
    frequencies: tuple = ()
    taxi_points: tuple = ()
    taxi_paths: tuple = ()
    parking: tuple = ()


# X-Plane's runway surfaces mapped broadly as SimConnect's
SURFACES = {1: 4, 2: 0, 3: 1, 4: 12, 5: 14, 12: 21, 13: 2, 14: 8, 15: 4}
FREQUENCY_KINDS = {50: "atis", 51: "unicom", 52: "clearance", 53: "ground", 54: "tower",
                   55: "approach", 56: "departure", 1050: "atis", 1051: "unicom",
                   1052: "clearance", 1053: "ground", 1054: "tower", 1055: "approach",
                   1056: "departure"}
FREQUENCY_CODES = frozenset(str(c) for c in FREQUENCY_KINDS)
CODE_RADIUS_M = {"A": 7.5, "B": 12.0, "C": 18.0, "D": 26.0, "E": 32.5, "F": 40.0}
PARKING_NEAR_M = 250.0
HEADERS = (b"1", b"16", b"17")


def _float(value, default=0.0):
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _ident(value):
    m = re.fullmatch(r"(\d{1,2})([LRCWS]?)", value.strip().upper())
    if m is None:
        return RunwayEnd(number=0, designator=value.strip().upper()[:3])
    return RunwayEnd(number=int(m.group(1)),
                     designator=m.group(2) if m.group(2) != "S" else "")


def _runway(ends, width_m, surface, elev_ft):
    (id1, lat1, lon1), (id2, lat2, lon2) = ends
    return LayoutRunway(
        lat=(lat1 + lat2) / 2, lon=(lon1 + lon2) / 2, elev_ft=elev_ft,
        heading_true=round(bearing_deg(lat1, lon1, lat2, lon2), 2),
        length_m=round(haversine_nm(lat1, lon1, lat2, lon2) * M_PER_NM, 1),
        width_m=width_m, primary=_ident(id1), secondary=_ident(id2), surface=surface)


def _frequency(code, value, name, towered):
    kind = FREQUENCY_KINDS.get(code)
    if kind is None:
        return None
    try:
        raw = int(value)
    except ValueError:
        return None
    mhz = raw / 1000.0 if code >= 1000 else raw / 100.0
    lowered = name.lower()
    if kind == "atis" and "awos" in lowered:
        kind = "awos"
    elif kind == "atis" and "asos" in lowered:
        kind = "asos"
    elif kind == "unicom" and not towered:
        kind = "ctaf"
    elif kind == "approach" and ("center" in lowered or "centre" in lowered):
        kind = "center"
    return AptFrequency(kind=kind, mhz=round(mhz, 3), name=name.strip())


def _parking_kind(kind, types, width, operation):
    code = width.upper() if width else ""
    heavy = code in ("D", "E", "F") or "heavy" in types
    if operation == "cargo":
        return "ramp_cargo"
    if operation == "military":
        return "ramp_mil_cargo"
    if kind == "gate" or operation == "airline":
        if heavy:
            return "gate_heavy"
        return "gate_medium" if code == "C" or (not code and "jets" in types) else "gate_small"
    if kind in ("hangar", "tie_down") or operation == "general_aviation":
        return ("ramp_ga_large" if heavy or code == "C"
                else "ramp_ga_medium" if code == "B" else "ramp_ga_small")
    if "helos" in types and "jets" not in types and "props" not in types:
        return "ramp_ga_small"
    return "ramp_ga_medium" if code in ("B", "C") else "ramp_ga_small" if code == "A" else "ramp_ga"


def parse_airport(lines, icao, magvar=0.0):
    """An airport's apt.dat rows as an AirportLayout."""
    if not lines:
        return None
    head = lines[0].split()
    if len(head) < 5:
        return None
    elev_ft = _float(head[1])
    name = " ".join(head[5:])
    meta = {}
    runways = []
    freqs = []
    nodes = {}
    edges = []
    vehicle_edges = []
    stands = []
    for line in lines[1:]:
        parts = line.split()
        if not parts:
            continue
        code = parts[0]
        if code == "1302" and len(parts) >= 3:
            meta[parts[1]] = " ".join(parts[2:])
        elif code == "100" and len(parts) >= 20:
            runways.append(_runway(
                ((parts[8], _float(parts[9]), _float(parts[10])),
                 (parts[17], _float(parts[18]), _float(parts[19]))),
                _float(parts[1]),
                SURFACES.get(int(_float(parts[2])), 4 if _float(parts[2]) < 50 else 0),
                elev_ft))
        elif code == "101" and len(parts) >= 9:
            runways.append(_runway(
                ((parts[3], _float(parts[4]), _float(parts[5])),
                 (parts[6], _float(parts[7]), _float(parts[8]))),
                _float(parts[1]), 2, elev_ft))
        elif code in FREQUENCY_CODES and len(parts) >= 2:
            freqs.append((int(code), parts[1], " ".join(parts[2:])))
        elif code == "1201" and len(parts) >= 5:
            nodes[int(parts[4])] = (_float(parts[1]), _float(parts[2]), parts[3])
        elif code == "1202" and len(parts) >= 5:
            edges.append({"a": int(parts[1]), "b": int(parts[2]), "type": parts[4],
                          "name": parts[5] if len(parts) > 5 else "", "zones": []})
        elif code == "1204" and len(parts) >= 3 and edges:
            edges[-1]["zones"].append((parts[1], parts[2]))
        elif code == "1206" and len(parts) >= 3:
            vehicle_edges.append((int(parts[1]), int(parts[2]),
                                  parts[4] if len(parts) > 4 else ""))
        elif code == "1300" and len(parts) >= 6:
            stands.append({"lat": _float(parts[1]), "lon": _float(parts[2]),
                           "hdg": _float(parts[3]) % 360, "kind": parts[4],
                           "types": parts[5], "name": " ".join(parts[6:]).strip(),
                           "width": "", "operation": ""})
        elif code == "1301" and len(parts) >= 2 and stands:
            stands[-1]["width"] = parts[1]
            stands[-1]["operation"] = parts[2] if len(parts) > 2 else ""
    icao = meta.get("icao_code", icao) or icao
    towered = meta.get("tower_service_type", "") == "atc" or any(
        c in (54, 1054) for c, _, _ in freqs)
    frequencies = tuple(f for c, v, n in freqs
                        if (f := _frequency(c, v, n, towered)) is not None)
    lat = _float(meta["datum_lat"]) if meta.get("datum_lat") else None
    lon = _float(meta["datum_lon"]) if meta.get("datum_lon") else None
    if lat is None or lon is None:
        if runways:
            lat = sum(r.lat for r in runways) / len(runways)
            lon = sum(r.lon for r in runways) / len(runways)
        elif nodes:
            lat, lon = next(iter(nodes.values()))[:2]
        elif stands:
            lat, lon = stands[0]["lat"], stands[0]["lon"]
        else:
            return None
    points, paths = _taxi_network(nodes, edges, vehicle_edges)
    parking = tuple(
        ParkingSpot(
            index=i, name=s["name"] or f"PARKING {i + 1}",
            kind=_parking_kind(s["kind"], s["types"], s["width"], s["operation"]),
            lat=s["lat"], lon=s["lon"], heading_true=round(s["hdg"], 1),
            radius_m=(CODE_RADIUS_M.get(s["width"].upper(), 0.0) if s["width"] else
                      (26.0 if "heavy" in s["types"] else
                       18.0 if "jets" in s["types"] else 12.0)))
        for i, s in enumerate(stands))
    paths += _parking_paths(points, paths, parking)
    return AirportLayout(
        icao=icao, name=name, region=meta.get("region_code", ""),
        lat=lat, lon=lon, elev_ft=elev_ft, magvar=round(magvar, 1),
        runways=tuple(runways), frequencies=frequencies,
        taxi_points=tuple(points), taxi_paths=tuple(paths), parking=parking)


def _taxi_network(nodes, edges, vehicle_edges):
    """Points and paths; a hold-short point is where a taxiway outside a runway's
    protected zone meets one inside it, or meets the runway itself."""
    inside = {}
    outside = set()
    on_runway = set()
    for e in edges:
        ends = (e["a"], e["b"])
        if e["type"] == "runway":
            on_runway.update(ends)
        elif e["zones"]:
            for n in ends:
                inside.setdefault(n, set()).update(kind for kind, _ in e["zones"])
        else:
            outside.update(ends)
    points = []
    for node, (lat, lon, _usage) in sorted(nodes.items()):
        kind = "normal"
        if node in outside and node in inside and node not in on_runway:
            kind = "ils_hold_short" if inside[node] == {"ils"} else "hold_short"
        elif node in outside and node in on_runway and node not in inside:
            kind = "hold_short"
        points.append(TaxiPoint(index=node, kind=kind, lat=lat, lon=lon))
    paths = []
    for e in edges:
        if e["a"] not in nodes or e["b"] not in nodes:
            continue
        if e["type"] == "runway":
            ident = e["name"].split("/")[0].strip().upper() if e["name"] else ""
            paths.append(TaxiPath(kind="runway", start=e["a"], end=e["b"], runway=ident))
        else:
            letter = e["type"].split("_")[-1].upper() if "_" in e["type"] else ""
            width = {"A": 7.5, "B": 10.5, "C": 15.0, "D": 18.0,
                     "E": 23.0, "F": 25.0}.get(letter, 0.0)
            paths.append(TaxiPath(kind="taxi" if e["name"] else "path",
                                  start=e["a"], end=e["b"], name=e["name"],
                                  width_m=width))
    for a, b, name in vehicle_edges:
        if a in nodes and b in nodes:
            paths.append(TaxiPath(kind="vehicle", start=a, end=b, name=name))
    return points, paths


def _parking_paths(points, paths, parking):
    """Each stand joined to the nearest taxiway point: X-Plane draws the lead-in
    but does not link it."""
    taxi_nodes = ({p.start for p in paths if p.kind in ("taxi", "path")}
                  | {p.end for p in paths if p.kind in ("taxi", "path")})
    candidates = [p for p in points if p.index in taxi_nodes and not p.is_hold_short]
    if not candidates:
        return []
    grid = {}
    for p in candidates:
        grid.setdefault((int(p.lat * 500), int(p.lon * 500)), []).append(p)
    out = []
    for s in parking:
        key = (int(s.lat * 500), int(s.lon * 500))
        near = [p for dy in (-1, 0, 1) for dx in (-1, 0, 1)
                for p in grid.get((key[0] + dy, key[1] + dx), ())]
        if not near:
            near = candidates
        best = min(near, key=lambda p: haversine_nm(s.lat, s.lon, p.lat, p.lon))
        if haversine_nm(s.lat, s.lon, best.lat, best.lon) * M_PER_NM <= PARKING_NEAR_M:
            out.append(TaxiPath(kind="parking", start=best.index, end=s.index, name=""))
    return out


def parse_apt_text(text, icao, magvar=0.0):
    """Parse an airport out of a full apt.dat text (finds its block by header)."""
    lines = text.splitlines()
    for i, line in enumerate(lines):
        parts = line.split()
        if len(parts) >= 4 and parts[0] in ("1", "16", "17"):
            block = [line]
            for nxt in lines[i + 1:]:
                head = nxt.split(" ", 1)[0] if nxt.split() else ""
                if head in ("1", "16", "17", "99") and nxt.strip():
                    break
                block.append(nxt)
            parsed = parse_airport(block, icao.upper(), magvar)
            if parsed is not None and parsed.icao.upper() == icao.upper():
                return parsed
    return None


# ---------------------------------------------------------------------------
# X-Plane Scenery Gateway fetcher: downloads the recommended scenery pack for
# an airport, extracts its apt.dat, and caches the parsed layout as JSON.
# ---------------------------------------------------------------------------

GATEWAY_API = "https://gateway.x-plane.com/apiv1"
CACHE_DIR = Path(os.environ.get("MERIDIAN_APT_CACHE",
                                str(Path.home() / ".cache" / "meridianatc" / "apt")))
CACHE_TTL_S = 30 * 86400


def _cache_path(icao):
    return CACHE_DIR / f"{icao.upper()}.json"


def _layout_to_json(layout):
    return {
        "icao": layout.icao, "name": layout.name, "region": layout.region,
        "lat": layout.lat, "lon": layout.lon, "elev_ft": layout.elev_ft,
        "magvar": layout.magvar,
        "runways": [{
            "lat": r.lat, "lon": r.lon, "elev_ft": r.elev_ft,
            "heading_true": r.heading_true, "length_m": r.length_m,
            "width_m": r.width_m, "surface": r.surface,
            "primary": [r.primary.number, r.primary.designator, r.primary.ils_ident],
            "secondary": [r.secondary.number, r.secondary.designator, r.secondary.ils_ident],
        } for r in layout.runways],
        "frequencies": [[f.kind, f.mhz, f.name] for f in layout.frequencies],
        "taxi_points": [[p.index, p.kind, p.lat, p.lon] for p in layout.taxi_points],
        "taxi_paths": [[p.kind, p.start, p.end, p.name, p.runway, p.width_m]
                       for p in layout.taxi_paths],
        "parking": [[p.index, p.name, p.kind, p.lat, p.lon, p.heading_true, p.radius_m]
                    for p in layout.parking],
    }


def _layout_from_json(d):
    return AirportLayout(
        icao=d["icao"], name=d.get("name", ""), region=d.get("region", ""),
        lat=d["lat"], lon=d["lon"], elev_ft=d.get("elev_ft", 0.0),
        magvar=d.get("magvar", 0.0),
        runways=tuple(LayoutRunway(
            lat=r["lat"], lon=r["lon"], elev_ft=r.get("elev_ft", 0.0),
            heading_true=r["heading_true"], length_m=r["length_m"],
            width_m=r["width_m"], surface=r.get("surface", 0),
            primary=RunwayEnd(number=r["primary"][0], designator=r["primary"][1],
                              ils_ident=r["primary"][2] if len(r["primary"]) > 2 else ""),
            secondary=RunwayEnd(number=r["secondary"][0], designator=r["secondary"][1],
                                ils_ident=r["secondary"][2] if len(r["secondary"]) > 2 else ""))
            for r in d.get("runways", ())),
        frequencies=tuple(AptFrequency(kind=f[0], mhz=f[1], name=f[2] if len(f) > 2 else "")
                          for f in d.get("frequencies", ())),
        taxi_points=tuple(TaxiPoint(index=p[0], kind=p[1], lat=p[2], lon=p[3])
                          for p in d.get("taxi_points", ())),
        taxi_paths=tuple(TaxiPath(kind=p[0], start=p[1], end=p[2],
                                  name=p[3] if len(p) > 3 else "",
                                  runway=p[4] if len(p) > 4 else "",
                                  width_m=p[5] if len(p) > 5 else 0.0)
                         for p in d.get("taxi_paths", ())),
        parking=tuple(ParkingSpot(index=p[0], name=p[1], kind=p[2], lat=p[3], lon=p[4],
                                  heading_true=p[5] if len(p) > 5 else 0.0,
                                  radius_m=p[6] if len(p) > 6 else 0.0)
                      for p in d.get("parking", ())))


def _fetch_json(url, timeout=30):
    req = urllib.request.Request(url, headers={"User-Agent": "MeridianATC/1.0"})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8", "replace"))


def _extract_apt_from_pack(pack_bytes, icao):
    """The airport's apt.dat rows out of a Gateway scenery pack zip: either a
    plain apt.dat inside, or the master zip's nested scenery zip."""
    zf = zipfile.ZipFile(io.BytesIO(pack_bytes))
    names = zf.namelist()
    direct = [n for n in names if n.endswith("apt.dat")]
    if direct:
        return zf.read(direct[0]).decode("utf-8", "replace").splitlines()
    for n in names:
        if n.endswith(".zip"):
            try:
                inner = zipfile.ZipFile(io.BytesIO(zf.read(n)))
            except zipfile.BadZipFile:
                continue
            apt = [m for m in inner.namelist() if m.endswith("apt.dat")]
            if apt:
                return inner.read(apt[0]).decode("utf-8", "replace").splitlines()
    return None


def fetch_gateway_layout(icao, timeout=40):
    """The airport's layout from the X-Plane Scenery Gateway's recommended pack,
    cached on disk for a month. None where the Gateway has no scenery for it."""
    icao = icao.upper()
    cache = _cache_path(icao)
    try:
        if cache.exists() and time.time() - cache.stat().st_mtime < CACHE_TTL_S:
            return _layout_from_json(json.loads(cache.read_text(encoding="utf-8")))
    except (OSError, ValueError, KeyError):
        pass
    try:
        meta = _fetch_json(f"{GATEWAY_API}/airport/{icao}", timeout=timeout)
    except Exception as exc:  # network down or airport unknown: no layout
        log.info("gateway: %s not fetched: %s", icao, exc)
        return None
    airport = meta.get("airport") or {}
    rec = airport.get("recommendedSceneryId")
    if not rec:
        return None
    try:
        scenery = _fetch_json(f"{GATEWAY_API}/scenery/{rec}", timeout=timeout)
    except Exception as exc:
        log.info("gateway: scenery %s for %s not fetched: %s", rec, icao, exc)
        return None
    blob = (scenery.get("scenery") or {}).get("masterZipBlob")
    if not blob:
        return None
    try:
        raw = base64.b64decode(blob)
        lines = _extract_apt_from_pack(raw, icao)
    except Exception as exc:
        log.info("gateway: %s pack unreadable: %s", icao, exc)
        return None
    if not lines:
        return None
    layout = parse_airport(lines, icao)
    if layout is None:
        return None
    try:
        cache.parent.mkdir(parents=True, exist_ok=True)
        cache.write_text(json.dumps(_layout_to_json(layout)), encoding="utf-8")
    except OSError:
        pass
    return layout


def load_cached_layout(icao):
    """Only what is already on disk: no network. None when never fetched."""
    cache = _cache_path(icao.upper())
    try:
        if cache.exists():
            return _layout_from_json(json.loads(cache.read_text(encoding="utf-8")))
    except (OSError, ValueError, KeyError):
        pass
    return None
