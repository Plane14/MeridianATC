"""Enroute convective-weather hazards and lateral avoidance geometry.

The model deliberately separates evidence from the avoidance decision.  X-Plane
radar samples are simulator truth but sparse and precipitation-only; Aviation
Weather Center reports are explicit convection but external and therefore only
strategic evidence for what a simulator is rendering.  Neither is treated as a
NEXRAD display, and ordinary cloud or rain is never by itself a thunderstorm.
"""

from __future__ import annotations

import json
import logging
import math
import re
import threading
import time
import zlib
from dataclasses import dataclass, field
from datetime import UTC, datetime

import requests

from ..navdata.build import bearing_deg, haversine_nm
from .metar import convective_weather, parse_metar

log = logging.getLogger(__name__)

AWC_BASE = "https://aviationweather.gov/api/data"
METERS_TO_FEET = 3.280839895
SEVERE_CLEARANCE_NM = 20.0
NORMAL_CLEARANCE_NM = 8.0
SCAN_AHEAD_NM = 80.0
SCAN_WIDTH_NM = 25.0
CIRCUMNAVIGATE_COVERAGE = 0.6

# Conservative first-pass interpretation of X-Plane's dimensionless ratios.
# They are precipitation/cloud amounts, not NEXRAD VIP levels; the high tops
# condition is what keeps ordinary rain from becoming a thunderstorm.
RADR_PRECIP_THREAT = 0.45
RADR_STRONG_PRECIP = 0.70
RADR_TALL_TOP_FT = 20000.0
RADR_CLUSTER_DEG = 0.06
RADR_POINT_AGE_S = 90.0
MAX_DECOMPRESSED_BYTES = 16 * 1024 * 1024


def _valid_coord(lat, lon) -> tuple[float, float] | None:
    if lat is None or lon is None or isinstance(lat, bool) or isinstance(lon, bool):
        return None
    try:
        latitude, longitude = float(lat), float(lon)
    except (TypeError, ValueError, OverflowError):
        return None
    if not (math.isfinite(latitude) and math.isfinite(longitude)):
        return None
    if not (-90.0 <= latitude <= 90.0 and -180.0 <= longitude <= 180.0):
        return None
    return latitude, longitude


@dataclass(frozen=True)
class HazardCell:
    """One lateral hazardous-weather blob."""

    lat: float
    lon: float
    radius_nm: float
    severity: float                 # 0 benign .. 1 severe
    source: str                     # xplane-radar, awc-metar, awc-sigmet, ...
    reason: str
    base_ft: float = 0.0
    top_ft: float = 0.0
    at: float = field(default_factory=time.time)
    polygon: tuple[tuple[float, float], ...] = ()  # (lat, lon)

    @property
    def severe(self) -> bool:
        return self.severity >= 0.75

    @property
    def clearance_nm(self) -> float:
        return SEVERE_CLEARANCE_NM if self.severe else NORMAL_CLEARANCE_NM

    def contains(self, lat: float, lon: float) -> bool:
        if self.polygon:
            return point_in_polygon(lat, lon, self.polygon)
        return haversine_nm(self.lat, self.lon, lat, lon) <= self.radius_nm

    def distance_nm(self, lat: float, lon: float) -> float:
        if self.polygon and self.contains(lat, lon):
            return 0.0
        if self.polygon:
            return min(haversine_nm(lat, lon, plat, plon)
                       for plat, plon in self.polygon)
        return max(0.0, haversine_nm(self.lat, self.lon, lat, lon)
                   - self.radius_nm)


@dataclass(frozen=True)
class AvoidancePlan:
    """A lateral deviation worth asking for, in executable terms."""

    threatening: bool
    side: str = ""                  # left / right
    degrees: int = 0
    miles_nm: int = 0
    heading_true: float = -1.0
    reason: str = ""
    source: str = ""
    nearest_nm: float = 0.0
    coverage: float = 0.0
    circumnavigate: bool = False


@dataclass(frozen=True)
class RadarPoint:
    """One X-Plane RADR sample, normalised to feet."""

    lat: float
    lon: float
    base_ft: float
    top_ft: float
    clouds_ratio: float
    precip_ratio: float
    at: float


def point_in_polygon(lat: float, lon: float,
                     polygon: tuple[tuple[float, float], ...]) -> bool:
    """Ray-casting containment for a small geographic polygon."""
    inside = False
    count = len(polygon)
    if count < 3:
        return False
    x, y = lon, lat
    j = count - 1
    for i in range(count):
        xi, yi = polygon[i][1], polygon[i][0]
        xj, yj = polygon[j][1], polygon[j][0]
        if (yi > y) != (yj > y):
            crossing = (xj - xi) * (y - yi) / ((yj - yi) or 1e-12) + xi
            if x < crossing:
                inside = not inside
        j = i
    return inside


def _angle_delta(a: float, b: float) -> float:
    return (a - b + 180.0) % 360.0 - 180.0


def xplane_cells(points, altitude_ft: float = 0.0,
                 now: float | None = None) -> list[HazardCell]:
    """Cluster current X-Plane radar points into convective candidates."""
    now = time.time() if now is None else now
    fresh = []
    for point in points or ():
        raw_at = getattr(point, "at", None)
        at = float(now if raw_at is None else raw_at)
        if now - at > RADR_POINT_AGE_S:
            continue
        precip = float(getattr(point, "precip_ratio", 0.0) or 0.0)
        top = float(getattr(point, "top_ft", 0.0) or 0.0)
        if precip < RADR_PRECIP_THREAT:
            continue
        # Precipitation well below the aeroplane is not its weather. Tall
        # precipitation is convective evidence; very strong precipitation
        # counts even when the vertical report is coarse or truncated.
        if altitude_ft and top and top < altitude_ft - 3000.0:
            continue
        if top < RADR_TALL_TOP_FT and precip < RADR_STRONG_PRECIP:
            continue
        fresh.append(point)
    buckets: dict[tuple[int, int], list] = {}
    for point in fresh:
        key = (round(float(point.lat) / RADR_CLUSTER_DEG),
               round(float(point.lon) / RADR_CLUSTER_DEG))
        buckets.setdefault(key, []).append(point)
    cells = []
    for cluster in buckets.values():
        lat = sum(p.lat for p in cluster) / len(cluster)
        lon = sum(p.lon for p in cluster) / len(cluster)
        spread = max((haversine_nm(lat, lon, p.lat, p.lon) for p in cluster),
                     default=0.0)
        precip = max(float(p.precip_ratio) for p in cluster)
        top = max(float(p.top_ft) for p in cluster)
        severity = min(1.0, 0.45 + precip * 0.45
                       + (0.15 if top >= 30000.0 else 0.0))
        if precip >= RADR_STRONG_PRECIP and top >= RADR_TALL_TOP_FT:
            severity = max(severity, 0.8)
        cells.append(HazardCell(
            lat, lon, max(2.0, spread + 1.5), severity, "xplane-radar",
            f"precipitation {precip:.2f}, tops {top:,.0f} ft",
            top_ft=top, at=max(float(getattr(p, "at", now) or now)
                               for p in cluster)))
    return cells


def _report_timestamp(value) -> float:
    """AWC observation time as epoch seconds, numeric or ISO-8601."""
    try:
        return float(value or 0.0)
    except (TypeError, ValueError):
        pass
    try:
        parsed = datetime.fromisoformat(str(value).replace("Z", "+00:00"))
        if parsed.tzinfo is None:
            parsed = parsed.replace(tzinfo=UTC)
        return parsed.timestamp()
    except (TypeError, ValueError):
        return 0.0


def metar_convective_cells(raw_reports, now: float | None = None) -> list[HazardCell]:
    """Explicit thunderstorm reports near the route, as coarse strategic cells."""
    now = time.time() if now is None else now
    by_station = {}
    for row in raw_reports or ():
        raw = row.get("rawOb") or row.get("raw") or ""
        coords = _valid_coord(row.get("lat"), row.get("lon"))
        if coords is None:
            continue
        lat, lon = coords
        weather = parse_metar(raw)
        present = (weather.present or "").upper()
        body = raw.split(" RMK", 1)[0].upper()
        if not convective_weather(weather):
            continue
        severe = bool(re.search(
            r"(?:^|\s)(?:\+TS\w*|[-+]?(?:GR|SQ|FC))(?:\s|$)", present or body))
        station = str(row.get("stationId") or row.get("station")
                        or row.get("site") or row.get("id")
                        or row.get("icaoId")
                        or f"{float(lat):.3f},{float(lon):.3f}")
        # The two-hour bbox answer carries several observations per station.
        # They are one weather system reported again, not several cells, and
        # counting each copy inflates the corridor coverage into a spurious
        # circumnavigation. Keep the newest report per station.
        obs = _report_timestamp(row.get("obsTime"))
        previous = by_station.get(station)
        if previous is not None and obs < previous[0]:
            continue
        by_station[station] = (obs, HazardCell(
            float(lat), float(lon), 10.0, 0.8 if severe else 0.55,
            "awc-metar", f"METAR {row.get('icaoId', '')}: explicit convection",
            at=now))
    return [cell for _obs, cell in by_station.values()]


def _rings_from_geometry(value) -> tuple[tuple[float, float], ...]:
    """Decode GeoJSON or compact AWC coordinate geometry to (lat, lon)."""
    try:
        return _decode_geometry(value)
    except (TypeError, ValueError, KeyError, IndexError):
        return ()


def _decode_geometry(value) -> tuple[tuple[float, float], ...]:
    if isinstance(value, str):
        text = re.sub(r"^\s*SRID\s*=\s*\d+\s*;\s*", "", value.strip(), flags=re.I)
        if not text:
            return ()
        # Domestic SIGMETs have historically carried WKT-ish polygons.  This
        # parser accepts the coordinate pairs without pretending to be a full
        # WKT implementation.
        nums = [float(x) for x in
                re.findall(r"[-+]?\d+(?:\.\d+)?", text)]
        if len(nums) >= 6:
            # AWC WKT is lon lat pairs.
            return tuple((nums[i + 1], nums[i])
                         for i in range(0, len(nums) - 1, 2))
        return ()
    if isinstance(value, dict):
        kind = value.get("type")
        coords = value.get("coordinates") or ()
        if kind == "Polygon" and coords:
            return tuple((float(p[1]), float(p[0])) for p in coords[0])
        if kind == "MultiPolygon" and coords and coords[0]:
            return tuple((float(p[1]), float(p[0])) for p in coords[0][0])
    if isinstance(value, (list, tuple)):
        if value and isinstance(value[0], dict):
            return tuple((float(p["lat"]), float(p["lon"])) for p in value
                         if "lat" in p and "lon" in p)
        if value and isinstance(value[0], (int, float)) and len(value) >= 2:
            return ((float(value[1]), float(value[0])),)
        if value and isinstance(value[0], (list, tuple)):
            if value[0] and isinstance(value[0][0], (int, float)):
                return tuple((float(p[1]), float(p[0])) for p in value)
            if value[0] and isinstance(value[0][0], (list, tuple)):
                return tuple((float(p[1]), float(p[0])) for p in value[0])
    return ()


def _altitude_ft(value) -> float | None:
    """A SIGMET altitude field in feet, accepting FL###, SFC and FT strings."""
    if value is None or isinstance(value, bool):
        return None
    if isinstance(value, str):
        text = value.strip().upper().replace(" ", "")
        if not text:
            return None
        if text in ("SFC", "GND", "SURFACE"):
            return 0.0
        try:
            if text.startswith("FL"):
                val = float(text[2:]) * 100.0
            elif text.endswith("FT"):
                val = float(text[:-2])
            else:
                val = float(text)
        except (TypeError, ValueError):
            return None
    else:
        try:
            val = float(value)
        except (TypeError, ValueError, OverflowError):
            return None
    return val if math.isfinite(val) and val >= 0.0 else None


def sigmet_cells(rows, altitude_ft: float = 0.0,
                 now: float | None = None) -> list[HazardCell]:
    """Convective SIGMET polygons, filtered to the aircraft's altitude band."""
    now = time.time() if now is None else now
    cells = []
    for row in rows or ():
        hazard = str(row.get("hazard", "")).upper()
        raw = str(row.get("rawAirSigmet") or row.get("rawSigmet") or "").upper()
        convective = bool(re.search(r"\b(?:VCTS|TS[A-Z]{0,4})\b", raw))
        if hazard not in ("CONV", "CONVECTIVE", "TS", "TSTM", "THUNDERSTORM") \
                and "CONVECTIVE" not in raw and not convective:
            continue
        valid_from = row.get("validTimeFrom")
        valid_to = row.get("validTimeTo")
        if valid_from not in (None, ""):
            stamp = _report_timestamp(valid_from)
            if stamp and now < stamp - 300.0:
                continue
        if valid_to not in (None, ""):
            stamp = _report_timestamp(valid_to)
            if stamp and now > stamp + 300.0:
                continue
        raw_base = row.get("altitudeLow1")
        if raw_base is None:
            raw_base = row.get("base")
        raw_top = row.get("altitudeHi1")
        if raw_top is None:
            raw_top = row.get("top")
        base_f = _altitude_ft(raw_base)
        top_f = _altitude_ft(raw_top)
        if altitude_ft is not None and base_f is not None and top_f is not None \
                and (altitude_ft < base_f - 3000.0
                     or altitude_ft > top_f + 3000.0):
            continue
        polygon = _rings_from_geometry(row.get("coords") or row.get("geometry")
                                       or row.get("geom"))
        if len(polygon) < 3:
            continue
        lat = sum(p[0] for p in polygon) / len(polygon)
        lon = sum(p[1] for p in polygon) / len(polygon)
        radius = max(haversine_nm(lat, lon, p[0], p[1]) for p in polygon)
        severity = 0.9 if "SEV" in str(row.get("severity") or row.get("qualifier") or "").upper() else 0.8
        cells.append(HazardCell(
            lat, lon, min(80.0, max(5.0, radius)), severity, "awc-sigmet",
            "convective SIGMET", base_f or 0.0, top_f or 0.0,
            now, polygon))
    return cells


def pirep_cells(rows, now: float | None = None) -> list[HazardCell]:
    """Recent severe-weather pilot reports as small high-confidence cells."""
    now = time.time() if now is None else now
    cells = []
    for row in rows or ():
        text = " ".join(str(row.get(k, "")) for k in
                        ("rawOb", "raw", "turbulence", "icing", "wxString")).upper()
        if not re.search(r"\b(?:SEV|SEVERE|EXTREME|TS|CB|TSTM|HAIL)\b", text):
            continue
        coords = _valid_coord(row.get("lat"), row.get("lon"))
        if coords is None:
            continue
        latitude, longitude = coords
        cells.append(HazardCell(latitude, longitude, 8.0, 0.8,
                                "awc-pirep", "severe-weather PIREP", at=now))
    return cells


def scan_route(cells, lat: float, lon: float, course_true: float,
               altitude_ft: float = 0.0, ahead_nm: float = SCAN_AHEAD_NM,
               width_nm: float = SCAN_WIDTH_NM) -> tuple[list[HazardCell], float]:
    """Hazards in the forward route corridor and their area coverage ratio."""
    hits = []
    area = 0.0
    corridor = max(1.0, ahead_nm * width_nm * 2.0)
    for cell in cells or ():
        references = [(cell.lat, cell.lon)]
        if cell.polygon:
            # A broad SIGMET's centroid can sit outside the corridor while one
            # side of the polygon crosses it. The vertices are sparse, but they
            # are honest geometry; the centre alone is not.
            references.extend(cell.polygon)
        in_corridor = False
        for ref_lat, ref_lon in references:
            dist = haversine_nm(lat, lon, ref_lat, ref_lon)
            if dist > ahead_nm + cell.radius_nm + cell.clearance_nm:
                continue
            bearing = bearing_deg(lat, lon, ref_lat, ref_lon)
            rel = abs(_angle_delta(bearing, course_true))
            forward = math.cos(math.radians(rel)) * dist
            lateral = abs(math.sin(math.radians(rel)) * dist)
            limit = width_nm + cell.radius_nm + cell.clearance_nm
            if forward >= -cell.radius_nm \
                    and forward <= ahead_nm + cell.radius_nm \
                    and lateral <= limit:
                in_corridor = True
                break
        if not in_corridor:
            continue
        hits.append(cell)
        area += math.pi * min(40.0, cell.radius_nm + cell.clearance_nm) ** 2
    return hits, min(1.0, area / corridor)



def _local_xy(lat: float, lon: float, lat0: float, lon0: float) -> tuple[float, float]:
    """Small-area east/north nautical-mile coordinates around the aircraft."""
    lon_delta = (lon - lon0 + 180.0) % 360.0 - 180.0
    return (lon_delta * 60.0 * math.cos(math.radians(lat0)),
            (lat - lat0) * 60.0)


def _polygon_local_xy(polygon, lat0: float, lon0: float) -> list[tuple[float, float]]:
    """Project a polygon as one compact shape, unwrapping dateline crossings."""
    if not polygon:
        return []
    unwrapped = [float(polygon[0][1])]
    for index in range(1, len(polygon)):
        previous = float(polygon[index - 1][1])
        current = float(polygon[index][1])
        delta = (current - previous + 180.0) % 360.0 - 180.0
        unwrapped.append(unwrapped[-1] + delta)
    centre = sum(unwrapped) / len(unwrapped)
    shift = round((lon0 - centre) / 360.0) * 360.0
    scale = 60.0 * math.cos(math.radians(lat0))
    return [((u + shift - lon0) * scale, (plat - lat0) * 60.0)
            for (plat, _plon), u in zip(polygon, unwrapped, strict=True)]


def _point_in_polygon_xy(point, vertices) -> bool:
    x, y = point
    inside = False
    j = len(vertices) - 1
    for i, (xi, yi) in enumerate(vertices):
        xj, yj = vertices[j]
        if (yi > y) != (yj > y):
            crossing = (xj - xi) * (y - yi) / ((yj - yi) or 1e-12) + xi
            if x < crossing:
                inside = not inside
        j = i
    return inside


def _dot(a, b) -> float:
    return a[0] * b[0] + a[1] * b[1]


def _cross(a, b) -> float:
    return a[0] * b[1] - a[1] * b[0]


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1])


def _point_segment_distance(p, a, b) -> float:
    ab = _sub(b, a)
    length2 = _dot(ab, ab)
    if length2 < 1e-12:
        return math.hypot(p[0] - a[0], p[1] - a[1])
    t = max(0.0, min(1.0, _dot(_sub(p, a), ab) / length2))
    closest = (a[0] + ab[0] * t, a[1] + ab[1] * t)
    return math.hypot(p[0] - closest[0], p[1] - closest[1])


def _ray_edge_intersection(direction, a, b):
    """Positive ray parameter where an infinite ray crosses segment a-b."""
    edge = _sub(b, a)
    denominator = _cross(direction, edge)
    if abs(denominator) < 1e-12:
        return None
    along_ray = _cross(a, edge) / denominator
    along_edge = _cross(a, direction) / denominator
    if along_ray >= 0.0 and -1e-9 <= along_edge <= 1.0 + 1e-9:
        return along_ray
    return None


def _segments_intersect(a, b, c, d) -> bool:
    def orient(p, q, r):
        return _cross(_sub(q, p), _sub(r, p))

    o1, o2, o3, o4 = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
    return (o1 * o2 < -1e-12 and o3 * o4 < -1e-12) or \
        min(_point_segment_distance(c, a, b), _point_segment_distance(d, a, b),
            _point_segment_distance(a, c, d), _point_segment_distance(b, c, d)) < 1e-9


def _segments_distance(a, b, c, d) -> float:
    if _segments_intersect(a, b, c, d):
        return 0.0
    return min(_point_segment_distance(a, c, d), _point_segment_distance(b, c, d),
               _point_segment_distance(c, a, b), _point_segment_distance(d, a, b))


def _circle_course_metrics(center, direction, radius: float, horizon: float):
    """(inside-now, entry-distance, exit-distance) for a ray and circle."""
    along = _dot(center, direction)
    closest2 = max(0.0, _dot(center, center) - along * along)
    if closest2 > radius * radius:
        return False, None, None
    half = math.sqrt(max(0.0, radius * radius - closest2))
    entry, exit_at = along - half, along + half
    inside = entry <= 0.0 <= exit_at and math.hypot(*center) <= radius
    if exit_at < 0.0 or entry > horizon:
        return inside, None, exit_at if inside else None
    return inside, max(0.0, entry), max(0.0, exit_at)


def _course_geometry_cost(cell: HazardCell, lat: float, lon: float,
                          course: float, horizon: float) -> float:
    """Cost of one hazard on one course, with body and clearance separated."""
    if not cell.polygon and haversine_nm(lat, lon, cell.lat, cell.lon)             > horizon + cell.radius_nm + cell.clearance_nm:
        return 0.0
    direction = (math.sin(math.radians(course)), math.cos(math.radians(course)))
    ray_end = (direction[0] * horizon, direction[1] * horizon)
    if len(cell.polygon) >= 3:
        vertices = _polygon_local_xy(cell.polygon, lat, lon)
        crossings = []
        clearance_distance = horizon
        for index, a in enumerate(vertices):
            b = vertices[(index + 1) % len(vertices)]
            hit = _ray_edge_intersection(direction, a, b)
            if hit is not None:
                crossings.append(hit)
            clearance_distance = min(clearance_distance,
                                     _segments_distance((0.0, 0.0), ray_end, a, b))
        inside = _point_in_polygon_xy((0.0, 0.0), vertices)
        if inside:
            ordered = sorted(hit for hit in crossings if hit >= 0.0)
            unique = []
            for hit in ordered:
                if not unique or hit - unique[-1] > 1e-6:
                    unique.append(hit)
            # Starting inside, the first crossing is an exit and a second
            # positive crossing is a re-entry into another part of a concave
            # polygon. Treat that re-entry as penetration, not as escape time.
            if len(unique) > 1 and unique[1] <= horizon:
                return 1000.0 * cell.severity / max(5.0, unique[1] + 5.0)
            exit_nm = unique[0] if unique else 0.0
            return cell.severity * (2.0 + min(20.0, exit_nm) / 10.0)
        body_hits = [hit for hit in crossings if hit <= horizon]
        if body_hits:
            entry = max(5.0, min(body_hits) + 5.0)
            return 1000.0 * cell.severity / entry
        shortfall = cell.clearance_nm - clearance_distance
        if shortfall > 0.0:
            return cell.severity * (shortfall + 1.0) / 10.0
        return 0.0

    center = _local_xy(cell.lat, cell.lon, lat, lon)
    body_inside, body_entry, body_exit = _circle_course_metrics(
        center, direction, cell.radius_nm, horizon)
    if body_inside:
        return cell.severity * (2.0 + min(20.0, body_exit or 0.0) / 10.0)
    if body_entry is not None:
        return 1000.0 * cell.severity / max(5.0, body_entry + 5.0)
    expanded = cell.radius_nm + cell.clearance_nm
    margin_inside, margin_entry, _margin_exit = _circle_course_metrics(
        center, direction, expanded, horizon)
    if margin_entry is not None and not margin_inside:
        closest = math.sqrt(max(0.0, _dot(center, center) - _dot(center, direction) ** 2))
        edge_distance = max(0.0, closest - cell.radius_nm)
        shortfall = cell.clearance_nm - edge_distance
        if shortfall > 0.0:
            return cell.severity * (shortfall + 1.0) / max(5.0, margin_entry + 5.0)
    return 0.0


def avoidance_plan(cells, lat: float, lon: float, course_true: float,
                   altitude_ft: float = 0.0,
                   ahead_nm: float = SCAN_AHEAD_NM) -> AvoidancePlan:
    """Choose the safer side and magnitude of a lateral weather deviation."""
    hits, coverage = scan_route(cells, lat, lon, course_true, altitude_ft,
                                ahead_nm=ahead_nm)
    if not hits:
        return AvoidancePlan(False, coverage=coverage)
    nearest = min(h.distance_nm(lat, lon) for h in hits)
    weighted = [h for h in hits
                if h.distance_nm(lat, lon) <= nearest + 10.0] or hits
    scores = {"left": 0.0, "right": 0.0}
    for cell in weighted:
        bearing = bearing_deg(lat, lon, cell.lat, cell.lon)
        rel = _angle_delta(bearing, course_true)
        dist = max(3.0, haversine_nm(lat, lon, cell.lat, cell.lon))
        weight = cell.severity * (cell.clearance_nm + 10.0) / dist
        # A hazard to the right is avoided to the left, and vice versa.
        scores["left" if rel >= 0.0 else "right"] += weight
    side = max(scores, key=scores.get)
    opposite = "right" if side == "left" else "left"
    if scores[opposite] > scores[side] * 1.2:
        side = opposite
    strongest = max(hits, key=lambda h: h.severity)
    severe = strongest.severe
    miles = int(math.ceil((strongest.radius_nm + strongest.clearance_nm
                           + 4.0) / 5.0) * 5)
    miles = max(15 if severe else 10, min(60, miles))
    degrees = max(20, min(90, int(math.ceil(math.degrees(
        math.atan2(miles, max(25.0, nearest + 20.0))) / 10.0) * 10)))
    circumnavigate = coverage >= CIRCUMNAVIGATE_COVERAGE
    if circumnavigate:
        degrees = max(degrees, 60)

    def course_cost(course: float) -> float:
        """Weighted penetration if the proposed deviation heading were flown."""
        return sum(_course_geometry_cost(cell, lat, lon, course, ahead_nm)
                   for cell in cells or ())

    courses = {
        "left": (course_true - degrees + 360.0) % 360.0,
        "right": (course_true + degrees + 360.0) % 360.0,
    }
    costs = {which: course_cost(course) for which, course in courses.items()}
    opposite = "right" if side == "left" else "left"
    # The first side only answers where the nearest cells sit. Check the
    # heading itself as well: a second cell already inside the scan must not
    # become the steering course merely because it was farther away.
    if costs[opposite] < costs[side] * 0.8:
        side = opposite
    heading = courses[side]
    return AvoidancePlan(
        True, side, degrees, miles, heading,
        strongest.reason, strongest.source, nearest, coverage,
        circumnavigate)


class EnrouteWeatherProvider:
    """Cached external convective-weather evidence for a moving route.

    The service is deliberately asynchronous: radio and flight control never
    wait for aviationweather.gov.  A query begins in the background and the
    last completed evidence is used until it expires.
    """

    REFRESH_S = 300.0
    EXPIRE_S = 900.0

    def __init__(self, enabled: bool = True, session: requests.Session | None = None):
        self.enabled = enabled
        self.session = session or requests.Session()
        self.session.headers.setdefault(
            "User-Agent", "MeridianATC enroute weather avoidance")
        self._lock = threading.Lock()
        self._cells: list[HazardCell] = []
        self._by_category: dict[str, list[HazardCell]] = {
            "metar": [],
            "domestic_sigmet": [],
            "intl_sigmet": [],
            "pirep": [],
        }
        self._at = 0.0
        self._asked_at = 0.0
        self._key = None
        self._busy = False

    @staticmethod
    def _key_for(lat: float, lon: float) -> tuple[int, int]:
        return (round(lat), round(lon))

    def update(self, lat: float, lon: float, altitude_ft: float = 0.0) -> None:
        """Start a route-area refresh when the aircraft has moved enough."""
        if not self.enabled:
            return
        coords = _valid_coord(lat, lon)
        if coords is None:
            return
        lat, lon = coords
        now = time.monotonic()
        key = self._key_for(lat, lon)
        with self._lock:
            if self._busy or (key == self._key and now - self._asked_at < self.REFRESH_S):
                return
            self._busy = True
            self._asked_at = now
            self._key = key
        thread = threading.Thread(target=self._fetch, args=(lat, lon, altitude_ft),
                                  name="MeridianATC-enroute-weather", daemon=True)
        try:
            thread.start()
        except RuntimeError:
            with self._lock:
                self._busy = False

    def _get(self, product: str, params: dict):
        response = self.session.get(f"{AWC_BASE}/{product}", params=params,
                                    timeout=12.0)
        response.raise_for_status()
        data = response.content
        if not data or response.status_code == 204:
            return []
        if data[:2] == b"\x1f\x8b":
            decomp = zlib.decompressobj(16 + zlib.MAX_WBITS)
            data = decomp.decompress(data, MAX_DECOMPRESSED_BYTES)
            if decomp.unconsumed_tail:
                raise ValueError("AWC response exceeds maximum decompressed size")
            tail = decomp.flush()
            if len(data) + len(tail) > MAX_DECOMPRESSED_BYTES:
                raise ValueError("AWC response exceeds maximum decompressed size")
            data += tail
            if not decomp.eof:
                raise ValueError("AWC gzip response is truncated")
        return json.loads(data.decode("utf-8")) if data else []

    def _fetch(self, lat: float, lon: float, altitude_ft: float) -> None:
        # One degree is approximately sixty miles.  The box covers the scan
        # horizon plus a margin in every direction.
        half_lat, half_lon = 1.5, 1.5 / max(0.35, math.cos(math.radians(lat)))
        bbox = (f"{lat - half_lat:.3f},{lon - half_lon:.3f},"
                f"{lat + half_lat:.3f},{lon + half_lon:.3f}")
        now = time.time()
        fresh_metar = fresh_domestic = fresh_intl = fresh_pirep = None
        try:
            metars = self._get("metar", {"bbox": bbox, "format": "json", "hours": 2})
            fresh_metar = metar_convective_cells(metars, now=now)
        except Exception:
            log.debug("enroute METAR fetch failed", exc_info=True)
        try:
            domestic = self._get("airsigmet", {"format": "json", "hazard": "conv"})
            fresh_domestic = sigmet_cells(domestic, altitude_ft, now=now)
        except Exception:
            log.debug("domestic SIGMET fetch failed", exc_info=True)
        try:
            international = self._get("isigmet", {"format": "json"})
            fresh_intl = sigmet_cells(international, altitude_ft, now=now)
        except Exception:
            log.debug("international SIGMET fetch failed", exc_info=True)
        try:
            pireps = self._get("pirep", {"bbox": bbox, "format": "json", "age": 3})
            fresh_pirep = pirep_cells(pireps, now=now)
        except Exception:
            log.debug("PIREP fetch failed", exc_info=True)
        updates = {
            "metar": fresh_metar,
            "domestic_sigmet": fresh_domestic,
            "intl_sigmet": fresh_intl,
            "pirep": fresh_pirep,
        }
        with self._lock:
            # Expire each category by its own cell timestamps so one healthy
            # feed cannot keep another failed feed's stale cells alive, and
            # track domestic/international SIGMETs separately so one outage
            # does not erase the other.
            cutoff = time.time() - self.EXPIRE_S
            for category, fresh in updates.items():
                if fresh is not None:
                    self._by_category[category] = list(fresh)
                else:
                    self._by_category[category] = [
                        c for c in self._by_category[category] if c.at >= cutoff
                    ]
            self._cells = [
                c for bucket in self._by_category.values() for c in bucket
            ]
            if any(item is not None for item in updates.values()):
                self._at = time.time()
            self._busy = False

    def cells(self) -> list[HazardCell]:
        now = time.time()
        with self._lock:
            fresh = [c for c in self._cells if now - c.at <= self.EXPIRE_S]
            if len(fresh) != len(self._cells):
                for category in self._by_category:
                    self._by_category[category] = [
                        c for c in self._by_category[category]
                        if now - c.at <= self.EXPIRE_S
                    ]
                self._cells = fresh
            return list(fresh)
