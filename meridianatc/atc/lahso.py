"""Intersecting-runway geometry and LAHSO feasibility.

The FAA chart supplement publishes the approved runway combinations and
available landing distances; this module uses that table rather than treating
every geometric intersection as a LAHSO point. Around it are the parts the
table does not answer: whether the type has a FAA LAHSO group, whether the
weather permits the operation, and whether an invented pilot's estimated
landing performance leaves a margin. A point that cannot be proved is not a
LAHSO point.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass

from ..navdata.build import project
from ..navdata.db import normalize_runway
from .circuit import runway_length_nm
from .final import final_for
from .flying import performance_for

# FAA Order JO 7110.118C: the available landing distance to a LAHSO point is
# never less than 2,500 ft.
MIN_ALD_FT = 2500.0
# The acceptance model adds margin rather than planning a maximum-performance
# stop on the exact brickwork.
SAFETY_MARGIN = 1.25
# Flare/touchdown dispersion before braking proper begins.
TOUCHDOWN_DISPERSION_FT = 900.0
# Fallback braking in feet per second squared where the performance table
# carries no figure: conservative for a dry runway with spoilers and brakes
# in normal use.
BRAKING_DECEL_FPS2 = 8.0
FT_PER_NM = 6076.11549
KT_TO_FPS = 1.68780986


@dataclass(frozen=True)
class Crossing:
    """Where another strip crosses the landing/departure direction."""

    runway: str
    along_nm: float          # from this direction's threshold
    other_along_nm: float    # from the other direction's threshold
    lat: float
    lon: float

    @property
    def ald_ft(self) -> float:
        return self.along_nm * FT_PER_NM


def _direction(course: float) -> tuple[float, float]:
    """East/north unit vector for a true course."""
    rad = math.radians(course)
    return math.sin(rad), math.cos(rad)


def _xy(lat: float, lon: float, lat0: float, lon0: float) -> tuple[float, float]:
    """Small-field east/north nautical-mile coordinates relative to lat0/lon0."""
    north = (lat - lat0) * 60.0
    east = (lon - lon0) * 60.0 * math.cos(math.radians(lat0))
    return east, north


def _split_runway(ident: str) -> tuple[int, str] | None:
    norm = normalize_runway(ident)
    digits = ""
    i = 0
    while i < len(norm) and norm[i].isdigit():
        digits += norm[i]
        i += 1
    if not digits:
        return None
    try:
        num = int(digits)
    except ValueError:
        return None
    if not 1 <= num <= 36:
        return None
    return num, norm[i:]


def _same_strip(a: str, b: str) -> bool:
    """Whether two directions are ends of one physical strip."""
    aa, bb = normalize_runway(a), normalize_runway(b)
    if aa == bb:
        return True
    pa, pb = _split_runway(aa), _split_runway(bb)
    if pa is None or pb is None:
        return False
    num_a, suf_a = pa
    num_b, suf_b = pb
    reciprocal = ((num_a + 17) % 36) + 1
    if num_b != reciprocal:
        return False
    mirror = {"L": "R", "R": "L", "C": "C", "": ""}
    return mirror.get(suf_a, suf_a) == suf_b


def crossing(navdb, ident: str, runway: str, other: str) -> Crossing | None:
    """The point where ``other``'s strip crosses ``runway``'s centreline.

    Both directions are measured from their own landing thresholds. Parallel
    strips, ends of the same strip, and centrelines intersecting outside
    either published pavement end are not crossings.
    """
    if _same_strip(runway, other):
        return None
    first = final_for(navdb, ident, runway)
    second = final_for(navdb, ident, other)
    if first is None or second is None:
        return None
    length_a = runway_length_nm(navdb, ident, runway)
    length_b = runway_length_nm(navdb, ident, other)
    if length_a <= 0.0 or length_b <= 0.0:
        return None
    ux, uy = _direction(first.course)
    vx, vy = _direction(second.course)
    qx, qy = _xy(second.lat, second.lon, first.lat, first.lon)
    det = ux * vy - uy * vx
    if abs(det) < 0.05:      # about three degrees: parallel for this purpose
        return None
    # p + t*u = q + s*v, all in nautical miles of east/north.
    t = (qx * vy - qy * vx) / det
    s = (qx * uy - qy * ux) / det
    if not (0.0 <= t <= length_a and 0.0 <= s <= length_b):
        return None
    lat, lon = project(first.lat, first.lon, first.course, t)
    return Crossing(normalize_runway(other), t, s, lat, lon)


def crossings(navdb, ident: str, runway: str) -> list[Crossing]:
    """Every other strip crossing ``runway``, nearest its threshold first."""
    found = []
    try:
        ends = list(navdb.runway_ends(ident))
    except Exception:
        return []
    for other, _heading, _row in ends:
        hit = crossing(navdb, ident, runway, other)
        if hit is not None and all(not _same_strip(hit.runway, x.runway)
                                   for x in found):
            found.append(hit)
    found.sort(key=lambda x: x.along_nm)
    return found


# JO 7110.65 3-9-9: where the extended centreline of one runway crosses a
# converging runway or its extended centreline within a mile of either
# departure end, the pair is worked exactly like an intersecting one.
CONVERGING_NM = 1.0


def converging(navdb, ident: str, runway: str, other: str) -> Crossing | None:
    """The near-end crossing of converging extended centrelines.

    Unlike :func:`crossing`, the intersection may sit up to
    :data:`CONVERGING_NM` beyond either departure end: the strips do not
    physically meet, but the climb-out paths do, and the tower separates
    them the same way.
    """
    if _same_strip(runway, other):
        return None
    first = final_for(navdb, ident, runway)
    second = final_for(navdb, ident, other)
    if first is None or second is None:
        return None
    length_a = runway_length_nm(navdb, ident, runway)
    length_b = runway_length_nm(navdb, ident, other)
    if length_a <= 0.0 or length_b <= 0.0:
        return None
    ux, uy = _direction(first.course)
    vx, vy = _direction(second.course)
    qx, qy = _xy(second.lat, second.lon, first.lat, first.lon)
    det = ux * vy - uy * vx
    if abs(det) < 0.05:
        return None
    t = (qx * vy - qy * vx) / det
    s = (qx * uy - qy * ux) / det
    # Within the strips is an ordinary crossing, already handled. Beyond a
    # departure end counts only inside the converging window.
    beyond_a = t > length_a and t <= length_a + CONVERGING_NM
    beyond_b = s > length_b and s <= length_b + CONVERGING_NM
    inside = (0.0 <= t <= length_a) and (0.0 <= s <= length_b)
    if inside or not (beyond_a or beyond_b):
        return None
    # Behind a landing threshold is the approach end, not the departure
    # end the converging-runway rule is written about.
    if t < 0.0 or s < 0.0:
        return None
    lat, lon = project(first.lat, first.lon, first.course, t)
    return Crossing(normalize_runway(other), t, s, lat, lon)


def converging_crossings(navdb, ident: str, runway: str) -> list[Crossing]:
    """Every strip converging on ``runway`` inside the separation window."""
    found = []
    try:
        ends = list(navdb.runway_ends(ident))
    except Exception:
        return []
    physical = {x.runway for x in crossings(navdb, ident, runway)}
    for other, _heading, _row in ends:
        hit = converging(navdb, ident, runway, other)
        if hit is not None and hit.runway not in physical and all(
                not _same_strip(hit.runway, x.runway) for x in found):
            found.append(hit)
    found.sort(key=lambda x: x.along_nm)
    return found



def reported_ceiling_ft(weather) -> float:
    """The reported ceiling in feet AGL, or a large value when there is no
    broken/overcast/vertical-visibility layer."""
    if weather is None:
        return 0.0
    layers = [float(height or 0.0) for cover, height in
              getattr(weather, "clouds", []) or []
              if str(cover).upper() in ("BKN", "OVC", "VV")]
    return min(layers) if layers else 99999.0


def tailwind_kt(weather, course: float) -> float:
    """The tailwind component on a runway course, knots.

    The reported gust is included: a calm mean wind with a tailwind gust is
    not the calm LAHSO condition FAA JO 7110.118C requires.
    """
    if weather is None or course is None:
        return 99.0
    speed = max(float(getattr(weather, "wind_kt", 0.0) or 0.0),
                float(getattr(weather, "gust_kt", 0.0) or 0.0))
    if speed < 0.5:
        return 0.0
    if getattr(weather, "variable", False):
        # A variable wind can be a tailwind; without a direction the safe
        # answer is the whole speed.
        return speed
    direction = float(getattr(weather, "wind_dir", 0.0) or 0.0)
    headwind = speed * math.cos(math.radians(direction - float(course)))
    return max(0.0, -headwind)

# FAA JO 7360.1K TBL 1, by 1,000-ft airport-elevation band from sea level
# through 7,999 ft. The final Group 2 figure is 3,500 in the order.
GROUP_MINIMA_FT = {
    1: (2500, 2550, 2600, 2650, 2700, 2750, 2800, 2850),
    2: (3000, 3050, 3100, 3150, 3200, 3250, 3300, 3500),
    3: (3500, 3550, 3600, 3650, 3700, 3750, 3800, 3850),
    4: (4000, 4050, 4100, 4150, 4200, 4250, 4300, 4350),
    5: (4500, 4550, 4600, 4650, 4700, 4750, 4800, 4850),
    6: (5000, 5100, 5200, 5300, 5400, 5500, 5600, 5700),
    7: (6000, 6100, 6200, 6300, 6400, 6500, 6600, 6700),
    8: (7000, 7100, 7200, 7300, 7400, 7500, 7600, 7700),
    9: (8000, 8100, 8200, 8300, 8400, 8500, 8600, 8700),
}


def aircraft_group(type_code: str) -> int:
    """The FAA LAHSO group for a type designator, zero when ineligible."""
    from .lahso_aircraft import AIRCRAFT_GROUPS

    return int(AIRCRAFT_GROUPS.get((type_code or "").strip().upper(), 0))


def group_minimum_ft(type_code: str, elevation_ft: float = 0.0) -> float:
    """The FAA group/elevation minimum ALD, zero when LAHSO is ineligible.

    Group 10 means strictly more than 8,000 feet, so its least whole-foot
    test is 8,001. Airports at or above 8,000 ft are outside the published
    elevation bands and are not invented into eligibility.
    """
    group = aircraft_group(type_code)
    if not group or elevation_ft >= 8000.0:
        return 0.0
    if group == 10:
        # FAA JO 7360.1K table 1 says "greater than 8000 feet", not 8,000:
        # published distances are whole feet, so 8,001 is the least answer.
        return 8001.0
    band = max(0, min(7, int(float(elevation_ft or 0.0) // 1000.0)))
    return float(GROUP_MINIMA_FT[group][band])


def _airport_keys(ident: str) -> list[str]:
    """The identifiers under which the FAA table may file one airport."""
    key = (ident or "").strip().upper()
    keys = [key] if key else []
    # The contiguous-US chart supplement uses FAA identifiers (PWK); the
    # navigation database uses ICAO identifiers (KPWK). Pacific rows publish
    # both, so PHNL is in the table in its own right.
    if len(key) == 4 and key.startswith("K"):
        keys.append(key[1:])
    return keys


def published_ald_ft(ident: str, landing_runway: str,
                     crossing_point: Crossing) -> float:
    """The FAA-published ALD for this exact runway combination, or zero.

    LAHSO is airport-specific rather than a geometric permission. A crossing
    strip that merely intersects is not enough: the chart-supplement table
    must publish the landing runway, that crossing runway pair, and the
    measured distance. Taxiway and predetermined-point rows intentionally do
    not satisfy this runway-intersection query.
    """
    from .lahso_data import PUBLISHED_POINTS

    wanted = normalize_runway(landing_runway)
    for key in _airport_keys(ident):
        for published_runway, point, distance in PUBLISHED_POINTS.get(key, ()):
            if normalize_runway(published_runway) != wanted:
                continue
            point = str(point).upper()
            if "-" not in point or "TWY" in point:
                continue
            left, right = point.split("-", 1)
            if (_same_strip(crossing_point.runway, left)
                    or _same_strip(crossing_point.runway, right)):
                return float(distance)
    return 0.0


def weather_acceptable(weather, course: float, *, air_carrier: bool = False,
                       vgsi: bool = False) -> bool:
    """Whether FAA JO 7110.118C weather/runway conditions permit LAHSO.

    Meridian does not receive an airport runway-condition report or braking-
    action score, so actual precipitation or frozen contamination is treated
    as disqualifying rather than guessed dry. Wind-shear/microburst remarks
    likewise terminate the operation. Air-carrier minima use the stricter
    no-VGSI figures unless the caller knows an operating PAPI/VASI exists.
    """
    if weather is None:
        return False
    need_ceiling = 1000.0 if not air_carrier or vgsi else 1500.0
    need_visibility = 3.0 if not air_carrier or vgsi else 5.0
    if float(getattr(weather, "visibility_sm", 0.0) or 0.0) < need_visibility:
        return False
    if reported_ceiling_ft(weather) < need_ceiling:
        return False
    if tailwind_kt(weather, course) >= 3.0:
        return False
    present = str(getattr(weather, "present", "") or "").upper()
    contaminated = False
    for token in present.split():
        code = token.lstrip("+-")
        if code.startswith(("DZ", "RA", "SN", "SG", "PL", "GR", "GS",
                            "UP", "SH", "TS", "FZ")):
            contaminated = True
            break
    if contaminated:
        return False
    reported = " ".join(str(getattr(weather, name, "") or "").upper()
                        for name in ("present", "remarks", "raw"))
    return not re.search(r"\b(?:LLWS|WS|MBST)\b|MICROBURST|WIND SHEAR",
                         reported)


def runway_vgsi(navdb, ident: str, runway: str) -> bool:
    """Whether simulator airport data shows a PAPI/VASI for this landing
    direction. Absence of data is False: never an invented visual glidepath."""
    wanted = normalize_runway(runway)
    try:
        rows = navdb.runways(ident)
    except Exception:
        return False
    for rw in rows:
        if normalize_runway(getattr(rw, "le_ident", "") or "") == wanted:
            return bool(getattr(rw, "le_vgsi", False))
        if normalize_runway(getattr(rw, "he_ident", "") or "") == wanted:
            return bool(getattr(rw, "he_vgsi", False))
    return False


def visual_reference_acceptable(navdb, airport, runway: str,
                                *, air_carrier: bool = False,
                                approaches=None, when=None) -> bool:
    """The JO 7110.118C glidepath/vertical guidance condition.

    Air-carrier LAHSO requires an electronic or visual glidepath by day and
    a visual glideslope indicator at night. Non-air-carrier operations have
    no such equipment condition. Where the simulator airport data has no
    PAPI/VASI inventory, or none for this end, one is never invented.
    """
    if not air_carrier:
        return True
    lat = float(getattr(airport, "lat", getattr(airport, "latitude", 0.0))
                or 0.0)
    lon = float(getattr(airport, "lon", getattr(airport, "longitude", 0.0))
                or 0.0)
    vgsi = runway_vgsi(navdb, getattr(airport, "ident", ""), runway)
    try:
        from .svfr import is_night
        if is_night(lat, lon, "faa", when):
            return vgsi
    except Exception:
        return False
    if vgsi:
        return True
    if approaches is None:
        return False
    try:
        return "ILS" in approaches.types(runway)
    except Exception:
        return False


def published_taxiway_ald(ident: str, landing_runway: str) -> list:
    """The FAA-published taxiway LAHSO rows for one landing runway.

    Each row is ``(taxiway, ald_ft)``: the hold-short point is the named
    taxiway where it crosses the landing runway, the distance measured
    from the landing threshold. Empty where the chart supplement publishes
    none -- and nowhere else is a taxiway hold short invented.
    """
    from .lahso_data import PUBLISHED_POINTS

    wanted = normalize_runway(landing_runway)
    found = []
    for key in _airport_keys(ident):
        for published_runway, point, distance in PUBLISHED_POINTS.get(key, ()):
            if normalize_runway(published_runway) != wanted:
                continue
            point = str(point).upper()
            if not point.startswith("TWY "):
                continue
            found.append((point[4:].strip(), float(distance)))
    return found


def required_landing_ft(type_code: str, *, light: bool = False) -> float:
    """A conservative landing distance for accepting LAHSO.

    The estimate uses the type's final-approach speed as touchdown speed,
    normal braking, touchdown dispersion, and a 25 percent margin. It is not
    a substitute for the approved airport LAHSO table; it is the reason the
    autonomous aircraft can refuse a geometrically legal but physically
    impossible restriction.
    """
    perf = performance_for(type_code, light=light)
    speed_fps = max(55.0, float(perf.approach_kt or 120.0)) * KT_TO_FPS
    # The traffic model's own class braking, rather than one transport jet
    # figure for everything: a Cessna neither slows nor may be counted on to
    # slow like a transport with spoilers and autobrakes.
    braking_fps2 = (float(perf.braking_kt_s or 0.0) * KT_TO_FPS
                    or BRAKING_DECEL_FPS2)
    braking = speed_fps * speed_fps / (2.0 * braking_fps2)
    return (TOUCHDOWN_DISPERSION_FT + braking) * SAFETY_MARGIN


def acceptable(crossing_point: Crossing, type_code: str, *,
               light: bool = False, agl_ft: float = 9999.0,
               ald_ft: float = 0.0, elevation_ft: float = 0.0,
               performance: bool = False) -> bool:
    """Whether the type can accept this hold-short point now.

    FAA JO 7110.65 3-10-5 notes that pilots may be unable to accept below
    1,000 ft AGL. Below that the autonomous first officer does not accept a
    new restriction; above it the answer is the ALD against the type's
    conservative landing distance.
    """
    if agl_ft < 1000.0:
        return False
    available = float(ald_ft or crossing_point.ald_ft)
    minimum = group_minimum_ft(type_code, elevation_ft)
    if not minimum or available < max(MIN_ALD_FT, minimum):
        return False
    # The group table is the controller's eligibility test. An invented
    # pilot still has the PIC's separate performance decision, so callers
    # modelling that acceptance may additionally apply the type's estimated
    # landing distance.
    return not performance or available >= required_landing_ft(
        type_code, light=light)


__all__ = ["converging", "converging_crossings", "Crossing", "MIN_ALD_FT", "acceptable", "crossing", "crossings",
           "aircraft_group", "group_minimum_ft", "published_ald_ft",
           "published_taxiway_ald",
           "reported_ceiling_ft", "required_landing_ft",
           "runway_vgsi", "tailwind_kt", "visual_reference_acceptable",
           "weather_acceptable"]
