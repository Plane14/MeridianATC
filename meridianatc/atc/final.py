"""Where an aeroplane is relative to the runway it is landing on.

Every arrival clearance used to be a radius round the airport reference
point: the approach clearance at eighteen miles, the handoff to the tower at
fifteen, the landing clearance at ten. A circle has no idea which way the
runway points, so an aeroplane nine miles the wrong side of the field -- on
the downwind, or flying past it -- was cleared to land on 25R exactly as if
it were on final.

A clearance belongs to a place on the approach instead: the *final-approach
cone*, the wedge either side of the extended centreline on the approach side
of the threshold, measured from the threshold rather than from the middle of
the airport. This module is that geometry and nothing else -- whether the
aeroplane is in the wedge, how far from the threshold it is, and whether it
is pointing down the runway -- so the arrival watch, the tower and the engine
all ask the same question.

The thresholds and headings are the navigation data's: the paved end of the
runway and its true heading. Displaced thresholds are moved inland from the pavement end where the
runway data publishes them; the difference is where the aeroplane is
flaring, not a rounding error on a short final.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache

from ..navdata.build import bearing_deg, haversine_nm, project
from ..navdata.db import normalize_runway

# The half-width of the wedge. Thirty degrees either side of the final
# course is wider than any localizer and narrower than a base leg, which is
# the distinction the clearances care about.
CONE_DEG = 30.0
# Pointing down the runway: a track within this of the final course. Wider
# than the cone, because an aeroplane intercepting from a base is in the
# wedge before it has finished turning.
ALIGNED_DEG = 45.0


@dataclass(frozen=True)
class Final:
    """One landing direction: where its threshold is and which way it goes."""

    runway: str
    lat: float
    lon: float
    course: float          # true
    displaced_nm: float = 0.0

    def distance(self, state) -> float:
        """Miles from the aeroplane to the threshold."""
        for name, limit in (("latitude", 90), ("longitude", 180)):
            value = getattr(state, name, None)
            if (name in getattr(state, "unavailable", ()) or not isinstance(value, (int, float))
                    or not math.isfinite(value) or abs(value) > limit):
                return math.inf
        return haversine_nm(state.latitude, state.longitude, self.lat, self.lon)

    def offset(self, state) -> float:
        """Degrees between the aeroplane and the extended centreline, seen
        from the threshold: zero on the centreline, ninety abeam, 180 over
        the far end."""
        distance = self.distance(state)
        if not math.isfinite(distance):
            return 180.0
        if distance < 0.05:
            return 0.0
        towards = bearing_deg(self.lat, self.lon, state.latitude, state.longitude)
        outbound = (self.course + 180.0) % 360.0
        return abs(((towards - outbound) + 540.0) % 360.0 - 180.0)

    def approach_side(self, state) -> bool:
        """Before the threshold rather than past it."""
        return self.offset(state) < 90.0

    def aligned(self, state, tolerance: float = ALIGNED_DEG) -> bool:
        """Tracking down the runway rather than across or away from it."""
        track = course_over_ground(state)
        if track is None:
            return False
        return abs(((track - self.course) + 540.0) % 360.0 - 180.0) <= tolerance

    def in_cone(self, state, within_nm: float, half_angle: float = CONE_DEG,
                aligned: bool = True) -> bool:
        """In the wedge, inside a range of the threshold, and -- unless told
        otherwise -- pointing down it."""
        if self.distance(state) > within_nm:
            return False
        if self.offset(state) > half_angle:
            return False
        return self.aligned(state) if aligned else True


def threshold_elevation_ft(navdb, ident: str, runway: str) -> float | None:
    """The landing threshold's own elevation, or None where the runway data
    does not carry one. Zero is a valid sea-level answer, not missing data."""
    try:
        return _threshold_elevation_ft(navdb, ident, runway)
    except TypeError:
        return _threshold_elevation_ft.__wrapped__(navdb, ident, runway)


@lru_cache(maxsize=512)
def _threshold_elevation_ft(navdb, ident: str, runway: str) -> float | None:
    wanted = normalize_runway(runway)
    try:
        rows = navdb.runways(ident)
    except Exception:
        return None
    for rw in rows:
        for end, prefix in ((getattr(rw, "le_ident", ""), "le"),
                            (getattr(rw, "he_ident", ""), "he")):
            if normalize_runway(end or "") != wanted:
                continue
            value = getattr(rw, f"{prefix}_elev_ft", None)
            return float(value) if value is not None else None
    return None


def course_over_ground(state) -> float | None:
    """The way the aeroplane is going.

    The ground track where the source has one, and the heading where it does
    not. A stand-in source leaves the track at zero.
    """
    track = getattr(state, "track_true", None)
    heading = getattr(state, "heading_true", None)
    unavailable = getattr(state, "unavailable", ())
    known_track = track != 0 or getattr(state, "source", "") not in ("none", "manual")
    for name, value in (("track_true", track if known_track else None),
                        ("heading_true", heading)):
        if name in unavailable or value is None:
            continue
        try:
            value = float(value)
        except (TypeError, ValueError):
            continue
        if math.isfinite(value):
            return value % 360.0
    return None


def final_for(navdb, ident: str, runway: str) -> Final | None:
    """The landing direction ``runway`` at ``ident``, or None if the data
    does not have that end with a position.

    The answer is the navigation data's and the data does not move, so it
    is worked out once per runway rather than once per scan -- the same
    question is asked by every watch every tick."""
    try:
        return _final_for(navdb, ident, runway)
    except TypeError:
        # A test's stand-in is not always hashable; it pays the lookup
        # every time, which a test can afford and a hash cannot.
        return _final_for.__wrapped__(navdb, ident, runway)


@lru_cache(maxsize=512)
def _final_for(navdb, ident: str, runway: str) -> Final | None:
    if not ident or not runway:
        return None
    wanted = normalize_runway(runway)
    for rw in navdb.runways(ident):
        for end, heading, lat, lon in rw.ends():
            if normalize_runway(end) != wanted:
                continue
            if lat is None or lon is None:
                return None
            if heading is None:
                from ..navdata.db import _heading_from_ident
                from ..navdata.magvar import to_true, variation

                magnetic = _heading_from_ident(end)
                if magnetic is None:
                    return None
                heading = to_true(magnetic, variation(lat, lon))
            displaced = 0.0
            if end == getattr(rw, "le_ident", None):
                displaced = float(getattr(rw, "le_displaced_ft", 0.0) or 0.0)
            elif end == getattr(rw, "he_ident", None):
                displaced = float(getattr(rw, "he_displaced_ft", 0.0) or 0.0)
            displaced_nm = 0.0
            if displaced:
                displaced_nm = float(displaced) / 6076.11549
                lat, lon = project(float(lat), float(lon), float(heading),
                                   displaced_nm)
            return Final(end, float(lat), float(lon), float(heading),
                         displaced_nm=displaced_nm)
    return None


__all__ = ["Final", "final_for", "course_over_ground", "CONE_DEG", "ALIGNED_DEG"]


# The caches above are only honest while the runway picture is: when the
# simulator publishes its own runways over the database's, they go.
from ..navdata.db import RUNWAY_CHANGE_HOOKS  # noqa: E402

RUNWAY_CHANGE_HOOKS.append(_final_for.cache_clear)
RUNWAY_CHANGE_HOOKS.append(_threshold_elevation_ft.cache_clear)
