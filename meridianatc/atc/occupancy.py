"""Who is on the runway, and who is about to be.

The tower's view of its runway was the invented traffic's own bookkeeping --
``TrafficInjector.runway_is_busy``, and ``landing_on_top`` over its list of
arrivals. An FSLTL airliner rolling out, or the simulator's own Cessna lined
up, was not on the runway as far as the tower knew, so the pilot was cleared
to land on top of it, or cleared to take off in front of something on a
two-mile final.

This reads the picture the traffic calls read
(``ControllerBrain.contacts``, the invented traffic and everything the
simulator reports) against the runway's own geometry: an aeroplane on the
strip, and an aeroplane in the final-approach cone of an end
(:mod:`meridianatc.atc.final`).
"""

from __future__ import annotations

import copy
from dataclasses import dataclass
from functools import lru_cache
from types import SimpleNamespace

from ..navdata.db import normalize_runway
from .circuit import runway_frame, runway_length_nm
from .final import CONE_DEG, final_for

# On the runway: within this of the centreline. A holding point is 30 to 90 m
# off it (ICAO Annex 14 table 3-2), so the plain figure is under the smallest
# of those, and a wider one is taken only for an aeroplane pointing along
# the runway -- lined up or rolling, not waiting at the side of it.
ACROSS_NM = 0.015
ACROSS_ALIGNED_NM = 0.03
ALIGNED_DEG = 30.0
# Off the ground but still over the strip: a departure that has just
# rotated is still the runway's until it is past this.
STILL_ON_IT_FT = 100.0
# On final: in the cone, below this above the field, pointing down it.
FINAL_BELOW_FT = 3000.0
FT_PER_NM = 6076.11549


@dataclass(frozen=True)
class OnRunway:
    contact: object
    along_nm: float
    moving: bool

    def describe(self, language: str = "en") -> str:
        return self.contact.describe(language)

    @property
    def written(self) -> str:
        return self.contact.written


@dataclass(frozen=True)
class OnFinal:
    """An arrival in the final-approach cone; shaped like the invented
    traffic's flights where the controller reads those (``distance_nm``,
    ``describe``, ``type_code``)."""

    contact: object
    distance_nm: float

    def describe(self, language: str = "en") -> str:
        return self.contact.describe(language)

    def indefinite(self, language: str = "en") -> str:
        return self.contact.indefinite(language)

    @property
    def written(self) -> str:
        return self.contact.written

    @property
    def type_code(self) -> str:
        return self.contact.type_code


def _turn(a: float, b: float) -> float:
    return abs(((a - b) + 540.0) % 360.0 - 180.0)


def runway_half_width_nm(navdb, ident: str, runway: str) -> float:
    """Half the published width of ``runway``, or 0.0 where the data does
    not say. The 75 ft floor mirrors the strip test in navdata/db.py.

    Published data, asked of every scan of every tick: worked out once
    per runway."""
    try:
        return _runway_half_width_nm(navdb, ident, runway)
    except TypeError:
        return _runway_half_width_nm.__wrapped__(navdb, ident, runway)


@lru_cache(maxsize=512)
def _runway_half_width_nm(navdb, ident: str, runway: str) -> float:
    wanted = normalize_runway(runway)
    try:
        rows = navdb.runways(ident)
    except Exception:
        return 0.0
    for rw in rows:
        names = {normalize_runway(getattr(rw, "le_ident", "") or ""),
                 normalize_runway(getattr(rw, "he_ident", "") or "")}
        if wanted in names:
            return max(float(getattr(rw, "width_ft", 0.0) or 0.0), 75.0)                 / 2.0 / FT_PER_NM
    return 0.0


def control_picture(contacts) -> list:
    """The positions ATC decisions should use for ``contacts``.

    ADS-B traffic is deliberately drawn behind the feed so the simulator's
    motion is continuous. The controller's separation question is the
    opposite one: where the real aircraft is now. ``Flight.lead_pose`` is
    exactly that position when the feed has one. Use it unless our tower
    froze the aircraft; a held strip is controlled against the held (drawn)
    position because that is the aeroplane the pilot can see.
    """
    effective = []
    for contact in contacts:
        lead = getattr(contact, "lead_pose", None)
        if (lead is not None
                and getattr(contact, "source", "") == "live"
                and not getattr(contact, "live_held", "")):
            try:
                contact = copy.copy(contact)
                contact.latitude = float(getattr(lead, "latitude", contact.latitude))
                contact.longitude = float(getattr(lead, "longitude", contact.longitude))
                contact.altitude_ft = float(getattr(lead, "altitude_ft", contact.altitude_ft))
                heading = getattr(lead, "heading", None)
                if heading is not None:
                    contact.heading = float(heading)
                contact.ground_speed_kt = float(getattr(
                    lead, "ground_speed_kt", contact.ground_speed_kt) or 0.0)
                contact.on_ground = bool(getattr(lead, "on_ground", contact.on_ground))
                vs = getattr(lead, "vertical_speed_fpm", None)
                if vs is not None and hasattr(contact, "vertical_rate_fpm"):
                    contact.vertical_rate_fpm = float(vs)
            except Exception:
                pass
        effective.append(contact)
    return effective


def on_the_runway(navdb, airport, runway: str, contacts) -> list[OnRunway]:
    """Everybody on the strip of ``runway`` (either end), nearest the
    threshold first."""
    final = final_for(navdb, getattr(airport, "ident", ""), runway)
    if final is None:
        return []
    length = runway_length_nm(navdb, airport.ident, runway)
    elevation = float(getattr(airport, "elev_ft", 0.0) or 0.0)
    # An aeroplane aligned with the centreline is on the runway when it is
    # on the pavement: the published half-width plus a small taxiway-edge
    # margin. Where the data has no width the fixed tolerance stands. The
    # fixed 0.03 NM (~55 m) reached well onto the close parallel taxiways
    # real fields build 60-90 m off the centreline, reading taxiing traffic
    # as a runway occupant that was never on the strip.
    published = runway_half_width_nm(navdb, airport.ident, runway)
    margin_nm = 30.0 / FT_PER_NM          # ~10 m of wing/taxi error
    aligned_width = (published + margin_nm) if published else ACROSS_ALIGNED_NM
    displaced_nm = float(getattr(final, "displaced_nm", 0.0) or 0.0)
    min_along = -(displaced_nm + 0.05)
    found = []
    for contact in control_picture(contacts):
        if not contact.on_ground and contact.altitude_ft - elevation > STILL_ON_IT_FT:
            continue
        along, across = runway_frame(contact.latitude, contact.longitude,
                                     final.lat, final.lon, final.course)
        if not min_along <= along <= length + 0.05:
            continue
        axis = min(_turn(contact.heading, final.course),
                   _turn(contact.heading, final.course + 180.0))
        width = aligned_width if axis <= ALIGNED_DEG else ACROSS_NM
        if abs(across) > width:
            continue
        found.append(OnRunway(contact, along, contact.ground_speed_kt >= 5.0))
    found.sort(key=lambda one: one.along_nm)
    return found


def on_final(navdb, airport, runway: str, contacts,
             within_nm: float) -> list[OnFinal]:
    """The arrivals in ``runway``'s final-approach cone inside ``within_nm``
    of its threshold, nearest first."""
    final = final_for(navdb, getattr(airport, "ident", ""), runway)
    if final is None:
        return []
    elevation = float(getattr(airport, "elev_ft", 0.0) or 0.0)
    found = []
    for contact in control_picture(contacts):
        if contact.on_ground:
            continue
        if contact.altitude_ft - elevation > FINAL_BELOW_FT:
            continue
        if getattr(contact, "vertical_rate_fpm", 0.0) > 300.0:
            continue
        seen = SimpleNamespace(latitude=contact.latitude,
                               longitude=contact.longitude,
                               track_true=contact.heading,
                               heading_true=contact.heading)
        if not final.in_cone(seen, within_nm, CONE_DEG):
            continue
        found.append(OnFinal(contact, final.distance(seen)))
    found.sort(key=lambda one: one.distance_nm)
    return found


_LIGHT_SINGLE_TURBOPROPS = frozenset({
    "C208", "PC12", "TBM7", "TBM8", "TBM9", "PC6T", "PA46", "M600", "KODI", "P46T",
})
_LIGHT_TWIN_TURBOPROPS = frozenset({
    "BE9L", "BE20", "BE9T", "PA31", "PAY1", "PAY2",
})


def _srs_category(type_code: str) -> int:
    """The FAA same-runway-separation category of a type, 1/2/3.

    JO 7110.65 3-9-6: category I is small single-engine propeller aircraft
    of 12,500 lbs or less and all helicopters; category II small twin-engine
    propeller aircraft of 12,500 lbs or less; category III everything else.
    """
    from .aircraft_class import HELICOPTER, PISTON_SINGLE, PISTON_TWIN, classify

    code = (type_code or "").strip().upper()
    if not code:
        return 3
    if code in _LIGHT_SINGLE_TURBOPROPS:
        return 1
    if code in _LIGHT_TWIN_TURBOPROPS:
        return 2
    name = classify(code).name
    if name in (PISTON_SINGLE, HELICOPTER):
        return 1
    if name == PISTON_TWIN:
        return 2
    return 3


def same_runway_separation_ft(ahead_type: str, behind_type: str) -> float:
    """The airborne distance a following departure needs behind a preceding
    one, JO 7110.65 3-9-6 (b): 3,000 ft where only category I aircraft are
    involved or a category I follows a category II; 4,500 ft where the
    succeeding aircraft or both are category II; 6,000 ft where either is
    category III."""
    ahead = _srs_category(ahead_type)
    behind = _srs_category(behind_type)
    if ahead == 3 or behind == 3:
        return 6000.0
    if behind == 2 or (ahead == 2 and behind == 2):
        return 4500.0
    return 3000.0


# A departure this high above the field and this far past the end is gone
# however it is pointing; a scan without the cap would follow it forever.
DEPARTURE_SCAN_BELOW_FT = 2500.0
DEPARTURE_SCAN_BEYOND_NM = 3.0
# "Turned to avert any conflict" reads as a track no longer the runway's.
TURNED_AWAY_DEG = 30.0


def departure_conflicts(navdb, airport, runway: str, contacts,
                        behind_type: str = "") -> list:
    """The preceding departures a takeoff roll still has to wait for.

    JO 7110.65 3-9-6: the roll begins only once the aircraft ahead has
    departed and crossed the runway end or turned to avert conflict -- or,
    where distances can be determined, once it is airborne with the
    category separation between them. Meridian can determine distances, so
    the second test is the one applied: airborne and far enough along the
    runway axis, where far enough counts from the departure threshold the
    follower rolls from. An aircraft past the end or turned away is no
    conflict at any distance.
    """
    final = final_for(navdb, getattr(airport, "ident", ""), runway)
    if final is None:
        return []
    length = runway_length_nm(navdb, airport.ident, runway)
    elevation = float(getattr(airport, "elev_ft", 0.0) or 0.0)
    displaced_nm = float(getattr(final, "displaced_nm", 0.0) or 0.0)
    min_along = -(displaced_nm + 0.05)
    found = []
    for contact in control_picture(contacts):
        if contact.on_ground:
            continue
        if contact.altitude_ft - elevation > DEPARTURE_SCAN_BELOW_FT:
            continue
        along, across = runway_frame(contact.latitude, contact.longitude,
                                     final.lat, final.lon, final.course)
        if not min_along <= along <= length + DEPARTURE_SCAN_BEYOND_NM:
            continue
        if abs(across) > 0.5:
            continue
        if _turn(contact.heading, final.course) > TURNED_AWAY_DEG:
            continue
        # Crossed the runway end: the first test of 3-9-6 is met.
        if along >= length:
            continue
        # Still over the strip. Airborne with the category distance behind
        # it is the second test; anything closer is a conflict.
        need = same_runway_separation_ft(
            getattr(contact, "type_code", "") or "", behind_type)
        if along * FT_PER_NM < need:
            found.append(OnFinal(contact, along))
    return found


__all__ = ["OnFinal", "OnRunway", "control_picture", "departure_conflicts",
           "on_final", "on_the_runway", "same_runway_separation_ft"]


# The caches above are only honest while the runway picture is: when the
# simulator publishes its own runways over the database's, they go.
from ..navdata.db import RUNWAY_CHANGE_HOOKS  # noqa: E402

RUNWAY_CHANGE_HOOKS.append(_runway_half_width_nm.cache_clear)
