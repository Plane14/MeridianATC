"""Continuous flights -- StormATC's Mission Builder, ported.

One leg at a time against the live session: when the flight lands, a
destination inside the configured range band is picked from the navigation
database, a minimal plan is built (origin and destination fixes only -- the
service does not invent navdata it does not have), and it is attached the
same way a SimBrief import is. ``reserve_factor`` scales the upper band the
same way StormATC used it: the leg must fit inside ``max_nm`` of what the
aircraft can do, which the caller is responsible for knowing; the factor
discounts it for reserves so a leg is never planned to the last drop.
"""

from __future__ import annotations

import logging
import math
import random
import threading
from dataclasses import dataclass

log = logging.getLogger(__name__)

MAX_SCANNED = 250


@dataclass(frozen=True)
class MissionRequest:
    """What a continuous mission may do: range band, turnaround, reserve."""
    min_nm: float = 30.0
    max_nm: float = 150.0       # 0: derive the band from the aircraft type
    service_minutes: int = 30
    reserve_factor: float = 1.2
    flight_rules: str = "ifr"

    def validate(self) -> list[str]:
        errors = []
        for name in ("min_nm", "max_nm", "service_minutes", "reserve_factor"):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                errors.append(f"{name} must be a finite number")
        if errors:
            return errors
        automatic = self.min_nm == 0 and self.max_nm == 0
        if self.min_nm < 0:
            errors.append("min range cannot be negative")
        elif self.min_nm < 1 and not automatic:
            errors.append("min range must be at least 1 NM")
        if self.max_nm < 0:
            errors.append("max range cannot be negative")
        if self.max_nm and self.max_nm <= self.min_nm:
            errors.append("max range must exceed min range")
        if self.service_minutes < 5:
            errors.append("service time must be at least 5 minutes")
        if self.reserve_factor < 1.0:
            errors.append("reserve factor must be at least 1.0")
        elif self.max_nm and self.max_nm / self.reserve_factor < self.min_nm:
            errors.append("reserve-adjusted range must reach the minimum range")
        if self.flight_rules not in ("ifr", "vfr"):
            errors.append("flight rules must be ifr or vfr")
        return errors


@dataclass(frozen=True)
class Leg:
    """A planned leg: the two ends and which leg of the mission it is."""
    number: int
    departure: str
    destination: str
    distance_nm: float
    callsign: str

    def summary(self) -> str:
        return f"{self.departure} \u2192 {self.destination}"


def automatic_mission_band(aircraft_type: str) -> tuple[float, float]:
    """A plausible leg-length band for the type, before reserves.

    The performance table's still-air range is the outer envelope, not a
    mission anybody plans to the last drop. Eighty percent leaves the
    ordinary diversion/contingency portion even before the mission's own
    reserve factor; the lower end is class-dependent because a helicopter's
    thirty-mile repositioning and an airliner's thirty-mile hop are not the
    same kind of operation.
    """
    from . import aircraft_class as ac
    from . import perftable

    reach = perftable.range_for(aircraft_type)
    cls = ac.classify(aircraft_type).name
    minimum = {
        ac.HELICOPTER: 10.0,
        ac.POWERED_LIFT: 15.0,
        ac.PISTON_SINGLE: 25.0,
        ac.PISTON_TWIN: 30.0,
        ac.TURBOPROP_SINGLE: 40.0,
        ac.TURBOPROP_TWIN: 50.0,
        ac.BUSINESS_JET: 80.0,
        ac.AIRLINER: 150.0,
    }.get(cls, 30.0)
    maximum = max(40.0, reach * 0.8)
    if maximum <= minimum:
        minimum = max(5.0, maximum * 0.35)
    return minimum, maximum


class ContinuousFlights:
    """Plans legs for a running mission against the live session."""

    def __init__(self, navdb, seed: int | None = None):
        self.navdb = navdb
        self._random = random.Random(seed)
        self._lock = threading.Lock()
        self._request: MissionRequest | None = None
        self._legs: list[Leg] = []
        self._generation = 0

    @property
    def running(self) -> bool:
        with self._lock:
            return self._request is not None

    @property
    def legs(self) -> list[Leg]:
        with self._lock:
            return list(self._legs)

    @property
    def last_route(self) -> str:
        with self._lock:
            if not self._legs:
                return ""
            leg = self._legs[-1]
            return f"Leg {leg.number}: {leg.summary()} ({leg.distance_nm:.0f} NM)"

    def start(self, request: MissionRequest) -> list[str]:
        """Begin a mission; returns validation errors (empty means running)."""
        errors = request.validate()
        if errors:
            return errors
        with self._lock:
            self._generation += 1
            self._request = request
            self._legs = []
        log.info("continuous mission: %.0f-%.0f NM, service %d min, "
                 "reserve %.2f", request.min_nm, request.max_nm,
                 request.service_minutes, request.reserve_factor)
        return []

    def stop(self) -> None:
        with self._lock:
            self._generation += 1
            self._request = None

    def plan_next_leg(self, at_lat: float, at_lon: float,
                      current_ident: str, callsign: str,
                      aircraft_type: str = "",
                      floats: bool = False) -> Leg | None:
        """Pick the next destination from where the flight now is.

        The nearest airport inside the band, among the scanned candidates,
        excluding the field the flight is on. ``reserve_factor`` shrinks the
        usable upper band so the leg is never the aircraft's last mile.
        ``aircraft_type`` is the ICAO designator flying the mission: where
        it is known, only a field with a runway the type can use is a
        destination at all -- the rest are skipped however near they are.
        ``None`` when nothing qualifies or no mission is running.
        """
        with self._lock:
            request = self._request
            generation = self._generation
        if request is None:
            return None
        if (not isinstance(at_lat, (int, float)) or not isinstance(at_lon, (int, float))
                or not math.isfinite(at_lat) or not math.isfinite(at_lon)
                or not -90 <= at_lat <= 90 or not -180 <= at_lon <= 180):
            log.warning("cannot plan a leg without a valid aircraft position")
            return None
        configured_min = request.min_nm
        configured_max = request.max_nm
        if configured_max <= 0.0:
            automatic_min, automatic_max = automatic_mission_band(aircraft_type)
            configured_max = automatic_max
            if configured_min <= 0.0:
                configured_min = automatic_min
        elif configured_min <= 0.0:
            configured_min = 1.0
        max_nm = configured_max / request.reserve_factor
        candidates = self.navdb.nearest_airports(
            at_lat, at_lon, limit=MAX_SCANNED, max_nm=max_nm,
            require_runway=True)
        current = (current_ident or "").strip().upper()
        eligible = [(ap, nm) for ap, nm in candidates
                    if ap.ident.upper() != current
                    and configured_min <= nm <= max_nm
                    and self._can_take(aircraft_type, ap, floats)]
        if not eligible:
            log.warning("no destination inside %.0f-%.0f NM",
                        configured_min, max_nm)
            return None
        # Choose around the type's useful leg length rather than always the
        # nearest field. Explicit bands use their midpoint; automatic bands
        # aim a little under half the usable maximum, the ordinary mission
        # rather than a ferry leg.
        ideal = (configured_min + max_nm) * 0.5 if request.max_nm > 0.0 \
            else configured_min + (max_nm - configured_min) * 0.45
        ranked = sorted(eligible, key=lambda pair: abs(pair[1] - ideal))
        pool = ranked[:min(5, len(ranked))]
        with self._lock:
            if generation != self._generation:
                return None
            airport, distance = self._random.choice(pool)
            leg = Leg(number=len(self._legs) + 1,
                      departure=current or "",
                      destination=airport.ident,
                      distance_nm=distance,
                      callsign=callsign or "")
            self._legs.append(leg)
        log.info("planned leg %s (%.0f NM)", leg.summary(), distance)
        return leg

    def _can_take(self, aircraft_type: str, airport,
                  floats: bool = False) -> bool:
        """Whether the field has a runway the type flying can use.

        No type means the caller did not know what is flying, and the
        mission plans on distance alone rather than refusing every
        field a runway is not proved for.
        """
        if not (aircraft_type or "").strip():
            return True
        from . import aircraft_class as ac
        return ac.airport_usable(
            airport, self.navdb.runways(airport.ident), aircraft_type,
            on_floats=floats)


__all__ = ["ContinuousFlights", "Leg", "MissionRequest", "automatic_mission_band"]
