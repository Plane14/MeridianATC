"""What a centre says about the route, unasked: the en route of an IFR flight.

Before this a centre answered a check-in and handed the flight on, and the
route between was the pilot's alone: a plan with a step climb flew it only
if the pilot asked, nobody was ever offered a shortcut, an aeroplane twenty
miles off its route was never asked about it, and "request deviation for
weather" was not understood. Four things, each switched under
``immersion.controller`` and each leaving a ``route`` decision row:

- **the plan's step climbs**: a cruise fix of the filed route planned higher
  than the flight is, two minutes ahead, gets "climb and maintain" that
  level, once, unless traffic is in the way (``plan_steps``);
- **shortcuts**: a quiet centre offers "proceed direct" a fix further down
  the route when it saves real miles, once a sector and never more often
  than every quarter of an hour, never into the STAR or past the top of
  descent (``shortcuts``; thresholds after LocalTC's ``routing.py``, read for
  the design only);
- **the off-route watch**: more than three miles off the route for a
  minute, not on a direct, a heading or a deviation: "verify you are
  proceeding direct {next fix}", once until it is back on its route
  (``off_route_watch``);
- **weather deviations**, which the controller answers when asked
  (``ControllerBrain._approve_deviation``, ``deviations``); this module ends
  them when the flight is back on its route.

Restricted, prohibited and danger volumes are also protected here: coded
volumes are treated as active because the open data has no dependable
activation calendar, direct shortcuts that would enter one are refused,
and a route about to penetrate one gets an executable deviation round it.
"""

from __future__ import annotations

import math
from typing import NamedTuple

from ..logs import decision
from ..navdata.build import bearing_deg, haversine_nm
from ..navdata.db import Station
from .controller import ControllerBrain, Reply
from .phraseology import language_of
from .route import CRZ, DSC
from .session import FlightSession, Instruction, station_key

# A plan's step climb is offered this long before the fix it is planned at.
# UNVERIFIED: a choice, not a measured or published figure.
PLAN_STEP_LEAD_S = 120.0
# Climbing or descending faster than this is not level in the cruise.
LEVEL_FPM = 300.0

# A shortcut saves at least this, goes no further than this, skips at least
# this many fixes, and comes no oftener than this (after LocalTC: 8 nm,
# 250 nm, 2 fixes, 900 s).
SHORTCUT_SAVES_NM = 8.0
SHORTCUT_MAX_NM = 250.0
SHORTCUT_MIN_FIXES = 2
SHORTCUT_EVERY_S = 900.0

# Off the route by more than this for this long (the IFR plan: 3 nm, a
# minute); back within this, a deviation is over.
OFF_ROUTE_NM = 3.0
OFF_ROUTE_FOR_S = 60.0
BACK_ON_COURSE_NM = 1.0
# A direct is flown until the fix is this close or a leg beyond it is.
DIRECT_REACHED_NM = 2.0
# A deviation rejoins at the first fix of the route at least this far on:
# past the weather, usually (after LocalTC: 40 nm).
DEVIATION_REJOIN_NM = 40.0

# Restricted, prohibited and danger volumes are looked this far down the
# route, sampled finely enough not to step over a small circle. The volume
# data has no dependable activation calendar, so a coded volume is treated
# as active; the controller's answer is conservative rather than late.
PROTECTED_CLASSES = frozenset({"R", "P", "Q"})
PROTECTED_SCAN_NM = 80.0
PROTECTED_SAMPLE_NM = 4.0
PROTECTED_DEVIATION_DEG = 30


class ProtectedConflict(NamedTuple):
    """The first protected volume a path or route enters."""

    volume: object
    lat: float
    lon: float
    altitude_ft: float
    distance_nm: float
    leg_index: int = 0


def _protected_at(navdb, lat: float, lon: float, altitude_ft: float):
    try:
        volumes = navdb.airspace_at(lat, lon, altitude_ft)
    except Exception:
        return None
    return next((v for v in volumes if getattr(v, "cls", "") in PROTECTED_CLASSES),
                None)


def protected_path_conflict(navdb, lat1: float, lon1: float,
                            lat2: float, lon2: float,
                            alt1_ft: float, alt2_ft: float,
                            *, leg_index: int = 0,
                            distance_before_nm: float = 0.0
                            ) -> ProtectedConflict | None:
    """The first R/P/Q volume a straight path enters, if it enters one.

    Altitude is interpolated between the ends. The sample spacing is a
    compromise: small enough for terminal-area circles, coarse enough that
    one centre tick does not walk hundreds of polygon tests.
    """
    distance = haversine_nm(lat1, lon1, lat2, lon2)
    steps = max(1, int(math.ceil(distance / PROTECTED_SAMPLE_NM)))
    for step in range(steps + 1):
        fraction = step / steps
        lat = lat1 + (lat2 - lat1) * fraction
        lon = lon1 + (lon2 - lon1) * fraction
        if alt1_ft > 0 and alt2_ft > 0:
            altitude = alt1_ft + (alt2_ft - alt1_ft) * fraction
        else:
            altitude = alt2_ft or alt1_ft
        volume = _protected_at(navdb, lat, lon, altitude)
        if volume is not None:
            return ProtectedConflict(
                volume, lat, lon, altitude,
                distance_before_nm + distance * fraction, leg_index)
    return None


def route_protected_conflict(route, progress, state, navdb,
                             scan_nm: float = PROTECTED_SCAN_NM
                             ) -> ProtectedConflict | None:
    """The first protected volume the remaining route penetrates.

    The active leg starts at the aircraft rather than its nominal origin:
    the question is what the flight will actually enter from here. Fix
    constraint altitudes are used where the plan has them; otherwise the
    route's cruise level stands in, so a volume vertically below or above
    the planned path does not produce a spurious avoidance turn.
    """
    if not route or progress is None or state is None or navdb is None:
        return None
    fixes = list(getattr(route, "fixes", ()) or ())
    if len(fixes) < 2 or not (0 < progress.leg < len(fixes)):
        return None
    current_alt = float(getattr(state, "altitude_ft", 0.0) or 0.0)
    cruise = float(getattr(route, "cruise_ft", 0.0) or current_alt)
    lat, lon = float(state.latitude), float(state.longitude)
    previous_alt = current_alt
    travelled = 0.0
    for index in range(progress.leg, len(fixes)):
        target = fixes[index]
        leg_nm = haversine_nm(lat, lon, target.lat, target.lon)
        if travelled > scan_nm:
            break
        target_alt = float(getattr(target, "alt_ft", 0.0) or 0.0) or cruise
        hit = protected_path_conflict(
            navdb, lat, lon, target.lat, target.lon,
            previous_alt, target_alt, leg_index=index,
            distance_before_nm=travelled)
        if hit is not None:
            return hit
        travelled += leg_nm
        lat, lon = target.lat, target.lon
        previous_alt = target_alt
    return None


def _protected_center(volume, fallback: tuple[float, float]) -> tuple[float, float]:
    """A representative centre for choosing which side to deviate."""
    if getattr(volume, "shape", "") == "circle" and (volume.lat or volume.lon):
        return float(volume.lat), float(volume.lon)
    ring = list(getattr(volume, "ring", ()) or ())
    if ring:
        return (sum(float(p[0]) for p in ring) / len(ring),
                sum(float(p[1]) for p in ring) / len(ring))
    return fallback


def protected_rejoin_fix(route, conflict: ProtectedConflict, volume=None):
    """The first later route fix outside the volume, else the route end."""
    volume = volume or conflict.volume
    fixes = list(getattr(route, "fixes", ()) or ())
    for fix in fixes[max(conflict.leg_index, 1):]:
        if getattr(fix, "is_marker", False):
            continue
        altitude = float(getattr(fix, "alt_ft", 0.0) or conflict.altitude_ft)
        try:
            inside = volume.contains(fix.lat, fix.lon, altitude)
        except Exception:
            inside = False
        if not inside:
            return fix
    return fixes[-1] if fixes else None

# The first descent has been cleared (atc/arrival.py): the cruise is over.
_DESCENDING_KEY = "arrival:descent_cleared"


class RouteWatch:
    """The centre's side of the en route, looked at every tick."""

    def __init__(self, brain: ControllerBrain):
        self.brain = brain

    def look(self, session: FlightSession, station: Station | None, state,
             now: float, language: str = "en") -> Reply | None:
        brain = self.brain
        route, progress = brain.route, brain.route_progress
        if not route or progress is None or station is None:
            return None
        if not session.ifr or session.emergency:
            return None
        if state is None or state.on_ground:
            return None
        self._follow_amendments(session, route, progress, state)
        if station.position != "CTR" or not session.established_with(station):
            return None
        pending = session.pending
        if pending is not None and not pending.read_back:
            return None
        p = brain.for_station(station, language)
        session.aircraft.language = language_of(p)
        return (self._protected_airspace(session, station, state, route,
                                         progress, now, p)
                or self._off_route(session, station, state, progress, now, p)
                or self._plan_step(session, station, state, route, progress, p)
                or self._shortcut(session, station, state, route, progress,
                                  now, p))

    # ------------------------------------------------------------------

    def _follow_amendments(self, session, route, progress, state) -> None:
        """A direct ends at its fix, a deviation back on the route."""
        if session.route_direct:
            i = route.fix_index(
                session.route_direct,
                hint=getattr(session, "route_direct_index", -1))
            fix = route.fixes[i] if i >= 0 else None
            if fix is None or progress.leg > i \
                    or state.distance_to(fix.lat, fix.lon) < DIRECT_REACHED_NM:
                session.route_direct = ""
                session.route_direct_index = -1
        # Approved while still on the route: over only once the flight has
        # been away from it and come back.
        off = abs(progress.cross_track_nm)
        if session.deviating == "approved" and off > OFF_ROUTE_NM:
            session.deviating = "away"
        elif session.deviating == "away" and off < BACK_ON_COURSE_NM:
            if hasattr(session, "clear_weather_deviation"):
                session.clear_weather_deviation()
            else:
                session.deviating = ""
            decision("route", event="back on course",
                     leg=progress.leg_name,
                     cross_track_nm=round(progress.cross_track_nm, 1))

    def _protected_airspace(self, session, station, state, route, progress,
                            now, p):
        """Keep the route out of restricted/prohibited/danger airspace.

        A centre does not wait for an infringement and then shout about it:
        seeing the filed line enter an active area, it moves the flight off
        that line early enough to remain clear. The executable form is the
        same lateral clearance the weather-deviation machinery already
        understands -- an approved deviation with a fix to rejoin at.
        """
        if not getattr(self.brain.realism, "protected_airspace", True):
            return None
        if session.deviating or session.route_direct \
                or session.assigned_heading is not None:
            return None
        conflict = route_protected_conflict(
            route, progress, state, self.brain.navdb)
        if conflict is None:
            return None
        groundspeed = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
        # About five minutes before entry, never closer-in than fifteen
        # miles: a protected-area reroute is coordinated earlier than an
        # ordinary weather deviation, not left to the boundary.
        lead_nm = max(15.0, groundspeed * 5.0 / 60.0)
        if conflict.distance_nm > lead_nm:
            return None
        volume = conflict.volume
        key = f"airspace:{getattr(volume, 'id', '') or getattr(volume, 'name', '')}"
        if key in session.advisories:
            return None
        session.advise_once(key)

        centre = _protected_center(volume, (conflict.lat, conflict.lon))
        course = float(getattr(state, "track_true", 0.0)
                       or getattr(state, "heading_true", 0.0) or 0.0)
        bearing = bearing_deg(state.latitude, state.longitude,
                              centre[0], centre[1])
        relative = (bearing - course + 540.0) % 360.0 - 180.0
        # Turn away from the volume's centre. Exactly ahead defaults left;
        # without terrain/peer-traffic knowledge there is no better side.
        side = "right" if relative < -1.0 else "left"
        degrees = PROTECTED_DEVIATION_DEG
        fix = protected_rejoin_fix(route, conflict)

        session.deviating = "approved"
        session.assigned_heading = None
        session.weather_deviation_side = side
        session.weather_deviation_degrees = degrees
        session.weather_deviation_miles_nm = max(
            15, int(math.ceil(abs(float(degrees)) * 0.75 / 5.0) * 5))
        session.weather_deviation_rejoin = getattr(fix, "ident", "") or ""
        session.weather_deviation_at = now
        session.weather_deviation_course = course
        session.weather_deviation_urgent = conflict.distance_nm <= 12.0

        name = getattr(volume, "name", "") or getattr(volume, "id", "") \
            or "protected airspace"
        decision("airspace", event="protected avoidance", volume=name,
                 cls=getattr(volume, "cls", ""), side=side, degrees=degrees,
                 distance_nm=round(conflict.distance_nm, 1),
                 rejoin=getattr(fix, "ident", None),
                 station=station.callsign)
        text = p.deviation_approved(session.aircraft, degrees, side,
                                    getattr(fix, "ident", ""))
        values = {"fix": fix.ident} if fix is not None else {}
        instruction = session.remember(Instruction(
            "deviation", station_key(station), text, values,
            readback_required=False))
        return Reply(text, station, instruction=instruction)

    def _off_route(self, session, station, state, progress, now, p):
        if not self.brain.realism.off_route_watch:
            return None
        excused = (session.route_direct or session.deviating
                   or session.assigned_heading is not None)
        if abs(progress.cross_track_nm) <= OFF_ROUTE_NM:
            session.off_route_since = 0.0
            session.off_route_asked = False
            return None
        if excused or session.off_route_asked:
            session.off_route_since = 0.0
            return None
        if not session.off_route_since:
            session.off_route_since = now
            return None
        if now - session.off_route_since < OFF_ROUTE_FOR_S:
            return None
        fix = progress.to_fix
        # Once while off: the next fix changes as the flight wanders, and
        # asking again for each would be one question said three times.
        session.off_route_asked = True
        decision("route", event="off route", leg=progress.leg_name,
                 cross_track_nm=round(progress.cross_track_nm, 1),
                 for_s=round(now - session.off_route_since),
                 asked="verify direct " + fix.ident)
        text = p.verify_direct(session.aircraft, fix.ident)
        instruction = session.remember(Instruction(
            "verify_direct", station_key(station), text, {},
            readback_required=False))
        return Reply(text, station, instruction=instruction)

    def _plan_step(self, session, station, state, route, progress, p):
        if not self.brain.realism.plan_steps:
            return None
        if _DESCENDING_KEY in session.advisories:
            return None
        if abs(float(state.vertical_speed_fpm or 0.0)) > LEVEL_FPM:
            return None
        assigned = float(session.assigned_altitude_ft or 0.0)
        if not assigned or float(state.altitude_ft or 0.0) < assigned - 500.0:
            return None
        # ETA by position, not ident: a route can pass a fix twice and the
        # dictionary kept only the last time, telling the step climb about
        # the wrong visit.
        queue = list(progress.eta_s)
        for fix in route.fixes[progress.leg:]:
            eta = None
            if queue and queue[0][0] == fix.ident:
                eta = queue.pop(0)[1]
            if fix.stage == DSC:
                break
            if fix.stage != CRZ or fix.is_marker \
                    or fix.alt_ft <= assigned + 500.0:
                continue
            if eta is None or eta > PLAN_STEP_LEAD_S:
                return None
            step = int(round(fix.alt_ft / 1000.0) * 1000)
            blocking = self.brain._climb_blocked_by(state, step)
            if blocking is not None:
                return None
            if not session.advise_once(f"route:step:{step}"):
                return None
            session.cruise_altitude_ft = max(
                float(session.cruise_altitude_ft or 0.0), float(step))
            decision("route", event="plan step climb", fix=fix.ident,
                     from_ft=int(assigned), to_ft=step, eta_s=round(eta))
            field = self.brain.navdb.airport(station.ident)
            text = p.climb_maintain(
                session.aircraft, step,
                transition_altitude=self.brain._transition_altitude(field))
            instruction = session.remember(Instruction(
                "altitude", station_key(station), text,
                {"altitude_ft": step}))
            return Reply(text, station, instruction=instruction)
        return None

    def _shortcut(self, session, station, state, route, progress, now, p):
        if not self.brain.realism.shortcuts:
            return None
        if _DESCENDING_KEY in session.advisories or session.deviating \
                or session.route_direct or session.assigned_heading is not None:
            return None
        if session.shortcut_at and now - session.shortcut_at < SHORTCUT_EVERY_S:
            return None
        if abs(float(state.vertical_speed_fpm or 0.0)) > LEVEL_FPM:
            return None
        key = f"route:shortcut:{station_key(station)}"
        if key in session.advisories:
            return None
        fixes = route.fixes
        i = progress.leg
        # Nothing at or past the top of descent, and nothing inside the
        # STAR but its first fix: those are the arrival's to fly.
        tod = route.top_of_descent
        end = fixes.index(tod) if tod is not None and tod in fixes \
            else len(fixes) - 1
        star = {f.ident for f in route.procedure(route.star, DSC)[1:]} \
            if route.star else set()
        best = None
        blocked = None
        along = progress.to_next_nm          # along the route to fixes[i]
        for j in range(i + 1, end):
            a, b = fixes[j - 1], fixes[j]
            along += haversine_nm(a.lat, a.lon, b.lat, b.lon)
            if j < i + SHORTCUT_MIN_FIXES:
                continue
            fix = fixes[j]
            if fix.is_marker or fix.ident in star \
                    or fix.ident == route.destination:
                continue
            direct = state.distance_to(fix.lat, fix.lon)
            if direct > SHORTCUT_MAX_NM:
                break
            if getattr(self.brain.realism, "protected_airspace", True):
                cruise = float(getattr(route, "cruise_ft", 0.0)
                               or getattr(state, "altitude_ft", 0.0) or 0.0)
                hit = protected_path_conflict(
                    self.brain.navdb, state.latitude, state.longitude,
                    fix.lat, fix.lon,
                    float(getattr(state, "altitude_ft", 0.0) or cruise),
                    float(getattr(fix, "alt_ft", 0.0) or cruise),
                    leg_index=j)
                if hit is not None:
                    blocked = hit
                    continue
            saves = along - direct
            if saves >= SHORTCUT_SAVES_NM and (best is None or saves > best[0]):
                best = (saves, j, fix, direct)
        if best is None:
            if blocked is not None:
                decision("airspace", event="shortcut refused",
                         fix=fixes[blocked.leg_index].ident,
                         volume=getattr(blocked.volume, "name", ""),
                         cls=getattr(blocked.volume, "cls", ""),
                         why="the direct path enters protected airspace")
            return None
        saves, index, fix, direct = best
        session.advise_once(key)
        session.shortcut_at = now
        # Offered, not cleared: a direct the pilot never asked for is a
        # readback and a reprogrammed box he did not want, so the centre
        # names what it would save and clears it on the yes ("direct OSPOK
        # is available, advise if you'd like it" -- the real offer, and
        # LocalTC's refinement of the same idea).
        session.route_offer = fix.ident
        session.route_offer_at = now
        session.route_offer_index = index
        decision("route", event="shortcut offered", station=station.callsign,
                 fix=fix.ident, saves_nm=round(saves, 1),
                 direct_nm=round(direct, 1), from_leg=progress.leg_name)
        miles = int(round(saves))
        text = (f"{session.aircraft.spoken(True)}, direct {fix.ident} "
                f"is available, it saves about {miles} miles, "
                f"advise if you'd like it.")
        return Reply(text, station)


def rejoin_fix(route, progress, state):
    """Where a deviation rejoins: the first route fix at least
    DEVIATION_REJOIN_NM on, short of the top of descent; or None."""
    if not route or progress is None:
        return None
    for fix in route.fixes[progress.leg:]:
        if fix.ident == "TOD":
            break
        if fix.is_marker or fix.ident == route.destination:
            continue
        if state.distance_to(fix.lat, fix.lon) >= DEVIATION_REJOIN_NM:
            return fix
    return None


__all__ = ["RouteWatch", "rejoin_fix", "OFF_ROUTE_NM", "SHORTCUT_SAVES_NM"]
