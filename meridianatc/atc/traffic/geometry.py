from __future__ import annotations

from ..ground import INTERSECTION_M
from ..taxi import say_words
from ._shared import (
    _CIRCUIT_PHASES,
    CIRCUIT_UPWIND_NM,
    CIRCUIT_WIDTH_NM,
    CLIMB_TO_FT,
    DESTINATION_AIRPORTS,
    GLIDE_FT_PER_NM,
    INITIAL_CLIMB_FT,
    ROLLING_KT,
    RUNWAY_ROLL_S,
    Flight,
    _runway_key,
    _strips_parallel,
    bearing_deg,
    circuit_height_agl,
    glide_altitude,
    landing_traffic,
    log,
    make_of,
    project,
    wake_suffix,
    wind_snapshot,
)


class GeometryMixin:
    # -- where it is going, for the map ------------------------------------

    # How far ahead a path on the map runs once an aeroplane is in the air
    # and has nothing nearer to aim at.
    PATH_OUT_NM = 25.0

    def route_ahead(self, flight: Flight) -> dict:
        """The rest of this aeroplane's way, as the map draws it.

        ``path`` is points of [latitude, longitude, altitude in feet] from
        where it is to where it is going: the taxi route it is on, the
        runway, the climb out towards its destination; or the approach, the
        runway and the stand. ``waypoints`` names the ones worth naming, as
        a kind and a value the panel puts into words. Nothing is invented
        for an aeroplane somebody else is flying: the simulator does not say
        where FSLTL's are going, and a line to nowhere would be a guess.
        """
        extra = {
            "origin": flight.origin, "destination": flight.destination,
            "origin_icao": flight.origin_icao or DESTINATION_AIRPORTS.get(
                flight.origin, ""),
            "destination_icao": flight.destination_icao
            or DESTINATION_AIRPORTS.get(flight.destination, ""),
            "squawk": flight.squawk,
            "make": make_of(flight.type_code),
            "airline": (flight.operator.icao if flight.operator else ""),
            "telephony": flight.aircraft.for_language("en").spoken_full,
            "stand": (self.ground.stands[flight.stand].number
                      if self.ground is not None and flight.stand is not None
                      and flight.stand < len(self.ground.stands) else None),
            "path": [], "waypoints": [],
        }
        if flight.observed:
            return extra
        try:
            path, waypoints = self._path(flight)
        except Exception:
            log.debug("could not work out %s's path", flight.written,
                      exc_info=True)
            return extra
        extra["path"] = [[round(lat, 6), round(lon, 6), round(alt)]
                         for lat, lon, alt in path]
        extra["waypoints"] = waypoints
        return extra

    def _path(self, flight: Flight):
        elevation = self.field.elevation_ft
        here = (flight.latitude, flight.longitude, flight.altitude_ft)
        path = [here]
        waypoints: list[dict] = []
        end = self._threshold(flight.runway)

        def mark(kind: str, value: str, lat: float, lon: float) -> None:
            waypoints.append({"kind": kind, "value": value,
                              "lat": round(lat, 6), "lon": round(lon, 6)})

        def along(taxi) -> None:
            if taxi is None or self.ground is None:
                return
            for x, z in taxi.points[max(1, taxi.index):]:
                lat, lon = self.ground.to_latlon(x, z)
                path.append((lat, lon, elevation))

        def out_of_the_circuit(lat: float, lon: float, alt: float,
                               heading: float) -> None:
            """Along the runway heading and then on course, climbing."""
            lat2, lon2 = project(lat, lon, heading, 6.0)
            path.append((lat2, lon2, max(alt, elevation + INITIAL_CLIMB_FT)))
            course = heading
            target = (flight.destination_icao
                      or DESTINATION_AIRPORTS.get(flight.destination))
            airport = self.navdb.airport(target) if target else None
            if airport is not None:
                course = bearing_deg(lat2, lon2, airport.lat, airport.lon)
            lat3, lon3 = project(lat2, lon2, course, self.PATH_OUT_NM)
            path.append((lat3, lon3, elevation + CLIMB_TO_FT))
            mark("destination", target or flight.destination, lat3, lon3)

        departing = not flight.arriving and flight.phase not in _CIRCUIT_PHASES
        if departing and flight.phase in ("clearance", "taxi", "ready",
                                          "waiting", "holding", "lineup",
                                          "takeoff") and not (
                flight.phase == "takeoff" and not flight.on_ground):
            planned = flight.planned
            to_hold, onto = ((planned[0], planned[1]) if planned is not None
                             else (flight.taxi, flight.line_up))
            if to_hold is not onto:
                along(to_hold)
                if self.ground is not None and len(path) > 1 \
                        and flight.phase in ("clearance", "taxi", "ready"):
                    # The holding point: the end of the taxi out, before the
                    # line-up leg onto the runway.
                    mark("hold", flight.runway, path[-1][0], path[-1][1])
            along(onto)
            if end is not None:
                lat, lon, heading = end
                roll_from = path[-1]
                lift = project(roll_from[0], roll_from[1], heading, 1.2)
                path.append((lift[0], lift[1], elevation + 400.0))
                mark("runway", flight.runway, roll_from[0], roll_from[1])
                out_of_the_circuit(lift[0], lift[1], elevation + 400.0,
                                   heading)
            return path, waypoints

        if flight.phase in ("takeoff", "departed", "go_around") \
                and not flight.arriving and end is not None:
            out_of_the_circuit(flight.latitude, flight.longitude,
                               flight.altitude_ft, end[2])
            return path, waypoints

        if flight.phase in _CIRCUIT_PHASES and end is not None:
            lat, lon, heading = end
            side = -1.0 if flight.pattern_direction != "right" else 1.0
            base = self._base_nm(flight)
            wide = (heading + 90.0 * side) % 360.0
            legs = {
                "upwind": project(lat, lon, heading, CIRCUIT_UPWIND_NM),
                "crosswind": project(*project(lat, lon, heading,
                                              CIRCUIT_UPWIND_NM), wide,
                                     CIRCUIT_WIDTH_NM),
                "downwind": project(*project(lat, lon, heading, -base), wide,
                                    CIRCUIT_WIDTH_NM),
                "base": project(lat, lon, heading, -base),
            }
            order = ["upwind", "crosswind", "downwind", "base"]
            pattern = elevation + circuit_height_agl(flight)
            for leg in order[order.index(flight.phase):]:
                point = legs[leg]
                path.append((point[0], point[1], pattern))
                mark("leg", leg, point[0], point[1])
            path.append((lat, lon, elevation))
            mark("threshold", flight.runway, lat, lon)
            return path, waypoints

        if flight.arriving and end is not None and flight.phase in (
                "inbound", "joining", "final", "landed"):
            lat, lon, heading = end
            if flight.phase != "landed":
                # A procedure the model is steering draws ahead as the
                # legs it is on -- the published path, offset final and
                # all -- rather than the straight-in there would be
                # without them.
                rest = getattr(getattr(flight, "procedure_nav", None),
                               "points", None)
                if rest:
                    for plat, plon, palt, _speed in rest:
                        path.append((plat, plon,
                                     palt or elevation + 50.0))
                else:
                    behind = project(
                        lat, lon, (heading + 180.0) % 360.0,
                        min(6.0, max(0.0, flight.distance_nm)))
                    path.append((behind[0], behind[1],
                                 glide_altitude(elevation, min(
                                     6.0, max(0.0, flight.distance_nm)),
                                     GLIDE_FT_PER_NM)))
                path.append((lat, lon, elevation + 50.0))
                mark("threshold", flight.runway, lat, lon)
            rollout = project(lat, lon, heading, 0.8)
            path.append((rollout[0], rollout[1], elevation))
            along(flight.taxi)
            return path, waypoints

        if flight.phase == "taxi_in":
            along(flight.taxi)
        if flight.stand is not None and self.ground is not None \
                and flight.stand < len(self.ground.stands):
            stand = self.ground.stands[flight.stand]
            lat, lon = self.ground.to_latlon(stand.x, stand.z)
            mark("stand", str(stand.number), lat, lon)
        return path, waypoints

    def _plan_departure(self, flight: Flight, extra_avoid=None):
        """The way from where it is to the holding point, and onto the
        runway: two legs, because they are two clearances.

        ``extra_avoid`` is more ground to keep out of the way -- the
        stretch a give-way reroute is staying off, which every fallback
        has to keep to or the new way meets the same nose."""
        runway = self._runway_xy(flight.runway)
        if runway is None:
            return None
        threshold, heading = runway
        layout = self.ground
        stand = (layout.stands[flight.stand] if flight.stand is not None
                 else None)
        if extra_avoid is not None:
            # A reroute starts where the aeroplane sits, not on the stand
            # it left -- and there is no pushback left to drive.
            stand = None
        here = layout.to_xy(flight.latitude, flight.longitude)
        closed = self._closed_runway_edges(
            flight.runway or self.field.departure_runway)
        from .. import aircraft_class
        need_m = aircraft_class.min_runway_ft(
            flight.type_code or "") * 0.3048
        # The runway's published length where it is published -- entries
        # beyond it do not exist, and a remaining distance counted from a
        # made-up figure is a wrong number on the frequency.
        surface = getattr(self.field, "surfaces", {}).get(
            flight.runway or self.field.departure_runway)
        length_m = (surface[2] * self._M_PER_NM
                    if surface else self.RUNWAY_LENGTH_M)
        extra = set(extra_avoid or ())
        legs = (layout.departure(stand, here, threshold, heading,
                                 length_m,
                                 avoid=self._avoid_user() | extra,
                                 closed=closed, need_m=need_m)
                or layout.departure(stand, here, threshold, heading,
                                    length_m, avoid=extra or None,
                                    closed=closed,
                                    need_m=need_m)
                or layout.departure(stand, here, threshold, heading,
                                    length_m, avoid=None,
                                    closed=closed,
                                    need_m=need_m))
        # Joining the runway anywhere but the threshold is an
        # intersection departure: the taxiway it commits on is the edge
        # it steps onto the pavement with (the route's last name when
        # that edge is unlabeled), and what the tower then says in the
        # line-up and the takeoff clearance (JO 7110.65 3-7-1).
        flight.intersection = ""
        flight.remaining_m = 0.0
        if legs is not None:
            along = getattr(legs[1], "entry_along_m", None)
            raw_along = getattr(legs[1], "entry_raw_along_m", along)
            if raw_along is not None and raw_along > INTERSECTION_M:
                names = layout.names_along(legs[0].nodes)
                joined_on = getattr(legs[1], "entry_name", "")
                name = joined_on or (names[-1] if names else "")
                if name:
                    flight.intersection = name
                    flight.remaining_m = max(
                        0.0, length_m - (along if along is not None else raw_along))
        return legs

    def _said_intersection(self, flight: Flight) -> str:
        """The taxiway an intersection departure joins, said the way it
        is read back ("A" as alpha, not a raw map label)."""
        if not flight.intersection:
            return ""
        return say_words(self.field.ident, [flight.intersection])[0]

    # An arrival inside this is close enough that a departure is kept at the
    # holding point rather than put on the runway in front of it. Lining one
    # up with somebody on a two-mile final is how a tower ends up sending the
    # arrival around, which is the mistake this exists to not make.
    LINEUP_BLOCK_NM = 4.0
    # And the slack on top of the roll itself. A departure released with
    # exactly enough time is a departure that goes wrong.
    DEPARTURE_MARGIN_S = 25.0

    def _conflicts(self, runway: str, other: Flight,
                   fallback: str = "") -> bool:
        """Whether ``other`` is on this runway's stream.

        Its own strip conflicts, and so does an intersecting or converging
        crossing strip. Parallel runways and non-intersecting runways with
        known geometry do not block each other; unknown geometry stays
        conservative.
        """
        r1 = runway or fallback
        r2 = other.runway or fallback
        strip = _runway_key(r1)
        theirs = _runway_key(r2)
        if theirs == strip:
            return True
        if _strips_parallel(theirs, strip):
            return False
        navdb = getattr(self, "navdb", None)
        ident = getattr(getattr(self, "field", None), "ident", "")
        if navdb is not None and ident and r1 and r2:
            try:
                from ..lahso import converging_crossings, crossings

                hits = crossings(navdb, ident, r1) + converging_crossings(navdb, ident, r1)
                if any(_runway_key(hit.runway) == theirs for hit in hits):
                    return True
                # Both runways exist in navdb and do not intersect or converge.
                if navdb.runways(ident):
                    return False
            except Exception:
                pass
        return True

    #: 7110.65 3-9-7 departure wake separation behind a heavy/super.
    WAKE_HEAVY_S = 120.0
    WAKE_SUPER_S = 180.0
    #: Parallel runways closer than this share wake separation; at or beyond
    #: it a departure on one is clear of the other's wake.
    WAKE_PARALLEL_CLOSE_FT = 2500.0

    def _record_wake_event(self, runway: str, now: float, type_code: str,
                           flight: Flight | None = None) -> None:
        """Record a wake-generating takeoff clearance or landing touchdown.

        The runway geometry travels with the event so a later departure can
        tell same-runway, crossing and closely-spaced parallel operations
        from the far-apart ones that do not share wake.
        """
        wake = wake_suffix(type_code)
        runway = runway or getattr(self.field, "departure_runway", "")
        events = getattr(self, "_wake_events", None)
        if events is None:
            events = self._wake_events = []
        # Keep only the window any wake separation can still reach.
        events[:] = [event for event in events
                     if now - float(event[0]) < 600.0]
        events.append((float(now), wake, runway, flight))
        rolled = getattr(self, "_wake_rolled", None)
        if rolled is None:
            rolled = self._wake_rolled = {}
        rolled[_runway_key(runway)] = (float(now), wake, runway)

    def _wake_parallel_spacing_ft(self, a: str, b: str) -> float | None:
        """Lateral separation of two parallel strips, in feet."""
        fn = getattr(self, "_parallel_spacing_ft", None)
        if callable(fn):
            try:
                found = fn(a, b)
                if found is not None:
                    return float(found)
            except Exception:
                pass
        try:
            import math

            def end_row(key: str):
                end = key.split("/")[0]
                rows = self.navdb.runways(self.field.ident) or []
                for row in rows:
                    for side in ("le", "he"):
                        if getattr(row, f"{side}_ident", "") == end:
                            return (float(getattr(row, f"{side}_lat", 0.0)),
                                    float(getattr(row, f"{side}_lon", 0.0)),
                                    float(getattr(row, f"{side}_heading", 0.0)
                                          or 0.0))
                return None

            first, second = end_row(a), end_row(b)
            if first is None or second is None:
                return None
            lat1, lon1, _h = first
            lat2, lon2, heading_deg = second
            heading = math.radians(heading_deg)
            dy = (lat2 - lat1) * 364000.0
            dx = (lon2 - lon1) * 364000.0 * math.cos(math.radians(lat1))
            return abs(dx * math.cos(heading) - dy * math.sin(heading))
        except Exception:
            return None

    def _wake_reaches_runway(self, own_runway: str,
                             other_runway: str = "",
                             other_strip: str = "") -> bool:
        """Whether a wake event on ``other_runway`` affects ``own_runway``.

        7110.65 3-9-7: the same runway, an intersecting/crossing runway, or
        a parallel runway whose centrelines are less than 2,500 ft apart.
        Parallels further apart are independent; with no geometry to prove
        that, the conservative answer is that the wake reaches.
        """
        own = own_runway or getattr(self.field, "departure_runway", "")
        if not own:
            return bool(other_runway or other_strip)
        strip = _runway_key(own)
        if other_strip:
            theirs = other_strip
        elif other_runway:
            theirs = _runway_key(other_runway)
        else:
            return True
        if theirs == strip:
            return True
        if _strips_parallel(theirs, strip):
            spacing = self._wake_parallel_spacing_ft(strip, theirs)
            if (spacing is not None
                    and spacing >= self.WAKE_PARALLEL_CLOSE_FT):
                return False
            return True
        other_name = other_runway or (
            theirs.split("/")[0] if theirs else "")
        navdb = getattr(self, "navdb", None)
        ident = getattr(getattr(self, "field", None), "ident", "")
        if navdb is not None and ident and other_name:
            try:
                from ..lahso import converging_crossings, crossings

                hits = (crossings(navdb, ident, own)
                        + converging_crossings(navdb, ident, own))
                if any(_runway_key(hit.runway) == _runway_key(other_name)
                       for hit in hits):
                    return True
                # Both strips are known and neither crossing nor converging:
                # they do not share wake on the pavement or climb-out.
                if navdb.runways(ident):
                    return False
            except Exception:
                pass
        return True

    def _wake_departure_wait_s(self, flight: Flight, now: float) -> float:
        """Seconds still owed to a heavy/super departure or landing.

        7110.65 3-9-7: two minutes behind a heavy, three behind a super,
        before the next aeroplane lines up or is cleared on the same strip,
        a crossing strip, or a parallel strip less than 2,500 ft away.
        """
        own_runway = flight.runway or self.field.departure_runway
        events: list[tuple] = []
        for event in getattr(self, "_wake_events", ()) or ():
            if event:
                events.append(tuple(event))
        for strip_key, value in (
                getattr(self, "_wake_rolled", None) or {}).items():
            if not value:
                continue
            if len(value) >= 3:
                events.append((value[0], value[1], value[2]))
            else:
                # Legacy two-tuple: the strip key is the only geometry.
                events.append((value[0], value[1], "", None,
                               strip_key))
        # Merge the event list and the legacy ordered map, letting a real
        # owner reference survive the duplicate so an aeroplane's own wake
        # event never holds it.
        merged: dict[tuple, Flight | None] = {}
        for event in events:
            rolled_at = float(event[0])
            wake = event[1] if len(event) > 1 else ""
            if wake not in ("heavy", "super"):
                continue
            other_runway = (event[2] if len(event) > 2 else "") or ""
            owner = event[3] if len(event) > 3 else None
            other_strip = event[4] if len(event) > 4 else ""
            marker = (rolled_at, wake, other_runway, other_strip)
            if marker not in merged or owner is not None:
                merged[marker] = owner
        wait = 0.0
        for marker, owner in merged.items():
            rolled_at, wake, other_runway, other_strip = marker
            if owner is flight:
                continue
            if not other_runway and not other_strip:
                other_strip = _runway_key(own_runway)
            if not self._wake_reaches_runway(own_runway, other_runway,
                                             other_strip):
                continue
            need = (self.WAKE_SUPER_S if wake == "super"
                    else self.WAKE_HEAVY_S)
            wait = max(wait, rolled_at + need - now)
        return max(0.0, wait)

    def _runway_taken_by_departure(self, flight: Flight) -> bool:
        """Whether another departure holds the runway: told to line up or
        to take off, and still on the ground."""
        strip = flight.runway or self.field.departure_runway
        for other in self.flights:
            if other is flight or other.done or other.arriving:
                continue
            if not other.on_ground:
                continue
            if not self._conflicts(strip, other,
                                   self.field.departure_runway):
                continue
            if other.phase in ("lineup", "takeoff") or any(
                    command.kind in ("line_up", "takeoff")
                    and not command.applied for command in other.commands):
                return True
        return False

    def _runway_occupier(self, flight: Flight) -> Flight | None:
        """The aeroplane on the runway in front of a waiting departure --
        the one whose roll the departure is waiting behind."""
        return next(
            (other for other in self.flights
             if other is not flight and not other.done
             and other.on_ground and other.runway == flight.runway
             and other.phase in ("takeoff", "landed")),
            None)

    @staticmethod
    def _lineup_reason(occupier: Flight | None, language: str) -> str:
        """Why the departure is being lined up behind somebody: a rolling
        departure ahead of it, or a landing clearing the runway -- the
        "departing traffic" / "landing traffic" a tower says when it does
        not clear an aeroplane straight off."""
        if occupier is None:
            return ""
        if occupier.phase == "takeoff":
            return "departing traffic"
        return landing_traffic(occupier.describe(language), language)

    def _somebody_lined_up(self, ignore: Flight | None = None,
                           runway: str = "") -> bool:
        """Whether the runway already has an aeroplane sitting on it."""
        return any(
            other is not ignore and not other.done
            and (other.phase == "lineup"
                 or self._already_told(other, "line_up"))
            and (not runway
                 or self._conflicts(runway, other,
                                    self.field.departure_runway))
            for other in self.flights)

    def _seconds_to_threshold(self, flight: Flight) -> float:
        """How long this arrival has left to run, at the speed it is doing."""
        return flight.distance_nm / max(30.0, flight.ground_speed_kt) * 3600.0

    def _nearest_arrival_s(self, flight: Flight,
                           runway: str = "") -> float:
        """How long before the closest thing on the approach is on the runway."""
        strip = (runway or getattr(flight, "runway", "")
                 or self.field.departure_runway)
        approaching = [other for other in self._approaching(flight)
                       if self._conflicts(strip, other,
                                          self.field.arrival_runway)]
        if not approaching:
            return 1e6
        return min(self._seconds_to_threshold(other) for other in approaching)

    def _room_to_depart(self, flight: Flight, now: float) -> bool:
        """Whether a departure has time to be gone before anybody lands.

        A tower does not decide this in miles, it decides it in seconds: the
        runway has to be free, the roll takes most of a minute, and whatever
        is on final has to still be on final at the end of it. Working in
        miles is what let a departure be lined up in front of an arrival that
        then had to be sent around.
        """
        needed = (max(0.0, self._runway_free_at(flight.runway) - now)
                  + RUNWAY_ROLL_S + self.DEPARTURE_MARGIN_S)
        strip = _runway_key(flight.runway or self.field.departure_runway)
        for other in self._approaching(flight):
            if getattr(other, "user_stand_in", False)                     and self._user_lahso_protects(
                        flight.runway or self.field.departure_runway):
                # The user's readback is the second half of the LAHSO: this
                # departure may roll while they land and stop short of it.
                continue
            theirs = _runway_key(other.runway
                                 or self.field.arrival_runway)
            if theirs != strip and _strips_parallel(theirs, strip):
                # A parallel final does not hold this runway's roll; a
                # crossing one still does.
                continue
            if self._seconds_to_threshold(other) < needed:
                return False
        crossing = self._user_crossing_final(
            flight.runway or self.field.departure_runway)
        if crossing is not None and not self._user_lahso_protects(
                flight.runway or self.field.departure_runway):
            _name, distance = crossing
            speed = max(30.0, float(getattr(self.user, "ground_speed_kt", 0.0)
                                    or 0.0))
            if distance / speed * 3600.0 < needed:
                return False
        return True

    def _user_lahso_takeoff_traffic(self, flight: Flight, phrase) -> str:
        """Traffic information for a departure protected by the user's LAHSO."""
        user = self.user
        runway = flight.runway or self.field.departure_runway
        if user is None or user.on_ground or not runway                 or not self._user_lahso_protects(runway):
            return ""
        crossing = self._user_crossing_final(runway)
        if crossing is None:
            return ""
        crossing_runway, _distance = crossing
        landing = str(getattr(user, "arrival_runway", "") or crossing_runway)
        make = make_of(user.type_code) or "aircraft"
        indefinite = f"{'an' if make[:1].upper() in 'AEIOU' else 'a'} {make}"
        return (f"traffic, {indefinite} landing runway {phrase.rwy(landing)}, "
                f"holding short of runway {phrase.rwy(runway)}")

    def _work_the_departure(self, flight: Flight, now: float) -> None:
        """Decide what to do with an aeroplane that wants the runway.

        The runway is one aeroplane wide, and it is not only AI aeroplanes on
        it: the person flying counts, and so does one of them on short final.
        Nothing is released while either is true, and what the departure is
        told depends on which of the two it is.
        """
        # An aeroplane already sitting on the runway has priority over one
        # still at the holding point: it cannot get out of the way, so the
        # moment the runway is free it goes, as long as there is time for the
        # roll. Making it wait for the full margin instead was what left a
        # departure stuck on the runway with an arrival closing on it -- and
        # the arrival was then the one that had to go round.
        pressing = (flight.phase == "lineup"
                    and not self.runway_occupied(
                        now, ignore=flight, runway=flight.runway)
                    and self._nearest_arrival_s(flight) >= RUNWAY_ROLL_S)

        flight.held_since = flight.held_since or now
        if flight.phase != "lineup" and self._runway_taken_by_departure(flight):
            # Somebody else already has the runway -- lined up, entering it,
            # or rolling. One departure at a time: the clearance that used to
            # go out here put a second aeroplane on the runway behind a
            # lined-up one, and the two rolled together.
            flight.next_at = now + self.random.uniform(4.0, 8.0)
            return

        wake_wait = self._wake_departure_wait_s(flight, now)
        if wake_wait > 0.0:
            # Even an aeroplane already lined up ("pressing") is held: wake
            # separation is owed before takeoff clearance, not only before
            # the first aeroplane lines up.
            flight.next_at = now + min(wake_wait, 20.0)
            return

        if not pressing and not self._room_to_depart(flight, now):
            blocking = self._traffic_on_final(self.LINEUP_BLOCK_NM,
                                              ignore=flight,
                                              runway=flight.runway)
            # Somebody is landing. The departure stays where it is: held at
            # the holding point if it is still there, and held on the runway
            # if it was already lined up before the arrival got this close.
            if (flight.phase != "lineup" and flight.step == 0
                    and blocking is not None):
                flight.step = 1
                self._exchange(
                    flight, now, "TWR",
                    controller=lambda c, a, s: c.hold_short_instruction(
                        a, flight.runway),
                    pilot_back=lambda p, a, s: p.wilco(a),
                    command=("hold_short", {"runway": flight.runway}),
                )
            flight.next_at = now + self.random.uniform(6.0, 14.0)
            return

        if self.runway_occupied(now, ignore=flight, runway=flight.runway):
            user = self.user
            if (user is not None and user.on_ground
                    and user.ground_speed_kt < ROLLING_KT
                    and self._user_on_runway(
                        flight.runway or self.field.departure_runway)):
                # The pilot is on the strip and not rolling: crossing it,
                # backtracking along it, turning round at the far end. A
                # "line up and wait" may only be issued behind somebody
                # leaving by the far end -- the pilot's way out is back
                # past whoever would line up, and the two of them meet
                # nose to nose on the pavement.
                flight.next_at = now + self.random.uniform(6.0, 14.0)
                return
            # Somebody is rolling, and will be gone in half a minute. That is
            # what lining up and waiting is for -- for one aeroplane. A runway
            # with three aeroplanes lined up on it is not a runway, and it was
            # what sent the next arrival round.
            if (flight.phase != "lineup" and flight.step < 2
                    and not self._somebody_lined_up(
                        flight, runway=flight.runway)):
                flight.step = 2
                occupier = self._runway_occupier(flight)
                reason = self._lineup_reason(occupier, flight.language)
                self._exchange(
                    flight, now, "TWR",
                    controller=lambda c, a, s: c.line_up_and_wait(
                        a, flight.runway, reason=reason, station=s,
                        intersection=self._said_intersection(flight)),
                    pilot_back=lambda p, a, s: p.line_up(
                        a, flight.runway,
                        intersection=self._said_intersection(flight)),
                    command=("line_up", {"runway": flight.runway}),
                )
            flight.next_at = now + self.random.uniform(6.0, 14.0)
            return

        def taking_the_runway(p, a, s):
            return p.line_up(a, flight.runway,
                             intersection=self._said_intersection(flight))
        if flight.pattern_work:
            self._exchange(
                flight, now, "TWR",
                controller=lambda c, a, s: c.closed_traffic_approved(
                    a, flight.runway, c.side(flight.pattern_direction),
                    self.field.weather, station=s),
                pilot_back=lambda p, a, s: p.takeoff(a, flight.runway),
                announce=taking_the_runway,
                command=("takeoff", {"runway": flight.runway}),
            )
        else:
            self._exchange(
                flight, now, "TWR",
                controller=lambda c, a, s: c.cleared_for_takeoff(
                    a, flight.runway, self.field.weather, station=s,
                    traffic=self._user_lahso_takeoff_traffic(flight, c),
                    intersection=self._said_intersection(flight),
                    remaining_m=flight.remaining_m),
                pilot_back=lambda p, a, s: p.takeoff(
                    a, flight.runway,
                    intersection=self._said_intersection(flight)),
                announce=taking_the_runway,
                command=("takeoff", {"runway": flight.runway}),
            )
        flight.wind_at_clearance = wind_snapshot(self.field.weather)
        self._record_wake_event(
            flight.runway or self.field.departure_runway, now,
            flight.type_code, flight=flight)
        self._hold_runway(flight.runway, now, RUNWAY_ROLL_S)
        flight.next_at = now + RUNWAY_ROLL_S * 0.5

    def _after_the_go_around(self, flight: Flight, now: float) -> None:
        """What happens to an aeroplane that has just been sent around.

        An IFR arrival with a missed coded flies the published procedure
        out to its end and is then put back into the arrival stream for
        another approach, which is what a real go-around buys. Everything
        else -- a VFR flight, or a field whose data codes no missed --
        climbs away on the runway heading and rejoins the circuit once it
        is high enough and far enough out, exactly as one does.
        """
        missed_nav = getattr(flight, "missed_nav", None)
        if missed_nav is not None:
            if not missed_nav.guidance(flight).done:
                flight.next_at = now + 3.0
                return
            if flight.phase == "missed_hold":
                # Orbiting the missed's hold fix: kept until the clock
                # runs out, which is how long the tower takes to work it
                # back into the arrivals.
                if now < flight.missed_hold_until:
                    flight.next_at = now + 3.0
                    return
                flight.missed_hold = False
            elif getattr(flight, "missed_hold", False):
                # The procedure ends in a hold: the aeroplane keeps the
                # racetrack a couple of minutes rather than turning
                # straight back onto final.
                flight.phase = "missed_hold"
                flight.missed_hold_until = \
                    now + self.random.uniform(120.0, 300.0)
                flight.next_at = now + 3.0
                return
            flight.missed_nav = None
            # The missed is flown: back into the stream for another
            # approach rather than round the circuit again.
            flight.phase = "inbound"
            flight.arriving = True
            flight.step = 0
            flight.next_at = now + 5.0
            return
        if flight.phase == "missed_hold":
            # A hold left over with no navigator (cleared in between):
            # back to the arrivals it goes.
            flight.missed_hold = False
            flight.phase = "inbound"
            flight.arriving = True
            flight.step = 0
            flight.next_at = now + 5.0
            return
        pattern_ft = (self.field.elevation_ft
                      + circuit_height_agl(flight))
        if getattr(flight, "ifr", False):
            # The published missed where the legs are not coded: runway
            # heading up to its altitude, then back into the arrival
            # stream for approach to sequence again -- the circuit is
            # the VFR aeroplane's way round, not this one's.
            goal = getattr(flight, "missed_alt_ft", 0.0) or pattern_ft
            if (flight.altitude_ft < goal - 100.0
                    and flight.distance_nm < 15.0):
                flight.next_at = now + 3.0
                return
            flight.phase = "inbound"
            flight.arriving = True
            flight.step = 0
            flight.next_at = now + 5.0
            return
        if (flight.altitude_ft < pattern_ft - 200.0
                and flight.distance_nm < CIRCUIT_UPWIND_NM):
            flight.next_at = now + 3.0
            return
        flight.phase = "upwind"
        flight.arriving = False
        flight.step = 0
        flight.next_at = now + 5.0

