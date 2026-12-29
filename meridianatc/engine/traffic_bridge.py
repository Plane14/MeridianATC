from __future__ import annotations

from ._shared import (
    RADIO,
    AircraftState,
    Candidate,
    FlightSession,
    Intent,
    ParsedIntent,
    Phase,
    Station,
    UserAircraft,
    XPlaneTraffic,
    adjust_render_counts,
    as_written,
    decision,
    fittings_for,
    fuselage_length,
    handling_spots,
    hashlib,
    haversine_nm,
    lod_windows,
    log,
    math,
    same_channel,
    spots_for,
    station_key,
    systems_wanted,
    time,
    timed,
    traffic_lock,
)


def _traffic_render_count(engine, delta: int) -> None:
    """Move a traffic render and the radio render count together."""
    adjust_render_counts(engine, delta, traffic_delta=delta)



class TrafficBridgeMixin:

    def _run_traffic(self, state: AircraftState, session: FlightSession) -> None:
        """Speak whatever the other traffic is saying on this frequency.

        The injector runs whether or not the user is listening -- aeroplanes
        keep taxiing when you change frequency -- but only what is said on the
        frequency in COM1 reaches the speakers.
        """
        station = self.station
        self.traffic.can_invent = self.simtraffic.drawing
        # The plan actually loaded in the sim's FMS, when X-Plane's
        # plugin can see it: a corroborating route for the First
        # Officer's procedure picks, read off the status channel the
        # plugin already reports on.
        xp = self.simtraffic
        self.brain.fms_idents = (xp.fms_idents()
                                 if isinstance(xp, XPlaneTraffic) else ())
        # A declared emergency clears the frequency for the pilot: the
        # other crews hold their calls until it stands down.
        self.traffic.radio_silence = bool(
            getattr(session, "emergency", "") or "") if session else False
        if station is None or not station.ident:
            self.traffic.density = self.config.traffic.density
            self.traffic.expedite = getattr(self.config.traffic, "expedite", True)
            self.brain.traffic = self.traffic
            self._work_the_field_here(state, session)
            now = time.monotonic()
            self.traffic.advance(now)
            self._keep_traffic_real(now)
            return

        from ..atc.enroute import is_oceanic

        if station.position == "CTR" and not is_oceanic(station):
            self.traffic.density = self.config.traffic.density
            self.traffic.expedite = getattr(self.config.traffic, "expedite", True)
            self.brain.traffic = self.traffic
            self._work_the_field_here(state, session)
            now = time.monotonic()
            self.traffic.advance(now)
            self._keep_traffic_real(now)
            self._work_the_centre(state, session, station, now)
            return

        # The density is a live setting, so it is read here rather than only
        # at startup: turning the frequency quiet has to take effect now, not
        # on the next run.
        self.traffic.density = self.config.traffic.density
        self.traffic.expedite = getattr(self.config.traffic, "expedite", True)
        self.brain.traffic = self.traffic

        # Update where the user is, which field/runways are active, and the
        # ground layout before taking observed aircraft so field switches never
        # evaluate observed positions against the previous airport.
        self.traffic.set_user(UserAircraft(
            callsign=session.aircraft.callsign.written,
            type_code=session.aircraft.type_code,
            latitude=state.latitude,
            longitude=state.longitude,
            altitude_ft=state.altitude_ft,
            heading=state.heading_true,
            ground_speed_kt=state.ground_speed_kt,
            on_ground=state.on_ground,
            arrival_runway=getattr(session, "arrival_runway", ""),
            lahso_runway=getattr(session, "lahso_runway", ""),
        ) if state.has_position else None)

        # The traffic uses the runway the user has been given, so the whole
        # field is working one configuration rather than two. Before the
        # user has been given one the brain's runway-in-use answer stands
        # in: the one decision every position works, so the traffic is
        # already on the configuration the user will be given rather than
        # inventing its own from the same wind.
        dep_rwy, arr_rwy = self._runways_for_field(session, station.ident)
        self.traffic.set_field(
            station.ident,
            departure_runway=dep_rwy,
            arrival_runway=arr_rwy,
            weather=self.cached_weather(station.ident),
            tuned=station,
        )

        with timed("tick.traffic.ground", warn_over_ms=500):
            self._follow_ground(station.ident)

        # The aeroplanes somebody else put in the simulator, before spawning
        # or advancing traffic: how many of them are on the field is what
        # decides how many more to invent, and a strip for one of them has to
        # exist before the tower looks at the field.
        with timed("tick.traffic.observed", warn_over_ms=500):
            self._take_observed(session)

        now = time.monotonic()
        if self.autonomous_flight is not None:
            self.traffic.enroute_cells = (
                lambda af=self.autonomous_flight:
                af._enroute_weather_cells(self.state))
        # Whatever has fallen due joins the back of the queue. It is not spoken
        # here: the frequency may be busy, and a transmission that cannot be
        # heard has to wait rather than disappear.
        with timed("tick.traffic.poll", warn_over_ms=500):
            calls = self.traffic.poll(now, station.position, station.mhz)
            with traffic_lock(self):
                self._traffic_queue.extend(calls)
        # On a frequency without a controller, crews coordinate among
        # themselves -- which includes asking who the new voice is.
        if self.config.traffic.pilots_talk and self.session is not None:
            try:
                self.traffic.maybe_call_the_user(
                    self.session, station.position, now)
            except Exception:
                log.debug("a crew calling the user failed", exc_info=True)
        with timed("tick.traffic.speak", warn_over_ms=500):
            self._speak_from_the_queue(station, now)

        # And the same aeroplanes, where they can be seen. This is every
        # flight the injector is running, not only the ones on this frequency:
        # an aeroplane does not vanish from the taxiway because you changed
        # channel.
        # Only the invented ones: the rest are already in the simulator, and
        # creating a second copy of an FSLTL aeroplane a foot from the first is
        # the one way this could make the window worse rather than better.
        with timed("tick.traffic.real", warn_over_ms=500):
            self._keep_traffic_real(now)

    centre_traffic = None

    def _work_the_centre(self, state: AircraftState, session: FlightSession,
                         station: Station, now: float) -> None:
        """The other flights on the centre frequency, invented and, with
        live traffic on, real; spoken through the same queue as a field's."""
        from ..atc.centre_traffic import CentreTraffic

        if not state.has_position:
            return
        if self.centre_traffic is None:
            self.centre_traffic = CentreTraffic(self.navdb,
                                                profile=self.traffic.profile)
        live = self._live_seen() if self.live_feed is not None else []
        weather_cells = ()
        if self.autonomous_flight is not None:
            try:
                weather_cells = self.autonomous_flight._enroute_weather_cells(state)
            except Exception:
                log.debug("centre weather scan failed", exc_info=True)
        try:
            calls = self.centre_traffic.poll(
                now, station, latitude=state.latitude,
                longitude=state.longitude, altitude_ft=state.altitude_ft,
                own_callsign=session.aircraft.callsign.written, live=live,
                density=self.config.traffic.density,
                weather_cells=weather_cells)
        except Exception:
            log.debug("the centre's traffic raised", exc_info=True)
            return
        with traffic_lock(self):
            self._traffic_queue.extend(calls)
        self._speak_from_the_queue(station, now)


    def _mark_jetway_stands(self, positions: list) -> None:
        """Flag the parked airliners the sim's own ATC should park instead.

        MSFS 2024 only docks a jetway to an aircraft its own ATC parked --
        and the input-event bridge is the version probe, input events not
        existing before 2024. The flag rides on the position dict while
        the aeroplane is strictly parked: the moment it is booked the
        ordinary creation takes over (an ATC object cannot be driven, and
        the sim shuts its doors besides), which is the removal-and-recreate
        the jetway going home needs. Experimental, and off unless
        ``traffic.jetways`` asks for it.
        """
        if not getattr(self.config.traffic, "jetways", False):
            return
        source = getattr(self, "source", None)
        if getattr(source, "_input_event_bridge", None) is None:
            return
        from ..integrations.jetways import takes_jetway
        airport = getattr(getattr(self, "traffic", None), "field", None)
        ident = getattr(airport, "ident", "") or ""
        if not ident:
            return
        for position in positions:
            if not position.get("static") or position.get("phase") != "parked":
                continue
            if not position.get("on_ground"):
                continue
            if takes_jetway(position.get("type", ""),
                            operator=position.get("operator", "")):
                position["park_atc_airport"] = ident

    def _keep_traffic_real(self, now: float) -> None:
        """Have the simulator draw the invented traffic, and keep only what
        it has drawn.

        An aeroplane is asked of the simulator first and joins the frequency
        once it is there; one the simulator cannot make is dropped without a
        word ever having been said about it.
        """
        positions = self.traffic.positions(invented_only=True)
        self._mark_jetway_stands(positions)
        # The unfiltered list is kept for the systems pass below: nothing
        # moves the aeroplanes between here and there within the tick, so
        # building the snapshots a second time was the same work done twice.
        # The radius filter and the ambient fill make new lists rather than
        # changing this one, which is what makes sharing it exact. The one
        # wrinkle is a recovery's redrawn aeroplane: the second call used to
        # pick it up because the first call had consumed the redraw flag.
        # It now waits one tick for its systems -- a quarter of a second,
        # once in the aeroplane's life, against the whole list being built
        # twice every tick of every flight.
        every_position = positions
        if self.state.has_position:
            # For how often each is drawn: thirty-five times a second near
            # the pilot, five at ten kilometres.
            self.simtraffic.viewer = (self.state.latitude, self.state.longitude)
            # And how far out any of them are drawn at all
            # (traffic.radius_nm): past it the simulator is not asked, on
            # either simulator.
            radius_nm = float(self.config.traffic.radius_nm or 0.0)
            if radius_nm > 0.0:
                positions = [p for p in positions
                             if haversine_nm(self.state.latitude,
                                             self.state.longitude,
                                             p["lat"], p["lon"]) <= radius_nm]
        self._choose_models(positions, now)
        # Who flies the AI-plane slots the field's own flights did not
        # claim (traffic.xplane_fill, native renderer only): "ambient"
        # fills them with our transit aeroplanes on real legs, "none"
        # leaves them empty, "sim" hands them back to X-Plane's own AI.
        # Either way the exclusive flag tells the plugin not to let the
        # simulator spawn into a gap while the roster is short.
        if getattr(self.simtraffic, "native", False):
            fill = getattr(self.config.traffic, "xplane_fill", "sim")
            self.simtraffic.exclusive = fill in ("ambient", "none")
            self.traffic.ambient_fill = fill == "ambient"
            if self.traffic.ambient_fill:
                room = self.simtraffic.MAX_SLOTS - len(positions)
                if room > 0:
                    positions = positions + self.traffic.ambient_positions(now, room)
        else:
            self.traffic.ambient_fill = False
        with timed("tick.traffic.sync", warn_over_ms=500):
            self.simtraffic.sync(positions, now)
        self._follow_me_car()
        self._taxi_route_overlay()
        confirmed, dropped = self.traffic.confirm(
            self.simtraffic.has, self.simtraffic.failed, now)
        with timed("tick.traffic.handling", warn_over_ms=500):
            self._keep_handling_real(now)
        with timed("tick.traffic.systems", warn_over_ms=500):
            self._keep_systems_real(now, every_position)
        self._say_traffic_status(now)
        self._say_motion_status(now)
        # What was already queued from an aeroplane that no longer exists
        # is not said either: a strip finished since the call was made
        # speaks for nobody, drawing or not. And when the simulator is
        # not drawing, nothing of ours is out there to speak for either.
        with traffic_lock(self):
            self._traffic_queue = [c for c in self._traffic_queue
                                   if not c.flight.done
                                   and (self.simtraffic.drawing
                                        or c.flight.observed)]
        for flight in confirmed:
            runway = self._spawned.pop(flight.written, None)
            if runway is None:
                continue
            if flight.phase == "lineup":
                self.emit("info",
                          f"{flight.written} is lined up on runway {runway}.",
                          key="log.traffic_spawned", callsign=flight.written,
                          runway=runway)
            else:
                self.emit("info",
                          f"{flight.written} is holding short of runway "
                          f"{runway} until the runway is free.",
                          key="log.traffic_spawned_holding",
                          callsign=flight.written, runway=runway)
        for flight in dropped:
            if self._spawned.pop(flight.written, None) is not None:
                self.emit("info",
                          f"The simulator could not create {flight.written}, "
                          f"so it is not on the runway.",
                          key="log.traffic_spawn_failed",
                          callsign=flight.written)

    # How far ahead of the aeroplane the follow-me car drives, and how close
    # to the clearance limit counts as arrived.
    FOLLOWME_LEAD_M = 35.0

    def _follow_me_car(self) -> None:
        """The follow-me car on the pilot's cleared route, X-Plane only.

        While a taxi route stands, the car drives it a short way ahead of
        the aeroplane to the clearance limit; the simulator draws it from
        the position the route says, not from anything it can see. Off the
        route it simply waits -- deviation is TaxiWatch's call.
        """
        from ..atc import taxi
        xp = self.simtraffic
        session, state = self.session, self.state
        car = None
        if (self.config.traffic.follow_me and session is not None
                and state is not None and state.has_position
                and state.on_ground
                and session.phase in (Phase.TAXI_OUT, Phase.TAXI_IN)):
            car = taxi.car_ahead(state.latitude, state.longitude,
                                 session.taxi_path, self.FOLLOWME_LEAD_M)
        if car is not None and isinstance(xp, XPlaneTraffic) and xp.available:
            xp.followme(True, *car)
            self._followme_on = True
        elif getattr(self, "_followme_on", False):
            if isinstance(xp, XPlaneTraffic) and xp.available:
                if xp.followme(False):
                    self._followme_on = False
            elif not isinstance(xp, XPlaneTraffic):
                self._followme_on = False

    # A standing route is re-sent on this clock; the plugin lets one that
    # stops arriving fade, so a silent engine leaves no stale line.
    ROUTE_RESEND_S = 10.0

    def _taxi_route_overlay(self) -> None:
        """The cleared taxi route on X-Plane's own map, X-Plane only.

        While a taxi route stands the plugin draws it as a markings layer,
        from the same ``session.taxi_path`` the follow-me car drives. A
        changed route goes at once; a standing one is re-sent on the
        keep-alive clock the plugin expires it by.
        """
        xp = self.simtraffic
        session = self.session
        path = (list(session.taxi_path)
                if session is not None
                and session.phase in (Phase.TAXI_OUT, Phase.TAXI_IN)
                else [])
        sent = getattr(self, "_route_sent", None)
        if isinstance(xp, XPlaneTraffic) and xp.available:
            now = time.monotonic()
            if path and (path != sent
                         or now - getattr(self, "_route_sent_at", 0.0)
                         > self.ROUTE_RESEND_S):
                if xp.route(path):
                    self._route_sent = path
                    self._route_sent_at = now
            elif not path and sent is not None and xp.route([], on=False):
                self._route_sent = None
        elif sent is not None:
            self._route_sent = None

    def _choose_models(self, positions: list[dict], now: float) -> None:
        """Mark each invented aeroplane with the level of detail it should
        be drawn at, for the injector to follow.

        Only with LOD on: without it no position carries a level and the
        injector draws what it always drew. One not yet drawn is created
        at the level its distance says; one standing on its stand is
        swapped when the decision says, so many a second; one moving is
        left as it is until it parks.
        """
        if isinstance(self.simtraffic, XPlaneTraffic) or not self.lod.enabled:
            return
        if self.lod.scheduled:
            self._choose_models_by_schedule(positions, now)
            return
        try:
            user = self.traffic.user
            user_xy = None
            layout = self.traffic.ground
            if user is not None and user.has_position:
                if layout is not None:
                    user_xy = layout.to_xy(user.latitude, user.longitude)
                else:
                    user_xy = (0.0, 0.0)

            def xy(position: dict) -> tuple[float, float]:
                if layout is not None:
                    return layout.to_xy(position["lat"], position["lon"])
                # Metres east and north of the pilot, near enough.
                from ..navdata.db import haversine_nm
                east = haversine_nm(user.latitude, user.longitude,
                                    user.latitude, position["lon"]) * 1852.0
                north = haversine_nm(user.latitude, user.longitude,
                                     position["lat"], user.longitude) * 1852.0
                return (east if position["lon"] >= user.longitude else -east,
                        north if position["lat"] >= user.latitude else -north)

            detailed_now = sum(
                1 for p in positions
                if self.simtraffic.target_level(p["callsign"]) == "detailed")
            candidates: list[Candidate] = []
            for position in positions:
                callsign = position["callsign"]
                has_detailed = self.simtraffic.has_detailed(
                    position.get("type", ""), position.get("operator", ""))
                if not self.simtraffic.has(callsign):
                    distance = None
                    if user_xy is not None:
                        x, z = xy(position)
                        distance = math.hypot(x - user_xy[0], z - user_xy[1])
                    level = self.lod.level_for_new(distance, detailed_now,
                                                   has_detailed)
                    if level == "detailed":
                        detailed_now += 1
                    position["level"] = level
                    continue
                # Stamped with where it is going, not where it was: on
                # the tick a swap finishes, the old level would be read as
                # an order to swap back.
                level = self.simtraffic.target_level(callsign)
                position["level"] = level
                busy = self.simtraffic.swapping(callsign)
                stationary = bool(position.get("on_ground")) and not position.get(
                    "ground_speed_kt") and (position.get("static")
                                            or position.get("intent") == "parked")
                x, z = xy(position) if user_xy is not None else (0.0, 0.0)
                candidates.append(Candidate(callsign, x, z, level=level,
                                            stationary=stationary,
                                            has_detailed=has_detailed,
                                            busy=busy))
            by_callsign = {p["callsign"]: p for p in positions}
            for callsign, level in self.lod.decide(candidates, user_xy, now):
                by_callsign[callsign]["level"] = level
        except Exception:
            log.debug("choosing the models raised", exc_info=True)

    def _apron_window(self, callsign: str, kind: str, now: float) -> str:
        """Where one of this program's aeroplanes is in its turnaround, from
        what the traffic, the ramp and the doors each know of it."""
        object_id = self.simtraffic.object_id(callsign)
        doors_open = self.simdoors.open_now(object_id)
        if kind == "booked":
            return lod_windows.PRE_BOARDING
        if kind == "boarding":
            return lod_windows.BOARDING
        if kind == "departing":
            # Boarding until every door reads shut, then waiting for the tug.
            if self.simdoors.can_push(object_id) and not doors_open:
                return lod_windows.CLOSED
            return lod_windows.BOARDING
        if kind == "arrived":
            # Blocked in and still on the radio: inside its deplaning round
            # by definition. Asking the ramp instead read it as closed up
            # on the tick it stopped -- the ramp had not seen it yet -- and
            # it was lightened at the gate and detailed again a tick later.
            return lod_windows.ARRIVAL
        if kind == "static":
            if self.handling.arrival_open(callsign, now) or doors_open:
                return lod_windows.ARRIVAL
            return lod_windows.PARKED
        return lod_windows.MOVING

    def _choose_models_by_schedule(self, positions: list[dict],
                                   now: float) -> None:
        """The schedule's choice of model (traffic.lod.mode: schedule).

        Detailed only in the turnaround window, near the pilot and under the
        cap; created detailed where it can be, which is an arrival whose
        stand is near and the departure booked beside the pilot, so that it
        never has to change at the gate. See meridianatc.atc.lod.
        """
        try:
            user = self.traffic.user
            layout = self.traffic.ground
            user_xy = None
            if (user is not None and user.has_position
                    and layout is not None):
                user_xy = layout.to_xy(user.latitude, user.longitude)
            detailed_now = sum(
                1 for p in positions
                if self.simtraffic.target_level(p["callsign"]) == "detailed")
            roles = self.handling.doors(now)
            candidates: list[Candidate] = []
            for position in positions:
                callsign = position["callsign"]
                type_code = position.get("type", "")
                operator = position.get("operator", "")
                has_detailed = self.simtraffic.has_detailed(type_code, operator)
                matches = self.simtraffic.livery_matches(type_code, operator,
                                                         callsign)
                kind, stand = self.traffic.apron_state(callsign)
                if layout is not None:
                    here = layout.to_xy(position["lat"], position["lon"])
                else:
                    here = None
                # Measured from where it will turn round while it is on
                # its way there; from where it is otherwise.
                where = stand if kind == "arriving" and stand else here
                if not self.simtraffic.has(callsign):
                    window = (lod_windows.ARRIVAL if kind == "arriving"
                              and stand else self._apron_window(
                                  callsign, kind, now))
                    distance = None
                    if user_xy is not None and where is not None:
                        distance = math.hypot(where[0] - user_xy[0],
                                              where[1] - user_xy[1])
                    level = self.lod.level_for_new(
                        distance, detailed_now, has_detailed, window=window,
                        livery_matches=matches)
                    if level == "detailed":
                        detailed_now += 1
                    position["level"] = level
                    continue
                level = self.simtraffic.target_level(callsign)
                position["level"] = level
                window = self._apron_window(callsign, kind, now)
                object_id = self.simtraffic.object_id(callsign)
                flight = self.traffic.flight_named(callsign)
                if (flight is not None and flight.by_hand
                        and self.lod.livery != "match"):
                    # Boarded with the test button: its doors are what the
                    # pilot asked to see, so the hide rule does not apply.
                    matches = True
                stationary = bool(position.get("on_ground")) and not position.get(
                    "ground_speed_kt") and kind in ("static", "booked",
                                                    "boarding", "departing",
                                                    "arrived")
                x, z = where if where is not None else (0.0, 0.0)
                candidates.append(Candidate(
                    callsign, x, z, level=level, stationary=stationary,
                    has_detailed=has_detailed,
                    busy=self.simtraffic.swapping(callsign),
                    window=window,
                    doors_open=bool(roles.get(callsign))
                    or self.simdoors.open_now(object_id),
                    doors_moving=self.simdoors.moving(object_id, now),
                    livery_matches=matches))
            by_callsign = {p["callsign"]: p for p in positions}
            for callsign, level in self.lod.decide(candidates, user_xy, now):
                by_callsign[callsign]["level"] = level
        except Exception:
            log.debug("choosing the models by schedule raised", exc_info=True)

    def _read_the_doors(self, standing: list, now: float) -> None:
        """Where each vehicle goes, from each model's own doors: ask the
        simulator once per model, and hand every aeroplane its spots."""
        points_reader = getattr(self, "servicepoints", None)
        if points_reader is None or not points_reader.available:
            return
        titles = {role: self.simvehicles.title_for(role)
                  for role in list(self._service_layout.get("roles", {}))
                  + list(handling_spots.SPOTS)}
        for one in standing:
            if one.observed:
                object_id, title = one.object_id, one.title
            else:
                object_id = self.simtraffic.object_id(one.callsign)
                title = self.simtraffic.title_of(one.callsign)
            if not object_id or not title:
                continue
            points = points_reader.points(title)
            if points is None:
                points_reader.ask(object_id, title, now)
                continue
            length = handling_spots.fuselage_length(one.type_code, one.light)
            fallback = {role: (right, fraction * length + extra, facing)
                        for role, (right, fraction, extra, facing)
                        in handling_spots.SPOTS.items()}
            # How high each door is on this model, and a loader docked by
            # its own belt: both from the points and the height the model
            # stands at (servicepoints.standing).
            # This aeroplane's own height where it is one of ours: the one
            # read with the points is another object's, at another moment.
            stand_alt = None if one.observed else (
                self.simtraffic.height_above_ground(one.callsign))
            pitch = 0.0
            if stand_alt is None:
                stand_alt = points_reader.standing(title)
            else:
                pitch = self.simtraffic.resting_pitch(one.callsign)
            fittings = fittings_for(points, stand_alt,
                                    self._service_layout, titles, pitch,
                                    listed=self.simvehicles.listed_gsx())
            chosen = dict(titles)
            for role, fitting in fittings.items():
                if fitting.get("title"):
                    chosen[role] = fitting["title"]
                    said = (one.callsign, role, fitting["title"])
                    if said not in self._stairs_said:
                        self._stairs_said.add(said)
                        log.info("stairs: %s %s, sill %.2f m: %s (%s)", one.callsign,
                                 role, fitting["sill"], fitting["title"], fitting["why"])
            one.fittings = fittings or None
            one.spots = spots_for(points, self._service_layout, chosen,
                                  one.type_code, fallback, fittings) or None

    def _keep_systems_real(self, now: float, positions: list | None = None) -> None:
        """This program's aeroplanes' engines and lights, by where each is
        in its day (meridianatc.atc.systems). Only objects this program drew;
        never the pilot's, never anybody else's."""
        simsystems = getattr(self, "simsystems", None)
        if simsystems is None or not simsystems.available:
            return
        try:
            simsystems.user_object_id = getattr(self.simwatch,
                                                "user_object_id", None)
            elevation = self.traffic.field.elevation_ft or 0.0
            wanted = {}
            if positions is None:
                positions = self.traffic.positions(invented_only=True)
            for position in positions:
                callsign = position["callsign"]
                flight = self.traffic.flight_named(callsign)
                if flight is None:
                    continue
                kind, _ = self.traffic.apron_state(callsign)
                objects = self.simtraffic.objects_of(callsign)
                if not objects:
                    continue
                goal = systems_wanted(
                    kind, flight.phase, now, parked_at=flight.parked_at,
                    pushing=flight.target.intent == "pushing back",
                    doors_shut=self.simdoors.can_push(objects[0]),
                    altitude_agl_ft=max(0.0, flight.altitude_ft - elevation),
                    on_ground=flight.on_ground, callsign=callsign)
                for object_id in objects:
                    wanted[object_id] = (callsign, goal)
            simsystems.sync(wanted, now)
        except Exception:
            log.debug("the engines and lights raised", exc_info=True)

    def _model_swapped(self, callsign: str, old: int, new: int,
                       title: str) -> None:
        """An aeroplane has changed object: its doors go with it."""
        self.simdoors.carry(old, new, title)

    def _model_removed(self, object_id: int, what: str) -> None:
        """An object of ours has been taken out of the simulator. The door
        layer keeps an aeroplane it no longer wants until its doors read
        shut, and one that has gone never reads anything again: at
        Innsbruck (15 October) an arrival removed as its doors were closing
        was asked after every four seconds for the rest of the session,
        each one an UNRECOGNIZED_ID."""
        self.simdoors.forget(object_id)

    def _may_push(self, callsign: str) -> bool:
        """Whether this program's aeroplane may push: every door the door
        layer knows of read shut. One it is not working is not held."""
        return self.simdoors.can_push(self.simtraffic.object_id(callsign))

    def _keep_handling_real(self, now: float) -> None:
        """Send the ground handling to the aeroplanes the simulator has
        drawn on their stands, and keep the vehicles where the turnaround
        says they are.

        Only aeroplanes the simulator has actually made: a baggage loader
        at an empty stand is the one thing worse than an empty one. The
        turnaround runs whether or not the simulator will draw vehicles, so
        the decision is cheap and the drawing fails closed on its own.
        """
        # The turnaround runs whenever handling is on: with vehicles off
        # (another tool draws them) the doors still follow its schedule.
        if not self.config.traffic.handling.enabled:
            return
        try:
            # Somebody else's parked aeroplanes are in the simulator by
            # definition; this program's only once it has drawn them.
            handle_observed = self.config.traffic.handling_observed
            # The pilot's own aeroplane, as the simulator names it: never
            # handled, its doors never touched (see SimDoors.is_the_pilot).
            pilot = getattr(self.simwatch, "user_object_id", None)
            if hasattr(self.simdoors, "user_object_id"):
                self.simdoors.user_object_id = pilot
            standing = [one for one in self.traffic.standing()
                        if ((one.observed and handle_observed)
                            or (not one.observed
                                and self.simtraffic.has(one.callsign)))
                        and not (one.observed and one.object_id in (0, pilot))]
            layout = self.traffic.ground
            user = self.traffic.user
            user_xy = None
            if layout is not None and user is not None and user.has_position:
                user_xy = layout.to_xy(user.latitude, user.longitude)
            # The pilot's aeroplane, for keeping the buses off it: its type
            # if known, else as long as the longest the buses serve.
            self.handling.pilot_footprint = None
            if user_xy is not None and user.on_ground:
                self.handling.pilot_footprint = (
                    user_xy[0], user_xy[1], float(user.heading),
                    fuselage_length(user.type_code) if user.type_code else 45.0)
            self.handling.elevation_ft = self.traffic.field.elevation_ft
            # Whose doors read shut, for the tug: the door layer's answer
            # where it is working, everybody's otherwise.
            ready = None
            if self.config.traffic.handling_doors and self.simdoors.available:
                ready = set()
                for one in standing:
                    object_id = (one.object_id if one.observed
                                 else self.simtraffic.object_id(one.callsign))
                    if self.simdoors.can_push(object_id):
                        ready.add(one.callsign)
            # The motion engine's rates go by how far each actor is from
            # the pilot, in the layout's metres.
            if hasattr(self.simvehicles, "motion"):
                self.simvehicles.motion.viewer_xy = user_xy
            self._read_the_doors(standing, now)
            vehicles = self.handling.positions(standing, layout, user_xy, now,
                                               ready=ready)
            self.simvehicles.sync(vehicles, now)
            if self.config.traffic.handling_doors:
                # Which simulator object each handled aeroplane is, and
                # which model: this program's by what the injector drew it
                # as, somebody else's by what the reader saw.
                roles = self.handling.doors(now)
                wanted = {}
                for one in standing:
                    if one.observed:
                        object_id, title = one.object_id, one.title
                    else:
                        object_id = self.simtraffic.object_id(one.callsign)
                        title = self.simtraffic.title_of(one.callsign)
                    if object_id:
                        wanted[object_id] = (title, one.callsign,
                                             roles.get(one.callsign, set()))
                self.simdoors.sync(wanted, now)
        except Exception:
            # Once at INFO, because a pass that raises every tick looks,
            # from the apron, exactly like one that is not running.
            if not self._handling_raised:
                self._handling_raised = True
                log.info("the ground handling raised; it is being retried "
                         "every tick", exc_info=True)
            else:
                log.debug("the ground handling raised", exc_info=True)

    def _say_observed(self) -> None:
        """Say once that the simulator's own traffic is being worked.

        Only when the count changes by enough to be news. A pilot who has
        started FSLTL wants to know the radio has noticed it -- "I have a
        hundred aeroplanes out there and the controller is talking to none of
        them" is otherwise a question with no answer on screen -- and a line
        every time an aeroplane taxis out of range is not news.
        """
        # Only the simulator's own aeroplanes. Live ADS-B flights are put
        # through the same observed list so they can be worked, but calling
        # them simulator traffic is wrong -- and in a no-sim session there is
        # no simulator for them to have come from at all.
        count = sum(1 for flight in self.traffic.flights
                    if flight.observed and flight.source != "live")
        if count == self._observed_said:
            return
        if count and abs(count - self._observed_said) < 3 and self._observed_said:
            return
        self._observed_said = count
        if not count:
            return
        self.emit("info",
                  f"Working {count} aircraft from the simulator's own traffic.",
                  key="log.traffic_observed", count=str(count))

    # Nobody waits forever. A transmission still queued this long after it fell
    # due has been overtaken by the flight it belongs to, and saying it now
    # would be worse than not saying it.
    TRAFFIC_STALE_S = 25.0

    # How long an exchange is remembered once something has been decided about
    # it. Its halves reach this queue separately, as each falls due, so the
    # decision about the first has to still be here when the last arrives --
    # and the last of a three-part exchange is queued about six seconds after
    # the first, so a minute and a half is generous rather than tight.
    EXCHANGE_MEMORY_S = 90.0

    def _exchange_heard(self, mark: int, heard: bool, now: float) -> None:
        """Remember what was decided about an exchange, and forget old ones."""
        if not mark:
            return
        with traffic_lock(self):
            self._exchanges[mark] = (heard, now)
            if len(self._exchanges) > 64:
                self._exchanges = {
                    key: value for key, value in self._exchanges.items()
                    if now - value[1] < self.EXCHANGE_MEMORY_S
                }

    # The chance a flight's first call goes unanswered while the frequency
    # is busy with somebody else's exchange -- never when it is not, because
    # then there was nobody to be talking over. Half of them was a frequency
    # that sounded broken rather than busy. UNVERIFIED: 12% is a figure
    # chosen, not measured.
    MISSED_FIRST_CALL = 0.12

    def _congested(self, station: Station, parsed) -> bool:
        """Whether an exchange between the controller and another aeroplane
        is half said on this frequency: its opening heard
        (``_exchanges``), and the rest still to come -- in this queue, or
        still in the traffic's own schedule, where a readback waits until it
        falls due. Reading only this queue ended the wait in the gap before
        the readback. Never for a distress or urgency call, which is
        answered whatever else is going on."""
        if not self.config.immersion.controller.congestion:
            return False
        if parsed.intent in (Intent.EMERGENCY, Intent.URGENCY,
                             Intent.MINIMUM_FUEL):
            return False
        with traffic_lock(self):
            to_come = list(self._traffic_queue)
            if self.traffic is not None:
                to_come += self.traffic.pending
            for call in to_come:
                if not self._on_this_channel(call, station):
                    continue
                decided = self._exchanges.get(call.exchange)
                if decided is not None and decided[0]:
                    return True
        return False

    def _first_call_missed(self, session: FlightSession, station: Station) -> bool:
        """Whether this first call goes unanswered, decided once per flight
        and station and seeded from both, so the same flight is treated the
        same way every time it is replayed. The next call is answered."""
        key = station_key(station)
        missed_set = getattr(session, "first_call_missed", None)
        if isinstance(missed_set, set):
            if key in missed_set:
                return False
        elif missed_set == key:
            return False
        seed = hashlib.sha256(
            f"{session.aircraft.callsign.written}|{key}".encode()).digest()
        missed = seed[0] / 256.0 < self.MISSED_FIRST_CALL
        decision("congestion", station=station.callsign,
                 said="nothing" if missed else "answered", why="first call")
        if missed:
            if isinstance(missed_set, set):
                missed_set.add(key)
            else:
                session.first_call_missed = key
        return missed

    def _say_held_reply(self, now: float) -> bool:
        """The answer held behind somebody else's exchange, once it is over.
        True when it went out."""
        text_lock = getattr(self, "_text_lock", None)
        if text_lock is not None:
            with text_lock:
                return self._say_held_reply_locked(now)
        return self._say_held_reply_locked(now)

    def _say_held_reply_locked(self, now: float) -> bool:
        held = self._held_reply
        if held is None:
            return False
        reply, station, spoken, since = held
        if self.station is None or station_key(self.station) != station_key(station):
            self._held_reply = None
            return False
        # The exchange is over when its last half has been said, not when it
        # has been taken off the queue to be said: so not while the radio is
        # still carrying it, nor in the breath the queue leaves after one.
        if (self._congested(station, ParsedIntent()) or not self.quiet_enough()
                or now < self._frequency_clear_at):
            return False
        self._held_reply = None
        session = self.session
        if reply.instruction is not None:
            # Issued now, so the readback is chased and CPDLC uplinked only
            # once the pilot actually hears it.
            reply.instruction.issued_at = time.monotonic()
            if session is not None:
                session.remember(reply.instruction)
            if getattr(self, "crew", None) is not None and hasattr(self.crew, "confirm"):
                self.crew.confirm(reply.instruction)
        if reply.handoff_to is not None and session is not None:
            session.handoff_pending = reply.handoff_to
            session.handoff_offered_at = time.monotonic()
        decision("congestion", station=station.callsign, said="answered_after",
                 waited_s=round(now - since, 1))
        datalink = reply.instruction is not None \
            and reply.instruction.delivery == "cpdlc"
        self.emit("cpdlc" if datalink else "atc", reply.text, station.callsign)
        if session is not None:
            session.note("atc", as_written(reply.text))
        RADIO.write("atc", text=reply.text, language=spoken,
                    station=station.callsign, frequency=round(station.mhz, 3),
                    instruction=(reply.instruction.kind
                                 if reply.instruction is not None else ""),
                    held=True)
        if not datalink:
            self.speak(reply.text, station, language=spoken)
        if reply.ground == "pushback":
            # The approval that waited out the congestion is still the one
            # that calls the tug -- and the one the first officer reads as
            # answered, so it is never asked for again.
            if session is not None and session.phase in (
                    Phase.PREFLIGHT, Phase.CLEARED):
                session.phase = Phase.PUSHBACK
            self._start_pushback()
        self._frequency_clear_at = now + 0.6
        return True

    def _speak_from_the_queue(self, station: Station, now: float) -> None:
        """Put the next queued transmission on the air, if the air is free.

        Not while a person is working it. The invented traffic is this
        program's, and playing it over a real controller's frequency would put
        aeroplanes on their radio that they cannot see and did not clear.
        """
        if self.stand_down:
            return
        # An answer the pilot was told to stand by for goes before anything
        # new from the traffic.
        if self._say_held_reply(now):
            return

        # Anything that belongs to a frequency the pilot has since left is
        # dropped, and so is anything that has waited too long -- but by the
        # exchange rather than by the transmission. A call, its clearance and
        # its readback go stale one after another, so a busy frequency used to
        # bin the aeroplane's call and then say the controller's answer to it,
        # or say the call and bin the answer. Either way the frequency sounded
        # like it was losing transmissions, which it was.
        #
        # So: an exchange that has been started is always finished, and one
        # that has gone stale before a word of it was said is dropped whole.
        with traffic_lock(self):
            if not self._traffic_queue:
                return
            is_closed = self.brain.closed(station)
            keep: list = []
            for call in self._traffic_queue:
                # A closed position has no controller for the traffic to talk
                # to either, so its frequency carries nobody's half of an
                # exchange.
                if not self._on_this_channel(call, station) or is_closed:
                    continue
                decided = self._exchanges.get(call.exchange)
                if decided is not None and not decided[0]:
                    continue                # its opening was never heard
                if decided is not None or now - call.at < self.TRAFFIC_STALE_S:
                    keep.append(call)
                    continue
                # Stale, and nothing of it has been said. The whole exchange
                # goes, including the halves not yet in this queue.
                self._exchange_heard(call.exchange, False, now)
            self._traffic_queue = [
                call for call in keep
                if not (call.exchange in self._exchanges
                        and not self._exchanges[call.exchange][0])
            ]
            if not self._traffic_queue:
                return

            # A go-around does not queue behind two taxi instructions. It is
            # the one thing a tower says that the rest of the frequency waits
            # for, and the aeroplane is already climbing away while it is said.
            self._traffic_queue.sort(key=lambda call: not call.urgent)

            # Never on top of the user, the controller answering the user, the
            # cabin, or queued TTS renders piling up on CPU. Non-urgent AI
            # chatter also defers while the pilot owes a readback.
            if (not self.quiet_enough() or now < self._frequency_clear_at
                    or int(getattr(self, "_traffic_renders", 0) or 0) > 0
                    or int(getattr(self, "_radio_renders", 0) or 0) > 0):
                return
            head = self._traffic_queue[0]
            if (not head.urgent and self.session is not None
                    and self.session.pending is not None
                    and self.session.pending.readback_required
                    and not self.session.pending.read_back):
                return

            call = self._traffic_queue.pop(0)
            # From here the rest of this exchange is heard however long the
            # frequency stays busy: half an exchange is the thing being fixed.
            self._exchange_heard(call.exchange, True, now)
        self._speak_traffic(call, station)
        # Long enough for the transmission to finish before the next one
        # starts, which the player being busy also enforces.
        self._frequency_clear_at = now + 0.6

    @staticmethod
    def _on_this_channel(call, station: Station) -> bool:
        """Whether a queued call is heard on the station tuned: by channel
        where the call knows its own (Ground and Tower on one frequency are
        one frequency), else by position."""
        if getattr(call, "mhz", 0.0) and station.mhz:
            return same_channel(call.mhz, station.mhz, 0)
        return call.position == station.position

    def _speak_traffic(self, call, station: Station) -> None:
        """Put one AI transmission on the air.

        A controller line is spoken by the controller the user is already
        talking to -- same facility, same position, so the same voice. A pilot
        line gets a voice of its own, keyed on the callsign, and drawn from the
        accent pool of the operator's own country: an Air France crew at
        Frankfurt still sounds French.
        """
        self.emit("traffic", call.text, call.speaker)
        RADIO.write(
            "traffic", text=call.text, language=call.language,
            speaker=call.speaker, from_pilot=call.from_pilot,
            station=station.callsign, frequency=round(station.mhz, 3),
            flight=call.flight.written if call.flight else "",
            rules=("IFR" if call.flight and call.flight.ifr else "VFR"),
            phase=call.flight.phase if call.flight else "",
        )
        if call.from_pilot and call.flight is not None:
            operator = call.flight.operator
            home = (operator.home[0] if operator and operator.home
                    else station.ident)
            args = dict(facility=call.flight.written, position="PILOT",
                        ident=home, language=call.language,
                        distance_nm=6.0,
                        altitude_ft=call.flight.altitude_ft)
        else:
            args = dict(facility=station.facility or station.ident,
                        position=station.position, ident=station.ident,
                        language=call.language,
                        distance_nm=station.distance_nm,
                        altitude_ft=self.state.altitude_ft)
        spoken = self.spoken_form(call.text)
        radio_fx = self.config.audio.radio_effects
        # Same lane, same priority as a real transmission: the frequency is
        # what these aeroplanes are heard on, and the cabin yields to it the
        # moment it is asked for rather than once it can be heard.
        _traffic_render_count(self, 1)
        try:
            self.synth.render_soon(
                lambda: self.synth.speak(spoken, radio=radio_fx, **args),
                on_done=lambda tr, err: self._traffic_spoken(tr, err, call),
                priority=0)
        except Exception:
            _traffic_render_count(self, -1)
            log.debug("traffic render submission failed", exc_info=True)

    def _traffic_spoken(self, transmission, error, call) -> None:
        """An AI transmission back from the lane: put it on the player."""
        _traffic_render_count(self, -1)
        if error is not None:
            log.debug("traffic synthesis failed", exc_info=error)
            return
        if transmission is None:
            return
        self.player.play(transmission.audio, transmission.sample_rate,
                         label=call.speaker)

    def _follow_region(self, state: AircraftState) -> None:
        """Keep the language set in step with where the aeroplane is."""
        if not state.has_position:
            return
        now = time.monotonic()
        if now - self._last_region_check < 20.0:
            return
        self._last_region_check = now
        airport = self.navdb.nearest_airport(
            state.latitude, state.longitude, max_nm=250.0, min_rank=1
        )
        if airport is not None:
            self.follow_languages(airport.ident)

