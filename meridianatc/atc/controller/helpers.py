from __future__ import annotations

from ..local_time import sim_epoch
from ._shared import (
    DEFAULT_TRANSITION_FT,
    DEPARTING_WITHIN_NM,
    FlightSession,
    Instruction,
    Phase,
    Reply,
    Station,
    _degrees_said,
    _side_said,
    _similar,
    bearing_deg,
    decision,
    flowmod,
    language_of,
    math,
    normalize_runway,
    re,
    station_key,
    time,
    transition_altitude,
)


class HelpersMixin:
    # ------------------------------------------------------------------
    # helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _station_name(station: Station, phraseology, short: bool = False) -> str:
        """A station's callup name in the language currently being spoken."""
        if station is None:
            return ""
        return station.callsign_in(language_of(phraseology), short=short)

    def _planned_sid(self, airport, weather) -> str:
        """The plan's SID, while the runway it was planned for is in use."""
        planned = self.plan_runways.get(getattr(airport, "ident", ""), {})
        sid = planned.get("sid", "")
        if not sid or weather is None:
            return ""
        runway = planned.get("departing", "")
        if runway and self._departure_runway(airport, weather) != runway:
            return ""
        return sid

    def _planned(self, airport, weather, which: str) -> str:
        """The plan's runway at this field, if the wind leaves it usable."""
        planned = self.plan_runways.get(getattr(airport, "ident", ""), {})
        runway = planned.get(which, "")
        if not runway or weather is None:
            return ""
        if not self.navdb.runway_within_limits(
                airport.ident, runway, weather.wind_dir, weather.wind_kt,
                gust_kt=weather.gust_kt, variable=weather.variable):
            return ""
        return runway

    def _flow_ends(self, airport, weather, *, departing: bool) -> list:
        """Every end the scenery flow works in this direction, in order.

        X-Plane's apt.dat runway-in-use rules are the airport's own "which
        runway when": where one passes it outranks a wind guess, which is
        all the fallback ever was. Empty under MSFS -- its facility data
        carries no flows -- or where no flow applies.
        """
        try:
            layout = self._layout_for(airport.ident)
        except Exception:
            layout = None
        flow = flowmod.pick_flow(getattr(layout, "flows", None), weather)
        if flow is None:
            return []
        return [normalize_runway(end) for end in flow.ends(departing) if end]

    def _flow_runway(self, airport, weather, *, departing: bool) -> str:
        """The scenery flow's first end for the direction, or ""."""
        ends = self._flow_ends(airport, weather, departing=departing)
        return ends[0] if ends else ""

    def _record_runway_change(self, airport, weather, departing: bool,
                              was: str, now: str) -> None:
        """A runway-in-use flip, logged and queued for the tower to say.

        The landing direction is the one announced; a departure-only
        change (a preferential system) is announced when it is the only
        one.
        """
        decision("runway_change", airport=airport.ident,
                 departing=departing, was=was, now=now,
                 wind_dir=round(float(getattr(weather, "wind_dir", 0.0) or 0.0)),
                 wind_kt=round(float(getattr(weather, "wind_kt", 0.0) or 0.0)),
                 gust_kt=round(float(getattr(weather, "gust_kt", 0.0) or 0.0)) or None,
                 variable=bool(getattr(weather, "variable", False)),
                 weather=getattr(weather, "source", "") or None)
        # Keep the two directions' records separately: a split-runway field
        # (landing 27R, departing 27L) can change both, and a departure-only
        # change must not overwrite the landing runway the watch announces.
        records = getattr(self, "runway_changes_by_direction", None)
        if records is None:
            records = {}
            self.runway_changes_by_direction = records
        records[(airport.ident, bool(departing))] = (was, now)
        if not departing:
            # The landing runway is the one the tower announces.
            self.runway_changes[airport.ident] = (was, now)
        elif ((airport.ident, False) not in records
              and (airport.ident not in self.runway_changes
                   or self.runway_changes[airport.ident][1] != now)):
            # No landing change recorded: a departure-only change is the
            # only one there is to announce, and later departure changes
            # replace it rather than being swallowed.
            self.runway_changes[airport.ident] = (was, now)


    def _ai_runway_choice(self, airport, weather, *, departing: bool,
                          baseline: str) -> str:
        """A bounded tactical runway choice, or the deterministic baseline.

        Planned and preferential-flow runways never reach this method. The
        candidates are only runway ends the current wind leaves inside the
        same deterministic limits the baseline logic uses; the model may
        choose among them, it may not invent one. Results are cached per
        baseline because runway-in-use is a stable operational decision, not
        a per-transmission coincidence.
        """
        gateway = getattr(self, "decision_gateway", None)
        if gateway is None or not baseline or airport is None:
            return baseline
        try:
            cache = getattr(self, "_ai_runway_cache", None)
            if cache is None:
                cache = self._ai_runway_cache = {}
            key = (airport.ident, bool(departing), baseline)
            if key in cache:
                cached = cache[key]
                if self.navdb.runway_within_limits(
                        airport.ident, cached, weather.wind_dir,
                        weather.wind_kt, gust_kt=weather.gust_kt,
                        variable=weather.variable):
                    return cached
                cache.pop(key, None)
            candidates = []
            seen = set()
            baseline_pair = set()
            for rw in self.navdb.runways(airport.ident):
                ends = {normalize_runway(rw.le_ident),
                        normalize_runway(rw.he_ident)}
                if baseline in ends:
                    baseline_pair = ends
                    break
            for rw in self.navdb.runways(airport.ident):
                for end, heading, _lat, _lon in rw.ends():
                    name = normalize_runway(end)
                    if not name or name in seen or heading is None:
                        continue
                    # A reversal of the same strip is a runway-change
                    # operation requiring coordination this scope does not
                    # own. Parallel or crossing wind-legal runways may be
                    # compared; the reciprocal end may not be selected.
                    if name != baseline and name in baseline_pair:
                        continue
                    if not self.navdb.runway_within_limits(
                            airport.ident, name, weather.wind_dir,
                            weather.wind_kt, gust_kt=weather.gust_kt,
                            variable=weather.variable):
                        continue
                    seen.add(name)
                    candidates.append({
                        "id": name,
                        "label": f"use runway {name}",
                        "speed_kt": float(weather.wind_kt or 0.0),
                        "max_speed_kt": 999.0,
                    })
            if len(candidates) < 2 or baseline not in seen:
                cache[key] = baseline
                return baseline
            from ..decisioning import select_candidate
            picked = select_candidate(
                gateway,
                "atc.runway_selection",
                "Which legal runway end should be the runway in use?",
                {"airport": airport.ident,
                 "departing": bool(departing),
                 "wind_dir": round(float(weather.wind_dir or 0.0), 1),
                 "wind_kt": round(float(weather.wind_kt or 0.0), 1),
                 "gust_kt": round(float(weather.gust_kt or 0.0), 1),
                 "baseline": baseline},
                candidates, baseline,
                f"atc.runway:{airport.ident}:{departing}:{baseline}",
                state_version=(int(float(weather.wind_dir or 0.0) / 10) * 100
                               + int(float(weather.wind_kt or 0.0))),
                timeout_s=0.5)
            picked = picked if picked in seen else baseline
            cache[key] = picked
            return picked
        except Exception:
            return baseline

    def _departure_runway(self, airport, weather) -> str:
        if airport is None:
            return "01"
        return self._runway_in_use(airport, weather, departing=True)

    def _arrival_runway(self, airport, weather, *, allow_ai: bool = True) -> str:
        if airport is None:
            return "01"
        return self._runway_in_use(airport, weather, departing=False,
                                   allow_ai=allow_ai)

    def _runway_in_use(self, airport, weather, *, departing: bool,
                       allow_ai: bool = True) -> str:
        """The one runway-in-use decision every position at the field works.

        There is exactly one answer per field and direction, and this is the
        only place it is made: the plan's where the operator planned one the
        airport is working, the scenery flow's where the airport's own data
        says which runway the weather works, the wind's where neither speaks.
        Every consumer --
        clearance, ground, tower, the traffic field, the ATIS -- reads this
        or what was read from it, so the whole field hears one runway.

        Whichever layer answered, the answer is then KEPT: a tower does not
        flip its runway on a gust, a late-loading scenery file, or a METAR
        blip. The runway in use stands while the passing flow still works it,
        or -- where no flow passes -- while the wind leaves it usable (a
        tailwind of 5 kt or less, gusts included: FAA JO 7110.65 3-5-1
        works the calm-wind runway below 5 kt of wind and the most aligned
        one at or over it, and 3-5-3 has tailwind and crosswind take
        precedence over capacity). It changes only when neither holds, and every
        change is recorded for the tower to announce.
        """
        key = (airport.ident, departing)
        current = normalize_runway(self.runway_in_use.get(key) or "")
        flow_ends = self._flow_ends(airport, weather, departing=departing)
        planned = self._planned(airport, weather,
                                "departing" if departing else "landing")
        operating = []
        if weather is not None:
            # A filed runway is authority only where the airport is actually
            # working it. At a preferential-runway field the curated
            # real-world configuration is that authority: Barcelona does not
            # open 24R for an ordinary departure merely because the flight
            # plan was built around it, while simultaneous ends (San
            # Francisco's 01L/01R) remain interchangeable because both are
            # operated. It also outranks the scenery's generic wind rule,
            # which knows the pavement but not the published noise
            # configuration.
            try:
                best = self.navdb.best_runway(
                    airport.ident, weather.wind_dir, weather.wind_kt,
                    departing=departing, variable=weather.variable,
                    gust_kt=weather.gust_kt)
                if best and self.navdb._preference(airport.ident, departing):
                    operating = [normalize_runway(end) for end in
                                 self.navdb.active_runways(
                                     airport.ident, best[0], departing,
                                     parallels=False)]
            except Exception:
                operating = []
        if not operating:
            operating = list(flow_ends)
        if planned and (not operating or planned in operating):
            if current and current != planned:
                self._record_runway_change(airport, weather, departing,
                                           current, planned)
            self.runway_in_use[key] = planned
            return planned

        if current:
            if operating:
                if current in operating:
                    # Stable within what the field's own flow or published
                    # preferential configuration works: the answer the first
                    # selection gave is one the weather still authorises.
                    return current
            elif weather is None or self._within_limits(
                    airport, current, weather):
                # No flow speaks for this direction: the wind's hysteresis
                # is the whole of the law.
                return current

        picked = ""
        if flow_ends:
            picked = flow_ends[0]
        elif weather is not None:
            best = self.navdb.best_runway(
                airport.ident, weather.wind_dir, weather.wind_kt,
                departing=departing,
                variable=weather.variable, gust_kt=weather.gust_kt)
            picked = best[0] if best else ""
        if not picked:
            picked = current or "01"
        if not current and not flow_ends and allow_ai \
                and self.realism.runway_change:
            # The bounded tactical choice is a first-selection refinement of
            # a wind answer only; the plan's and the flow's runways are the
            # airport's own and are not the model's to second-guess.
            picked = self._ai_runway_choice(airport, weather,
                                            departing=departing,
                                            baseline=picked)
        if current and picked != current:
            self._record_runway_change(airport, weather, departing,
                                       current, picked)
        self.runway_in_use[key] = picked
        return picked

    def _within_limits(self, airport, runway: str, weather) -> bool:
        """Whether the wind leaves the runway usable, gusts included."""
        try:
            return bool(self.navdb.runway_within_limits(
                airport.ident, runway, weather.wind_dir, weather.wind_kt,
                gust_kt=weather.gust_kt, variable=weather.variable))
        except Exception:
            return False

    def _wind_runway(self, airport, weather, *, departing: bool) -> str:
        """The unified runway-in-use answer, under its old name.

        Kept for the callers and the tests that ask for the wind's runway:
        the answer is the same single decision every position now works.
        """
        return self._runway_in_use(airport, weather, departing=departing)

    @classmethod
    def _departing(cls, session, state) -> bool:
        """Whether a flight is outbound from where it took off.

        The phase says so, or the aeroplane is still near the field it
        left and is not an arrival back at it.
        """
        if session.phase.outbound:
            return True
        if session.phase in (Phase.DESCENT, Phase.APPROACH, Phase.LANDING):
            return False
        origin = session.departure
        if origin is None or state is None or not getattr(state, "has_position", False):
            return False
        return state.distance_to(origin.lat, origin.lon) <= DEPARTING_WITHIN_NM

    @classmethod
    def _transition_altitude(cls, airport) -> int:
        """Where altitudes become flight levels.

        The table moved to :mod:`meridianatc.navdata.db`, beside the dialect and
        the registration prefix, because the controller was not the only thing
        that needed it. The other aeroplanes on the frequency say their own
        levels, and they were reading every one of them against eighteen
        thousand feet -- so a controller over London issued a flight level and
        the aircraft read it back in thousands of feet.
        """
        if airport is None:
            return DEFAULT_TRANSITION_FT
        return transition_altitude(airport.ident)

    @staticmethod
    def _default_cruise(session: FlightSession) -> float:
        """A plausible cruise level clamped to aircraft ceiling and route length."""
        from ...navdata.build import haversine_nm
        from ..perftable import clamp_cruise_altitude

        route_nm = 0.0
        if session.departure is not None and session.destination is not None:
            route_nm = haversine_nm(
                session.departure.lat, session.departure.lon,
                session.destination.lat, session.destination.lon)
        return clamp_cruise_altitude(
            session.cruise_altitude_ft,
            type_code=session.aircraft.type_code,
            profile=session.profile,
            route_nm=route_nm,
            wake=session.aircraft.wake,
        )

    def _valid_level(self, feet: float, state, airport, upward: bool) -> float:
        """The nearest level an aeroplane can be cleared to, above or below.

        Whole thousands; and above the transition, the semicircular rule on
        the magnetic track (ICAO Annex 2 Appendix 3, 14 CFR 91.179): 000-179
        odd, 180-359 even, and above FL410 the RVSM steps of four thousand
        (odd 410, 450...; even 430, 470...). "Request climb" at 17,143 ft
        used to give flight level two one one.
        """
        transition = self._transition_altitude(airport)
        if feet <= transition:
            step = 1000.0
            base = 0.0
        else:
            from ...navdata.magvar import to_magnetic, variation
            from ..final import course_over_ground

            track = course_over_ground(state) if state is not None else None
            if track is not None and getattr(state, "has_position", False):
                track = to_magnetic(track, variation(state.latitude, state.longitude))
            east = track is None or track < 180.0
            if east:
                if feet > 41000.0:
                    step, base = 4000.0, 41000.0
                else:
                    step, base = 2000.0, 1000.0
            else:
                if feet >= 43000.0:
                    step, base = 4000.0, 43000.0
                elif feet > 40000.0:
                    return 43000.0 if upward else 40000.0
                else:
                    step, base = 2000.0, 0.0
        if upward:
            level = math.ceil((feet - base) / step) * step + base
        else:
            level = math.floor((feet - base) / step) * step + base
        return float(level)

    def _centre_step_valid(self, session, station, state, here_ft: float,
                           assigned_ft: float, cruise_ft: float) -> float:
        """The centre's habitual intermediate step, valid for the track.

        The table in ``climb.centre_step`` is a height band, not permission
        to use the wrong parity: an eastbound flight must not be cleared to
        FL260 merely because that is the centre's usual figure. The filed
        cruise itself remains the final answer even when its parity is the
        filed/approved exception.
        """
        from ..climb import centre_step

        step = float(centre_step(station.callsign, here_ft, assigned_ft,
                                 cruise_ft))
        cruise = float(cruise_ft or 0.0)
        if not step or not cruise or step >= cruise:
            return step
        airport = session.departure or self.navdb.airport(station.ident)
        valid = self._valid_level(step, state, airport, upward=True)
        return float(min(valid, cruise))

    def _next_level_up(self, session, state) -> float:
        """The next level up, valid for the direction, never below where the
        aeroplane is, and the filed/clamped cruise level at most."""
        from ..perftable import clamp_cruise_altitude

        current = getattr(state, "altitude_ft", 0.0) or session.assigned_altitude_ft
        target = clamp_cruise_altitude(
            session.cruise_altitude_ft or self._default_cruise(session),
            type_code=session.aircraft.type_code,
            profile=session.profile,
            wake=session.aircraft.wake,
        )
        # Steps as a controller gives them: two thousand below the flight
        # levels, then RVSM's thousand-foot steps in the flight levels.
        step = 2000 if current < 18000 else 1000
        airport = self.navdb.airport(getattr(session.departure, "ident", "") or "") \
            if session.departure else None
        wanted = max(current + step, 3000.0)
        level = self._valid_level(wanted, state, airport, upward=True)
        # Inside the band near the top the filed level is the answer, valid
        # for the direction or not: it is what was filed and approved.
        if level >= target:
            return float(target)
        return level

    def _next_level_down(self, session, state) -> float:
        """The next level down, rounded to a usable altitude.

        Descents are issued in the steps a controller actually uses -- large
        ones in the flight levels, smaller ones below -- and never to a level
        the aircraft is already at or beneath.
        """
        current = getattr(state, "altitude_ft", 0.0) or session.assigned_altitude_ft
        if current <= 0:
            return 10000.0
        step = 8000 if current > 24000 else 3000
        target = current - step
        # A level, not a number: whole, and valid for the direction above
        # the transition.
        airport = session.destination or session.departure
        level = self._valid_level(min(target, current - 1000), state, airport,
                                  upward=False)
        return float(max(3000, level))

    # A step climb is refused for an aeroplane this close laterally that sits
    # between the level the flight is leaving and the one it asked for, or
    # inside the vertical buffer above that one: 1,000 ft through the RVSM
    # band (FL290 to FL410 inclusive, FAA 7110.65 2-1-27 / ICAO Doc 9574)
    # and 2,000 ft above it. The lateral figure is a judgment, not a
    # citation: real controllers judge it off the closure, and ten miles is
    # what two airliners closing head-on cover in under a minute.
    STEP_CLIMB_TRAFFIC_NM = 10.0
    STEP_CLIMB_CLOSING_NM = 15.0

    def _climb_block_info(self, state, target_ft: float):
        """Return ``(contact, limit_nm)`` blocking a climb to ``target_ft``."""
        if state is None or not getattr(state, "has_position", False):
            return None, float(self.STEP_CLIMB_TRAFFIC_NM)
        current = float(getattr(state, "altitude_ft", 0.0) or 0.0)
        own_gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
        raw_own_trk = getattr(state, "track_true", None)
        own_trk = None if raw_own_trk is None else float(raw_own_trk)
        nearest = None
        # RVSM 1,000 ft separation ends at FL410 inclusive; traffic above
        # FL410 requires 2,000 ft vertical separation even when climbing TO FL410.
        vertical_buffer = 1000.0 if target_ft < 41000.0 else 2000.0
        for contact in self.contacts():
            if contact.on_ground:
                continue
            c_alt = float(contact.altitude_ft)
            c_vs = float(
                getattr(contact, "vertical_rate_fpm", None)
                if getattr(contact, "vertical_rate_fpm", None) is not None
                else (getattr(contact, "vertical_speed_fpm", 0.0) or 0.0)
            )
            in_band = current + 500.0 < c_alt < target_ft + vertical_buffer
            # Also catch traffic vertically converging into the climb layer
            # within ~1-2 minutes.
            converging = (
                (target_ft + vertical_buffer <= c_alt <= target_ft + vertical_buffer + 2000.0
                 and c_vs < -500.0)
                or (current - 1500.0 <= c_alt <= current + 500.0
                    and c_vs > 500.0)
            )
            if not (in_band or converging):
                continue
            miles = state.distance_to(contact.latitude, contact.longitude)
            limit_nm = float(self.STEP_CLIMB_TRAFFIC_NM)
            c_gs = float(getattr(contact, "ground_speed_kt", 0.0) or 0.0)
            raw_c_trk = getattr(contact, "track_true", None)
            if raw_c_trk is None:
                raw_c_trk = getattr(contact, "heading", None)
            if (own_gs > 100.0 and c_gs > 100.0 and own_trk is not None
                    and raw_c_trk is not None and hasattr(state, "bearing_to")):
                try:
                    c_trk = float(raw_c_trk)
                    los_rad = math.radians(float(state.bearing_to(
                        contact.latitude, contact.longitude)))
                    own_proj = own_gs * math.cos(math.radians(own_trk) - los_rad)
                    c_proj = c_gs * math.cos(math.radians(c_trk) - los_rad)
                    closing_kt = own_proj - c_proj
                    if closing_kt > 600.0:
                        limit_nm = max(
                            limit_nm,
                            float(getattr(self, "STEP_CLIMB_CLOSING_NM", 15.0)),
                        )
                except Exception:
                    pass
            if miles > limit_nm:
                continue
            if nearest is None or miles < nearest[0]:
                nearest = (miles, contact, limit_nm)
        if nearest is None:
            return None, float(self.STEP_CLIMB_TRAFFIC_NM)
        return nearest[1], nearest[2]

    def _climb_blocked_by(self, state, target_ft: float):
        """The contact a climb to ``target_ft`` would go through, or None."""
        contact, _limit = HelpersMixin._climb_block_info(self, state, target_ft)
        return contact

    # A request for descent this long or more before it is due gets "expect
    # lower"; nearer, the descent itself (after LocalTC: 15 minutes).
    DESCENT_ASK_MIN = 15.0
    # The speed limit below 10,000 ft (14 CFR 91.117(a), SERA.6001).
    SPEED_LIMIT_KT = 250
    SPEED_LIMIT_BELOW_FT = 10000.0

    def _answer_speed(self, parsed, session, station, p, state) -> Reply:
        """A requested speed, or the pilot's own speed.

        A numeric request is issued as a speed restriction and stored on the
        session; above the 10,000 ft limit it is refused below it. A request
        for own speed / no restriction lifts only a restriction the controller
        had given -- and never lifts the regulatory 250 kt limit below 10,000
        ft.
        """
        asked = int(parsed.get("speed_kt") or 0)
        altitude = float(getattr(state, "altitude_ft", 0.0) or 0.0)
        aircraft = session.aircraft
        if asked > 0:
            if altitude < self.SPEED_LIMIT_BELOW_FT \
                    and asked > self.SPEED_LIMIT_KT:
                decision("request", asked="speed", answer="unable",
                         why="speed limit", knots=asked)
                return Reply(p.unable_because(aircraft, "speed_limit"), station)
            current = float(
                getattr(state, "indicated_airspeed_kt", 0.0)
                or getattr(state, "ground_speed_kt", 0.0) or 0.0)
            reduce = bool(current and asked < current - 5.0)
            text = p.speed_restriction(aircraft, asked, maintain=not reduce)
            session.assigned_speed_kt = float(asked)
            session.speed_given = "requested"
            session.speed_lifted = False
            decision("request", asked="speed", answer="assigned",
                     knots=asked, maintain=not reduce)
            instruction = session.remember(Instruction(
                "speed", station_key(station), text, {"speed_kt": int(asked)}))
            return Reply(text, station, instruction=instruction)
        if altitude < self.SPEED_LIMIT_BELOW_FT:
            decision("request", asked="speed", answer="unable",
                     why="speed limit", knots=None)
            return Reply(p.unable_because(aircraft, "speed_limit"), station)
        destination = session.destination
        if (session.speed_given and not session.speed_lifted
                and self.arrivals is not None and destination is not None
                and state is not None and getattr(state, "has_position", False)
                and self.arrivals._traffic_ahead(
                    state, destination,
                    state.distance_to(destination.lat, destination.lon))):
            decision("request", asked="speed", answer="unable",
                     why="traffic ahead")
            return Reply(p.unable_because(aircraft, "traffic_ahead"), station)
        had_restriction = bool(
            session.speed_given or session.assigned_speed_kt)
        session.speed_lifted = had_restriction
        session.assigned_speed_kt = None
        decision("request", asked="speed", answer="no restriction",
                 knots=asked or None)
        return Reply(p.no_speed_restrictions(aircraft), station)

    def _answer_hold(self, session, station, p, state) -> Reply:
        """The hold itself, over the arrival's last fix, wherever the
        flight is; unable without a fix to hold over."""
        session.hold_requested = True
        destination = session.destination
        reply = None
        if self.arrivals is not None and destination is not None \
                and state is not None and getattr(state, "has_position", False):
            reply = self.arrivals._give_hold(
                session, station, state, destination, "requested",
                self.arrivals._arrivals_queued(state, destination), p,
                sim_epoch(), weather_for=getattr(self, "weather_for", None))
        if reply is None:
            session.hold_requested = False
            decision("request", asked="hold", answer="unable",
                     why="no holding fix")
            return Reply(p.unable_because(session.aircraft, "no_hold_fix"),
                         station)
        decision("request", asked="hold", answer="hold")
        return reply

    def _descent_asked_early(self, session, station, p, state) -> Reply | None:
        """"Request descent" before the descent is due: "expect lower in N
        minutes" well ahead of it, the descent itself nearer; None leaves
        the old answer (the descent is already under way, or no route)."""
        from ..arrival import FIRST_DESCENT_KEY

        destination = session.destination
        if (not self.realism.ifr_descent or self.arrivals is None
                or destination is None or FIRST_DESCENT_KEY in session.advisories
                or state is None or not getattr(state, "has_position", False)):
            return None
        speed = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
        if speed < 100.0:
            return None
        level = max(float(state.altitude_ft or 0.0),
                    float(session.assigned_altitude_ft or 0.0))
        to_run = state.distance_to(destination.lat, destination.lon)
        to_go, start, lead = self.arrivals._descent_point(
            destination, state, level, to_run, session)
        minutes = (to_go - start - lead) / speed * 60.0
        if minutes > self.DESCENT_ASK_MIN:
            decision("request", asked="descent", answer="expect lower",
                     minutes=round(minutes))
            text = p.expect_lower(session.aircraft, int(round(minutes)))
            return Reply(text, station, instruction=session.remember(
                Instruction("expect_lower", station_key(station), text, {},
                            readback_required=False)))
        decision("request", asked="descent", answer="the descent now",
                 minutes=round(minutes))
        return self.arrivals._first_descent(
            session, station, state, destination, to_run,
            getattr(self, "weather_for", None), p, force=True)

    def _airport_named(self, parsed):
        """An airport said by its ICAO code, written or in the alphabet."""
        from ..speech import _ALPHABET_REVERSE

        text = getattr(parsed, "text", "") or ""
        # Spelled first: "Lima India Romeo Alfa" is LIRA, and "Lima" on its
        # own is a word of the alphabet, not the code LIMA.
        words = re.findall(r"[a-z]+", text.lower())
        letters = [_ALPHABET_REVERSE.get(w, "") for w in words]
        for i in range(len(letters) - 3):
            group = letters[i:i + 4]
            if all(len(g) == 1 for g in group):
                found = self.navdb.airport("".join(group).upper())
                if found is not None:
                    return found
        # Then a code typed in capitals.
        for token in re.findall(r"\b[A-Z]{4}\b", text):
            found = self.navdb.airport(token)
            if found is not None:
                return found
        return None

    def _divert(self, parsed, session, station, p, state, back: bool) -> Reply:
        """Back to the field left, or on to the alternate (or the airport
        named): "cleared to (airport) via direct, maintain ...", and the
        arrival worked from here to there."""
        aircraft = session.aircraft
        if back:
            target = session.departure
        else:
            target = self._airport_named(parsed)
            alternate = getattr(self.route, "alternate", "") if self.route else ""
            if target is None and alternate:
                target = self.navdb.airport(alternate)
        if target is None:
            decision("request", asked="return" if back else "diversion",
                     answer="unable", why="no airport")
            return Reply(p.unable_because(aircraft, "no_alternate"), station)
        self._new_destination(session, target)
        if not session.ifr:
            decision("request", asked="return" if back else "diversion",
                     answer="cleared", to=target.ident, rules="vfr")
            text = (p.vfr_direct_to(aircraft, target.spoken)
                    if hasattr(p, "vfr_direct_to")
                    else p.vfr_altitude_discretion(aircraft))
            instruction = session.remember(Instruction(
                "diversion", station_key(station), text,
                {"airport": target.spoken}, required_items=set(),
                readback_required=False))
            return Reply(text, station, instruction=instruction)
        altitude = float(session.assigned_altitude_ft
                         or round(float(getattr(state, "altitude_ft", 0.0) or 0.0), -2))
        session.assigned_altitude_ft = altitude
        decision("request", asked="return" if back else "diversion",
                 answer="cleared", to=target.ident, altitude_ft=int(altitude))
        text = p.cleared_to_airport(
            aircraft, target.spoken, altitude,
            transition_altitude=self._transition_altitude(target))
        instruction = session.remember(Instruction(
            "diversion", station_key(station), text,
            {"altitude_ft": int(altitude), "airport": target.spoken},
            required_items={"altitude_ft"}))
        return Reply(text, station, instruction=instruction)

    @staticmethod
    def _new_destination(session, airport) -> None:
        """Everything the arrival kept about the old destination, dropped."""
        session.destination = airport
        if not session.phase.on_ground:
            # An arrival from here on, not a climb-out: departure must not
            # hand it to the centre as one.
            session.phase = Phase.DESCENT
        session.arrival_runway = ""
        session.approach_choice, session.approach_key = None, ()
        session.vector_leg, session.vector_side, session.vector_at = "", 0.0, 0.0
        session.hold, session.hold_requested = None, False
        session.star_join, session.descend_via = "", ""
        session.speed_given, session.speed_lifted = "", False
        session.assigned_speed_kt = None
        session.field_in_sight = False
        session.advisories = {key for key in session.advisories
                              if not key.startswith(("arrival:", "hold:"))
                              and key not in ("handoff:approach",
                                              "handoff:tower")}

    def _approve_deviation(self, parsed, session, station, p, state) -> Reply:
        """"Request deviation twenty degrees left for weather": approved,
        with the first route fix forty miles on to rejoin at (after
        LocalTC). The weather is the pilot's to see, so it is not refused;
        the off-route watch stands down until the flight is back on its
        route (atc/routing.py)."""
        from ..routing import rejoin_fix

        text_heard = parsed.normalized or ""
        heard_side = _side_said(text_heard)
        heard_degrees = _degrees_said(text_heard, getattr(parsed, "language", "en"))
        active = bool(getattr(session, "weather_deviation_at", 0.0)
                      and getattr(session, "deviating", ""))
        # A report such as "deviating right of course" carries no angle.
        # Zero is not an approval to fly the original course: preserve the
        # manoeuvre already being flown, or use the standard thirty-degree
        # deviation where the report is the first one heard.
        side = heard_side or getattr(session, "weather_deviation_side", "") \
            if active else heard_side
        degrees = int(heard_degrees or (
            getattr(session, "weather_deviation_degrees", 0) if active else 0)
            or 30)
        side = side or "left"
        fix = None
        if state is not None and getattr(state, "has_position", False):
            fix = rejoin_fix(self.route, self.route_progress, state)
            if fix is None and getattr(self.route, "fixes", None):
                # A short radar-vectors plan can have no en-route fix far
                # enough ahead to name. The rejoin instruction still must
                # exist: when able, direct the destination is the finite
                # clearance, not an open-ended heading off course.
                fix = self.route.fixes[-1]
        session.deviating = "approved"
        # The deviation approval is itself the lateral clearance now; an
        # older vector must not keep verifying against a heading the pilot
        # has been approved to leave.
        session.assigned_heading = None
        session.weather_deviation_side = side
        session.weather_deviation_degrees = degrees
        # The miles figure is not reliably spoken in the existing phraseology,
        # so the executable approval uses the angle as the control and a
        # conservative default corridor. A pilot may manoeuvre inside it, not
        # roam at will.
        miles = max(
            15, int(math.ceil(abs(float(degrees)) * 0.75 / 5.0) * 5))
        if active and not heard_degrees:
            miles = int(getattr(session, "weather_deviation_miles_nm", 0)
                        or miles)
        session.weather_deviation_miles_nm = miles
        session.weather_deviation_rejoin = (
            getattr(session, "weather_deviation_rejoin", "")
            if active and not heard_degrees else "") \
            or getattr(fix, "ident", "") or ""
        if not (active and not heard_degrees):
            session.weather_deviation_at = time.monotonic()
        current_course = float(
            getattr(state, "track_true", 0.0) or getattr(state, "heading_true", 0.0) or 0.0)
        # Re-clearing an active deviation continues the manoeuvre relative
        # to the original course. Resetting the reference to the present
        # deviation heading every five minutes makes the aircraft spiral:
        # each "60 right" approval is then sixty degrees farther right of
        # the last deviation rather than sixty degrees off the route.
        session.weather_deviation_course = (
            float(getattr(session, "weather_deviation_course", -1.0) or -1.0)
            if active else current_course)
        if session.weather_deviation_course < 0.0:
            session.weather_deviation_course = current_course
        session.weather_deviation_urgent = (
            bool(getattr(session, "weather_deviation_urgent", False))
            if active and not heard_degrees else False) \
            or "immediately" in text_heard.lower() \
            or "urgent" in text_heard.lower()
        session.establish(station)
        decision("route", event="deviation", station=station.callsign,
                 side=side or None, degrees=degrees or None,
                 rejoin=getattr(fix, "ident", None))
        text = p.deviation_approved(session.aircraft, degrees, side,
                                    getattr(fix, "ident", ""))
        values = {"fix": fix.ident} if fix is not None else {}
        instruction = session.remember(Instruction(
            "deviation", station_key(station), text, values,
            readback_required=False))
        return Reply(text, station, instruction=instruction)

    def _direct_on_the_plan(self, parsed, session, station, p, state) -> Reply:
        """A direct asked of a centre, with a flight plan loaded.

        Granted to a fix still ahead on the route; anything else is unable.
        Without the plan the controller matched the word against every
        navaid within 250 miles and cleared the flight to whichever sounded
        nearest, which over Vietnam was a beacon in China.
        """
        from ..final import course_over_ground

        aircraft = session.aircraft
        heard = (parsed.get("fix", "") or "").upper()
        best, score = None, 0.0
        for fix in self.plan_fixes:
            alike = max(_similar(heard, fix.ident),
                        _similar(heard, (fix.name or "").upper()))
            if alike > score:
                best, score = fix, alike
        if not heard or best is None or score < 0.6:
            decision("enroute_direct", station=station.callsign, fix=heard,
                     event="direct refused", granted=False,
                     reason=f"{heard} is not on the flight plan")
            if not heard:
                session.expected_fix = True
                return Reply(p.unable_unknown_fix(aircraft), station)
            return Reply(p.unable_direct(aircraft, heard), station)
        route = getattr(self, "route", None)
        index = -1
        if state is not None and getattr(state, "has_position", False):
            # "Behind" is a place on the plan, not an angle off the nose:
            # a flight deviated or tracking the wrong leg turns -- hard,
            # maybe past ninety degrees -- to the fix that is still ahead
            # in the route's order. The off-nose test is kept only where
            # the plan cannot order the fix at all.
            progress = (route.progress(state.latitude, state.longitude,
                                       float(getattr(
                                           state, "ground_speed_kt", 0.0)
                                           or 0.0),
                                       hint=getattr(
                                           session, "route_direct_index", -1))
                        if route is not None else None)
            if progress is not None:
                index = route.fix_index(best.ident, after=progress.leg)
            if progress is not None and index >= 0:
                behind = index < progress.leg
            else:
                track = course_over_ground(state)
                if track is None:
                    track = float(getattr(state, "heading_true", 0.0) or 0.0)
                bearing = bearing_deg(state.latitude, state.longitude,
                                      best.lat, best.lon)
                behind = abs(((bearing - track) + 540.0) % 360.0 - 180.0) > 90.0
            if behind:
                decision("enroute_direct", station=station.callsign,
                         fix=best.ident, event="direct refused", granted=False,
                         reason=f"{best.ident} is already behind the flight")
                return Reply(p.unable_direct(aircraft, best.ident), station)
        if state is not None and getattr(state, "has_position", False) \
                and getattr(self.realism, "protected_airspace", True):
            from ..routing import protected_path_conflict
            cruise = float(getattr(route, "cruise_ft", 0.0)
                           or getattr(state, "altitude_ft", 0.0) or 0.0)
            conflict = protected_path_conflict(
                self.navdb, state.latitude, state.longitude,
                best.lat, best.lon,
                float(getattr(state, "altitude_ft", 0.0) or cruise),
                float(getattr(best, "alt_ft", 0.0) or cruise))
            if conflict is not None:
                decision("enroute_direct", station=station.callsign,
                         fix=best.ident, event="direct refused", granted=False,
                         volume=getattr(conflict.volume, "name", ""),
                         cls=getattr(conflict.volume, "cls", ""),
                         reason="the direct path enters protected airspace")
                return Reply(p.unable_direct(aircraft, best.ident), station)
        decision("enroute_direct", station=station.callsign, fix=best.ident,
                 event="direct granted", granted=True,
                 reason=f"{best.ident} is ahead on the flight plan")
        # The clearance the pilot read back is the clearance flown: the
        # fix is stored where the FO's direct law watches for it, the
        # same field the controller's own shortcut writes -- a grant
        # that stayed only in the transcript was never flown.
        session.route_direct = best.ident
        # The index is a hint to route.fix_index, which works on the
        # route's own list: resolved there first, since plan_fixes and the
        # route do not number their fixes alike.
        if index < 0 and route is not None:
            index = route.fix_index(best.ident)
        session.route_direct_index = (index if index >= 0
                                      else self.plan_fixes.index(best))
        spoken = best.name if best.name and best.name.upper() != best.ident else ""
        text = p.direct_to(aircraft, best.ident, fix_spoken=spoken)
        instruction = session.remember(
            Instruction("direct", station_key(station), text,
                        {"fix": best.ident},
                        readback_required=False))
        return Reply(text, station, instruction=instruction)

    def _resolve_fix(self, heard: str, state) -> tuple[str, str]:
        """Match a mis-heard fix name against real navaids nearby.

        Recognition regularly turns CAMRN into "cammen". Rather than refusing,
        the heard word is matched against navaids in the area, which is what a
        controller does when a readback is close but not exact.
        """
        heard = (heard or "").upper()
        if not heard or state is None or not getattr(state, "has_position", False):
            return heard, ""

        candidates = self.navdb.nearest_navaids(
            state.latitude, state.longitude, limit=40, max_nm=150.0
        )
        best_ident, best_name, best_score = heard, "", 0.0
        for navaid, _d in candidates:
            ident = (navaid.get("ident") or "").upper()
            name = (navaid.get("name") or "")
            score = max(_similar(heard, ident), _similar(heard, name.upper()))
            if score > best_score:
                best_ident, best_name, best_score = ident, name, score
        if best_score >= 0.6:
            return best_ident, best_name
        # Nothing nearby it could be: refuse rather than clearing the
        # flight to a fix that exists nowhere we can point to -- the
        # clearance a controller cannot name a position for is "unable".
        return "", ""

    @staticmethod
    def _bearing_to(state, airport) -> tuple[int, float]:
        """Where a field is from the aircraft, as a clock position and a range.

        Zero and zero when the position or the heading is unknown, which reads
        as "no position given" and leaves the phrase without the clause.
        """
        if state is None or airport is None or not getattr(state, "has_position", False):
            return 0, 0.0
        # An explicit None: a heading of north is 0, and "or" took it for no
        # heading and read the magnetic one instead.
        heading = getattr(state, "heading_true", None)
        if heading is None:
            heading = getattr(state, "heading_magnetic", None)
        distance = state.distance_to(airport.lat, airport.lon)
        if heading is None:
            return 0, distance
        import math

        lat1 = math.radians(state.latitude)
        lat2 = math.radians(airport.lat)
        dlon = math.radians(airport.lon - state.longitude)
        y = math.sin(dlon) * math.cos(lat2)
        x = (math.cos(lat1) * math.sin(lat2)
             - math.sin(lat1) * math.cos(lat2) * math.cos(dlon))
        bearing = (math.degrees(math.atan2(y, x)) + 360.0) % 360.0
        relative = (bearing - float(heading) + 360.0) % 360.0
        oclock = int(round(relative / 30.0)) or 12
        return (oclock if oclock <= 12 else oclock - 12), distance

    @staticmethod
    def _distance_to(state, airport) -> float:
        """How far the aircraft is from a field, in nautical miles.

        Zero when either is unknown, which reads as "at the field" and keeps
        the no-simulator case working the way it always has.
        """
        if state is None or airport is None or not getattr(state, "has_position", False):
            return 0.0
        return state.distance_to(airport.lat, airport.lon)

    def _nearest_airport(self, state):
        if state is None or not getattr(state, "has_position", False):
            return None
        return self.navdb.nearest_airport(
            state.latitude, state.longitude, max_nm=60.0, min_rank=1
        )

    def _destination_tower(self, session, station) -> Station | None:
        target = session.destination
        if target is None:
            return None
        return self.controller_at(target.ident, "TWR",
                                  runway=session.arrival_runway)


# How far from the field it left a flight can still be a departure whatever
# the phase tracker says: the tracker calls it en route at ten thousand feet.
