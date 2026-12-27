from __future__ import annotations

from ..session import clear_going_around
from ._shared import (
    AutonomousPhase,
    contextlib,
    log,
    math,
    time,
)


class WeatherOpsMixin:
    # -- weather ---------------------------------------------------------------

    def _monitor_weather(self, state, now: float) -> None:
        """What the weather is doing, answered the way a crew answers it.

        Nothing is invented: the icing call is made on the cloud and the
        temperature the sim is rendering, the rough air on the wind the
        airframe is actually in, the wind limits on the same METAR the
        controllers quote. The departure and approach checks live at the
        decisions they gate; what is watched here is what the airframe is
        in, which is nobody's phase to own.
        """
        # An emergency already declared does not calm the air: the
        # windshear on the PAN PAN's diversion approach is still a
        # windshear.
        if not getattr(self, "_weather_reactions", True):
            return
        self._watch_icing(state, now)
        self._watch_turbulence(state, now)
        self._watch_density_altitude(state)
        self._watch_ifr_pickup(state, now)
        self._watch_enroute_convection(state, now)

    def _enroute_weather_cells(self, state):
        """Current enroute hazards: simulator-native where it exists, and
        explicit external convective evidence as the MSFS strategic fallback."""
        from ...weather.enroute import xplane_cells

        cells = []
        radar_points = getattr(getattr(self, "sim", None),
                               "weather_radar_points", None)
        if callable(radar_points):
            try:
                cells.extend(xplane_cells(
                    radar_points(), getattr(state, "altitude_ft", 0.0)))
            except Exception:
                log.debug("X-Plane weather-radar scan failed", exc_info=True)
        provider = getattr(self, "enroute_weather", None)
        if provider is not None and getattr(state, "has_position", False):
            provider.update(state.latitude, state.longitude,
                            getattr(state, "altitude_ft", 0.0))
            cells.extend(provider.cells())
        # Current-point evidence is an immediate corroborating override, not
        # a scan: hail or a published CB type is convective evidence, while
        # MSFS rain alone is not. On MSFS the heavy-rain rate has to agree
        # with a strong world-vertical draft before it is treated as a cell.
        from ...weather.enroute import HazardCell

        point_hail = float(getattr(state, "hail_ratio", 0.0) or 0.0) > 0.05
        point_cb = float(getattr(state, "cloud_type_max", 0.0) or 0.0) >= 2.6 \
            and (float(getattr(state, "turbulence_factor", 0.0) or 0.0) >= 4.0
                 or int(getattr(state, "ambient_precip_state", 0) or 0) > 0)
        msfs_convection = getattr(state, "source", "") == "simconnect" \
            and float(getattr(state, "ambient_precip_rate_mmh", 0.0) or 0.0) >= 4.0 \
            and abs(float(getattr(state, "ambient_wind_y_kt", 0.0) or 0.0)) >= 8.0
        if (point_hail or point_cb or msfs_convection) \
                and getattr(state, "has_position", False):
            reason = "hail/CB evidence at the aircraft" \
                if point_hail or point_cb else "heavy rain with a strong vertical draft"
            cells.append(HazardCell(
                state.latitude, state.longitude, 5.0, 0.8, "point-evidence",
                reason, top_ft=float(getattr(state, "altitude_ft", 0.0) or 0.0)))
        return cells

    @staticmethod
    def _weather_source_label(plan) -> str:
        """Human provenance for a hazard source.

        AWC evidence is useful strategy, not the simulator's own precipitation
        field, so it is never allowed to masquerade as a cockpit radar scan.
        """
        if str(getattr(plan, "source", "")).startswith("awc-"):
            return "external approximate weather"
        return str(getattr(plan, "source", "weather"))

    def _enroute_weather_plan(self, state):
        """The avoidance decision ahead of the aircraft, if there is one."""
        from ...weather.enroute import avoidance_plan

        if not getattr(state, "has_position", False):
            return None
        # Scan the leg navigation is about to fly, not the instantaneous
        # track. Immediately after a deviation ends the aircraft is still
        # physically on the deviation heading while turning back; scanning
        # that transient heading re-detects the same cell and restarts the
        # deviation one second after "clear of weather".
        course, ahead_nm = self._weather_route_scan_course(
            state, getattr(self, "session", None))
        return avoidance_plan(
            self._enroute_weather_cells(state), state.latitude,
            state.longitude, course, getattr(state, "altitude_ft", 0.0),
            ahead_nm=ahead_nm)

    def _watch_enroute_convection(self, state, now: float) -> None:
        """Scan ahead and ask ATC for a weather deviation before entering
        a convective cell, as an IFR crew should. If penetration is imminent
        and no answer has come, safety outranks the clearance and the crew
        deviates while telling ATC."""
        if self.state.phase not in (AutonomousPhase.CLIMB,
                                    AutonomousPhase.CRUISE,
                                    AutonomousPhase.DESCENT) \
                or getattr(state, "on_ground", True):
            return
        session = self.session
        if session is None:
            return
        active = bool(getattr(session, "deviating", "")
                      and getattr(session, "weather_deviation_at", 0.0))
        if active:
            self._weather_deviation_requested_at = 0.0
            self._weather_deviation_request_sent = True
            self._weather_deviation_request_why = ""
            return
        plan = self._enroute_weather_plan(state)
        if plan is None or not plan.threatening:
            self._weather_deviation_requested_at = 0.0
            self._weather_deviation_request_sent = True
            self._weather_deviation_request_why = ""
            return
        asked = float(getattr(self, "_weather_deviation_requested_at", 0.0) or 0.0)
        first = not asked
        request_sent = bool(getattr(self, "_weather_deviation_request_sent", True))
        # A frequency still unkeying after the readback is not "no ATC
        # answer": the crew waits the beat and keys the request rather
        # than treating one congested second as lost communications. The
        # request is therefore keyed on first sighting and keyed again on
        # later polls while the last attempt never got out -- a retune or a
        # congested beat lasts seconds, and a crew that asked once and heard
        # nothing should ask again rather than maneuver without ever having
        # reached ATC. The safety clock below is latched on first sighting
        # either way, so a dead frequency still ends in a deviation instead
        # of a wait that never runs out. The comms state is only consulted
        # while a request is still owed -- the first sighting or a retry --
        # never once it is on the frequency and the crew waits on the answer.
        frequency_busy = ((first or not request_sent)
                          and self._comms_ready() and not self._unkeyed())
        if first or (not request_sent and not frequency_busy):
            self._weather_deviation_plan = plan
            transmitted = self._fo_say("weather_deviation")
            if first:
                self._weather_deviation_requested_at = now
                asked = now
            if transmitted:
                self._weather_deviation_request_sent = True
                self._weather_deviation_request_why = ""
                self._emit("info",
                           f"Convective weather {plan.nearest_nm:.0f} miles ahead "
                           f"({self._weather_source_label(plan)}): requesting {plan.degrees} degrees {plan.side}",
                           "autonomous.weather.deviation_request")
                return
            # The outcome of the attempt is kept for the urgent emit below:
            # it is asked again for the advisory itself and would overwrite
            # the reason the request was refused.
            self._weather_deviation_request_sent = False
            self._weather_deviation_request_why = (
                getattr(self, "_fo_say_why", "") or "unsent")
            request_sent = False
        # A quiet frequency is acceptable when the weather is still far away;
        # it is not acceptable with the cell at the windshield. Maneuver and
        # inform ATC, as the pilot-in-command ultimately must. When the call
        # cannot be made at all and the cell is already close, there is no
        # controller whose answer is worth waiting for -- but a frequency
        # that is merely busy is not "cannot be made", so the crew keeps
        # asking until the safety clock runs out rather than deviating on
        # one congested second.
        cannot_reach = (not request_sent) and not frequency_busy
        close = plan.nearest_nm <= 12.0
        if (not cannot_reach or not close) and (
                now - asked < 18.0 or not close):
            return
        course = float(getattr(state, "track_true", 0.0)
                       or getattr(state, "heading_true", 0.0) or 0.0)
        # Once the deterministic safety timer has expired the crew must act;
        # the model's only authority is which safe side of the cell to use.
        # Continuing into close convection is explicitly safety-critical and
        # therefore vetoed before an active model answer can select it.
        from ..decisioning import select_candidate
        planned = f"deviate_{plan.side.lower()}"
        opposite_side = "right" if plan.side.lower() == "left" else "left"
        opposite = f"deviate_{opposite_side}"
        # The opposite side is a candidate only where deterministic route
        # geometry says it is not materially worse than the planned side.
        # Otherwise it is marked safety-critical and the gateway vetoes it
        # even in active mode.
        try:
            from ...weather.enroute import SCAN_AHEAD_NM, _course_geometry_cost
            cells = self._enroute_weather_cells(state)
            courses = {
                "left": (course - plan.degrees + 360.0) % 360.0,
                "right": (course + plan.degrees + 360.0) % 360.0,
            }
            costs = {
                side: sum(_course_geometry_cost(cell, state.latitude,
                                                state.longitude, track,
                                                SCAN_AHEAD_NM)
                          for cell in cells)
                for side, track in courses.items()
            }
            opposite_cost = costs.get(opposite_side, 0.0)
            # Any positive cost means body penetration or a clearance
            # shortfall somewhere on the scan. A different escape heading is
            # acceptable only when geometry shows it is genuinely clear, not
            # merely no worse than the heading already unsafe enough to force
            # this urgent deviation.
            opposite_unsafe = opposite_cost > 1e-6
        except Exception:
            opposite_unsafe = True
        chosen = select_candidate(
            getattr(self, "decision_gateway", None),
            "fo.weather_deviation",
            "Convection is imminent and ATC has not answered. Which safe deviation side should the crew use?",
            {"nearest_nm": round(plan.nearest_nm, 1),
             "degrees": plan.degrees, "planned_side": plan.side,
             "altitude_ft": int(getattr(state, "altitude_ft", 0.0) or 0),
             "source": self._weather_source_label(plan)},
            [{"id": planned,
              "label": f"deviate {plan.degrees} degrees {plan.side}",
              "separation_nm": max(0.0, plan.nearest_nm),
              "min_separation_nm": 0.0},
             {"id": opposite,
              "label": f"deviate {plan.degrees} degrees {opposite_side}",
              "safety_critical": opposite_unsafe,
              "separation_nm": max(0.0, plan.nearest_nm),
              "min_separation_nm": 0.0},
             {"id": "continue_course", "label": "continue on course",
              "safety_critical": True,
              "terrain_clearance_ft": 0.0, "min_terrain_ft": 1.0}],
            planned,
            "fo.weather_deviation:" + str(int(course)),
            state_version=int(plan.nearest_nm * 10), timeout_s=0.5)
        deviation_side = opposite_side if chosen == opposite else plan.side
        session.deviating = "approved"
        session.assigned_heading = None
        session.weather_deviation_side = deviation_side
        session.weather_deviation_degrees = plan.degrees
        session.weather_deviation_miles_nm = plan.miles_nm
        session.weather_deviation_course = course
        session.weather_deviation_at = now
        session.weather_deviation_urgent = True
        self._urgent_deviation_side = deviation_side
        self._fo_say("deviating_weather")
        sent = bool(getattr(self, "_weather_deviation_request_sent", True))
        why = (f", request_why={getattr(self, '_weather_deviation_request_why', '')}"
               if not sent else "")
        self._emit("warning",
                   "No ATC answer with convection imminent: deviating and advising "
                   f"(request_sent={sent}, "
                   f"cell={plan.nearest_nm:.0f}nm, waited={now - asked:.0f}s{why})",
                   "autonomous.weather.deviation_urgent")

    def _watch_ifr_pickup(self, state, now: float) -> None:
        """A VFR leg flown into cloud files IFR, the pop-up pickup.

        The sim's word is the honest one: ``ambient_in_cloud`` is the
        sky the aeroplane is actually in, not the METAR it was filed
        against. A wisp of cloud is not a reason to change the flight's
        rules -- the clock must see a stay in it -- but a leg flown into
        sustained IMC on a VFR filing is a flight that needs a clearance,
        so the FO files it: ``session.ifr`` flips, and the ask goes out
        on the frequency the way the ground one did (``_work_the_calls``
        makes the call until somebody issues it, or announces it once
        where nobody can). A helicopter, a circuit flight, a leg with
        nowhere to be cleared to, and the pilot's "VFR only" preference
        are all left alone.
        """
        session = self.session
        if (session is None or self._is_helicopter or self._heli is not None
                or not self._request_ifr
                or getattr(session, "ifr", False)
                or getattr(session, "pattern_work", False)
                or getattr(session, "destination", None) is None
                or getattr(state, "on_ground", True)
                or self.state.phase not in (AutonomousPhase.CLIMB,
                                            AutonomousPhase.CRUISE,
                                            AutonomousPhase.DESCENT)):
            self.state.imc_since = 0.0
            return
        if not getattr(state, "ambient_in_cloud", False):
            self.state.imc_since = 0.0
            return
        if not self.state.imc_since:
            self.state.imc_since = now
            return
        if now - self.state.imc_since < 25.0:
            return
        session.ifr = True
        flight_cfg = getattr(getattr(self, "config", None), "flight", None)
        if flight_cfg is not None:
            # The flight is filed IFR from here: the settings screen
            # should say so, the way the preflight filing writes back.
            flight_cfg.ifr = True
        self._emit("info", "In cloud on a VFR leg: picking up IFR",
                   "autonomous.weather.ifr_pickup")

    # The phases that are still at the departure field before the takeoff
    # the density-altitude numbers belong to. Arrival taxi-in and landing
    # are excluded: the takeoff warning has no business there.
    PRE_DEPARTURE_PHASES = (
        AutonomousPhase.INIT,
        AutonomousPhase.PREFLIGHT,
        AutonomousPhase.REQUEST_CLEARANCE,
        AutonomousPhase.PUSHBACK,
        AutonomousPhase.TAXI_OUT,
        AutonomousPhase.HOLDING_SHORT,
        AutonomousPhase.LINE_UP,
    )

    def _watch_density_altitude(self, state) -> None:
        """The hot-and-high briefing, before the takeoff it matters to.

        Density altitude is pressure altitude corrected for temperature
        -- the altitude the airframe performs at, not the one the field
        sits at. A runway at five thousand feet on a thirty-degree day
        flies like eight thousand, and a crew that does not say so is a
        crew that rotates into a longer takeoff than they briefed. Said
        once, on the ground, where the numbers still come cheap.
        """
        phase = getattr(self.state, "phase", None)
        if getattr(self.state, "density_alt_said", False) \
                or not state.on_ground \
                or phase not in self.PRE_DEPARTURE_PHASES:
            return
        airport = getattr(getattr(self, "session", None), "departure", None)
        elev_raw = (getattr(airport, "elev_ft", None)
                    if airport is not None else None)
        if elev_raw is None:
            getter = getattr(self, "_get_current_airport", None)
            if callable(getter):
                with contextlib.suppress(Exception):
                    airport = getter()
                    elev_raw = getattr(airport, "elev_ft", None)
        # The field the aeroplane is taking off from, not the
        # destination the session happens to prefer in _field_elevation.
        elev = float(elev_raw) if elev_raw is not None else 0.0
        density_alt = self._density_altitude(state, elev)
        if density_alt is None:
            return
        oat_raw = getattr(state, "ambient_temperature_c", None)
        oat = 15.0 if oat_raw is None else float(oat_raw)
        if density_alt - elev < 2500.0 and density_alt < 7000.0:
            return
        self.state.density_alt_said = True
        self._emit(
            "info",
            f"Density altitude {density_alt:,.0f} ft (field "
            f"{elev:,.0f} ft, {oat:.0f} C): expect a longer takeoff",
            "autonomous.weather.density")

    def _density_altitude(self, state, elev_ft: float | None = None):
        """Density altitude in feet (including sea-level and below-sea-level fields)."""
        if state is None:
            return None
        from ..atmosphere import density_altitude_from, density_altitude_ft
        da = density_altitude_ft(state)
        if da is not None:
            return da
        elev = (float(elev_ft) if elev_ft is not None
                else self._field_elevation(state))
        oat_raw = getattr(state, "ambient_temperature_c", None)
        oat = 15.0 if oat_raw is None else float(oat_raw)
        return density_altitude_from(elev, oat)

    def _watch_icing(self, state, now: float) -> None:
        """Ice protection on in visible moisture near freezing -- the
        kit the type actually carries, not every switch the sim has.

        TAT is the figure a crew watches -- it is warmer than ambient at
        speed, which is the same reason an aeroplane ices in cloud that
        is not strictly below freezing. What gets switched is the type's
        own list (atc.powerplant.ice_kit_for): a carburetted piston gets
        its induction heat on its own envelope, a turbine its engine and
        inlet anti-ice, an unprotected airframe nothing at all -- a
        write that does not exist does no harm, but a switch the type
        never had is not asked for either.
        """
        from ..powerplant import ice_kit_for
        code = (getattr(state, "type_code", "") or ""
                or getattr(getattr(self.session, "aircraft", None),
                           "type_code", "") or "")
        kit = ice_kit_for(code,
                          getattr(self, "_aircraft_class", "") or "")
        tat_raw = getattr(state, "total_air_temperature_c", None)
        ambient_raw = getattr(state, "ambient_temperature_c", None)
        tat = (float(ambient_raw) if ambient_raw is not None else 15.0) \
            if tat_raw is None else float(tat_raw)
        ambient = 15.0 if ambient_raw is None else float(ambient_raw)
        moisture = (bool(getattr(state, "ambient_in_cloud", False))
                    or int(getattr(state, "ambient_precip_state", 0) or 0) > 0)
        icing = (not state.on_ground) and moisture \
            and -30.0 < min(tat, ambient) < 6.0
        d = self.director
        engines = range(1, int(getattr(state, "engine_count", 0) or 1) + 1)
        last_ice_at = float(getattr(self.state, "icing_said_at", 0.0) or 0.0)
        if icing and not self.state.icing_said:
            self.state.icing_said = True
            if kit.pitot:
                d.pitot_heat(True)
            if kit.engine_inlet or kit.inertial_separator:
                # One SimVar serves the cowl anti-ice, the inlet lip and
                # the PT6's inertial separator: whichever the model wired
                # is the one that answers. A model-specific director hook
                # (the Colimata Concorde's IGV switches, for example) wins
                # over the stock variables, which that aircraft does not use.
                model_specific = getattr(d, "anti_ice", None)
                handled = bool(model_specific and model_specific(True) is True)
                if not handled:
                    for index in engines:
                        d.write(f"GENERAL ENG ANTI ICE POSITION:{index}", 1.0)
            if kit.prop_deice:
                for index in engines:
                    d.write(f"PROP DEICE SWITCH:{index}", 1.0)
            if kit.airframe_deice:
                d.write("STRUCTURAL DEICE SWITCH", 1.0)
            if kit.windshield:
                model_specific = getattr(d, "window_heat", None)
                if not (model_specific and model_specific(True) is True) \
                        and not d.write("WINDSHIELD DEICE SWITCH:1", 1.0):
                    d.write("WINDSHIELD DEICE SWITCH", 1.0)
            if (now - last_ice_at) >= 60.0:
                self.state.icing_said_at = now
                self._emit("info", "Icing conditions: anti-ice and pitot "
                           "heat on", "autonomous.weather.icing")
        elif not moisture or min(tat, ambient) >= 8.0 or min(tat, ambient) <= -32.0:
            # Out of the envelope with a 2C hysteresis deadband -- re-arm
            # advisory only after clearly exiting icing conditions.
            self.state.icing_said = False
        # Carburetted induction ice obeys its own envelope -- broader
        # than the structural one, and low power all by itself -- and a
        # carburetted engine wants its heat on the ground too, for the
        # run-up. Tracked on ``carb_set`` so the FO's own application
        # comes back off when the sky dries; a lever the pilot set
        # himself is never touched.
        if kit.carb_heat and self._any_engine_running(state):
            want = self._carb_heat_wanted(state)
            if want != self.state.carb_set:
                wrote = False
                # Every carburetted engine gets its lever: writing only
                # :1 left a twin's second engine to ice on its own.
                for index in engines:
                    if d.write(f"GENERAL ENG ANTI ICE POSITION:{index}",
                               1.0 if want else 0.0):
                        wrote = True
                if wrote:
                    self.state.carb_set = want
                    if want:
                        self._emit("info", "Carburettor heat on",
                                   "autonomous.weather.carb")
        # Ice that is accreting anyway is a route problem, not a switch
        # problem: it is said once so the pilot hears it -- earlier on an
        # airframe that was never certified to carry it.
        ice = float(getattr(state, "structural_ice_pct", 0.0) or 0.0)
        warn_at = 40.0 if kit.known_ice else 25.0
        if ice >= warn_at and not self.state.ice_warned:
            self.state.ice_warned = True
            note = "" if kit.known_ice else \
                " (not certified for known icing)"
            self._emit("info",
                       f"Ice accreting on the airframe ({ice:.0f}%)"
                       f"{note}: consider leaving this altitude",
                       "autonomous.weather.ice")

    def _watch_turbulence(self, state, now: float) -> None:
        """Rough air, as the airframe reports it.

        The vertical wind is the only convective evidence the sim
        publishes, and it is honest evidence: a ten-knot up or downdraft
        is a thousand feet a minute. In it the speed is pulled back to
        the penetration figure; on final a swing of it is a windshear,
        and a windshear is a go-around, not a recovery attempt.
        """
        if state.on_ground:
            return
        try:
            vertical = (float(getattr(state, "ambient_wind_y_kt", 0.0) or 0.0)
                        if "ambient_wind_y_kt" not in
                        getattr(state, "unavailable", ())
                        else float(getattr(state, "aircraft_wind_y_kt", 0.0)
                                   or 0.0))
        except (TypeError, ValueError, OverflowError):
            vertical = 0.0
        if not math.isfinite(vertical):
            vertical = 0.0
        updraft = abs(vertical)
        if updraft >= 12.0:
            self.state.turbulence_until = now + 30.0
            if not self.state.turbulence_said:
                self.state.turbulence_said = True
                self._emit("info",
                           "Rough air: pulled back toward the turbulence "
                           "penetration speed",
                           "autonomous.weather.turbulence")
        elif now > self.state.turbulence_until:
            self.state.turbulence_said = False

        # Windshear is a fixed-wing problem, twice over: on the approach
        # it is a go-around, on the departure it is the escape manoeuvre
        # -- max power, the climb attitude, and the configuration held.
        if self._heli is not None:
            return
        try:
            agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        except (TypeError, ValueError, OverflowError):
            agl = 0.0
        hist = getattr(self, "_wind_z_hist", None)
        if hist is None:
            hist = self._wind_z_hist = []
        phase = self.state.phase
        sub = getattr(self.state, "sub", "") or ""
        approaching = (phase == AutonomousPhase.APPROACH
                       and sub in ("intercept", "final"))
        departing = phase in (AutonomousPhase.TAKEOFF,
                              AutonomousPhase.CLIMB)
        if not (math.isfinite(agl) and 0.0 < agl < 1500.0
                and (approaching or departing)):
            # A missed approach or a pause in telemetry must not leave old
            # final-approach samples to combine with the next approach.
            hist.clear()
            self._wind_z_hist_at = None
            self._wind_z_hist_phase = None
            return
        mode = "approach" if approaching else "departure"
        last_at = getattr(self, "_wind_z_hist_at", None)
        if (getattr(self, "_wind_z_hist_phase", None) != mode
                or last_at is None or now < last_at or now - last_at > 2.5):
            hist.clear()
        self._wind_z_hist_phase = mode
        self._wind_z_hist_at = now
        # The headwind, kept for a few polls: fifteen knots appearing or
        # vanishing across it is the textbook shear figure.
        try:
            longitudinal = float(getattr(state, "aircraft_wind_z_kt", 0.0)
                                 or 0.0)
        except (TypeError, ValueError, OverflowError):
            return
        if not math.isfinite(longitudinal):
            return
        hist.append(longitudinal)
        del hist[:len(hist) - 8]
        swing = (max(hist) - min(hist)) if len(hist) >= 4 else 0.0
        since = float(getattr(self.state, "windshear_since", 0.0) or 0.0)
        if not (swing >= 15.0 or (updraft >= 10.0 and agl < 500.0)) \
                or (since > 0.0 and now - since <= 20.0):
            return
        if mode == "approach":
            if getattr(self.state, "weather_ga_active", False):
                return
            self.state.windshear_since = now
            self.state.weather_gas += 1
            self.state.weather_ga_active = True
            hist.clear()
            self._wind_z_hist_at = None
            self._emit("info", "Windshear: going around",
                       "autonomous.weather.windshear")
            self._start_go_around(state)
        else:
            # The departure escape: the flag that makes the FO urgent
            # and holds the configuration, full power, and the climb
            # the phase is already flying -- the book says not to change
            # anything until clear of the shear.
            self.state.windshear_since = now
            self.director.takeoff_power()
            self._last_lever = 1.0
            self._emit("info",
                       "Windshear escape: max power, configuration held",
                       "autonomous.weather.windshear_departure")

    @staticmethod
    def _clear_weather_deviation(session) -> None:
        session.deviating = ""
        session.weather_deviation_side = ""
        session.weather_deviation_degrees = 0
        session.weather_deviation_miles_nm = 0
        session.weather_deviation_rejoin = ""
        session.weather_deviation_at = 0.0
        session.weather_deviation_course = -1.0
        session.weather_deviation_urgent = False

    def _weather_route_scan_course(self, state, session) -> tuple[float, float]:
        """The course and distance normal navigation is about to fly."""
        assigned = getattr(session, "assigned_heading", None)
        if assigned is not None:
            if getattr(state, "has_position", False):
                from ...navdata.magvar import to_true, variation
                course = to_true(float(assigned),
                                 variation(state.latitude, state.longitude))
            else:
                course = float(assigned) % 360.0
        else:
            raw_trk = getattr(state, "track_true", None)
            if raw_trk is not None and "track_true" not in (
                    getattr(state, "unavailable", ()) or ()):
                course = float(raw_trk)
            else:
                course = float(getattr(state, "heading_true", 0.0) or 0.0)
        ahead_nm = 80.0
        route = getattr(getattr(self, "brain", None), "route", None)
        if not getattr(state, "has_position", False):
            return course, ahead_nm
        try:
            progress = getattr(getattr(self, "brain", None),
                               "route_progress", None)
            if progress is None and route is not None:
                progress = route.progress(
                    state.latitude, state.longitude,
                    float(getattr(state, "ground_speed_kt", 0.0) or 0.0),
                    hint=getattr(session, "route_direct_index", -1))
            fix = getattr(progress, "to_fix", None) if progress is not None else None
            if fix is None:
                # A direct VFR leg often has no route object at all. It
                # still has a destination, and the scan horizon is that
                # destination -- not the raw eighty-mile horizon that
                # kept making the short EBSH-EBSP leg avoid weather far
                # beyond it.
                fix = self._direct_destination(route, session)
            if fix is not None:
                from ...weather.enroute import bearing_deg

                course = bearing_deg(state.latitude, state.longitude,
                                     fix.lat, fix.lon)
                # The threat scan belongs to the leg still to be flown,
                # never to sky beyond the destination. ``to_go`` is the
                # route distance remaining; scanning the raw eighty-mile
                # horizon made the 26-mile EBSH-EBSP leg deviate around a
                # cell seventy miles past its destination, and the R22
                # live validation spent the cruise flying away from EBSP.
                ahead_nm = min(80.0, max(
                    state.distance_to(fix.lat, fix.lon) + 5.0,
                    float(getattr(progress, "to_go_nm", 0.0) or 0.0) + 2.0))
        except Exception:
            log.debug("weather route scan course resolution failed",
                      exc_info=True)
        return course, ahead_nm

    def _weather_rejoin_clear(self, state, session) -> tuple[bool, bool]:
        """(clear, rejoin-still-valid) for the navigation leg to resume."""
        from ...weather.enroute import bearing_deg, scan_route

        ahead_nm = 80.0
        rejoin = getattr(session, "weather_deviation_rejoin", "") or ""
        route = getattr(getattr(self, "brain", None), "route", None)
        rejoin_valid = False
        course = None
        if rejoin and route is not None:
            try:
                index = self._direct_index(route, rejoin, session, state)
                if 0 <= index < len(route.fixes):
                    fix = route.fixes[index]
                    course = bearing_deg(state.latitude, state.longitude,
                                         fix.lat, fix.lon)
                    ahead_nm = min(80.0, state.distance_to(fix.lat, fix.lon) + 10.0)
                    rejoin_valid = True
            except Exception:
                log.debug("weather-deviation rejoin fix resolution failed",
                          exc_info=True)
        if course is None:
            # No assigned fix -- or a diversion that replaced the route the
            # fix belonged to -- means the scan belongs to the leg normal
            # navigation will actually fly next, never to the pre-deviation
            # course frozen at the old position.
            course, ahead_nm = self._weather_route_scan_course(state, session)
        try:
            hits, _coverage = scan_route(
                self._enroute_weather_cells(state), state.latitude,
                state.longitude, course, getattr(state, "altitude_ft", 0.0),
                ahead_nm=ahead_nm, width_nm=10.0)
            return not hits, rejoin_valid
        except Exception:
            log.debug("weather-deviation rejoin scan failed", exc_info=True)
            return False, rejoin_valid

    def _fly_weather_deviation(self, state) -> None:
        """Fly the lateral limits of an approved weather deviation.

        The clearance controls only lateral manoeuvring: the phase machine and
        altitude logic keep their normal vertical assignment. When the approved
        lateral distance has been covered, the route is resumed direct the
        clearance's rejoin fix where one was issued.
        """
        session = getattr(self, "session", None)
        if session is None or not getattr(session, "weather_deviation_at", 0.0):
            return
        if not getattr(self, "_weather_reactions", True):
            # Switching weather reactions off means the leg is flown as
            # cleared; it must also end a manoeuvre already in progress,
            # not merely prevent the next one.
            self._clear_weather_deviation(session)
            return
        if getattr(state, "on_ground", True):
            return
        if getattr(session, "assigned_heading", None) is not None:
            # A vector issued after the deviation approval is an amended
            # lateral clearance. The aeroplane may not keep steering the old
            # weather offset while reading the new heading back to ATC.
            self._clear_weather_deviation(session)
            self._emit("info",
                       "Weather deviation ended: ATC assigned a new heading",
                       "autonomous.weather.deviation_amended")
            return
        if self.state.phase not in (AutonomousPhase.CLIMB,
                                    AutonomousPhase.CRUISE,
                                    AutonomousPhase.DESCENT):
            # Once the phase machine is flying the approach, its intercept and
            # final courses own the aeroplane. A lateral enroute clearance may
            # not keep replacing them merely because its timer is still running.
            self._clear_weather_deviation(session)
            self._emit("info",
                       "Weather deviation ended: approach guidance has priority",
                       "autonomous.weather.deviation_ended_for_approach")
            return
        elapsed = time.monotonic() - float(session.weather_deviation_at)
        # The mileage is a corridor the crew may manoeuvre within, not a
        # distance it must fly before coming back. Once the deviation is
        # established, keep scanning the rejoin leg; otherwise an approved
        # twenty-five-mile corridor becomes fifteen minutes flying away
        # from the route long after the cell is abeam.
        scan_after = 60.0
        clear = True
        rejoin_valid = False
        if elapsed >= scan_after:
            try:
                clear, rejoin_valid = self._weather_rejoin_clear(state, session)
            except Exception:
                log.debug("weather-deviation completion scan failed",
                          exc_info=True)
                clear = False
        # "When able" means when the rejoin leg ahead is clear, not merely
        # when a clock ran out. External evidence expires by itself; a clock
        # is not permission to turn back through a cell still in evidence.
        if elapsed >= scan_after and clear:
            rejoin = getattr(session, "weather_deviation_rejoin", "") or ""
            if rejoin and rejoin_valid:
                session.route_direct = rejoin
            self._clear_weather_deviation(session)
            self._fo_say("clear_of_weather")
            self._emit("info",
                       "Clear of the weather deviation: resuming the route",
                       "autonomous.weather.deviation_complete")
            return
        if elapsed >= scan_after and not clear:
            # A lateral approval is a bounded clearance, not indefinite
            # permission to disappear off course. If the way back is still
            # blocked five minutes after the deviation was established, the
            # crew puts the continuing deviation back on the frequency and
            # obtains a fresh clearance instead of silently flying it forever.
            last = float(getattr(self, "_weather_reclearance_at", 0.0) or 0.0)
            if elapsed >= 300.0 and time.monotonic() - last >= 90.0                     and self._fo_say("weather_deviation"):
                self._weather_reclearance_at = time.monotonic()
        degrees = int(getattr(session, "weather_deviation_degrees", 0) or 30)
        side = (getattr(session, "weather_deviation_side", "") or "left").lower()
        sign = -1.0 if side.startswith("l") else 1.0
        raw_course = getattr(session, "weather_deviation_course", None)
        course = -1.0 if raw_course is None else float(raw_course)
        if course < 0.0:
            raw_trk = getattr(state, "track_true", None)
            if raw_trk is not None and "track_true" not in (
                    getattr(state, "unavailable", ()) or ()):
                course = float(raw_trk)
            else:
                course = float(getattr(state, "heading_true", 0.0) or 0.0)
        if elapsed >= scan_after and not clear:
            # Do not parallel the weather forever. Probe progressively
            # smaller offsets back toward the rejoin leg and fly the tightest
            # one still clear of the cells; the deviation therefore works
            # back toward the destination instead of becoming a holding
            # heading to nowhere.
            try:
                from ...weather.enroute import scan_route
                rejoin_course, ahead_nm = self._weather_route_scan_course(
                    state, session)
                cells = self._enroute_weather_cells(state)
                for fraction in (0.25, 0.5, 0.75, 1.0):
                    candidate = int(round(degrees * fraction))
                    probe = (rejoin_course + sign * candidate + 360.0) % 360.0
                    hits, _coverage = scan_route(
                        cells, state.latitude, state.longitude, probe,
                        getattr(state, "altitude_ft", 0.0),
                        ahead_nm=ahead_nm, width_nm=10.0)
                    if not hits:
                        degrees = candidate
                        course = rejoin_course
                        break
            except Exception:
                log.debug("weather-deviation progressive rejoin scan failed",
                          exc_info=True)
        target = (course + sign * degrees + 360.0) % 360.0
        # A weather deviation is flown in heading mode. NAV left engaged
        # keeps steering the flight-plan leg while the bug says otherwise.
        self.director.nav(False)
        self.state.ap_nav_mode = False
        self.director.heading(self._magnetic(target, state))
        self.state.ap_hdg_mode = True

    def _field_weather(self, airport):
        """The weather the controllers are quoting for a field, or None.

        It is the engine's merged figure -- the sim's where the field is
        close enough to speak for itself, the observation's elsewhere --
        so the FO's decision matches the wind the tower just read out.
        """
        if airport is None:
            return None
        weather_for = getattr(self.brain, "weather_for", None)
        if weather_for is None:
            return None
        for ident in (getattr(airport, "icao", "") or "",
                      getattr(airport, "ident", "") or ""):
            if not ident:
                continue
            try:
                wx = weather_for(ident)
            except Exception:
                log.debug("weather for %s failed", ident, exc_info=True)
                continue
            if wx is not None:
                return wx
        return None

    @staticmethod
    def _convective(weather) -> bool:
        """Whether the report's sky is convective: a thunderstorm, hail,
        squall or funnel in the present weather, or a CB in the clouds.
        The raw body is scanned as well as the parsed group -- a storm
        in the vicinity still counts."""
        from ...weather.metar import convective_weather
        return convective_weather(weather)

    def _weather_gate_usable(self, weather, *, report: bool = False,
                             airport=None, now: float | None = None) -> bool:
        """Whether weather is this field's current observation or sim wind.

        Nearest-field borrowings, default calm and stale or malformed cache
        entries are advisory only: they must never trigger a landing gate.
        Simulator wind below the circuit is current even when the observation
        merged alongside it is old, but cloud/visibility gates still need a
        current own-field report.
        """
        if weather is None:
            return False
        source = str(getattr(weather, "source", "") or "").strip()
        if source == "default" or source.startswith("nearest "):
            return False
        raw = getattr(weather, "raw", "") or ""
        if report and not raw:
            return False
        wind_from = getattr(weather, "wind_from", None) or {}
        wind_values = [str(wind_from.get(key) or "")
                       for key in ("direction", "speed", "gust")]
        sim_wind = bool(wind_values) and all(
            value == "sim" or value.startswith("sim")
            for value in wind_values)
        if not report and sim_wind:
            return True
        target = airport
        if target is None:
            target = getattr(getattr(self, "session", None),
                             "destination", None)
        idents = {str(getattr(target, key, "") or "").upper()
                  for key in ("icao", "ident")} - {""}
        override = str(getattr(getattr(getattr(self, "config", None),
                                       "weather", None),
                               "station_override", "") or "").upper()
        if override:
            idents.add(override)
        tokens = source.split()
        station = ""
        if (len(tokens) > 1
                and tokens[0] in ("metar", "cached", "sim", "nearest")
                and not tokens[1].startswith("(")):
            station = tokens[1].upper()
        if station and idents and station not in idents:
            return False
        if wind_values and not sim_wind:
            for value in wind_values:
                parts = value.split()
                if (len(parts) > 1
                        and parts[0] in ("metar", "cache", "cached", "sim")
                        and idents and parts[1].upper() not in idents):
                    return False
        observed = str(getattr(weather, "observed_utc", "") or "")
        if observed:
            from ...weather.metar import (
                CACHE_MAX_AGE_S,
                CURRENT_OBS_AGE_S,
                observation_age_s,
            )
            age = observation_age_s(observed, now)
            if age is None:
                return not source or source in ("metar", "cache", "cached",
                                                "sim")
            limit = CURRENT_OBS_AGE_S if source else CACHE_MAX_AGE_S
            if age > limit:
                return False
        elif station:
            return False
        return True

    def _wind_limits(self) -> tuple[float, float]:
        """(crosswind, tailwind) in knots this class/type is demonstrated to.

        Fixed-wing classes use the conservative class figures; a rotorcraft
        uses its HeliProfile's per-type crosswind/tailwind limits, so the
        shared wind watch actually warns for helicopters instead of an
        unbounded (99, 99) pass-through.
        """
        if self._is_helicopter:
            from ..autonomous_heli import heli_profile_for
            code = ""
            ident = getattr(self, "_aircraft_identity", None)
            if callable(ident):
                try:
                    code = str(ident()[1] or "")
                except Exception:
                    code = ""
            if not code:
                session = getattr(self, "session", None)
                aircraft = getattr(session, "aircraft", None)
                raw = getattr(aircraft, "type_code", "") or ""
                if isinstance(raw, str):
                    code = raw
            if not code:
                state = getattr(self, "_last_state", None)
                raw = getattr(state, "type_code", "") if state is not None else ""
                if isinstance(raw, str):
                    code = raw
            profile = heli_profile_for(code)
            cross = float(getattr(profile, "max_crosswind_kt", 16.0) or 16.0)
            tail = float(getattr(profile, "max_tailwind_kt", 9.0) or 9.0)
            return cross, tail
        cruise = float(getattr(self.performance, "cruise_kt", 0.0) or 0.0)
        if cruise >= 230.0:
            return 30.0, 15.0
        if cruise >= 140.0:
            return 25.0, 10.0
        return 15.0, 10.0

    @staticmethod
    def _runway_wind(weather, heading: float) -> tuple[float, float, float]:
        """(headwind, crosswind, tailwind) in knots on a runway heading.

        The gust is counted, not reported separately: it is the number
        the airframe sees at the worst moment of the flare. A variable
        wind is nobody's crosswind -- it is worked as calm, the same way
        the runway chooser works it.
        """
        if weather is None or getattr(weather, "variable", False):
            return 0.0, 0.0, 0.0
        try:
            wind_kt = float(getattr(weather, "wind_kt", 0.0) or 0.0)
            gust_kt = float(getattr(weather, "gust_kt", 0.0) or 0.0)
            wind_dir = float(getattr(weather, "wind_dir", 0.0) or 0.0)
            heading_deg = float(heading)
        except (TypeError, ValueError, OverflowError):
            return 0.0, 0.0, 0.0
        if not all(math.isfinite(value) for value in
                   (wind_kt, gust_kt, wind_dir, heading_deg)):
            return 0.0, 0.0, 0.0
        wind = max(wind_kt, gust_kt, 0.0)
        if wind < 0.5 or heading_deg < 0.0:
            return 0.0, 0.0, 0.0
        off = math.radians((wind_dir - heading_deg) % 360.0)
        head = wind * math.cos(off)
        return max(0.0, head), abs(wind * math.sin(off)), max(0.0, -head)

    def _vapp(self, state) -> float:
        """The approach speed as a crew would fly it: the figure, plus
        half the gust, capped -- the additive a gusty day asks for, so
        the speed that is flown covers the speed that gusts."""
        refresh = getattr(self, "_refresh_speeds", None)
        if callable(refresh) and state is not None:
            refresh(state)
        base = (self.state.vapp_kt
                or self.performance.approach_kt
                or (self.performance.touchdown_kt + 5.0
                    if self.performance.touchdown_kt else 0.0))
        if not base or not getattr(self, "_weather_reactions", False):
            return base
        wx = self._field_weather(self.session.destination)
        gust = float(getattr(wx, "gust_kt", 0.0) or 0.0)
        steady = float(getattr(wx, "wind_kt", 0.0) or 0.0)
        if gust <= steady:
            return base
        return base + max(0.0, min((gust - steady) * 0.5, 15.0))

    def _route_diversion(self, state=None) -> None:
        """The destination changed under the flight: the plan filed again
        direct, the old field's procedures dropped, and the approach
        machinery reset so the new field is worked out fresh rather
        than on the old one's numbers."""
        phase = self.state.phase
        sub = getattr(self.state, "sub", "") or ""
        if state is None:
            state = getattr(self, "_last_state", None)
        on_ground = (bool(getattr(state, "on_ground", False))
                     if state is not None else False)
        committed_landing = (
            phase == AutonomousPhase.LANDING
            and (on_ground or sub == "rollout"
                 or float(getattr(self.state, "touchdown_at", 0.0)
                          or 0.0) > 0.0)
        )
        self.session.sid = ""
        self.session.descend_via = ""
        self.session.star_join = ""
        self.state.sid_nav = None
        self.state.star_nav = None
        self.state.sid_key = ()
        self.state.star_key = ()
        self.state.procedure_suspended = ""
        if self.use_route is not None:
            try:
                from ..route import Route, RouteFix, from_string, resolver
                dest = self.session.destination
                origin = (self.session.departure
                          or self._get_current_airport())
                state = self.get_state() if callable(getattr(
                    self, "get_state", None)) else None
                if origin is not None and state is not None                         and getattr(state, "has_position", False):
                    # A simulator FMS still requires a valid airport in its
                    # ADEP block; the raw ICAO coordinate token accepted by
                    # Meridian's route parser is rejected there and leaves
                    # the emergency aircraft with no lateral plan at all.
                    # Keep the legal departure airport as the plan header,
                    # but make present position the first en-route fix so
                    # guidance sequences from where the aeroplane actually is.
                    route = Route(
                        fixes=(
                            RouteFix(origin.ident, origin.lat, origin.lon,
                                     kind="apt"),
                            RouteFix("PPOS", float(state.latitude),
                                     float(state.longitude), via="DCT",
                                     kind="wpt"),
                            RouteFix(dest.ident, dest.lat, dest.lon,
                                     via="DCT", kind="apt"),
                        ),
                        origin=origin.ident,
                        destination=dest.ident,
                        source="diversion")
                else:
                    origin_ident = getattr(origin, "ident", "") or dest.ident
                    route = from_string(
                        f"DCT {dest.ident}", origin_ident, dest.ident,
                        resolver(self.navdb))
                self.use_route(route)
            except Exception:
                log.debug("autonomous enroute route build failed",
                          exc_info=True)
        # The old field's instructions are done with: the assignments,
        # the landing clearance and the approach the tower gave are not
        # carried to the new field.
        session = self.session
        session.assigned_heading = None
        session.assigned_speed_kt = None
        session.assigned_altitude_ft = 0.0
        session.cleared_landing = False
        clear_going_around(session)
        if not committed_landing:
            session.arrival_runway = ""
        # The tower's orbit was spacing at the old field: the emergency
        # arrival at the new one does not resume it, at the height it
        # began or the turn it had left. The direct to a fix on the old
        # route is not the new route's either.
        session.orbiting = ""
        session.orbit_track = -1.0
        session.orbit_turned = 0.0
        session.route_direct = ""
        session.route_direct_index = -1
        self.state.orbit_alt_ft = 0.0
        self.state.orbit_track = -1.0
        self.state.orbit_turned = 0.0
        self._end_direct()
        self.state.direct_cleared = ""
        # The rejoin circuit and wind crab were learned on the old
        # field's geometry: left standing, the approach would fly the
        # old airport's downwind point.
        self._rejoin_path = None
        self._crab_deg = 0.0
        if phase in (AutonomousPhase.CLIMB,
                     AutonomousPhase.CRUISE,
                     AutonomousPhase.DESCENT,
                     AutonomousPhase.APPROACH) or (
                phase == AutonomousPhase.LANDING and not committed_landing):
            self.state.runway_heading = 0.0
            self.state.runway_lat = 0.0
            self.state.runway_lon = 0.0
            self.state.runway_length_ft = 0.0
            self.state.runway_width_ft = 0.0
            self.state.runway_key = ()
            self.state.aligned = False
            self.state.stabilized = False
            self.state.configured = ""
            self.state.minima_ft = 200.0
            self.state.approach_recipe = None
            self.state.approach_recipe_tried = False
            self.state.approach_recipe_key = ()
            self.state.approach_tuned = False
            self.state.circling = False
            self.state.circle_done = False
            self.state.circle_path = []
            self.state.circle_index = 0
            self.state.tod_nm = 0.0
            self.state.weather_gas = 0
            self.state.weather_ga_active = False
            self.state.missed_nav = None
            self.state.missed_circle_target = None
            self.state.speed_plan_anchor_kt = 0.0
            # The old field's approach scars are done with too: its
            # go-around count, its flare clock, its gear-up call and the
            # missed-approach height the throttle gate still reads. A
            # stale flare clock is the next pass going around the moment
            # it sinks under sixty feet.
            self.state.go_arounds = 0
            self.state.go_around_at = 0.0
            self.state.go_around_started_at = 0.0
            self.state.go_around_reason = ""
            self.state.divert_after_missed = False
            self.state.flare_at = 0.0
            self.state.touchdown_at = 0.0
            self.state.rollout_at = 0.0
            self.state.missed_alt_ft = 0.0
            self.state.gear_ga_done = False
            self.state.gear_up_said = False
            self._transition(AutonomousPhase.DESCENT)
            self._goto_sub("")

    def _departure_wind_ok(self, state) -> bool:
        """Whether the wind and the cells let the aeroplane go.

        A crosswind or a tailwind the class is not demonstrated for is
        held for, as a crew holds short for a gusty wind rather than
        rolling in it; a thunderstorm over the field is waited out. Both
        are held for twenty minutes, then called -- a wind that is not
        coming back is a plan that is not flying.
        """
        weather = self._field_weather(
            self.session.departure or self._get_current_airport())
        if str(getattr(weather, "source", "") or "").startswith("nearest "):
            weather = None
        if weather is None:
            self.state.convective_hold_said = False
            self.state.wind_hold_said = False
            self.state.wind_hold_since = 0.0
            return True
        now = time.monotonic()
        # A cell overhead is waited out while the pilot's setting says to
        # wait; flown through when it says to go -- the demonstrated wind
        # limits below are the envelope and hold either way. Read live:
        # flipping it off mid-hold releases the flight without a restart.
        if getattr(self.config.immersion, "autonomous_departure_hold",
                   True) and self._convective(weather):
            mode = str(getattr(self.config.immersion,
                               "autonomous_departure_weather_mode", "hold")
                       or "hold").lower()
            if mode == "deviate":
                # A cell over the airfield is not automatically a cell on the
                # first climb-out miles. Only a demonstrably clear short
                # corridor releases the departure; an incomplete or positive
                # scan keeps the hold.
                from ...weather.enroute import scan_route
                course = float(getattr(self.state, "runway_heading", 0.0) or 0.0)
                # Only a fresh simulator radar scan can demonstrate that the
                # first climb-out miles are clear. External METAR/SIGMET
                # evidence is strategic: it can add a hazard, but its absence
                # cannot prove a thunderstorm-scale hole in the corridor.
                wall_now = time.time()
                evidence = False
                radar_points = getattr(getattr(self, "sim", None),
                                       "weather_radar_points", None)
                if callable(radar_points):
                    try:
                        from ...weather.enroute import bearing_deg, haversine_nm

                        bins = [False, False, False]
                        for point in radar_points():
                            if wall_now - point.at >= 120.0:
                                continue
                            dist = haversine_nm(state.latitude, state.longitude,
                                                point.lat, point.lon)
                            bearing = bearing_deg(state.latitude, state.longitude,
                                                  point.lat, point.lon)
                            rel = math.radians((bearing - course + 180.0) % 360.0 - 180.0)
                            forward = math.cos(rel) * dist
                            lateral = math.sin(rel) * dist
                            if 0.0 <= forward <= 15.0 and abs(lateral) <= 7.0:
                                bins[min(2, int(forward // 5.0))] = True
                        # A fresh point somewhere around the aeroplane is not
                        # corridor coverage. Each five-mile slice of the first
                        # climb-out corridor needs a fresh sample before empty
                        # cells may be read as clear air.
                        evidence = all(bins)
                    except Exception:
                        evidence = False
                cells = self._enroute_weather_cells(state)
                if evidence:
                    # Where the simulator's own scan is fresh, a coarse METAR
                    # point at the field is superseded as local geometry; the
                    # tactical cells and explicit larger-scale polygons count.
                    cells = [cell for cell in cells
                             if cell.source != "awc-metar"]
                hits, _coverage = scan_route(
                    cells, state.latitude, state.longitude, course,
                    ahead_nm=15.0, width_nm=7.0)
                if not hits and getattr(state, "has_position", False) and evidence:
                    if not getattr(self, "_departure_deviation_said", False):
                        self._departure_deviation_said = True
                        self._emit("info",
                                   "Thunderstorm at the field, but the departure corridor is clear: departing",
                                   "autonomous.weather.departure_deviate")
                    # The convective hold is answered; only the demonstrated
                    # wind checks below still apply.
                    mode = "bypass"
                else:
                    mode = "hold"
            if mode != "bypass":
                if not self.state.convective_hold_said:
                    self.state.convective_hold_said = True
                    self.state.wind_hold_since = now
                    log.info("holding departure: thunderstorm at the field")
                    self._emit("info",
                               "Holding departure: thunderstorm at the field",
                               "autonomous.weather.hold")
                elif now - self.state.wind_hold_since > 1200.0:
                    self._set_error("Thunderstorm over the field for twenty "
                                    "minutes; not departing into it")
                return False
        _head, cross, tail = self._runway_wind(
            weather, self.state.runway_heading)
        xlim, tlim = self._wind_limits()
        if cross > xlim or tail > tlim:
            if not self.state.wind_hold_said:
                self.state.wind_hold_said = True
                self.state.wind_hold_since = now
                log.info("holding departure: %.0f kt crosswind, %.0f kt "
                         "tailwind (limits %.0f/%.0f)",
                         cross, tail, xlim, tlim)
                self._emit(
                    "info",
                    f"Holding departure: {cross:.0f} kt crosswind, "
                    f"{tail:.0f} kt tailwind (limits {xlim:.0f}/"
                    f"{tlim:.0f})", "autonomous.weather.hold")
            elif now - self.state.wind_hold_since > 1200.0:
                self._set_error("Departure wind beyond limits and not "
                                "improving")
            return False
        # Cleared: the clocks go back to zero, so the next cell or gust
        # is a new hold -- not an instant failure on the old one's time.
        self.state.wind_hold_said = False
        self.state.convective_hold_said = False
        self.state.wind_hold_since = 0.0
        return True

    def _landing_wind_bad(self, state) -> bool:
        """Whether the wind on the landing runway is past the limits."""
        if not self.state.runway_heading:
            return False
        destination = getattr(self.session, "destination", None)
        weather = self._field_weather(destination)
        if not self._weather_gate_usable(weather, report=False,
                                         airport=destination):
            return False
        _head, cross, tail = self._runway_wind(
            weather, self.state.runway_heading)
        if not (math.isfinite(cross) and math.isfinite(tail)):
            return False
        xlim, tlim = self._wind_limits()
        return cross > xlim or tail > tlim

    def _weather_below_minima(self, state) -> bool:
        """Whether the field's own report puts the approach out: the
        ceiling under the minima, or the visibility under what the
        approach can be flown to. A field that does not report is not a
        field below minima -- only a current own-field report can say that."""
        destination = getattr(self.session, "destination", None)
        weather = self._field_weather(destination)
        if weather is None or not getattr(weather, "raw", ""):
            return False
        if not self._weather_gate_usable(weather, report=True,
                                         airport=destination):
            return False
        heights = []
        for cover, height in getattr(weather, "clouds", None) or []:
            if cover not in ("BKN", "OVC", "VV"):
                continue
            try:
                value = float(height)
            except (TypeError, ValueError, OverflowError):
                continue
            if math.isfinite(value) and value >= 0.0:
                heights.append(value)
        ceiling = min(heights, default=None)
        try:
            minima = float(self.state.minima_ft or 200.0)
        except (TypeError, ValueError, OverflowError):
            minima = 200.0
        if not math.isfinite(minima):
            minima = 200.0
        if ceiling is not None and ceiling + 50.0 < minima:
            return True
        recipe = self.state.approach_recipe
        floor_sm = 1.5 if getattr(recipe, "circling", False) else (
            0.75 if getattr(recipe, "family", "") in ("ils", "rnav")
            else 1.0)
        visibility = getattr(weather, "visibility_sm", None)
        if visibility is None:
            visibility_sm = 10.0
        else:
            try:
                visibility_sm = float(visibility)
            except (TypeError, ValueError, OverflowError):
                return False
            if not math.isfinite(visibility_sm) or visibility_sm < 0.0:
                return False
        # Zero visibility is a report, not a missing one.
        return visibility_sm < floor_sm

    def _vmc_for_vfr(self, state) -> bool:
        """Whether a VFR leg could actually be released here: the weather
        reported at both ends is at or above the control-zone minima the
        controller judges a release by (``atc.svfr``). A field that does
        not report, or a realism that never refuses, holds nobody back.
        """
        realism = getattr(getattr(self, "brain", None), "realism", None)
        if realism is not None and not getattr(realism, "special_vfr", True):
            return True
        region_for = getattr(getattr(self, "brain", None), "region_for", None)
        for airport in (getattr(self.session, "departure", None)
                        or self._get_current_airport(),
                        getattr(self.session, "destination", None)):
            if airport is None:
                continue
            weather = self._field_weather(airport)
            if weather is None or not getattr(weather, "raw", ""):
                continue
            if str(getattr(weather, "source", "") or "").startswith("nearest "):
                # ``weather_for`` borrows the nearest reporting field for
                # wind and advisory context, but that is not this field's
                # observation. The release rule above is explicit: a field
                # that does not report holds nobody back. Treating a low
                # overcast fifty miles away as EBSH's own sky refiled the
                # explicitly-VFR EBSH-EBSP chain IFR and then forced its
                # visual circuit to the instrument stabilization gate.
                continue
            observed = getattr(weather, "observed_utc", "") or ""
            if observed:
                from ...weather.metar import CURRENT_OBS_AGE_S, observation_age_s
                age = observation_age_s(observed)
                if age is not None and age > CURRENT_OBS_AGE_S:
                    continue
            try:
                from ..svfr import _VMC, _VMC_DEFAULT, visibility_m
                region = (region_for(airport.ident)
                          if region_for is not None else "icao")
                vmc_ceiling, vmc_visibility = _VMC.get(
                    region, _VMC_DEFAULT)
                # The filing's ceiling is the observation's, not the
                # simulator's sky: ``ceiling_ft`` blanks the layers
                # when the merged weather is sim-sourced because the
                # *release* is judged against the sky the plane flies
                # in -- but the filing is paperwork, and the paperwork
                # is the METAR. A field reporting OVC004 files IFR even
                # if someone painted the sim's sky clear.
                ceiling = min(
                    (float(h) for cover, h in
                     getattr(weather, "clouds", None) or []
                     if cover in ("BKN", "OVC", "VV")),
                    default=float("inf"))
                if ceiling < vmc_ceiling \
                        or visibility_m(weather) < vmc_visibility:
                    return False
            except Exception:
                log.debug("VMC check for %s failed",
                          getattr(airport, "ident", "?"), exc_info=True)
        return True

    def _ifr_required(self, state) -> bool:
        """Whether the leg is filed and flown IFR, decided the way a crew
        files it: the aircraft's operation first, then the weather it
        would fly in.

        A transport never goes VFR -- the airliner, the business jet and
        the turboprop twin file IFR whatever the sky; a schedule is not
        cancelled for a clear one. A light aeroplane truly may go VFR,
        and does where the weather reported at both ends leaves the
        control zones at VMC -- the same minima the controller answers a
        release by. Below VMC there is no VFR to be had, so the flight
        files IFR. The pilot's own preference (``autonomous_request_ifr``)
        comes first of all: off, only VFR is ever flown, and where the
        weather refuses a release the flight does not go at all.
        """
        if not self._request_ifr:
            return False
        # The filing outranks the weather and the airframe: a flight
        # plan (SimBrief, the chain's own, or the rules the pilot set
        # on the flight) that says IFR is flown IFR -- a C172 on an IFR
        # plan asks for the clearance it was filed under, not a VFR
        # release the sky happens to allow, and a helicopter's plan is
        # as much a plan as a wing's is.
        if getattr(self.session, "ifr", False):
            return True
        from .. import aircraft_class as ac
        cls = getattr(self, "_aircraft_class", "") or ac.AIRLINER
        if cls in (ac.AIRLINER, ac.BUSINESS_JET, ac.TURBOPROP_TWIN):
            return True
        # An explicit VFR filing is a filing too. The leg validation's
        # C172 had ``ifr_setting`` false, yet the night heuristic silently
        # rewrote it into an IFR clearance at an uncontrolled field. Night
        # VFR is a qualification question, not an automatic IFR filing;
        # where the reported weather is VMC the crew's chosen rules stand.
        # Actual IMC still files IFR rather than inventing a VFR release.
        explicit_vfr = getattr(self.session, "ifr_setting", True) is False
        if explicit_vfr and self._vmc_for_vfr(state):
            return False
        # Night is the other thing a light pilot files around: outside
        # the US the rating to fly VFR in the dark is its own paper
        # (SERA.5010 -- the FAA's 91.155 keeps night VFR ordinary), so
        # the Skyhawk over Calais after sunset goes on a plan like the
        # one it would file for cloud.
        if cls in (ac.PISTON_SINGLE, ac.PISTON_TWIN, ac.TURBOPROP_SINGLE):
            airport = (getattr(self.session, "departure", None)
                       or self._get_current_airport())
            region_for = getattr(getattr(self, "brain", None),
                                 "region_for", None)
            region = (region_for(getattr(airport, "ident", "") or "")
                      if region_for is not None else "icao")
            if region != "faa":
                from ..svfr import is_night
                lat = (float(getattr(state, "latitude", 0.0) or 0.0)
                       or float(getattr(airport, "lat", 0.0) or 0.0))
                lon = (float(getattr(state, "longitude", 0.0) or 0.0)
                       or float(getattr(airport, "lon", 0.0) or 0.0))
                if is_night(lat, lon, region):
                    return True
        return not self._vmc_for_vfr(state)

    def _divert_for_weather(self, state) -> None:
        """Two attempts at a destination the weather keeps shutting: the
        alternate gets the flight instead, said like a pilot would."""
        dest = self._pick_alternate(state)
        if dest is None:
            self.state.weather_gas = 0
            self.state.weather_ga_active = False
            hist = getattr(self, "_wind_z_hist", None)
            if hist is not None:
                hist.clear()
            self._wind_z_hist_at = None
            self._wind_z_hist_phase = None
            self.state.windshear_since = 0.0
            self._emit("error",
                       "Destination weather below limits and no alternate "
                       "in reach; trying the approach again",
                       "autonomous.weather.no_alternate")
            return
        self._emit("info",
                   f"Weather below limits at the destination: diverting "
                   f"to {dest.ident}", "autonomous.weather.divert")
        if self.crew.transmit:
            with contextlib.suppress(Exception):
                self.crew.transmit(
                    f"diverting to {dest.ident}, weather below minima")
        self.session.destination = dest
        self.state.weather_gas = 0
        self.state.weather_ga_active = False
        self._route_diversion(state)

