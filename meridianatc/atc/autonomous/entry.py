from __future__ import annotations

from ._shared import (
    AutonomousPhase,
    AutonomousState,
    FlightSession,
    Phase,
    autofly_limit,
    haversine_nm,
    log,
    time,
)


class EntryMixin:
    # -- entry -------------------------------------------------------------

    def _detect_flight_mode(self, session: FlightSession) -> str:
        """Resolve ``fixed_wing``, ``rotorcraft``, or ``powered_lift`` via aircraft catalog."""
        from .. import aircraft_catalog

        try:
            state = self.get_state()
        except Exception:
            state = None
        icao = getattr(getattr(session, "aircraft", None), "type_code", "") or ""
        title = getattr(getattr(session, "aircraft", None), "title", "") or ""
        if state is not None and getattr(state, "connected", False):
            profile = aircraft_catalog.profile_for(icao, title, state=state)
            self._aircraft_class = profile.aircraft_class
            return profile.flight_mode
        if getattr(getattr(session, "profile", None), "kind", "") == "helicopter":
            from .. import aircraft_class as ac
            self._aircraft_class = ac.HELICOPTER
            return "rotorcraft"
        profile = aircraft_catalog.profile_for(icao, title, state=None)
        self._aircraft_class = profile.aircraft_class
        return profile.flight_mode

    @property
    def enabled(self) -> bool:
        return self._enabled

    def enable(self, *, _begin: bool = True) -> None:
        with self._control_lock:
            self._enabled = True
            self._disabled_reason = ""
            self.config.immersion.autonomous_flight = True
            if _begin and self.session is not None and self.state.phase in (
                    AutonomousPhase.INIT, AutonomousPhase.COMPLETE,
                    AutonomousPhase.ERROR, AutonomousPhase.SHUTDOWN):
                self.begin_flight(self.session)

    def disable(self) -> None:
        """Stop the FO's hands, then hand the aeroplane back."""
        with self._control_lock:
            self._enabled = False
            self.config.immersion.autonomous_flight = False
            self._handoff()

    def _waiting_for_simulator(self, aircraft) -> bool:
        """The manual placeholder is not a verdict while a simulator is
        expected. The link connects asynchronously, so the first reads of
        a session are the manual source the engine holds the position with
        until X-Plane or MSFS answers -- and the same placeholder reappears
        when a live link is lost and being retried. Neither says what the
        simulator itself can do, so neither may condemn it: the link's
        recovery engages the FO when the capable source answers. A manual
        state with the simulator switched off (``--no-sim``) is the genuine
        case this returns False for."""
        return (getattr(aircraft, "source", "") == "manual"
                and bool(self.config.sim.enabled))

    def engage(self, session: FlightSession | None = None) -> bool:
        """The panel's engage, live: start the machine fresh wherever the
        aeroplane already is. False when there is no flight to fly yet --
        the next ``begin_flight`` picks the flag up instead."""
        with self._control_lock:
            self.enable(_begin=False)
            session = session or self.session
            if session is None:
                return False
            self.begin_flight(session)
        return True

    def disengage(self) -> None:
        """The panel's stop: same as ``disable`` -- off, controls handed
        back, config flag cleared so a restart does not fly itself."""
        self.disable()

    def _handoff(self) -> None:
        """Leave the aeroplane controllable the instant the FO lets go:
        surfaces centred, and every mode *this machine* engaged back off.

        The surfaces centre unconditionally -- a deflected elevator left
        from a flare is the worst souvenir there is. The AP and AT come
        off only where the FO turned them on: an autopilot the pilot
        engaged before the FO did is the pilot's, not this machine's to
        switch.
        """
        heli = self._heli
        if heli is not None and hasattr(heli, "handoff"):
            try:
                heli.handoff()
            except Exception:
                log.debug("rotorcraft handoff raised", exc_info=True)
        pl = getattr(self, "_powered_lift", None)
        if pl is not None and hasattr(pl, "handoff"):
            try:
                pl.handoff()
            except Exception:
                log.debug("powered-lift handoff raised", exc_info=True)
        spec = getattr(self, "_specialty", None)
        if spec is not None and hasattr(spec, "handoff"):
            try:
                spec.handoff()
            except Exception:
                log.debug("specialty handoff raised", exc_info=True)
        # A leg the sim's own pilot was flying comes back with the rest:
        # handing off with the AI still engaged leaves an aeroplane
        # nobody is managing.
        self._sim_ai_release(self._last_state)
        d = self._dir
        if d is None:
            return
        try:
            d.elevator(0.0)
            d.aileron(0.0)
            d.rudder(0.0)
            d.steering(0.0)
            d.center_controls()
            ap_owned = self.state.ap_master or getattr(self.state, "ap_wanted", False)
            if ap_owned:
                d.autopilot(False)
            if self.state.ap_apr_mode:
                d.approach(False)
                d.localizer(False)
            if self.state.ap_vs_mode:
                d.vs_hold(False)
            if self.state.ap_alt_mode:
                d.alt_hold(False)
            if self.state.ap_speed_mode:
                d.airspeed_hold(False)
                d.autothrottle_disconnect()
            if self._ap_mode == "managed" and ap_owned:
                d.level_change(False)
            state = self._last_state
            if state is None or getattr(state, "on_ground", True):
                d.throttle(0.0)
                d.throttle_idle()
                d.brakes(0.0)
            # Release sim-side overrides via the source API (falling back to event)
            # after surface centering so no override remains latched after disengage.
            if self.sim is not None and hasattr(self.sim, "release_overrides"):
                self.sim.release_overrides()
            elif getattr(state, "source", "") == "xplane":
                d.send(b"RELEASE_OVERRIDES", 0)
            d.reset()
        except Exception:
            log.debug("autonomous handoff raised", exc_info=True)
        self._last_lever = 0.0
        self._seed_control_learning()
        self._pedal_demand = 0.0
        self._demand_streak = 0
        self._steer_want = None
        self._turn_commit = 0
        self._turn_rate_dps = 0.0
        self._steer_last_hdg = None
        self._stall_last_hdg = None
        self._last_hdg = None
        self.state.ap_master = False
        self.state.ap_hdg_mode = False
        self.state.ap_nav_mode = False
        self.state.ap_alt_mode = False
        self.state.ap_vs_mode = False
        self.state.ap_speed_mode = False
        self.state.ap_apr_mode = False
        self.state.ap_wanted = False
        self.state.ap_requested_at = 0.0
        self.state.ap_engaged_seen = False
        self.state.ap_dropout_since = 0.0
        self.state.ap_retry_count = 0
        self.state.ap_last_retry_at = 0.0
        self.state.ap_fallback_active = False
        self.state.ap_fallback_reason = ""
        self.state.ap_confirm_since = 0.0
        self.state.upset_active = False
        self.state.upset_kind = ""
        self._climb_ctrl_state = None
        self._upset_state = None
        # The leg's learned trims and polarities are written down now --
        # a handoff at an error is exactly when they must not be lost.
        from .. import adaptation
        adaptation.save(force=True)

    def status(self) -> dict:
        """What the panel shows about the FO: on or off, and if on, what
        the machine is doing."""
        return {
            "available": self.sim is not None,
            "enabled": self._enabled,
            "disabled_reason": self._disabled_reason,
            "helicopter": self._is_helicopter,
            "flight_mode": getattr(self, "_flight_mode", "fixed_wing"),
            "phase": self.state.phase.value,
            "sub": self.state.sub or "",
            "pushback_direction": self.state.push_direction,
            "pushback_target_heading": self.state.push_target_heading,
            "error": (self.state.error_message
                      if self.state.phase == AutonomousPhase.ERROR else ""),
        }

    def _runway_spawn(self, state, session: FlightSession):
        """The runway end a ground spawn is physically lined up on.

        A simulator quick start puts the aeroplane on the runway itself,
        often aligned at the numbers. Airport geometry, not the session's
        initial PREFLIGHT label, is the evidence: inside the runway
        rectangle and pointing materially down it.
        """
        if state is None or not getattr(state, "connected", False) \
                or not getattr(state, "on_ground", True) \
                or not getattr(state, "has_position", True) \
                or getattr(self, "navdb", None) is None:
            return None
        lat = getattr(state, "latitude", None)
        lon = getattr(state, "longitude", None)
        if lat is None or lon is None:
            return None
        try:
            airport = self.navdb.home_airport(float(lat), float(lon))
        except Exception:
            airport = None
        if airport is None:
            airport = getattr(session, "departure", None)
        if airport is None:
            return None
        try:
            rows = list(self.navdb.runways(airport.ident) or [])
        except Exception:
            return None

        from ...navdata.db import bearing_deg, haversine_nm, normalize_runway
        from ..flying import offset_from_track

        wanted = normalize_runway(
            getattr(session, "departure_runway", "") or "")
        heading_now = float(getattr(state, "heading_true", 0.0) or 0.0)
        best = None
        for row in rows:
            coords = (getattr(row, "le_lat", None), getattr(row, "le_lon", None),
                      getattr(row, "he_lat", None), getattr(row, "he_lon", None))
            if None in coords:
                continue
            length_m = float(getattr(row, "length_ft", 0.0) or 0.0) * 0.3048
            if length_m <= 0.0:
                length_m = haversine_nm(
                    coords[0], coords[1], coords[2], coords[3]) * 1852.0
            width_m = max(
                float(getattr(row, "width_ft", 0.0) or 0.0) * 0.3048, 15.0)
            ends = (
                (normalize_runway(getattr(row, "le_ident", "") or ""),
                 coords[0], coords[1], coords[2], coords[3]),
                (normalize_runway(getattr(row, "he_ident", "") or ""),
                 coords[2], coords[3], coords[0], coords[1]),
            )
            for ident, end_lat, end_lon, other_lat, other_lon in ends:
                if not ident:
                    continue
                runway_heading = bearing_deg(
                    end_lat, end_lon, other_lat, other_lon)
                along_nm, across_nm = offset_from_track(
                    float(lat), float(lon), end_lat, end_lon, runway_heading)
                along_m = along_nm * 1852.0
                across_m = across_nm * 1852.0
                if abs(across_m) > width_m / 2.0 + 2.0 \
                        or along_m < -30.0 or along_m > length_m + 30.0:
                    continue
                hdg_err = abs((heading_now - runway_heading + 540.0)
                              % 360.0 - 180.0)
                if hdg_err > 35.0:
                    continue
                exact = bool(wanted and ident == wanted)
                score = (not exact, abs(across_m), hdg_err)
                if best is None or score < best[0]:
                    best = (score, ident, airport)
        if best is None:
            return None
        return {"airport": best[2], "runway": best[1]}

    def _runway_spawn_sub(self, state) -> str:
        """The preflight step a stationary runway spawn honestly starts at.

        A runway start with the engines already running is the quick-start
        the comment below has always assumed: its first decision is the
        clearance. A cold-and-dark runway start is not prepared merely
        because it is on the numbers; it begins with systems and the
        before-start cards, and the holding-point gate then cranks the
        engines before anyone calls ready.
        """
        out, seen = self._engines_out(state)
        return "clearance" if seen and not out else "systems"

    def _continue_departure_from_clearance(self, state) -> None:
        """Leave the clearance phase for the surface the aeroplane is on.

        A stand continues to pushback. A runway quick-start is already at
        the runway, so the same completed clearance leads to the holding
        point logic instead: the before-takeoff card, runway occupancy and
        the tower's takeoff clearance still gate the roll.
        """
        session = getattr(self, "session", None)
        spawn = (self._runway_spawn(state, session)
                 if session is not None else None)
        if spawn is None:
            if getattr(self.state, "parked_off_stand", False):
                on_water = hasattr(self, "_on_water") and self._on_water(state)
                if not on_water and not getattr(self.state, "chocks_removed", False):
                    self.director.remove_chocks()
                    self.state.chocks_removed = True
                if getattr(self.state, "gpu_connected", False):
                    self.director.gpu(False)
                    self.state.gpu_connected = False
                out, seen = self._engines_out(state)
                if seen and out:
                    self._transition(AutonomousPhase.PUSHBACK)
                else:
                    self._transition(AutonomousPhase.TAXI_OUT)
                    self._emit("info", "No stand pushback needed; taxiing from "
                               "where the last leg parked",
                               "autonomous.chain.off_stand")
            else:
                self._transition(AutonomousPhase.PUSHBACK)
            return
        if not getattr(session, "departure_runway", ""):
            session.departure_runway = spawn["runway"]
        self._find_runway(state)
        speed = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
        if speed > 10.0:
            self._transition(AutonomousPhase.TAKEOFF)
            self._goto_sub("roll")
        else:
            self._transition(AutonomousPhase.HOLDING_SHORT)
        self._emit("info", "Runway spawn: pushback skipped",
                   "autonomous.spawn.runway")

    def _reconcile_first_live_spawn(self, state) -> None:
        """Re-place an early ground phase when the first real telemetry
        says the simulator spawned the aeroplane on a runway.

        Flights often begin while the source is still the manual placeholder;
        the entry decision then has no position to read. That placeholder is
        not a verdict. The first connected read is the first honest chance to
        tell a stand from the runway, so the correction happens once there --
        before a pushback call can strand a runway quick-start waiting for a
        tug that was never needed.
        """
        # Re-resolve the learned store before the tick's controllers run:
        # live identification can settle after the session was built, and
        # the adaptive switches can change mid-flight.
        self._sync_adaptation(state)
        if getattr(self, "_spawn_reconciled", False):
            return
        session = getattr(self, "session", None)
        if session is None:
            self._spawn_reconciled = True
            return
        if not getattr(state, "has_position", True):
            # A just-connected source can answer before its first real
            # coordinates arrive. Do not spend the one correction on that
            # placeholder; the next tick with a position is the first honest
            # read.
            return
        self._spawn_reconciled = True
        early = (AutonomousPhase.PREFLIGHT, AutonomousPhase.REQUEST_CLEARANCE,
                 AutonomousPhase.PUSHBACK, AutonomousPhase.TAXI_OUT)
        if not getattr(state, "on_ground", True):
            if self.state.phase in early:
                # The first live read can contradict the placeholder the
                # entry decision was made from. An airborne quick-start must
                # join the airborne machine, not continue into preflight's
                # clearance call and ask the tower for a departure while
                # already inbound.
                phase, sub = self._entry_phase(session)
                if self.state.phase != phase:
                    self._transition(phase)
                if sub:
                    self._goto_sub(sub)
            return
        if self.state.phase not in early:
            return
        if self._runway_spawn(state, session) is None:
            return
        speed = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
        if speed > 10.0:
            # A roll already moving cannot wait for the clearance workflow
            # to notice it. Join the takeoff the airframe is physically on.
            self._continue_departure_from_clearance(state)
        elif self.state.phase == AutonomousPhase.PREFLIGHT:
            # The manual placeholder never ran the preflight it chose: the
            # first live read is still before the first checklist action.
            # A ready-on-the-runway spawn joins at the clearance decision;
            # a cold one joins at the systems it still has not powered.
            self._goto_sub(self._runway_spawn_sub(state))
        elif self.state.phase in (AutonomousPhase.PUSHBACK,
                                  AutonomousPhase.TAXI_OUT):
            # These two are already the wrong answer to a runway spawn. The
            # earlier two still have their clearance step ahead of them, and
            # that step now leaves by surface geometry itself.
            self._continue_departure_from_clearance(state)

    def _entry_phase(self, session: FlightSession):
        """Where an engage joins the flight, by where the aeroplane is.

        A ground start walks the whole machine from preflight; an engage
        in the air must not -- a FO asked to take over on climbout who
        began by running the before-start checklist would fly the
        aeroplane into whatever was in front of it.
        """
        try:
            state = self.get_state()
        except Exception:
            state = None
        if state is None or not getattr(state, "connected", False) \
                or getattr(state, "on_ground", True):
            spawn = (self._runway_spawn(state, session)
                     if session is not None else None)
            if spawn is not None:
                if not getattr(session, "departure_runway", ""):
                    session.departure_runway = spawn["runway"]
                speed = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
                self._find_runway(state)
                if speed > 10.0:
                    # Already rolling down the strip: braking that back into
                    # a hold because the session was born as PREFLIGHT would
                    # be the unsafe answer. Join the roll the aeroplane is on.
                    return AutonomousPhase.TAKEOFF, "roll"
                # A runway quick-start begins with the aeroplane already
                # prepared, but the flight still needs the clearance or
                # release its rules require. Join preflight at that decision;
                # its exit then follows surface geometry rather than always
                # inventing a stand and a tug. A cold runway start is not
                # prepared merely by being there: it begins with systems.
                return AutonomousPhase.PREFLIGHT, self._runway_spawn_sub(state)
            if session is not None and (
                    getattr(session, "cleared_takeoff", False)
                    or getattr(session, "lined_up", False)
                    or getattr(session, "phase", None) in (
                        Phase.HOLDING_SHORT, Phase.LINED_UP,
                        Phase.TAKEOFF)) \
                    and float(getattr(state, "ground_speed_kt", 0.0)
                              or 0.0) <= 10.0:
                # Re-engaged where the leg already was: at the bars
                # under, or waiting on, the takeoff clearance -- not
                # walked back to a preflight the flight is long past,
                # whose next radio call asked the tower for a pushback.
                return AutonomousPhase.HOLDING_SHORT, ""
            return AutonomousPhase.PREFLIGHT, "systems"
        session_phase = getattr(session, "phase", Phase.PREFLIGHT)
        if session_phase in (Phase.APPROACH, Phase.LANDING):
            return AutonomousPhase.APPROACH, "intercept"
        if session_phase == Phase.DESCENT:
            return AutonomousPhase.DESCENT, ""
        if session_phase == Phase.ENROUTE and session is not None:
            destination = getattr(session, "destination", None)
            if destination is not None and getattr(state, "has_position", False):
                try:
                    distance = state.distance_to(
                        getattr(destination, "lat", 0.0),
                        getattr(destination, "lon", 0.0))
                except Exception:
                    distance = haversine_nm(
                        getattr(state, "latitude", 0.0),
                        getattr(state, "longitude", 0.0),
                        getattr(destination, "lat", 0.0),
                        getattr(destination, "lon", 0.0))
                agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
                vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
                if distance <= 15.0 and agl <= 3000.0 and vs <= 500.0:
                    # An airborne start already low inside the terminal
                    # area is an arrival, not a departure to climb away
                    # from. Joining the approach machine is also what makes
                    # the first radio call an inbound check-in rather than
                    # the preflight machine's impossible VFR departure ask.
                    return AutonomousPhase.APPROACH, "intercept"
        target = self._altitude_target(state)
        altitude = float(getattr(state, "altitude_ft", 0.0) or 0.0)
        if target and altitude > target + 500.0:
            return AutonomousPhase.DESCENT, ""
        if target and abs(altitude - target) <= 500.0:
            return AutonomousPhase.CRUISE, ""
        return AutonomousPhase.CLIMB, ""

    def _reset_scratch(self) -> None:
        """The instance-level scratch a new leg must not inherit.

        ``self.state`` is replaced outright for a new flight; these are
        the fields that live on the machine itself -- the control loops'
        memory (an integrator wound by the last leg's go-around would
        start this leg's throttle where that one ended), the radio and
        checklist bookkeeping, and the push/taxi flags. Left over, they
        are how the second leg flies the first leg's ghosts.
        """
        self._pids = {}
        self._wind_z_hist.clear()
        self._ga_flag_seen = False
        self._emergency_level = 0
        self._fuel_known = False
        self._fuel_capacity_seen = 0.0
        # The debounce clocks a watch armed last leg belongs to last
        # leg's sky: a shortage or a dead NAV still timing when the
        # flight changed must not fall over the line on this leg's
        # first tick.
        self._fuel_leg_since = 0.0
        self._fuel_min_since = 0.0
        self._depart_fuel_wrote_at = 0.0
        self._flow_ema = 0.0
        self._flow_ema_at = 0.0
        self._electrical_since = 0.0
        self._engines_since = 0.0
        self._nav_off_since = 0.0
        self._divert_pending = False
        # The FMS writes each departure wants -- the present-position
        # direct on the climb's first NAV, and the vector rewrite --
        # were spent on the last leg's climb; this leg's gets its own.
        self._fms_direct_done = False
        self._vector_fms_hdg = None
        self._checklist_item_id = 0
        self._checklist_item_since = 0.0
        self._checklist_perform_since = 0.0
        self._checklist_sent = set()
        self._checklist_active = ""
        self._checklist_last_now = 0.0
        self._dialled_at = float("-inf")
        self._comms_settled = True
        self._call_tried_at = float("-inf")
        self._call_on = ""
        self._last_busy_at = float("-inf")
        self._last_lever = 0.0
        self._flaps_asked = 0.0
        self._flaps_commanded = None
        self._lever_at = 0.0
        self._ground_still_since = 0.0
        self._held_at_split = False
        self._taxi_announced = False
        self._taxi_in_announced = False
        self._pickup_announced = False
        self._taxi_reask = False
        self._taxi_reasks = 0
        # The once-per-arrival stale-route cleanup is once per leg, not
        # once per process: a chained arrival otherwise keeps the previous
        # airport's taxi route because the cleanup was spent on leg one.
        self._arrival_taxi_reset = False
        self._off_path_since = 0.0
        self._self_plan_at = float("-inf")
        # The brake check belongs to a leg's first roll: a new flight
        # gets the pedal squeeze its taxi deserves.
        self._brake_checked = False
        self._brake_check_until = 0.0
        # The approach circuit and engine-limit memory belong to the
        # last leg's field and powerplant: a rejoin path pointed at the
        # previous airport, a crab angle learned on its wind, a lever
        # cap walked down by its hot engine, and the engine roster it
        # reported all start clean here.
        self._rejoin_path = None
        self._crab_deg = 0.0
        self._unstable_since = None
        self._ga_marked_at = 0.0
        self._ga_slow_since = None
        self._recovery_at = 0.0
        self._weather_reclearance_at = 0.0
        self._query_answered_at = -1.0
        self._intentions_answered_at = -1.0
        self._unstick_roll_since = 0.0
        self._over_since = {}
        self._limit_cap = 1.0
        self._limit_clean = 0.0
        self._limit_step = 0.0
        self._engines_live = set()
        self._backtrack_blocked = False
        self._spawn_reconciled = False
        self._flc_refused = False
        self._flc_vs = 0.0
        self._flc_asked_at = 0.0
        self._speed_bug_kt = 0.0
        self._throttle_at_stop = False
        self._climb_target_warned = False
        self._at_distrusted = False
        self._at_bad_since = 0.0
        self._bus_volts_ref = 0.0
        self._low_volts_since = 0.0
        self._low_volts_said = False
        self._mixture_leaned = False
        self._mixture_setting = 1.0
        self._condition_at = 0.0
        self._fuel_switch_at = 0.0
        self._no_oxygen_warned = False
        self._oxygen_on_said = False
        self._oxygen_action_at = 0.0
        self._flaps_owed = None
        self._off_ground_since = 0.0
        self._lineup_done = False
        self._lineup_on = None
        self._lineup_synth = None
        self._lineup_progress = 0.0
        self._taxi_route = None
        self._taxi_progress = 0.0
        self._stand_overshot = False
        self._stranded_rejoin = False
        self._taxi_rejoin_override = False
        self._strobe_for_crossing = False
        self._taxi_engine_restart_at = None
        self._self_plan_in_at = float("-inf")
        self._com_dial_target = None
        self._com_dialled_at = 0.0
        self._com_retry_at = float("-inf")
        self._procedure_path_key = None
        self._procedure_path_index = 0
        self._circle_seg = None
        self._circle_seg_at = 0.0
        self._circuit_pursue = None
        self._circuit_pursue_pt = None
        self._ready_asked_on = ""
        self._ready_asked_at = 0.0
        self._departure_deviation_said = False
        self._weather_deviation_requested_at = 0.0
        self._step_climb_asked_at = 0.0
        self._step_climb_session = None
        self._step_climb_level = 0.0
        self._step_climb_level_at = 0.0
        self._step_climb_reference_lb = 0.0
        self._step_climb_fuel_burned_lb = 0.0
        self._step_climb_fuel_at = 0.0
        self._tod_planned_alt_ft = 0.0
        self._touchdown_since = 0.0
        self._last_ga_flap_at = 0.0
        self._short_final_ap_at = 0.0
        self._steer_last_hdg = None
        self._steer_hdg_at = 0.0
        self._stall_last_hdg = None
        self._stall_last_hdg_at = 0.0
        self._last_hdg = None
        # The flare's learned sink telemetry belongs to the flare that
        # measured it: a new leg starts with none, not the previous leg's.
        self._flare_sink = 0.0
        self._flare_sink_at = 0.0
        # Additional per-leg state that must not leak across chained legs
        # or aircraft switches.
        self._first_tick_mono = None
        self._load_on_ground = None
        self._ga_revision_seen = None
        self._weather_deviation_request_sent = False
        self._weather_deviation_request_why = ""
        self._weather_deviation_plan = None
        self._urgent_deviation_side = ""
        self._rejoin_completed = False
        self._circle_missed_close = False
        self._crank_event_sent = False
        self._crank_lit_count = 0
        self._crank_throttle_cracked = False
        self._backtrack_turned = False
        self._stop_since = None
        self._rolling_stop_since = None
        self._lineup_settling = False
        self._divert_from_ident = None
        self._taxi_in_still_since = 0.0
        self._at_seen_working = False
        self._terrain_floor_active = False
        self._flc_off_at = 0.0
        self._brake_stuck_warned = False
        self._climb_speed_warned = False
        self._climb_ctrl_state = None
        self._upset_state = None
        st = getattr(self, "state", None)
        if st is not None:
            st.ap_wanted = False
            st.ap_requested_at = 0.0
            st.ap_engaged_seen = False
            st.ap_dropout_since = 0.0
            st.ap_retry_count = 0
            st.ap_last_retry_at = 0.0
            st.ap_fallback_active = False
            st.ap_fallback_reason = ""
            st.ap_confirm_since = 0.0
            st.upset_active = False
            st.upset_kind = ""
        self._seed_control_learning()

    def _seed_control_learning(self) -> None:
        """The scratch state the airframe's learned store preloads.

        A fresh leg starts where the last leg on this model ended: the
        steering polarity it was measured to have, the yaw authority a
        unit of tiller buys, and the vote tally those were decided by.
        With no store -- a model the simulator never named, or the
        setting off -- every seed is the untried one.
        """
        adapt = getattr(self, "_adapt", None)
        if adapt is not None and getattr(adapt, "enabled", False):
            # The stored polarity and the vote tally are two views of the
            # same measurement: an explicit manual steer.flip is honoured
            # on every transport (the ground tracker persists flips there
            # now), and a negative steer tally is itself evidence of a
            # reversed axis. Neither is erased by the source's name.
            votes = int(adapt.signs.get("steer", 0))
            self._pedal_flip = bool(
                adapt.value("steer.flip", 0.0) > 0.5 or votes < 0)
            self._pedal_votes = votes
            self._yaw_authority = adapt.value("steer.authority", 0.0)
            # The authority measured at each speed is its own figure:
            # bands a previous flight filled are preloaded, and a store
            # that only carries the legacy whole-speed number leaves
            # every band to seed from it at first use.
            self._yaw_authority_b = {
                i: v for i in range(6)
                if (v := adapt.value(f"steer.authority.{i}", 0.0)) > 0.0}
            self._brake_authority_b = {
                i: v for i in range(6)
                if (v := adapt.value(f"brake.authority.{i}", 0.0)) > 0.0}
        else:
            self._pedal_flip = False
            self._pedal_votes = 0
            self._yaw_authority = 0.0
            self._yaw_authority_b = {}
            self._brake_authority_b = {}
        self._broke_lever = None

    def begin_flight(self, session: FlightSession) -> None:
        """Start a new autonomous flight, serialized against control ticks."""
        with self._control_lock:
            self._begin_flight(session)

    def _begin_flight(self, session: FlightSession) -> None:
        self.session = session
        # The config's own word on chaining, re-read each flight: an
        # emergency's kill is this flight's, not the program's.
        self._chained = bool(
            self.config.immersion.autonomous_chained_flights)
        aircraft = self.get_state()
        if (self._enabled and aircraft is not None
                and autofly_limit(aircraft)
                and not self._waiting_for_simulator(aircraft)):
            self._enabled = False
            self._disabled_reason = autofly_limit(aircraft)
            self._handoff()
            self._emit("info", autofly_limit(aircraft), "log.autofly_unavailable")
        self.state = AutonomousState()
        # What this airframe has taught the loops before, resolved for
        # the model actually in the sim -- before the scratch state and
        # the rotorcraft controller are seeded from it.
        from .. import adaptation
        self._adapt = adaptation.for_session(
            session, enabled=self._adaptive, state=aircraft)
        title, type_code = self._aircraft_identity(aircraft)
        self._adapt_signature = (
            adaptation.aircraft_key(title, type_code), bool(self._adaptive))
        self._adapt_managed = True
        self._aircraft_identity_seen = (title, type_code)
        self._pid_policy = bool(self._use_pids)
        self.state.phase, sub = self._entry_phase(session)
        self.state.phase_entered_at = time.monotonic()
        self._goto_sub(sub)
        if self._dir is not None:
            self._dir.reset()
        if getattr(self, "_concorde_systems", None) is not None:
            self._concorde_systems.reset()
        self._perf = None
        self._speeds = None
        self._gains = None
        self._heli = None
        self._powered_lift = None
        self._specialty = None
        self._reset_scratch()
        # A new ownership boundary starts from a clean control ownership
        # boundary too. X-Plane's joystick override flags are simulator
        # state, not process state: a killed or crashed prior backend can
        # leave them latched into the next flight, where the "fresh" run
        # is secretly flown by the last run's frozen stick positions.
        # Physical joystick input is not an override; releasing these is
        # exactly the handoff the old process never got to make.
        sim = getattr(self, "sim", None)
        if sim is not None and hasattr(sim, "release_overrides"):
            try:
                sim.release_overrides()
            except Exception:
                log.debug("begin-flight override release raised", exc_info=True)
        # Detect flight mode before performance so mode-specific profiles apply.
        flight_mode = self._detect_flight_mode(session)
        self._flight_mode = flight_mode
        self._is_helicopter = (flight_mode == "rotorcraft")
        # Compute aircraft performance for chain planning
        self._compute_aircraft_performance(session)
        if aircraft is not None:
            self._cap_cruise_for_physiology(session, aircraft)
        if flight_mode == "rotorcraft":
            from ..autonomous_heli import RotorcraftFlight

            self._heli = RotorcraftFlight(self)
            self._heli.begin(session)
        elif flight_mode == "powered_lift":
            from .powered_lift import PoweredLiftFlight

            self._powered_lift = PoweredLiftFlight(self)
            self._powered_lift.begin(session)
        elif flight_mode in ("glider", "airship", "gyroplane"):
            from .specialty import make_specialty_flight

            self._specialty = make_specialty_flight(flight_mode, self)
            if self._specialty is not None:
                self._specialty.begin(session)
        # A leg handed to the sim's own pilot on the last flight is taken
        # back before this one starts: the delegation flag belongs to a
        # leg, never to the aeroplane.
        self._sim_ai_release(self._last_state)
        self._sim_ai_said = False
        # The engine calls this for every new session, engaged or not --
        # only the engaged machine gets to announce itself.
        if self._enabled:
            self._emit("info", "Autonomous flight started",
                       "autonomous.started")

    def _cap_cruise_for_physiology(self, session, aircraft) -> None:
        """Keep a filed cruise out of the hypoxia heights with no oxygen.

        The controller's clearance and the FO's envelope both read the
        session level; capping it once here keeps the two from filing a
        level the aeroplane then refuses to fly.
        """
        type_code = (getattr(aircraft, "type_code", "")
                     or getattr(session.aircraft, "type_code", ""))
        if type_code and type_code != getattr(aircraft, "type_code", ""):
            # A no-sim/manual flight often knows the type only because the
            # pilot filed it. The session aircraft is the same aeroplane;
            # use that type for the pressurisation question rather than
            # treating an empty manual dataref as an unpressurised piston.
            from contextlib import suppress
            from dataclasses import replace
            with suppress(TypeError):
                aircraft = replace(aircraft, type_code=type_code)
        ceiling = self._physiological_ceiling(aircraft)
        cruise = float(getattr(session, "cruise_altitude_ft", 0.0) or 0.0)
        if ceiling and (not cruise or cruise > ceiling):
            session.cruise_altitude_ft = ceiling

    def set_chain_flights(self, flights: list[dict]) -> None:
        """Set up chained flights from a list of flight plans."""
        self.state.chain_flights = flights
        self.state.chain_flight_index = 0

