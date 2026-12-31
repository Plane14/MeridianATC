from __future__ import annotations

import math

from ._shared import (
    AutonomousPhase,
    Phase,
    autofly_limit,
    capabilities,
    log,
    threading,
    time,
)
from .autopilot_guard import _HAND_FLOWN_SUBS


class LoopMixin:
    # -- the loop ------------------------------------------------------------

    def tick(self) -> None:
        """Main autonomous flight loop, run by the controls lane."""
        lock = getattr(self, "_control_lock", None)
        if lock is None:
            # Unit tests often build the FO with __new__; production assigns
            # the lock in AutonomousFlight.__init__ before the lanes exist.
            lock = self._control_lock = threading.RLock()
        with lock:
            self._tick_locked()

    def _tick_locked(self) -> None:
        if not self._enabled:
            return

        state = self.get_state()
        if state is None or not state.connected:
            return
        if getattr(state, "paused", False) or getattr(state, "stalled", False):
            # Simulator is paused or stalled on a scenery frame: freeze all PIDs,
            # learning, and timers until live frames resume.
            return
        if getattr(state, "crashed", False):
            import time as _time
            now_mono = _time.monotonic()
            first_at = getattr(self, "_first_tick_mono", None)
            if first_at is None:
                self._first_tick_mono = now_mono
                first_at = now_mono
            settled = now_mono - first_at > 10.0                 and now_mono - getattr(self, "_reloc_mono", 0.0) > 10.0
            if not settled:
                # X-Plane does not reliably clear has_crashed across a
                # flight reload: a chain born in the seconds after one
                # inherits the wreckage flag of the flight that died and
                # condemns itself at birth -- exactly what killed the
                # first post-stall validation chain four seconds in.
                # Crash evidence only counts once the flight has been
                # alive long enough to have crashed on its own.
                return
            # A crash is terminal evidence, not a landing or a state to keep
            # flying through. X-Plane may reset the airframe afterwards, but
            # that reset is a new flight rather than a recovery by this one.
            self._enabled = False
            self._disabled_reason = "Aircraft crashed; autonomous flight terminated"
            self._handoff()
            self._emit("error", self._disabled_reason, "autonomous.crashed")
            return
        if getattr(state, "relocated", False):
            import time as _time
            self._reloc_mono = _time.monotonic()
            for pid in getattr(self, "_pids", {}).values():
                pid.reset(pid.output)
            self._steer_last_hdg = None
            self._steer_hdg_at = 0.0
            self._stall_last_hdg = None
            self._stall_last_hdg_at = 0.0
            self._stall_last_yaw_rate = 0.0
            self._flow_ema = None
            self._flaps_owed = None
            self._flaps_commanded = None
            self._last_hdg = None
            self._climb_ctrl_state = None
            self._upset_state = None
            reset_upset = getattr(self, "_reset_upset_guard", None)
            if callable(reset_upset):
                reset_upset()
            if getattr(self, "_heli", None) is not None:
                heli = self._heli
                heli._pedal_at = 0.0
                heli._cyc_at = 0.0
                heli._att_at = 0.0
                heli._deck_hdg = None
                heli._deck_rate_hdg = None
                heli._touchdown_committed = False
                heli._ground_contact_ticks = 0
                heli._ground_contact_since = 0.0
                heli._taxi_stopped_since = 0.0
                heli._taxi_prev_hdg = None
                heli._taxi_prev_at = 0.0
                heli._taxi_want_hdg = None
                heli._taxi_route_ref = None
                heli._off_path_since = 0.0
                heli._taxi_reask = False
                heli._hover_taxi_cross_track_m = 0.0
            if getattr(self, "_powered_lift", None) is not None:
                self._powered_lift._vector_at = 0.0
                self._powered_lift._hover_hdg = None
                self._powered_lift._land_hdg = None
            return
        reason = autofly_limit(state)
        if reason:
            if self._waiting_for_simulator(state):
                # The manual placeholder while the link is negotiated or
                # retried: not flying, but not condemned either -- the
                # capable source's first read is what the FO answers to.
                return
            self._enabled = False
            self._disabled_reason = reason
            self._handoff()
            self._emit("info", reason, "log.autofly_unavailable")
            return
        self._last_state = state
        self._reconcile_first_live_spawn(state)
        # What the loops have learned about this model is written down
        # on a slow clock while the flight runs, not only when it ends.
        if getattr(self, "_adapt", None) is not None:
            from .. import adaptation
            adaptation.save()
        if not self._can_fly_phase(state):
            self._manual_control_required()
            return
        if not capabilities(state.source).flight_axes and not self.state.ap_master:
            self.state.ap_master = self.director.autopilot(True)

        now = time.monotonic()
        self._log_telemetry(state, now)
        # The chain's silent wedges cost hours of validation because a
        # stopped aircraft is invisible from outside: the radio log keeps
        # talking while the aeroplane never moves. Once a minute the loop
        # says plainly where it is, what it is doing, and how fast -- the
        # first evidence a frozen chain was ever asked for.
        last_beat = getattr(self, "_state_beat_at", 0.0)
        if now - last_beat >= 60.0:
            self._state_beat_at = now
            log.info(
                "chain: phase=%s sub=%s gs=%.1fkt lat=%.5f lon=%.5f "
                "parkbrake=%s trap=%s thr=%.2f",
                getattr(self.state, "phase", None),
                getattr(self.state, "sub", None),
                getattr(state, "ground_speed_kt", 0.0) or 0.0,
                getattr(state, "latitude", 0.0) or 0.0,
                getattr(state, "longitude", 0.0) or 0.0,
                getattr(state, "parking_brake", None),
                getattr(state, "parking_brake_trap", None),
                (getattr(state, "throttle_pct", 0.0) or 0.0) / 100.0)

        # A helicopter is flown by its own controller, on every pass of the
        # loop rather than the fixed-wing action interval: the cyclic,
        # collective and pedals are closed-loop controls, not once-a-second
        # mode selections. The radio and the checklists are a FO's jobs
        # whatever it flies, so they run from here either way.
        self._manage_comms(state, now)
        self._drive_checklist(state, now)
        # The weather watch is a FO's job whatever is flown, like the
        # radios: a helicopter ices and is blown around as an aeroplane
        # does. The go-around parts are the fixed-wing phases' own.
        self._monitor_weather(state, now)
        # The engine watch runs on the same fast cadence: a needle past
        # the type's published red line is said once, and the lever cap
        # the throttle code reads is what keeps it off the line.
        self._watch_engines(state, now)
        # The cowl flaps ride the same watch: a lever change belongs to
        # the phase, a CHT running hot cannot wait for the next one.
        self._manage_cooling(state)
        # Neither can a tank running dry: an engine fed from an empty
        # tank with fuel still aboard is a selector position, and it is
        # moved now rather than after the engine has quit.
        self._manage_fuel_transfer(state)
        self._manage_fuel_tanks(state)
        # Airborne with the transponder still in standby is not a mode a
        # radar service can see properly; preflight may have run before the
        # bus or model accepted the selector, so altitude reporting is a
        # watch rather than a one-time write.
        self._manage_transponder(state, now)
        # And pitch trim that keeps winding while the aeroplane is
        # already flown is the second pilot on the axis: MeridianATC
        # never writes trim in flight, so continued motion is the sim's
        # own autopilot or autotrim fighting the elevator -- the live
        # King Air's stabiliser swinging 43% to -19% on the LECO final.
        self._watch_trim_fight(state, now)
        # And a turboprop's condition lever is the same kind of watch --
        # the fuel cock and the governor's floor in one handle, lifted
        # off a stop the phase cannot run on before the engine starves
        # or the prop refuses the power.
        self._manage_condition(state)
        # Oxygen is the same kind of watch: an unpressurised cabin does
        # not wait for the next one-second phase action before the masks
        # and valve are used.
        self._manage_oxygen(state)
        # Concorde's phase-dependent systems are the same kind of watch:
        # reheat and engine ratings follow speed, height and phase rather
        # than only a checklist line.
        concorde = getattr(self, "_concorde_systems", None)
        if concorde is not None:
            concorde.tick(self, state)
        self._manage_step_climb(state, now)
        if not self._enabled:
            return
        # Emergencies outrank the phase: a MAYDAY changes what the flight
        # is for before it changes where the aeroplane is pointed. The
        # rotorcraft watch runs here too -- its controller's tick is what
        # flies the autorotation that follows.
        self._monitor_emergency(state, now)
        # The load watch runs on the same fast cadence as the weather and
        # the emergencies -- a pull past the limit cannot wait for the
        # one-second mode selections, and its touchdown report edges off
        # the air->ground change wherever it happens.
        self._monitor_load(state, now)
        # A flap stage the speed gate refused is selected as soon as the
        # aeroplane has slowed to it.
        self._configure_owed(state)
        # See-and-avoid rides the same watch: a meeting a minute out is
        # a turn made now, not a go-around made at the merge.
        self._watch_traffic(state, now)
        # The stall watch runs on the same cadence: a trigger held past
        # a gust hands the axes to the recovery, which flies them every
        # tick until the wing is flying again -- no mode selection waits
        # on the one-second interval for that.
        was_stalling = self.state.stall_recovering
        self._monitor_stall(state, now)
        if self.state.stall_recovering:
            self._upset_state = None
            # The recovery flies the axes itself -- a sim AI left
            # engaged underneath it is two pilots on one yoke.
            self._sim_ai_release(state)
            if was_stalling:
                self._fly_stall_recovery(state, now)
            return
        if getattr(self, "_flight_control_check_active", False) \
                and (self._heli is not None
                     or getattr(self, "_powered_lift", None) is not None
                     or getattr(self, "_specialty", None) is not None):
            # Rotorcraft and powered-lift controllers write the same axes
            # every fast tick. While the checklist is proving full and
            # correct control travel, the sweep is the sole pilot.
            return
        if self._heli is not None:
            self._heli.tick(state)
            return
        if getattr(self, "_powered_lift", None) is not None:
            self._powered_lift.tick(state)
            return
        if getattr(self, "_specialty", None) is not None:
            self._specialty.tick(state)
            return

        # In the scripted no-sim plant, ``on_ground`` away from the takeoff
        # and landing phases is terrain contact, not a weird but flyable
        # attitude: the harness has no terrain model and treats reaching the
        # reference elevation as the wheels touching. Without this terminal
        # check a failed descent can roll across half a continent at full
        # power while the phase still says cruise or approach.
        approach_at_field = False
        if self.state.phase == AutonomousPhase.APPROACH:
            try:
                dest = getattr(self.session, "destination", None)
                lat = getattr(dest, "helipad_lat", None) or getattr(dest, "lat", None)
                lon = getattr(dest, "helipad_lon", None) or getattr(dest, "lon", None)
                approach_at_field = lat is not None and lon is not None \
                    and state.distance_to(float(lat), float(lon)) <= 15.0
            except Exception:
                approach_at_field = False
        if bool(getattr(state, "on_ground", False)) \
                and getattr(self.state, "airborne_at", 0.0) \
                and not approach_at_field \
                and self.state.phase in (AutonomousPhase.CLIMB,
                                         AutonomousPhase.CRUISE,
                                         AutonomousPhase.DESCENT,
                                         AutonomousPhase.APPROACH):
            self._set_error("Ground contact away from a landing")
            return

        # Attitude upsets and AP dropouts run on the fast tick for fixed-wing
        # flights and outrank phase handlers and the one-second cadence.
        self._monitor_upset(state, now)
        if getattr(self.state, "upset_active", False):
            self._sim_ai_release(state)
            self._fly_upset_recovery(state, now)
            return

        # The phases that are flown by hand -- rotation, the flare, the
        # go-around's pitch, the taxi -- want a faster hand than the 1 Hz
        # mode selections the rest of the flight needs.
        interval = self._action_interval()
        if now - self.state.last_action_at < interval:
            return

        # Pushback progress, which the phase reads: a push that has moved the
        # aeroplane and then stopped is done, however the tug was attached.
        # The threshold is under a knot: a tug walks the aeroplane, and two
        # knots is faster than the push ever gets.
        if self.state.phase == AutonomousPhase.PUSHBACK and self.state.sub == "wait":
            on_gnd = bool(getattr(state, "on_ground", True))
            moving = on_gnd and (state.ground_speed_kt or 0.0) > 0.8
            lat_raw = getattr(state, "latitude", None)
            lon_raw = getattr(state, "longitude", None)
            if on_gnd and lat_raw is not None and lon_raw is not None:
                try:
                    from ...navdata.build import haversine_nm
                    lat = float(lat_raw)
                    lon = float(lon_raw)
                    prev_lat = getattr(self.state, "push_prev_lat", None)
                    prev_lon = getattr(self.state, "push_prev_lon", None)
                    prev_at = float(getattr(self.state, "push_prev_at", 0.0) or 0.0)
                    if not moving and prev_lat is not None and now > prev_at:
                        rate = haversine_nm(
                            prev_lat, prev_lon, lat, lon,
                        ) * 1852.0 / (now - prev_at)
                        moving = rate > 0.4
                    self.state.push_prev_lat = lat
                    self.state.push_prev_lon = lon
                    self.state.push_prev_at = now
                except Exception:
                    pass
            if moving:
                if not self.state.moved_since_push:
                    self.state.push_moved_at = now
                self.state.moved_since_push = True
                self.state.still_since = now
            elif self.state.moved_since_push and self.state.still_since == 0.0:
                self.state.still_since = now

        # The flag's delegation, where it applies: the quiet en-route
        # legs are handed to the sim's own AI pilot while the FO keeps
        # the radios, the watch and the mission; every other moment --
        # taxi, takeoff, the approach, the flare, an emergency, a stall
        # -- is the FO's own loops, delegation or not. A leg the write
        # could not engage is flown like any other.
        if self._sim_ai_wanted(state):
            self._sim_ai_hold(state, now)
            if self._delegated:
                self.state.last_action_at = now
                return
        else:
            self._sim_ai_release(state)

        self._execute_phase(state, now)
        self._fly_direct(state)
        self._fly_hold(state, now)
        self._fly_weather_deviation(state)
        self._fly_avoidance(state)

        self.state.last_action_at = now

    def _action_interval(self) -> float:
        """The seconds between phase actions in the state the flight is in.

        The hand-flown phases want a faster hand than the 1 Hz mode
        selections the rest of the flight needs: rotation, the flare, the
        line-up and the roll are named by their sub-state, and the taxi is
        fast in every sub-state -- including the empty one it actually
        runs in. ``_transition`` wipes ``sub`` on the way into the phase,
        the taxi dispatch reads a blank as "taxi" without ever writing it
        back, and a gate that waited on the word never saw it: the whole
        taxi was steered at the one-second cadence, four times slower
        than the hand it was designed for -- the weave the apron showed,
        worst on a castoring nosewheel whose only steering is the inside
        brake answered two seconds of swing late.
        """
        fast = (
            self.state.phase in (AutonomousPhase.TAKEOFF,
                                 AutonomousPhase.LANDING,
                                 AutonomousPhase.LINE_UP)
            and self.state.sub in ("rotate", "flare", "taxi",
                                   "align", "backtrack", "turn_out",
                                   "roll", "rollout", "initial_climb")
        ) or (
            self.state.phase == AutonomousPhase.LINE_UP and not self.state.sub
        )
        if self.state.phase in (AutonomousPhase.TAXI_OUT,
                                AutonomousPhase.TAXI_IN):
            fast = True
        # The go-around is hand-flown too, from the APPROACH phase: its
        # pitch and power answer wants the same quarter-second hand.
        if (
            fast
            or self.state.sub == "go_around"
            or getattr(self.state, "upset_active", False)
            or getattr(self.state, "ap_fallback_active", False)
            or float(getattr(self.state, "ap_dropout_since", 0.0) or 0.0) > 0.0
        ):
            return 0.25
        return self.ACTION_INTERVAL

    # A jet's optimum and maximum levels rise as fuel weight burns off.
    # The first officer evaluates OPT/MAX altitude from gross-weight ratio
    # and ISA deviation (falling back to integrated fuel flow when weight
    # or MTOW is unpublished) and asks CTR for the next valid level once
    # there is still enough cruise distance past the projected TOD.
    STEP_CLIMB_WEIGHT_DROP = 0.015
    STEP_CLIMB_SETTLE_S = 180.0
    STEP_CLIMB_FALLBACK_HOURS = 0.75
    STEP_CLIMB_MIN_FT = 25000.0
    STEP_CLIMB_REASK_S = 600.0
    STEP_CLIMB_REMAINING_NM = 100.0
    STEP_CLIMB_AMORTIZE_MIN = 10.0

    def _manage_step_climb(self, state, now: float) -> None:
        """Ask ATC for a cruise step climb when the jet is light enough.

        This is deliberately pilot-initiated, as it is in the real system:
        the crew knows the weight, temperature, and performance, and the
        controller only approves or refuses. When
        ``autonomous_auto_step_climb`` is enabled (the default), the FO may
        step above the initially filed cruise up to the OPT/MAX envelope
        and certified ceiling (or ``session.max_cruise_altitude_ft`` if set).
        """
        from .. import aircraft_class as ac
        from ..step_climb import (
            compute_envelope,
            effective_ceiling_ft,
            is_supersonic_jet,
            isa_deviation_c,
            min_remaining_nm_for_step,
            next_step_target_ft,
            total_fuel_flow_pph,
        )

        self.state.step_climb_target_ft = 0.0
        self.state.step_climb_cruise_climb = False
        session = getattr(self, "session", None)
        if not getattr(self, "_manage_radio", False) or session is None \
                or not session.ifr or session.emergency:
            return
        if self.state.phase != AutonomousPhase.CRUISE \
                or session.phase != Phase.ENROUTE:
            return
        cls = getattr(self, "_aircraft_class", "")
        if cls not in (ac.BUSINESS_JET, ac.AIRLINER):
            return
        station = getattr(session, "current_station", None)
        if station is None or station.position != "CTR" \
                or not session.established_with(station):
            return
        assigned = float(session.assigned_altitude_ft or 0.0)
        cruise = float(session.cruise_altitude_ft or 0.0)
        altitude = float(getattr(state, "altitude_ft", 0.0) or 0.0)
        vs = abs(float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0))
        if not (math.isfinite(assigned) and math.isfinite(altitude)
                and math.isfinite(vs)):
            return
        if assigned < self.STEP_CLIMB_MIN_FT \
                or abs(altitude - assigned) > 500.0 or vs > 300.0:
            return

        cfg_imm = getattr(getattr(self, "config", None), "immersion", None)
        auto_step = bool(getattr(
            cfg_imm, "autonomous_auto_step_climb",
            getattr(self, "_auto_step_climb", True)))
        type_code = (
            getattr(state, "type_code", "")
            or getattr(getattr(session, "aircraft", None), "type_code", "")
            or ""
        )
        perf = getattr(self, "performance", None)
        cruise_kt = float(
            getattr(state, "estimated_cruise_kt", 0.0)
            or getattr(perf, "cruise_kt", 0.0)
            or 0.0
        )
        mach = float(getattr(state, "airspeed_mach", 0.0) or 0.0)
        supersonic = is_supersonic_jet(type_code, cruise_kt=cruise_kt, mach=mach)
        ceiling = effective_ceiling_ft(
            getattr(state, "service_ceiling_ft", 0.0),
            getattr(state, "design_cruise_alt_ft", 0.0),
            aircraft_class=cls,
            type_code=type_code,
            supersonic=supersonic,
        )
        max_cruise = float(getattr(session, "max_cruise_altitude_ft", 0.0) or 0.0)
        if auto_step:
            cap = min(ceiling, max_cruise) if max_cruise > 0.0 else ceiling
        else:
            if not cruise:
                return
            cap = min(cruise, ceiling)
            if max_cruise > 0.0:
                cap = min(cap, max_cruise)
        if assigned >= cap - 500.0:
            return

        airport = None
        brain = getattr(self, "brain", None)
        navdb = getattr(brain, "navdb", None)
        if navdb is not None:
            try:
                airport = navdb.airport(getattr(station, "ident", "") or "")
            except Exception:
                airport = None
        if airport is None:
            airport = getattr(session, "departure", None)

        target, is_cruise_climb = next_step_target_ft(
            assigned, cap, brain._valid_level, state, airport,
            supersonic=supersonic,
        )
        if target < assigned + 1000.0:
            return

        destination = getattr(session, "destination", None)
        if destination is not None and getattr(state, "has_position", False):
            try:
                remaining_nm = float(state.distance_to(destination.lat, destination.lon))
                field_elev = float(getattr(destination, "elev_ft", 0.0) or 0.0)
                approach_kt = float(getattr(perf, "approach_kt", 0.0) or 0.0)
                gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
                min_nm = min_remaining_nm_for_step(
                    target, field_elev, cruise_kt, approach_kt, gs,
                    floor_nm=self.STEP_CLIMB_REMAINING_NM,
                    amortize_min=self.STEP_CLIMB_AMORTIZE_MIN,
                )
                if not math.isfinite(remaining_nm) or remaining_nm < min_nm:
                    return
            except Exception:
                pass

        weight = float(getattr(state, "total_weight_lb", 0.0) or 0.0)
        mtow = float(getattr(state, "max_gross_weight_lb", 0.0) or 0.0)
        new_level = (
            getattr(self, "_step_climb_session", None) is not session
            or getattr(self, "_step_climb_level", 0.0) != assigned
        )
        if new_level:
            self._step_climb_session = session
            self._step_climb_level = assigned
            self._step_climb_level_at = now
            self._step_climb_reference_lb = weight
            self._step_climb_fuel_burned_lb = 0.0
            self._step_climb_fuel_at = now
            return

        if weight > 0.0 and mtow > 0.0 \
                and math.isfinite(weight) and math.isfinite(mtow):
            if float(getattr(self, "_step_climb_reference_lb", 0.0) or 0.0) <= 0.0:
                self._step_climb_reference_lb = weight
            isa_dev = isa_deviation_c(state, altitude)
            env = compute_envelope(
                weight, mtow, ceiling,
                aircraft_class=cls,
                supersonic=supersonic,
                isa_dev_c=isa_dev,
            )
            if target > env.max_alt_ft:
                return
            step_span = max(1000.0, target - assigned)
            if env.opt_alt_ft < target - 0.5 * step_span:
                return
            burnt = float(getattr(self, "_step_climb_reference_lb", weight)) - weight
            settled = (now - float(getattr(self, "_step_climb_level_at", now))
                       >= self.STEP_CLIMB_SETTLE_S)
            if burnt < mtow * self.STEP_CLIMB_WEIGHT_DROP \
                    and not (settled and env.opt_alt_ft >= target):
                return
        else:
            flow = total_fuel_flow_pph(state)
            if flow <= 0.0:
                return
            last_at = float(getattr(self, "_step_climb_fuel_at", now))
            dt_s = max(0.0, min(60.0, now - last_at))
            self._step_climb_fuel_at = now
            burned = float(getattr(self, "_step_climb_fuel_burned_lb", 0.0)) \
                + flow * (dt_s / 3600.0)
            self._step_climb_fuel_burned_lb = burned
            if burned < flow * self.STEP_CLIMB_FALLBACK_HOURS:
                return

        asked_at = getattr(self, "_step_climb_asked_at", None)
        if asked_at is not None and float(asked_at) > 0.0 \
                and now - float(asked_at) < self.STEP_CLIMB_REASK_S:
            return
        self.state.step_climb_target_ft = target
        self.state.step_climb_cruise_climb = is_cruise_climb
        if self._fo_say("step_climb"):
            self._step_climb_asked_at = now
        else:
            self.state.step_climb_target_ft = 0.0
            self.state.step_climb_cruise_climb = False

    # How often the sim's own numbers are written down: dense enough to
    # rebuild a ground track from, sparse enough to leave the rest of
    # the log readable.
    TELEMETRY_S = 5.0

    def _log_telemetry(self, state, now: float) -> None:
        """The simulator's own numbers, on a slow clock.

        Every other line in this log is what the FO *asked for*; this
        one is what the aeroplane *answered* -- where it is, how it is
        moving, the switches the sim reports -- the half of the story a
        "the model ignored the write" report is made of.
        """
        if now - getattr(self, "_telemetry_at", 0.0) < self.TELEMETRY_S:
            return
        self._telemetry_at = now

        def g(name):
            return getattr(state, name, 0.0) or 0.0

        def _r(val, digits=None):
            num = float(val) if val is not None else 0.0
            if not math.isfinite(num):
                return None
            return round(num) if digits is None else round(num, digits)

        def _i(val):
            num = float(val) if val is not None else 0.0
            return int(num) if math.isfinite(num) else 0

        log.info(
            "telem: lat %.5f lon %.5f hdg %.0f trk %.0f "
            "gs %.1f ias %.0f vs %+.0f alt %.0f agl %.0f "
            "pitch %+.1f bank %+.1f thr %.0f%% v %.1f gnd %s ap %s "
            "wind %.0f@%.0f",
            g("latitude"), g("longitude"),
            g("heading_true"), g("track_true"),
            g("ground_speed_kt"), g("indicated_airspeed_kt"),
            g("vertical_speed_fpm"), g("altitude_ft"),
            g("altitude_agl_ft"),
            g("pitch_deg"), g("bank_deg"), g("throttle_pct"),
            g("main_bus_volts"),
            1 if g("on_ground") else 0, 1 if g("autopilot") else 0,
            g("ambient_wind_direction"), g("ambient_wind_velocity"),
            extra={
                "telem": {
                    "lat": _r(g("latitude"), 6),
                    "lon": _r(g("longitude"), 6),
                    "hdg": _r(g("heading_true"), 1),
                    "trk": _r(g("track_true"), 1),
                    "gs_kt": _r(g("ground_speed_kt"), 2),
                    "ias_kt": _r(g("indicated_airspeed_kt"), 1),
                    "vs_fpm": _r(g("vertical_speed_fpm")),
                    "alt_ft": _r(g("altitude_ft")),
                    "agl_ft": _r(g("altitude_agl_ft")),
                    "pitch_deg": _r(g("pitch_deg"), 1),
                    "bank_deg": _r(g("bank_deg"), 1),
                    "throttle_pct": _r(g("throttle_pct"), 1),
                    "main_bus_volts": _r(g("main_bus_volts"), 1),
                    "on_ground": bool(g("on_ground")),
                    "autopilot": bool(g("autopilot")),
                    "autothrottle": bool(g("autothrottle")),
                    "flaps_index": _i(g("flaps_index")),
                    "gear_down": bool(g("gear_down")),
                    "parking_brake": bool(g("parking_brake")),
                    "paused": bool(g("paused")),
                    "wind_dir": _r(g("ambient_wind_direction")),
                    "wind_kt": _r(g("ambient_wind_velocity"), 1),
                    "source": getattr(state, "source", "") or "",
                }})

    # -- sim-AI delegation ---------------------------------------------------

    # The legs a sim's own pilot can be asked to fly: en-route, where
    # holding a heading, a level and a descent rate is the whole job.
    # Everything closer to the ground stays the FO's -- X-Plane's
    # ai_flies_aircraft does a straight-and-level job it cannot taxi or
    # land, and MSFS's delegate is not trusted below the approach gate.
    DELEGABLE_PHASES = (AutonomousPhase.CLIMB,
                        AutonomousPhase.CRUISE,
                        AutonomousPhase.DESCENT)

    def _sim_ai_wanted(self, state) -> bool:
        """Whether this tick should hand the flying to the sim's AI."""
        # A vector or an armed avoidance turn outranks the delegation:
        # neither reaches a sim's own pilot, so the FO takes the leg
        # back and flies the instruction itself.
        return bool(getattr(self, "_use_sim_ai", False)
                    and not self._is_helicopter
                    and self.state.phase in self.DELEGABLE_PHASES
                    and self.state.sub != "go_around"
                    and not self.state.stall_recovering
                    and not self.state.emergency
                    and not self.state.emergency_descent
                    and self.session.assigned_heading is None
                    and not getattr(self.session, "route_direct", "")
                    and not getattr(self.state, "direct_fix", "")
                    and getattr(self.session, "hold", None) is None
                    and not getattr(self.session, "weather_deviation_at", 0.0)
                    and self.state.avoid_heading < 0.0)

    def _sim_ai_set(self, state, on: bool) -> bool:
        """Ask the sim to fly the leg itself (or stop), source by source.

        X-Plane: ``sim/operation/prefs/ai_flies_aircraft`` -- the sim's
        internal pilot flies the user's aircraft while it stands, and a
        zero hands the flying model back cleanly. MSFS exposes no
        delegation event at all (the AI-assist feature is not reachable
        through SimConnect), so this side always declines -- a blind
        toggle would latch ``_delegated`` while nobody flies the leg.
        """
        try:
            if state.source == "xplane":
                return bool(self.sim.dref(
                    "sim/operation/prefs/ai_flies_aircraft",
                    1.0 if on else 0.0))
            if state.source == "simconnect":
                return False
        except Exception:
            log.debug("sim AI delegation write failed", exc_info=True)
        return False

    def _sim_ai_hold(self, state, now: float) -> None:
        """Engage the delegation once, then keep the mission honest."""
        if not getattr(self, "_delegated", False):
            if not self._sim_ai_set(state, True):
                # No delegation path on this source (or the write fell
                # off): the flag stops asking and the leg is flown like
                # any other -- the not-available line once per flight.
                self._use_sim_ai = False
                if not getattr(self, "_sim_ai_said", False):
                    self._sim_ai_said = True
                    self._emit("info",
                               "Simulator AI assist is not available; "
                               "flying with the First Officer's own "
                               "autopilot",
                               "autonomous.sim_ai.unused")
                return
            self._delegated = True
            self._emit("info",
                       "Flying delegated to the simulator's AI for this "
                       "leg",
                       "autonomous.sim_ai.delegated")
        if self._delegated:
            self._delegate_mission(state, now)

    def _sim_ai_release(self, state) -> None:
        """Take the leg back from the sim's pilot, if it had one."""
        if not getattr(self, "_delegated", False):
            return
        self._delegated = False
        if state is not None:
            self._sim_ai_set(state, False)
            self._emit("info",
                       "First Officer flying again",
                       "autonomous.sim_ai.resumed")

    def _delegate_mission(self, state, now: float) -> None:
        """The mission bookkeeping a delegated leg still owes.

        The sim's pilot holds heading, level and rate; it owns no
        clearance, no checklist, no top of descent. The phase advances
        on the same terms the flown legs do -- an assigned approach or
        descent, the level-off at the climb's target, the plan's TOD --
        and the descent gets an AGL floor so a sim AI's late level-off
        cannot sail the aeroplane past the approach it never starts.
        """
        if self.session.phase == Phase.DESCENT \
                and self.state.phase != AutonomousPhase.DESCENT:
            self._transition(AutonomousPhase.DESCENT)
            return
        if self.session.phase in (Phase.APPROACH, Phase.LANDING):
            self._transition(AutonomousPhase.APPROACH)
            return
        if self.state.emergency_descent:
            self._transition(AutonomousPhase.DESCENT)
            return
        if self.state.phase in (AutonomousPhase.CRUISE, AutonomousPhase.DESCENT):
            self._run_checklist_for_phase(self.state.phase.value)
        if self.state.phase == AutonomousPhase.CLIMB:
            target = self._altitude_target(state)
            if target and abs((state.altitude_ft or 0.0) - target) < 200:
                self._transition(AutonomousPhase.CRUISE)
        elif self.state.phase == AutonomousPhase.CRUISE:
            self._ensure_tod(state)
            distance = self._distance_to_destination_nm(state)
            if distance is not None and self.state.tod_nm > 0.0 \
                    and distance <= self.state.tod_nm:
                self._transition(AutonomousPhase.DESCENT)
        elif self.state.phase == AutonomousPhase.DESCENT:
            agl = state.altitude_agl_ft or 0.0
            if 0.0 < agl < 1500.0:
                self._transition(AutonomousPhase.APPROACH)

    def _watch_trim_fight(self, state, now: float) -> None:
        """Warn when pitch trim keeps winding in controlled flight.

        MeridianATC never writes pitch trim in flight: trim that moves
        monotonically for tens of seconds while the autopilot holds the
        aeroplane is a second pilot on the pitch axis -- the sim's own
        autopilot or an autotrim system fighting the elevator. That
        fight ended the live LECO final with the stabiliser wound
        through sixty per cent of its range. Said loudly once a minute,
        not acted on: which system owns the trim is the pilot's call.
        """
        trim = getattr(state, "elevator_trim_pct", None)
        airborne = not getattr(state, "on_ground", True)
        if trim is None or not airborne:
            self._trim_fight = None
            return
        try:
            trim = float(trim)
        except (TypeError, ValueError):
            return
        watch = getattr(self, "_trim_fight", None)
        if watch is None:
            self._trim_fight = (now, trim, trim, 0.0)
            return
        started, ref, last, travelled = watch
        delta = trim - last
        # Monotonic accumulation: motion in one direction adds to the
        # travelled figure, a reversal or a stop drains it. Wandering
        # trim that goes nowhere says nothing; a runaway of fifteen per
        # cent of the range in one direction is the fight.
        if delta * (travelled if travelled else 1.0) >= 0.0:
            travelled += delta
        else:
            travelled = delta
        if abs(travelled) >= 15.0:
            if self._trim_fight_disengage(state):
                self._trim_fight = (now, trim, trim, 0.0)
                return
            if now - getattr(self, "_trim_fight_warned_at", 0.0) >= 60.0:
                self._trim_fight_warned_at = now
                self._emit(
                    "warning",
                    "Pitch trim is winding on its own: another autopilot "
                    "or an autotrim system is fighting for the pitch "
                    "axis -- disengage it or the aeroplane is being "
                    "trimmed against the autopilot flying it",
                    "autonomous.trim.fight")
            self._trim_fight = (now, trim, trim, 0.0)
            return
        self._trim_fight = (started, ref, trim, travelled)

    def _trim_fight_disengage(self, state) -> bool:
        """Switch off the autopilot a runaway found fighting the First
        Officer's own hands.

        During the hand-flown subs -- rotation, the initial climb, the
        flare, the go-around, a stall or upset recovery -- the elevator
        is the FO's, and an AP still engaged is a second pilot winding
        the stabiliser against it: the axis cannot be shared, so the AP
        is switched rather than warned about. A leg the sim AP is flying
        on the FO's own request keeps the warning instead: the winding
        there is the autopilot's ordinary autotrim, and whose else the
        motion might be remains the pilot's call.
        """
        sub = str(getattr(self.state, "sub", "") or "").lower()
        hand_flown = (sub in _HAND_FLOWN_SUBS
                      or getattr(self.state, "upset_active", False)
                      or getattr(self.state, "stall_recovering", False)
                      or getattr(self.state, "ap_fallback_active", False))
        ap_on = (bool(getattr(state, "autopilot", False))
                 or bool(getattr(self.state, "ap_master", False)))
        d = getattr(self, "director", None)
        if not (hand_flown and ap_on) or d is None:
            return False
        d.autopilot(False)
        d.approach(False)
        d.localizer(False)
        d.vs_hold(False)
        d.alt_hold(False)
        if getattr(self, "_ap_mode", "managed") == "managed":
            d.level_change(False)
        self.state.ap_master = False
        self.state.ap_apr_mode = False
        self.state.ap_vs_mode = False
        self.state.ap_alt_mode = False
        self._emit(
            "warning",
            "Pitch trim is winding on its own: autopilot disengaged -- "
            "it was trimming against the First Officer's controls",
            "autonomous.trim.fight_off")
        return True

    def _manage_transponder(self, state, now: float) -> None:
        """Keep altitude reporting selected once the aeroplane is airborne."""
        if getattr(state, "on_ground", True):
            self.state.transponder_alt_written_at = 0.0
            return
        if getattr(state, "transponder_state", -1) == 4:
            return
        if now - getattr(self.state, "transponder_alt_written_at", 0.0) < 5.0:
            return
        self.state.transponder_alt_written_at = now
        session = getattr(self, "session", None)
        code = getattr(session, "squawk", "") \
            or getattr(state, "transponder_code", "") or "1200"
        self.director.transponder(str(code))
        self.director.write("TRANSPONDER STATE:1", 4.0)

    def _can_fly_phase(self, state) -> bool:
        return capabilities(state.source).flight_axes or (
                not self._is_helicopter and self.state.phase in (
                    AutonomousPhase.CLIMB, AutonomousPhase.CRUISE,
                    AutonomousPhase.DESCENT, AutonomousPhase.APPROACH)
                and self.state.sub != "go_around")

    def _manual_control_required(self) -> None:
        self._enabled = False
        self._handoff()
        self._emit("info", "Take manual control: this simulator cannot hand "
                   "over these flight phases.", "log.autofly_manual")

    def _execute_phase(self, state, now: float) -> None:
        """Execute logic for the current autonomous phase."""
        phase = self.state.phase
        if not self._can_fly_phase(state):
            self._manual_control_required()
            return

        # The session can move under a phase that is not watching it: a
        # clearance the tower takes back becomes a taxi to a stand while
        # the FO is still holding for the strip in ``align`` -- which
        # left it parked on the runway for the rest of the session.
        # Ground phases before the takeoff follow the session to the
        # stand, the way the takeoff's own ``await`` already does.
        if self.session.phase == Phase.TAXI_IN \
                and self.session.taxi_path \
                and phase in (AutonomousPhase.HOLDING_SHORT,
                              AutonomousPhase.LINE_UP,
                              AutonomousPhase.TAKEOFF):
            self._transition(AutonomousPhase.TAXI_IN)
            phase = AutonomousPhase.TAXI_IN

        try:
            if phase == AutonomousPhase.PREFLIGHT:
                self._phase_preflight(state, now)
            elif phase == AutonomousPhase.REQUEST_CLEARANCE:
                self._phase_request_clearance(state, now)
            elif phase == AutonomousPhase.PUSHBACK:
                self._phase_pushback(state, now)
            elif phase == AutonomousPhase.TAXI_OUT:
                self._phase_taxi_out(state, now)
            elif phase == AutonomousPhase.HOLDING_SHORT:
                self._phase_holding_short(state, now)
            elif phase == AutonomousPhase.LINE_UP:
                self._phase_line_up(state, now)
            elif phase == AutonomousPhase.TAKEOFF:
                self._phase_takeoff(state, now)
            elif phase == AutonomousPhase.CLIMB:
                self._phase_climb(state, now)
            elif phase == AutonomousPhase.CRUISE:
                self._phase_cruise(state, now)
            elif phase == AutonomousPhase.DESCENT:
                self._phase_descent(state, now)
            elif phase == AutonomousPhase.APPROACH:
                self._phase_approach(state, now)
            elif phase == AutonomousPhase.LANDING:
                self._phase_landing(state, now)
            elif phase == AutonomousPhase.TAXI_IN:
                self._phase_taxi_in(state, now)
            elif phase == AutonomousPhase.PARKED:
                self._phase_parked(state, now)
            elif phase == AutonomousPhase.SHUTDOWN:
                self._phase_shutdown(state, now)
            elif phase == AutonomousPhase.CHAIN_NEXT:
                self._phase_chain_next(state, now)
            elif phase == AutonomousPhase.ERROR:
                self._phase_error(state, now)
        except Exception as e:
            log.exception("autonomous flight error in phase %s: %s", phase, e)
            self._set_error(f"Phase {phase.value}: {e}")

