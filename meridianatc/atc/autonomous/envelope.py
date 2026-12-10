from __future__ import annotations

from ._shared import AutonomousPhase, time


class EnvelopeMixin:
    # -- the envelope ------------------------------------------------------

    # FAA guidance encourages supplemental oxygen above 10,000 ft in an
    # unpressurised aeroplane, and EASA/ICAO rules require flight-crew
    # oxygen for the whole time there. It is a planning ceiling, not a
    # claim that a short legal excursion higher is impossible.
    NO_OXYGEN_CEILING_FT = 10000.0

    # Type inference is only a fallback where the simulator never says.
    # The notable unpressurised turboprops and pressurised pistons are
    # the exceptions to their engine families.
    _UNPRESSURIZED_TURBOPROPS = frozenset({
        "C208", "DHC6", "PC6", "BE99", "D228", "SH33", "SH36",
    })
    _PRESSURIZED_PISTONS = frozenset({
        "PA46", "P46T", "P210", "C340", "C414", "C421", "AEST",
    })

    def _pressurized_airframe(self, state) -> bool:
        """Whether the airframe can keep the cabin below the oxygen levels."""
        if getattr(state, "pressurization_capable", False):
            return True
        if float(getattr(state, "pressurization_diff_psi", 0.0) or 0.0) > 0.2:
            return True
        altitude = float(getattr(state, "pressure_altitude_ft", 0.0)
                         or getattr(state, "altitude_ft", 0.0) or 0.0)
        cabin = float(getattr(state, "cabin_altitude_ft", 0.0) or 0.0)
        if altitude > 10000.0 and cabin and cabin < altitude - 2000.0:
            return True
        code = (getattr(state, "type_code", "") or "").upper()
        raw_engine = getattr(state, "engine_type", -1)
        engine = int(raw_engine if raw_engine is not None else -1)
        if code in self._PRESSURIZED_PISTONS:
            return True
        if code in self._UNPRESSURIZED_TURBOPROPS or engine == 3:
            return False
        if engine in (1, 5):
            return True
        if engine == 0:
            return False
        if code:
            # Manual/no-sim states often know the type but not the engine
            # enumeration. The type table is enough for the pressurisation
            # question: jets and ordinary turboprops are pressure aircraft,
            # pistons are not unless the exception table already answered.
            from .. import aircraft_class as ac
            cls = ac.classify(code).name
            if cls in (ac.BUSINESS_JET, ac.AIRLINER,
                       ac.TURBOPROP_SINGLE, ac.TURBOPROP_TWIN):
                return True
        return False

    @staticmethod
    def _oxygen_system_available(state) -> bool:
        """Whether the model carries usable crew oxygen.

        The .acf capacity proves the system exists; the simulator's
        contents gauge, where it answers, proves there is oxygen in it.
        A missing gauge answer is not an empty bottle -- older models
        never publish one -- so the capacity is enough then.
        """
        capacity = float(getattr(state, "oxygen_capacity_liters", 0.0) or 0.0)
        remaining = float(getattr(state, "oxygen_remaining_liters", 0.0) or 0.0)
        if capacity > 0.0:
            unavailable = getattr(state, "unavailable", ()) or ()
            if "oxygen_remaining_liters" not in unavailable:
                return remaining > 0.0
            return True
        return bool(remaining > 0.0 or getattr(state, "oxygen_on", False))

    def _physiological_ceiling(self, state) -> float:
        """The altitude the airframe's occupants can be planned to, or 0.

        Zero means physiology imposes no lower cap than the airframe's
        own ceiling. An unpressurised aeroplane with no oxygen system is
        not filed into the hypoxia heights merely because its wings and
        engines can physically reach them.
        """
        if self._pressurized_airframe(state) or self._oxygen_system_available(state):
            return 0.0
        return self.NO_OXYGEN_CEILING_FT

    def _model_ceiling(self, state) -> float:
        """The loaded model's operational ceiling, physiology included.

        X-Plane fills ``service_ceiling_ft`` from Plane Maker's
        ``acf/_max_atc_alt_ft``. MSFS cannot read ``ui_certified_ceiling``
        through SimConnect; its documented operational stand-in is
        DESIGN CRUISE ALT, the value its own ATC/flight planner uses.
        """
        service = float(getattr(state, "service_ceiling_ft", 0.0) or 0.0)
        cruise = float(getattr(state, "design_cruise_alt_ft", 0.0) or 0.0)
        declared = min(service, cruise) if service and cruise else service or cruise
        physiological = self._physiological_ceiling(state)
        if declared and physiological:
            return min(declared, physiological)
        return declared or physiological

    def _airframe_envelope(self, state):
        """The unified envelope for the exact airframe in the simulator.

        The fixed-wing FO used to keep a second, smaller copy of this
        answer here, which meant the type-specific rotorcraft/powered-lift
        tables and the autofly profiles' structural limits were dead code
        for the aeroplane they described. Resolve through the shared model
        instead; dynamic configuration (the flap-dependent stall speed) is
        still applied below because it changes in flight.
        """
        from .. import aircraft_catalog, autofly
        from ..envelope_model import resolve_envelope

        code = self._type_code_now() or (getattr(state, "type_code", "") or "")
        session = getattr(self, "session", None)
        title = getattr(getattr(session, "aircraft", None), "title", "") \
            or getattr(state, "title", "") or ""
        perf = self.performance
        try:
            profile = aircraft_catalog.profile_for(code, title, state=state)
        except Exception:
            profile = None
        ac_class = getattr(profile, "aircraft_class", "") \
            or getattr(self, "_aircraft_class", "") or ""
        try:
            autofly_prof, _how = autofly.nearest(code, title, ac_class, perf)
        except Exception:
            autofly_prof = None
        return resolve_envelope(
            icao=code,
            state=state,
            profile=profile,
            performance=perf,
            speeds=getattr(self, "_speeds", None),
            autofly_prof=autofly_prof,
        )

    def _limits(self, state) -> dict:
        """What the aeroplane may be asked to do, in the units it thinks in.

        Every commanded figure goes through here. Simulator-published red
        lines outrank the add-on profile, which outranks the type table and
        class fallback. The stall floor is weight-scaled by the shared
        envelope and then interpolated for the flap actually out.
        """
        perf = self.performance
        env = self._airframe_envelope(state)
        barber = float(getattr(state, "barber_pole_kt", 0.0) or 0.0)
        design_vc = float(getattr(state, "design_vc_kt", 0.0) or 0.0)
        max_ias = env.vmo_kt or env.vne_kt or perf.cruise_kt * 1.35
        if design_vc > 0.0:
            max_ias = min(max_ias, design_vc)
        max_indicated = float(getattr(state, "max_indicated_kt", 0.0) or 0.0)
        if max_indicated > 0.0:
            max_ias = min(max_ias, max_indicated)
        if barber > 0.0:
            max_ias = min(max_ias, barber * 0.95)
        vs1 = env.vs1_kt
        vs0 = env.vs0_kt
        min_clean = vs1 * 1.3 if vs1 > 0.0 else 0.0
        flap_fraction = 0.0
        detents = int(getattr(state, "flaps_detents", 0) or 0)
        index = int(getattr(state, "flaps_index", 0) or 0)
        if index > 0:
            flap_fraction = min(1.0, index / float(max(1, detents - 1))
                                if detents > 1 else index / 4.0)
        if vs1 > 0.0 and vs0 > 0.0:
            stall = vs1 + (vs0 - vs1) * flap_fraction
        else:
            stall = vs0 or vs1 or 0.0
        flap_max = env.vfe_kt or self._config_limits(state)[0]
        # Vlo is the speed at which the gear may be operated; Vle is the
        # speed at which it may remain down. The extension gate uses the
        # former; speed commands in configuration must respect the latter.
        gear_operate = env.vlo_kt or self._config_limits(state)[1]
        gear_extended = env.vle_kt or gear_operate
        max_mach = env.mmo or float(getattr(state, "mach_max_operate", 0.0)
                                    or getattr(state, "barber_pole_mach", 0.0) or 0.0)
        ceiling = (env.service_ceiling_ft or self._model_ceiling(state)
                   or float(getattr(perf, "ceiling_ft", 0.0) or 0.0))
        pos_g = env.pos_g or float(getattr(perf, "pos_g", 0.0) or 0.0)
        neg_g = env.neg_g or float(getattr(perf, "neg_g", 0.0) or 0.0)
        if not pos_g:
            pos_g, neg_g = self._g_class_limits()
        return {
            "max_ias_kt": max_ias,
            "min_clean_kt": min_clean,
            "stall_kt": stall,
            "flap_max_kt": flap_max,
            "gear_max_kt": gear_extended,
            "gear_operate_kt": gear_operate,
            "gear_extended_kt": gear_extended,
            "max_mach": max_mach,
            "ceiling_ft": ceiling,
            "vs_up_fpm": min(env.climb_fpm or perf.climb_fpm, 4000.0),
            "vs_dn_fpm": -min(env.descend_fpm or perf.descend_fpm, 4000.0),
            "g_pos": pos_g,
            "g_neg": neg_g,
            "envelope": env,
        }

    def _g_class_limits(self) -> tuple[float, float]:
        """The class's structural G limits, (positive, negative).

        The normal-category figures: a transport's +2.5/-1.0, a
        light aeroplane's +3.8/-1.5. An aerobatic or utility-category
        model that wants more says so in its autofly profile; here the
        conservative number flies for everyone.
        """
        if self.performance.cruise_kt >= 140.0:
            return 2.5, -1.0
        return 3.8, -1.5

    def _config_limits(self, state=None) -> tuple[float, float]:
        """(max speed for any flap, for the gear down), by class.

        An airliner works to roughly 250/265; a light aeroplane's manual
        says 110-ish for the flaps and about 130 for the wheels. The
        cruise figure is the proxy: it is the class's idea of how big the
        aeroplane is.
        """
        flap = float(getattr(state, "flap_max_kt", 0.0) or 0.0)
        gear = float(getattr(state, "gear_max_kt", 0.0) or 0.0)
        if flap > 0.0 and gear > 0.0:
            return flap, gear
        if self.performance.cruise_kt >= 230.0:
            fallback = (250.0, 265.0)
        elif self.performance.cruise_kt >= 140.0:
            fallback = (200.0, 200.0)
        else:
            fallback = (110.0, 130.0)
        return flap or fallback[0], gear or fallback[1]

    def _safe_speed(self, state, kt: float, lim: dict | None = None) -> float:
        """An indicated-airspeed command inside the envelope.

        The ceiling is the red line; the floor is the stall's margin --
        a demand inside it is raised to the approach's thirty per cent
        over the book figure, the way a crew's slowest number is still
        a flying speed. Where the red line sits under the floor the red
        line wins.
        """
        if lim is None:
            lim = self._limits(state)
        value = float(kt or 0.0)
        if value <= 0.0:
            return 0.0
        ceiling = lim["max_ias_kt"]
        # Configuration limits are airspeed limits too: flap or retractable
        # gear already out is flown under its own speed even when the
        # schedule asks for more. Fixed gear is not a configuration debt.
        if int(getattr(state, "flaps_index", 0) or 0) > 0:
            ceiling = min(ceiling, lim["flap_max_kt"])
        from ..notices import RETRACTABLE
        if getattr(state, "gear_down", False) \
                and getattr(self, "_aircraft_class", "") in RETRACTABLE:
            ceiling = min(ceiling, lim["gear_max_kt"])
        floor = max(45.0, (lim["stall_kt"] or 0.0) * 1.3)
        return min(max(value, floor), ceiling)

    def _safe_altitude(self, state, ft: float, lim: dict | None = None) -> float:
        """An altitude command under the ceiling, where one is known."""
        if lim is None:
            lim = self._limits(state)
        value = float(ft or 0.0)
        if lim["ceiling_ft"] > 0.0:
            value = min(value, lim["ceiling_ft"])
        return value

    def _flaps_allowed(self, state) -> bool:
        """Whether a flap may come out now: never past the flap speed."""
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        lim = self._limits(state)
        if ias > lim["flap_max_kt"]:
            if not self.state.flap_gate_warned:
                self.state.flap_gate_warned = True
                self._emit("info",
                           f"Flaps held: {ias:.0f} kt is past the flap "
                           "speed", "autonomous.limits.flaps")
            return False
        return True

    def _gear_allowed(self, state) -> bool:
        """Whether the gear may come out now: never past the gear speed."""
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        lim = self._limits(state)
        if ias > lim["gear_max_kt"]:
            if not self.state.gear_gate_warned:
                self.state.gear_gate_warned = True
                self._emit("info",
                           f"Gear held: {ias:.0f} kt is past the gear "
                           "speed", "autonomous.limits.gear")
            return False
        return True

    def _set_flaps(self, state, fraction: float) -> None:
        """Move the flap lever -- an extension is gated by the flap speed.

        Retraction is always allowed: bringing them in early is a drag
        penalty, never an airframe one. The lever's last request stands
        for where it is now: a request below it is coming in, whatever
        the schedule called the move -- a go-around's first stage asked
        while past the flap speed must not be held as an extension.
        """
        retracting = fraction <= getattr(self, "_flaps_asked", 0.0)
        if retracting or self._flaps_allowed(state):
            self._flaps_asked = fraction
            self._flaps_owed = None
            self.director.flaps(fraction)
        else:
            # Refused for speed: the stage is owed, not done. It is
            # selected the moment the aeroplane is slow enough for it
            # (see _configure_owed) -- a schedule that ticked the stage
            # off here flew the rest of the descent, and sometimes the
            # final, with the flap it never got.
            self._flaps_owed = fraction

    def _configure_owed(self, state) -> None:
        """Select the flap a speed gate refused earlier, now the speed
        allows it. Run every tick. (The gear is asked again by the
        approach itself until the model says it is down.)"""
        if getattr(state, "on_ground", False) \
                or self.state.phase not in (AutonomousPhase.DESCENT,
                                            AutonomousPhase.APPROACH,
                                            AutonomousPhase.LANDING):
            self._flaps_owed = None
            return
        owed = getattr(self, "_flaps_owed", None)
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        if owed is not None \
                and ias <= self._limits(state)["flap_max_kt"]:
            self._flaps_owed = None
            if owed > getattr(self, "_flaps_asked", 0.0):
                self._flaps_asked = owed
                self.director.flaps(owed)

    def _lever_position(self, state) -> float:
        """Where the levers are, 0..1, as the sim last reported them."""
        pct = float(getattr(state, "throttle_pct", 0.0) or 0.0)
        if pct > 0.0:
            return max(0.0, min(1.0, pct / 100.0))
        return getattr(self, "_last_lever", 0.0)

    def _run_checklist_for_phase(self, checklist_name: str) -> None:
        """Trigger a checklist for the current phase."""
        if checklist_name in self.state.checklists_completed:
            return
        runner = self.crew.checklists
        active = bool(getattr(self, "_checklist_active", ""))
        if runner is not None and (runner.waiting or active):
            # The checklist before this one is still being worked: let it
            # finish rather than abandon it mid-item. The callers move on
            # and never ask again, so the debt is queued and the checklist
            # driver picks it up once the runner is free.
            deferred = list(getattr(self.state, "checklist_deferred", []))
            if checklist_name not in deferred:
                deferred.append(checklist_name)
            self.state.checklist_deferred = deferred
            return
        if runner is not None:
            runner.start(checklist_name)
            self._checklist_active = checklist_name
            self._checklist_active_since = time.monotonic()
            self._checklist_seen_running = False
        self.state.checklists_completed.add(checklist_name)

