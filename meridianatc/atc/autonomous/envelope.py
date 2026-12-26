from __future__ import annotations

from ._shared import AutonomousPhase


class EnvelopeMixin:
    # -- the envelope ------------------------------------------------------

    # FAA guidance encourages supplemental oxygen above 10,000 ft in an
    # unpressurised aeroplane, and EASA/ICAO rules require flight-crew
    # oxygen for the whole time there. It is a planning ceiling, not a
    # claim that a short legal excursion higher is impossible.
    NO_OXYGEN_CEILING_FT = 10000.0

    def _pressurized_airframe(self, state) -> bool:
        """Whether the airframe can keep the cabin below the oxygen levels."""
        from ..envelope_model import is_pressurized_type

        return is_pressurized_type(
            (getattr(state, "type_code", "") or "").upper(), state=state)

    @staticmethod
    def _oxygen_system_available(state) -> bool:
        """Whether the model carries usable crew oxygen."""
        from ..envelope_model import oxygen_system_available

        return oxygen_system_available(state)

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
        perf_cruise = float(getattr(perf, "cruise_kt", 0.0) or 0.0)
        max_ias = env.vmo_kt or env.vne_kt or (
            perf_cruise * 1.35 if perf_cruise > 0.0 else 250.0)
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
            "vs_up_fpm": min(up_fpm := (env.climb_fpm or perf.climb_fpm), 10000.0 if up_fpm > 4000.0 else 4000.0),
            "vs_dn_fpm": -min(dn_fpm := (env.descend_fpm or perf.descend_fpm), 10000.0 if dn_fpm > 4000.0 else 4000.0),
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
        floor_kt = 45.0
        env = lim.get("envelope")
        if env is not None:
            try:
                published = float(env.min_ias_floor_kt or 0.0)
            except (TypeError, ValueError, AttributeError):
                published = 0.0
            if published > 0.0:
                floor_kt = published
        floor = max(floor_kt, (lim["stall_kt"] or 0.0) * 1.3)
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

    def _spoilers_allowed(self, state) -> bool:
        """Whether this airframe carries speedbrakes/spoilers."""
        if not hasattr(self, "_airframe_envelope"):
            return True
        tcode = str(getattr(state, "type_code", "") or "").strip()
        raw_en = getattr(state, "engine_type", -1)
        eng_t = -1 if raw_en is None else int(raw_en)
        if not tcode and eng_t < 0:
            return True
        try:
            return bool(self._airframe_envelope(state).has_spoilers)
        except Exception:
            return True

    def _on_water(self, state) -> bool:
        """Whether the aircraft is on a water surface (with XP12 navdata fallback).

        Does not mutate ``state.surface_type`` so unpublished XP12 telemetry
        stays ``-1`` while gear/brake/water-rudder logic still recognizes
        water runways and seaplane bases.
        """
        raw = getattr(state, "surface_type", -1)
        if raw is not None and int(raw) >= 0:
            return int(raw) == 2
        navdb = getattr(self, "navdb", None)
        if navdb is None:
            return False
        try:
            session = getattr(self, "session", None)
            phase = getattr(getattr(self, "state", None), "phase", None)
            pname = str(getattr(phase, "value", phase) or "").lower()
            arriving = pname in ("approach", "landing", "taxi_in", "parked", "shutdown")
            airport = (
                getattr(session, "destination", None) if arriving
                else getattr(session, "departure", None)
            )
            if airport is None and hasattr(self, "_get_current_airport"):
                airport = self._get_current_airport()
            if airport is None:
                return False
            ident = getattr(airport, "ident", "") or ""
            rws = list(navdb.runways(ident) or ()) if ident else []
            rw_id = ""
            if (getattr(state, "has_position", False)
                    and getattr(state, "on_ground", False)
                    and hasattr(navdb, "runway_at")):
                rw_id = navdb.runway_at(
                    ident, state.latitude, state.longitude,
                    heading=getattr(state, "heading_true", 0.0) or 0.0,
                ) or ""
            if not rw_id:
                rw_id = (
                    getattr(session, "arrival_runway", "") if arriving
                    else getattr(session, "departure_runway", "")
                ) or ""
            if rw_id and rws:
                rw_up = rw_id.upper()
                for rw in rws:
                    ends = {
                        str(getattr(rw, "le_ident", "") or "").upper(),
                        str(getattr(rw, "he_ident", "") or "").upper(),
                    }
                    if rw_up in ends:
                        return "WAT" in str(getattr(rw, "surface", "") or "").upper()
            if rws and all("WAT" in str(getattr(rw, "surface", "") or "").upper() for rw in rws):
                return True
            if str(getattr(airport, "type", "") or "").lower() == "seaplane_base":
                from .. import aircraft_class as ac
                return bool(ac.amphibious(
                    getattr(state, "type_code", "") or "",
                    bool(getattr(state, "on_floats", False)),
                ))
        except Exception:
            return False
        return False

    def _gear_allowed(self, state) -> bool:
        """Whether the gear may come out now: never past the gear speed or on water."""
        if self._on_water(state):
            return False
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        lim = self._limits(state)
        # Vlo is the speed at which the gear may be operated; Vle
        # (`gear_max_kt`) is the speed at which it may remain extended.
        # The extension gate belongs on the former.
        operate_kt = lim.get("gear_operate_kt", lim["gear_max_kt"])
        if ias > operate_kt:
            if not self.state.gear_gate_warned:
                self.state.gear_gate_warned = True
                self._emit("info",
                           f"Gear held: {ias:.0f} kt is past the gear "
                           "speed", "autonomous.limits.gear")
            return False
        return True

    def _set_flaps(self, state, fraction: float) -> None:
        """Move the flap lever to the nearest real detent -- extensions gated by speed.

        Retraction is always allowed: bringing them in early is a drag
        penalty, never an airframe one. Both the bookkeeping and the
        command sent to the simulator use the snapped detent ratio so the
        handle never stops between physical notches.
        """
        from ..flaps import flap_detent_count, snap_flap

        detents = flap_detent_count(state)
        expected, snapped = snap_flap(fraction, detents)
        retracting = snapped <= getattr(self, "_flaps_asked", 0.0)
        commanded = getattr(self, "_flaps_commanded", None)
        if snapped > 0.0 and commanded is not None \
                and abs(snapped - commanded) < 0.001:
            if expected is None:
                self._flaps_asked = snapped
                self._flaps_owed = None
                return
            if int(getattr(state, "flaps_index", 0) or 0) == expected:
                self._flaps_asked = snapped
                self._flaps_owed = None
                return
            # The handle telemetry contradicts the remembered command --
            # a hardware control, a checklist's direct index write, or a
            # model-specific detent moved it afterwards. The absolute
            # position is therefore due again; trusting the bookkeeping
            # alone would leave the aeroplane in somebody else's flap.
        if retracting or self._flaps_allowed(state):
            self._flaps_asked = snapped
            self._flaps_owed = None
            self.director.flaps(snapped)
            # FLAPS_SET is an absolute lever position, not a momentary
            # nudge. Repeating it every control tick cannot move the
            # surface faster; it only floods the simulator and masks the
            # writes that are actually changing something.
            self._flaps_commanded = snapped
        else:
            # Refused for speed: the stage is owed, not done. It is
            # selected the moment the aeroplane is slow enough for it
            # (see _configure_owed) -- a schedule that ticked the stage
            # off here flew the rest of the descent, and sometimes the
            # final, with the flap it never got.
            self._flaps_owed = snapped

    def _configure_owed(self, state) -> None:
        """Select the flap a speed gate refused earlier, now the speed
        allows it. Run every tick. (The gear is asked again by the
        approach itself until the model says it is down.)"""
        from ..flaps import flap_detent_count, snap_flap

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
            _idx, snapped = snap_flap(owed, flap_detent_count(state))
            if snapped > getattr(self, "_flaps_asked", 0.0):
                self._flaps_asked = snapped
                self.director.flaps(snapped)
                self._flaps_commanded = snapped

    def _lever_position(self, state) -> float:
        """Where the levers are, 0..1, as the sim last reported them."""
        pct = float(getattr(state, "throttle_pct", 0.0) or 0.0)
        if pct > 0.0:
            return max(0.0, min(1.0, pct / 100.0))
        return getattr(self, "_last_lever", 0.0)
