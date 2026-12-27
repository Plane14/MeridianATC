from __future__ import annotations

import time

from ._shared import (
    Airport,
    AutonomousPhase,
    contextlib,
    haversine_nm,
    log,
)

#: Fuel density, pounds per US gallon.
AVGAS_LB_PER_GAL = 6.0
JET_A_LB_PER_GAL = 6.7

#: Sensible cruise fuel flows for rotorcraft, pounds per hour, total
#: airframe. Piston helicopters burn avgas at 50-100 lb/hr; turbine
#: singles and twins sit in their own bands. A type absent from the table
#: falls back to its powerplant family below.
_HELI_FUEL_FLOW_PPH: dict[str, float] = {
    # Piston training / light helicopters.
    "R22": 55.0, "R44": 85.0, "CBRI": 60.0, "G2CA": 60.0,
    "B47J": 70.0, "B47G": 70.0,
    # Light turbine singles.
    "R66": 130.0, "B06": 220.0, "B407": 240.0, "H125": 240.0,
    "AS50": 240.0, "AS55": 250.0, "EC30": 260.0, "EC35": 280.0,
    "EC45": 280.0, "H145": 280.0, "H160": 300.0, "SCOU": 250.0,
    "WASP": 250.0, "S97": 450.0,
    # Medium twins and heavy rotorcraft.
    "UH1": 350.0, "A109": 420.0, "B412": 520.0, "A139": 560.0,
    "S76": 600.0, "S61": 700.0, "AS32": 850.0, "EC25": 900.0,
    "H225": 900.0, "S64": 900.0, "H47": 1050.0, "CH53": 1150.0,
    "H53": 1150.0, "H53S": 1150.0, "EH10": 800.0, "AW10": 800.0,
}

#: Rotorcraft known to burn Jet-A even if Doc 8643 has no row for the
#: spelling. A rotorcraft outside this set and without an answered
#: turboshaft ENGINE TYPE defaults to avgas/piston rather than being
#: priced as a 300 lb/hr turbine.
_TURBINE_HELI_TYPES = frozenset({
    "R66", "B06", "B407", "B412", "B427", "B429", "B430", "B505",
    "UH1", "EC20", "EC25", "EC30", "EC35", "EC45", "EC55", "H60",
    "H125", "H145", "H160", "H500", "H64", "AS32", "AS3B", "AS50",
    "AS55", "AS65", "S61", "S76", "S92", "SK76", "A109", "A119",
    "A129", "A139", "A149", "A169", "A189", "A6", "MD52", "MD60",
    "EXPL", "GUMA", "LAMA", "NH90", "TIGR", "SCOU", "WASP", "S64",
    "S97", "AW10", "CH53", "H53", "H53S", "EH10", "H47", "H225",
})
_PISTON_HELI_TYPES = frozenset({"R22", "R44", "CBRI", "G2CA", "B47J", "B47G"})


class FuelMixin:
    # Climb power burns more than the settled cruise figure the flow
    # estimate publishes -- roughly a third again for a normal climb.
    CLIMB_FUEL_FACTOR = 1.35

    # -- fuel planning -------------------------------------------------------

    def _type_code(self, state=None) -> str:
        from .. import aircraft_class as ac
        raw = (getattr(state, "type_code", "") or "") \
            if state is not None else ""
        if not isinstance(raw, str) or not raw.strip():
            raw = getattr(getattr(getattr(self, "session", None), "aircraft", None),
                          "type_code", "")
        return ac.canonical_type(raw)

    def _is_helicopter_state(self, state, code: str = "") -> bool:
        from .. import aircraft_class as ac
        if getattr(self, "_is_helicopter", False):
            return True
        description = ac.DOC_8643.get(code, "")
        if description.startswith("H"):
            return True
        if state is not None:
            if str(getattr(state, "category", "") or "").strip().lower() \
                    == "helicopter":
                return True
            title = (getattr(state, "title", "") or "").lower()
            if any(word in title for word in ("helicopter", "cabri", "guimbal")):
                return True
        return getattr(self, "_aircraft_class", "") == ac.HELICOPTER

    def _is_electric(self, state) -> bool:
        """Whether the aircraft is electrically propelled or unpowered (glider)."""
        if state is not None and bool(getattr(state, "is_electric", False)):
            return True
        from ..aircraft_catalog import profile_for
        code = self._type_code(state)
        title = (getattr(state, "title", "") or "") if state is not None else ""
        return profile_for(code, title, state).propulsion in ("electric", "glider")

    def _is_turbine(self, state) -> bool:
        """Whether the aeroplane burns Jet-A: a jet, a turboprop or a
        turbine helicopter does; a piston -- including a piston
        helicopter -- does not.

        The simulator's ``ENGINE TYPE`` is decisive where it has
        answered; the type's Doc 8643 description answers where it has
        not; the class the session began with is the fallback, and the
        commonest class (a piston single) is what it falls back to.
        """
        from .. import aircraft_class as ac

        # ``ENGINE TYPE`` is -1 until the sim answers; 0 is a real answer
        # -- a piston -- and must not be folded into "unknown".
        raw = getattr(state, "engine_type", -1) if state is not None else -1
        kind = -1 if raw is None else int(raw)
        if kind in (ac.SIM_JET, ac.SIM_HELO_TURBINE, ac.SIM_TURBOPROP):
            return True
        if kind == ac.SIM_PISTON:
            return False
        # The designator's power letter: 'J' and 'T' are Jet-A, 'P' is
        # avgas -- which is also what an H1P helicopter burns.
        code = self._type_code(state)
        description = ac.DOC_8643.get(code)
        if description:
            return description[-1] in ("T", "J")
        # Unknown helicopter designator: only a known turbine rotorcraft
        # or an answered turboshaft is Jet-A; an unknown small helicopter
        # defaults to piston/avgas rather than assuming a 300 lb/hr turbine.
        if self._is_helicopter_state(state, code):
            if code in _PISTON_HELI_TYPES:
                return False
            return code in _TURBINE_HELI_TYPES
        name = getattr(self, "_aircraft_class", "")
        if not name:
            name = ac.classify(code).name
        return name not in (ac.PISTON_SINGLE, ac.PISTON_TWIN)

    def _lb_per_gal(self, state=None) -> float:
        """The fuel's weight per gallon: what the tanks themselves say,
        else Jet-A on a turbine and avgas else (including piston
        helicopters)."""
        gal = float(getattr(state, "fuel_total_gal", 0.0) or 0.0)
        lb = float(getattr(state, "fuel_total_lb", 0.0) or 0.0)
        if gal > 0.5 and lb > 0.0:
            return lb / gal
        return JET_A_LB_PER_GAL if self._is_turbine(state) else AVGAS_LB_PER_GAL

    def _fuel_flow_pph(self, state, estimate: bool = False,
                       now: float | None = None) -> float:
        """Pounds an hour the type burns in cruise, or 0 where unknown.

        The model's own ESTIMATED FUEL FLOW is the only honest answer for
        an in-flight emergency -- a guessed flow is how an aeroplane with
        plenty aboard gets a minimum-fuel call. For the turnaround's fuel
        order, where erring costs a fuller tank rather than a distress,
        the engine type's rough figure stands in.
        """
        if self._is_electric(state):
            return 0.0
        from .. import aircraft_class as ac
        flow = float(getattr(state, "est_fuel_flow_pph", 0.0) or 0.0)
        if flow > 0.0 and not estimate:
            # What the projection must price is the settled cruise burn,
            # not this second's needle: a low-level overpowered climb-out
            # or a speed the autothrottle has not caught yet both read
            # far above what the rest of the leg will burn, and the live
            # Baron maydayed a full tank two minutes after takeoff for
            # exactly that. The exponential average carries the figure
            # past the transient; two and a half minutes constant is the
            # slow end of a power reduction settling.
            now = time.monotonic() if now is None else now
            ema = float(getattr(self, "_flow_ema", 0.0) or 0.0)
            last = float(getattr(self, "_flow_ema_at", 0.0) or 0.0)
            if ema <= 0.0:
                # Seed at the book figure where the type publishes one,
                # not the transient needle: the first airborne reading
                # is takeoff power almost everywhere.
                try:
                    book = float(getattr(self.performance,
                                         "cruise_fuel_pph", 0.0) or 0.0)
                except Exception:
                    book = 0.0
                ema = book if book > 0.0 else flow
            elif now > last:
                # Asymmetric settling: a falling needle is a power
                # reduction, real within seconds of the levers moving --
                # the projection should heal at that pace. A rising one
                # is almost always a transient -- climb power held into
                # the level-off, a speed the autothrottle has not caught
                # -- so it is admitted slowly.
                constant = 20.0 if flow < ema else 150.0
                alpha = min(1.0, (now - last) / constant)
                ema += (flow - ema) * alpha
            self._flow_ema = ema
            self._flow_ema_at = now
            return ema
        if not estimate:
            return flow
        if flow > 0.0 and not getattr(state, "on_ground", True):
            # Airborne the settled needle is the honest figure even for
            # an estimate. On the ground it is the idle flow, and pricing
            # a five-hundred-mile leg at idle is how the live Baron was
            # cleared to depart a hundred-gallon load against a
            # hundred-and-thirteen-gallon leg: the estimate exists for
            # the dispatch desk, not the tarmac needle.
            return flow
        # 0 is a real answer -- a piston, eighty pounds an hour -- and
        # ``or -1`` used to fold it into "unknown", which is the airliner
        # figure: a Cessna held short for more fuel than its tanks hold.
        raw = getattr(state, "engine_type", -1)
        kind = -1 if raw is None else int(raw)
        # A type profile's POH figure is total-airframe flow, not per
        # engine. It wins over the propulsion-class estimate: the King
        # Air's two PT6s are not two airliner-sized 900 lb/hr turbines,
        # which is what priced a 24-mile LEST-LECO leg as impossible.
        try:
            typed = float(getattr(self.performance, "cruise_fuel_pph", 0.0)
                          or 0.0)
        except Exception:
            typed = 0.0
        if typed > 0.0:
            return typed
        count = int(getattr(state, "engine_count", 0) or 0) or 1
        code = self._type_code(state)
        title = (getattr(state, "title", "") or "") if state is not None else ""
        name = getattr(self, "_aircraft_class", "") or ac.classify(
            code, title=title).name
        heli = (self._is_helicopter_state(state, code)
                or kind == ac.SIM_HELO_TURBINE or name == ac.HELICOPTER)
        if heli:
            per_type = _HELI_FUEL_FLOW_PPH.get(code)
            if per_type is not None:
                return per_type
            if self._is_turbine(state) or kind == ac.SIM_HELO_TURBINE:
                return 300.0 * count
            # Unknown small piston helicopter.
            return 75.0 * count
        if kind == ac.SIM_PISTON or name in (ac.PISTON_SINGLE, ac.PISTON_TWIN):
            return 80.0 * count
        if kind == ac.SIM_TURBOPROP or name in (
                ac.TURBOPROP_SINGLE, ac.TURBOPROP_TWIN):
            if name == ac.TURBOPROP_SINGLE:
                return 380.0
            # Light turboprop twins burn roughly 250-350 lb/hr a side in
            # cruise; the large regional turboprops are about twice that.
            per_engine = 800.0 if code in {"AT76", "DH8D"} else 300.0
            return per_engine * count
        if kind == ac.SIM_JET or name in (ac.BUSINESS_JET, ac.AIRLINER):
            per_engine = 900.0 if name == ac.BUSINESS_JET else 2500.0
            return per_engine * count
        return 600.0 * count

    def _reserve_hours(self) -> float:
        """The reserve the legs are planned to, in hours.

        Per the ruleset being flown: the IFR figure (14 CFR 91.167's
        forty-five minutes past the alternate) is the configured one;
        VFR wants only thirty minutes past the destination (91.151),
        and a VFR leg priced at the IFR figure calls fuel-critical a
        Sunday flight that never filed a plan.
        """
        if not getattr(self.session, "ifr", True):
            return max(0.25, min(30.0, self._reserve_min) / 60.0)
        return max(0.25, self._reserve_min / 60.0)

    def _pick_alternate(self, state, destination=None) -> Airport | None:
        """The nearest field that can take the aeroplane, for the reserve.

        What a crew files: the closest suitable airport to the
        destination that is not the destination itself. None where there
        is no other field in reach -- an aeroplane with no alternate gets
        no alternate fuel figure, and is not penalised for a field that
        does not exist.
        """
        dest = destination or self.session.destination
        if dest is None:
            return None
        # The thirty nearest, not the eight: the suitability check is
        # what rules a strip out, and a jet ringed by strips too short
        # still wants the field a little further on that takes it.
        for airport, _dist in self.navdb.nearest_airports(
                dest.lat, dest.lon, limit=30, max_nm=120.0,
                require_runway=not getattr(self, "_is_helicopter", False)):
            if airport.ident == dest.ident:
                continue
            if self._airport_suitable(airport):
                return airport
        return None

    def _fuel_needed_gal(self, state, destination=None,
                         alternate=None, estimate: bool = False,
                         now: float | None = None) -> dict | None:
        """Gallons the rest of the leg needs, broken down for the caller.

        ``leg_gal`` reaches the destination; ``total_gal`` is leg +
        diversion to the alternate + the reserve, the figure a crew may
        not go below without saying so. None where the burn or the field
        is not known -- then no emergency is ever projected on a guess.
        """
        flow = self._fuel_flow_pph(state, estimate=estimate, now=now)
        dest = destination or self.session.destination
        if flow <= 0.0 or dest is None \
                or not getattr(state, "has_position", False):
            return None
        # The rest of the leg is flown at the type's own speed, not the
        # one the aeroplane happens to be making now: a leg priced at
        # climb-out groundspeed calls a full tank short for no reason.
        # The figure is the same one the autopilot will actually command
        # -- the model's estimate where it publishes one, its Vno pulled
        # back to a cruise setting next, the class's number last.
        cruise = self._cruise_speed_kt(state) or 120.0
        gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
        # Priced at the type's own speed, not the one the aeroplane
        # happens to be making: a climb-out's groundspeed calls a full
        # tank short for no reason. A groundspeed near the cruise figure,
        # though, is a headwind being made good -- and a headwind does
        # burn more.
        speed = max(60.0, min(cruise, gs) if gs > 0.8 * cruise else cruise)
        leg_nm = state.distance_to(dest.lat, dest.lon)
        leg_hr = leg_nm / speed
        alt = alternate if alternate is not None \
            else self._pick_alternate(state, dest)
        divert_hr = 0.0
        if alt is not None:
            divert_hr = max(15.0, haversine_nm(
                dest.lat, dest.lon, alt.lat, alt.lon)) / speed
        per_gal = self._lb_per_gal(state)
        leg_gal = leg_hr * flow / per_gal
        # The pieces the great-circle figure is short by, priced the way
        # a load sheet prices them: the taxi and run-up at idle flow, the
        # climb out at climb power, and the contingency the ruleset
        # holds against the weather and the routing -- five per cent of
        # the leg, ICAO Annex 6's figure.
        taxi_gal = 0.25 * flow * 0.3 / per_gal
        climb_alt = float(getattr(self.session, "cruise_altitude_ft",
                                  0.0) or 8000.0) or 8000.0
        climb_hr = min(leg_hr, climb_alt / (1200.0 * 60.0))
        climb_gal = climb_hr * flow * self.CLIMB_FUEL_FACTOR / per_gal
        contingency_gal = (leg_gal + climb_gal) * 0.05
        # Alternate fuel is an IFR requirement (91.169); a VFR leg does
        # not file one and is not priced for a field it will never
        # divert to.
        ifr = getattr(self.session, "ifr", True)
        divert_gal = divert_hr * flow / per_gal if ifr else 0.0
        reserve_gal = self._reserve_hours() * flow / per_gal
        unusable = float(getattr(state, "fuel_unusable_gal", 0.0) or 0.0)
        total = (leg_gal + taxi_gal + climb_gal + contingency_gal
                 + divert_gal + reserve_gal + unusable)
        return {"leg_gal": leg_gal + unusable,
                "taxi_gal": taxi_gal,
                "climb_gal": climb_gal,
                "contingency_gal": contingency_gal,
                "divert_gal": divert_gal,
                "reserve_gal": reserve_gal,
                "total_gal": total,
                "alternate": alt if ifr else None}

    def _declare_emergency(self, kind: str, state, mayday: bool = True) -> None:
        """The call, the squawk, a divert, and the plan changed to match.

        A distress is MAYDAY and squawked 7700; an urgency is PAN PAN --
        one engine of several, minimum fuel, an electrical problem that
        still leaves a radio. The session hears either way, because the
        transmission goes through the ordinary parser like a pilot's.
        """
        # Severity outranks, it does not silence: a PAN PAN already made
        # does not swallow a MAYDAY after it, and a MAYDAY is not
        # repeated for every lesser thing that follows. A distinct
        # failure at the same severity -- an engine failure after fuel --
        # is still new and owns the aeroplane (best glide, its card), so
        # only a repeat of the same kind at the same or lower severity is
        # suppressed.
        level = 2 if mayday else 1
        current_level = getattr(self, "_emergency_level", 0) or 0
        handled = getattr(self, "_emergency_kinds", None)
        if not handled or current_level <= 0:
            handled = {}
            self._emergency_kinds = handled
        if handled.get(kind, 0) >= level:
            return
        handled[kind] = level
        self._emergency_level = max(current_level, level)
        self.state.emergency = kind
        self.state.emergency_declared = True
        # An emergency ends the chain: nobody flies the next leg on one.
        self._chained = False
        # 7700 is the emergency squawk for urgency and distress alike.
        if getattr(self, "session", None) is not None:
            self.session.squawk = "7700"
        self.state.squawk_dialled = "7700"
        with contextlib.suppress(Exception):
            self.sim.set_squawk("7700")
        # Nearest airport that can take the aeroplane, for the divert --
        # "can take" as in the runway fits it, not as in the services a
        # scheduled leg would book: the fuel truck a dead aeroplane
        # never uses does not rule a field out.
        current = self._get_current_airport()
        if current is not None:
            for airport, _dist in self.navdb.nearest_airports(
                    current.lat, current.lon, limit=60,
                    max_nm=max(120.0,
                               float(self.state.aircraft_range_nm or 0.0)),
                    require_runway=not getattr(self, "_is_helicopter", False)):
                if self._airport_suitable(airport):
                    self.state.emergency_destination = airport
                    break
        dest = self.state.emergency_destination
        dest_name = dest.ident if dest is not None else "nearest airport"
        callsign = getattr(getattr(self.session.aircraft, "callsign", None),
                           "written", "") or "this aircraft"
        # The memory items the book carries for this trouble: the first
        # officer works the card the way any other checklist is worked,
        # doing what the aeroplane lets it do and reading the rest aloud.
        # A kind with no card in this aircraft's book starts nothing --
        # an invented checklist is worse than none.
        card = {"engine": "emergency_engine",
                "engine-out": "emergency_engine_out",
                "electrical": "emergency_electrical",
                "fuel": "emergency_fuel",
                "fire": "emergency_fire"}.get(kind)
        if card:
            runner = getattr(getattr(self, "crew", None), "checklists", None)
            book = getattr(runner, "titles", None) if runner is not None else None
            try:
                known = bool(book and card in (runner.titles() or {}))
            except Exception:
                known = False
            if known:
                hw = getattr(runner, "has_work", None)
                busy = hw if isinstance(hw, bool) else bool(getattr(runner, "waiting", False))
                if busy or getattr(self, "_checklist_active", ""):
                    deferred = list(getattr(self.state, "checklist_deferred",
                                            []))
                    if card not in deferred:
                        deferred.append(card)
                    self.state.checklist_deferred = deferred
                else:
                    try:
                        runner.start(card)
                        self.state.checklists_completed.add(card)
                        self._checklist_active = card
                        self._checklist_active_since = time.monotonic()
                        self._checklist_seen_running = False
                    except Exception:
                        log.debug("emergency checklist %s did not start",
                                  card, exc_info=True)
        if dest is not None:
            # Save the pre-diversion destination before telling the
            # controller so _execute_diversion knows whether it still
            # needs to re-route away from the old field.
            prev_dest = getattr(self.session, "destination", None)
            self._divert_from_ident = getattr(prev_dest, "ident", "") or ""
            # The frequency hears the diversion before the maneuvering
            # below is safe to begin. Make the session agree first: the
            # controller answers this transmission synchronously, and an
            # arrival runway kept from the old destination is not a runway
            # at the field the crew just said it is diverting to.
            prev_ident = (getattr(prev_dest, "ident", "") or "").upper()
            dest_ident = (getattr(dest, "ident", "") or "").upper()
            self.session.destination = dest
            if not prev_ident or dest_ident != prev_ident:
                self.session.arrival_runway = ""
        prefix = "Mayday mayday mayday" if mayday else "Pan pan pan pan"
        text = (f"{prefix}, {callsign} "
                f"{kind} emergency, diverting to {dest_name}")
        if self.crew.transmit:
            with contextlib.suppress(Exception):
                self.crew.transmit(text)
        else:
            log.warning("Emergency declared but no radio to say it: %s", text)
        self._emit("error", f"Emergency: {kind}; diverting to {dest_name}",
                   "autonomous.emergency")
        # Fly the diversion: the destination changes, the route goes
        # direct, and the phases in flight pick the new field up on their
        # own -- an aircraft on final does not climb back to cruise to
        # divert, it descends to the new one.
        if dest is not None:
            # Below the maneuvering floor the distress gets the call,
            # the squawk and the filed divert -- but not the turn.
            # "Aviate" at seventy feet is the departure flown straight
            # ahead while the aeroplane climbs; a MAYDAY banked toward
            # a new field at treetop height is the stall the emergency
            # did not cause.
            agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
            if agl >= self.DIVERT_MIN_AGL_FT:
                self._execute_diversion(state)
            else:
                self._divert_pending = True

    def _execute_diversion(self, state) -> None:
        """Turn the filed divert into the flying: new destination,
        direct route, emergency descent."""
        dest = self.state.emergency_destination
        if dest is None:
            return
        prev_ident = getattr(self, "_divert_from_ident", None)
        if prev_ident is not None:
            same_destination = bool(
                prev_ident and prev_ident == getattr(dest, "ident", ""))
            self._divert_from_ident = None
        else:
            current_destination = getattr(self.session, "destination", None)
            same_destination = bool(
                current_destination is not None
                and getattr(current_destination, "ident", "")
                == getattr(dest, "ident", ""))
        self.session.destination = dest
        # The filing is moot; the guidance is not: IFR stays so the
        # diversion can still fly the new field's ILS, and the
        # below-minima gate still stands, precisely when both are
        # needed most.
        # An emergency descent: get down to a survivable height now,
        # the approach machinery handles the rest. On final the
        # approach is waved off for the new field, with the cached
        # runway geometry dropped so it resolves again.
        if not same_destination:
            self._route_diversion(state)
        # Aviate: get down toward a height the field can be landed
        # from, now -- a MAYDAY does not fly the plan's top of
        # descent, it flies the ground it is over. Already being on
        # the destination's approach is the exception: reloading the
        # same field as a "diversion" resets the phase machine in the
        # middle of the manoeuvre without buying any guidance at all.
        committed_landing = (
            self.state.phase == AutonomousPhase.LANDING
            and (getattr(state, "on_ground", False)
                 or getattr(self.state, "sub", "") == "rollout"))
        if not committed_landing and (
                not same_destination or self.state.phase not in (
                    AutonomousPhase.APPROACH, AutonomousPhase.LANDING)):
            dest_elev = getattr(dest, "elev_ft", None)
            elev = (float(dest_elev) if dest_elev is not None
                    else self._field_elevation(state))
            self.session.assigned_altitude_ft = elev + 2500.0
            self.state.emergency_descent = True

