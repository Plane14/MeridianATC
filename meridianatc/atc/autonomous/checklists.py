"""First Officer checklist driving, verification, and phase-guarded switch execution."""

from __future__ import annotations

from ._shared import (
    _engine_check,
    ip,
    log,
)
from .ground_control import GroundControlMixin


def _want_check_on(expected) -> bool:
    return (expected is True) or expected == "on" \
        or (isinstance(expected, (int, float))
            and not isinstance(expected, bool) and expected > 0)


class ChecklistsMixin(GroundControlMixin):
    # The checklist vars whose control is a toggle rather than a set:
    # asking twice flips the switch back off, so each is asked once.
    _TOGGLED_ONCE = frozenset({"seatbelt_sign"})

    # -- the checklist, answered by the FO flying ---------------------------

    def _drive_checklist(self, state, now: float) -> None:
        """Work an open checklist: do the item, then answer it."""
        runner = self.crew.checklists
        if runner is None:
            return
        item, run_state = runner.pending()
        if item is None:
            self._checklist_item_id = 0
            active = getattr(self, "_checklist_active", "")
            if active:
                running = getattr(runner, "running", "")
                done = getattr(runner, "done", set())
                if running == active or runner.waiting:
                    self._checklist_seen_running = True
                    return
                if active in done or getattr(
                        self, "_checklist_seen_running", False):
                    self._checklist_active = ""
                    self._checklist_seen_running = False
                elif now - getattr(self, "_checklist_active_since", 0.0) < 3.0:
                    return
                else:
                    self._checklist_active = ""
                    self._checklist_seen_running = False
            deferred = list(getattr(self.state, "checklist_deferred", []))
            if deferred and not runner.waiting:
                name = deferred.pop(0)
                self.state.checklist_deferred = deferred
                if name not in self.state.checklists_completed:
                    runner.start(name)
                    self.state.checklists_completed.add(name)
                    self._checklist_active = name
                    self._checklist_active_since = now
                    self._checklist_seen_running = False
            return
        if id(item) != self._checklist_item_id:
            self._checklist_item_id = id(item)
            self._checklist_item_since = now
            self._checklist_perform_since = now
            self._checklist_sent.clear()
            return
        if run_state == "held":
            if now - self._checklist_item_since > 4.0:
                runner.hear(ip.Said(who=ip.FIRST_OFFICER, what=ip.CONTINUE))
                self._checklist_item_since = now
            return
        if run_state not in ("waiting", "queued"):
            return
        # A queued line is already the item being worked. Speech rendering
        # is narration, not procedure time: on a slow or silent machine the
        # FO cannot leave generators, condition levers and fuel selectors
        # untouched for minutes merely because the voice is still being
        # synthesised. Work and verify the item while the line catches up.
        if self._perform_check_item(state, item) \
                and now - self._checklist_perform_since < 4.0:
            self._checklist_item_since = now
            return
        if now - self._checklist_item_since >= 2.0:
            runner.fo_answer()
            self._checklist_item_since = now

    def _perform_check_item(self, state, item) -> bool:
        """Move the switch an item's check names, where it disagrees."""
        checks = getattr(item, "checks", None) or ()
        if not checks:
            return False
        asked_any = False
        for check in checks:
            if self._move_for_check(state, check):
                asked_any = True
        return asked_any

    def _move_for_check(self, state, check) -> bool:
        runner = self.crew.checklists
        try:
            expected = runner._expected(check)
        except Exception:
            expected = check.value
        ok, _actual = _engine_check(state, check, expected)
        if ok:
            return False
        if check.var in self._TOGGLED_ONCE \
                and check.var in self._checklist_sent:
            return True
        if check.var == "parking_brake" \
                and getattr(state, "parking_brake_trap", False) \
                and _want_check_on(expected) \
                and check.var in self._checklist_sent:
            # A trapped-pressure system never gets its parking brake set
            # -- toe braking substitutes, hydraulically invisible to the
            # parking ratio -- so the verification can never pass and the
            # card would re-ask for the control forever.
            return False
        if check.var == "parking_brake" \
                and ((state.ground_speed_kt or 0.0) > 5.0
                     or not getattr(state, "on_ground", True)):
            return True
        start_only = check.var in {
            "engines_running", "condition_pct", "starter_active", "ignition_on",
        } or (check.var.startswith("eng")
              and check.var.endswith("_ignition_on"))
        if start_only and getattr(state, "on_ground", True) is False:
            # An engine-start card still running because speech synthesis was
            # slow must not keep moving start/condition controls in flight.
            # Low idle may be correct at twelve per cent Ng on the ramp; it is
            # not correct in a go-around fifteen minutes later.
            return False
        asked = self._switch_for(state, check.var, expected,
                                 op=getattr(check, "op", "eq") or "eq")
        if asked:
            self._checklist_sent.add(check.var)
        return asked

    def _switch_for(self, state, var: str, expected, op: str = "eq") -> bool:
        """The cockpit control behind a checklist variable, phase-guarded."""
        d = self.director
        want_on = (expected is True) or expected == "on" \
            or (isinstance(expected, (int, float))
                and not isinstance(expected, bool) and expected > 0)
        on_ground = bool(getattr(state, "on_ground", False))
        gs = getattr(state, "ground_speed_kt", 0.0) or 0.0
        parked = on_ground and gs <= 5.0
        airborne = getattr(state, "on_ground", True) is False

        def _ck_ie(event: str, value: float) -> bool:
            """One aircraft-published input event, or False to fall through."""
            try:
                from ...sim.input_events import (
                    find_input_event, write_input_event)
                name = find_input_event(d, event)
                return bool(name) and write_input_event(d, name, value)
            except Exception:
                return False

        table = {
            "parking_brake": lambda: self._ground_brake(state, want_on),
            "gear_down": lambda: (
                (want_on and self._gear_allowed(state))
                or (not want_on
                    and not getattr(state, "on_ground", True)
                    and (getattr(state, "vertical_speed_fpm", 0.0) or 0.0) > 300.0)
            ) and d.gear(want_on),
            "landing_light": lambda: d.landing_light(want_on),
            "taxi_light": lambda: d.taxi_light(want_on),
            "nav_light": lambda: d.nav_lights(want_on),
            "strobe_light": lambda: d.strobes(want_on),
            "beacon_light": lambda: d.beacon(want_on),
            "pitot_heat": lambda: d.pitot_heat(want_on),
            "seatbelt_sign": lambda: d.seatbelts(want_on),
            "battery_master": lambda: (want_on or parked) and d.battery(want_on),
            "avionics_master": lambda: (want_on or parked) and d.avionics(want_on),
            "spoilers_armed": lambda: d.spoilers_arm(want_on),
            # Phase-guard autopilot/autothrottle writes so ground checklists do not
            # accidentally engage airborne servos while taxiing/parked.
            "autopilot": lambda: (airborne or not want_on) and d.autopilot(want_on),
            "autothrottle": lambda: ((d.autothrottle_arm() if airborne else False)
                                     if want_on else d.autothrottle_disconnect()),
            "gps_drives_nav1": lambda: d.write("GPS DRIVES NAV1", 1.0 if want_on else 0.0),
            "fuel_selector": lambda: d.write("FUEL TANK SELECTOR:1",
                                             float(expected) if float(expected) > 0 else 1.0),
            # Phase-guard engine cutoff: never cut mixture/condition/engines from a
            # checklist step while airborne.
            "mixture_pct": lambda: ((float(expected) > 0.0 or parked)
                                    and d.mixture(float(expected) / 100.0)),
            "apu_pct": lambda: d.write("APU SWITCH", 1.0 if want_on else 0.0),
            "collective_position": lambda: d.send(
                b"AXIS_COLLECTIVE_SET",
                int(-16383.0 + (0.0 if float(expected) <= 10.0
                                else float(expected)) / 100.0 * 32766.0)) or d.send(
                b"HELICOPTER_COLLECTIVE_SET",
                int(16384.0 * (0.0 if float(expected) <= 10.0
                               else float(expected)) / 100.0)),
            "rotor_brake_active": lambda: d.send(
                b"ROTOR_BRAKE_ON" if want_on else b"ROTOR_BRAKE_OFF", 0),
            "rotor_clutch_active": lambda: d.send(
                b"ROTOR_CLUTCH_SWITCH_SET", 1 if want_on else 0),
            "rotor_governor_on": lambda: d.send(
                b"ROTOR_GOV_SWITCH_ON" if want_on else b"ROTOR_GOV_SWITCH_OFF", 0),
            "engines_running": lambda: (want_on or parked) and self._engines_for_checklist(want_on),
            "condition_pct": lambda: ((float(expected) > 0.0 or parked)
                                      and d.condition(round(float(expected) / 50.0))),
            "throttle_pct": lambda: ((not on_ground or gs <= 30.0 or float(expected) <= 20.0)
                                     and d.throttle(min(1.0, float(expected) / 100.0))),
            "prop_pct": lambda: d.prop(min(1.0, float(expected) / 100.0)),
            "transponder_state": lambda: d.write(
                "TRANSPONDER STATE:1",
                float(expected[0] if isinstance(expected, (list, tuple)) else expected)),
            "transponder_code": lambda: d.transponder(str(expected)),
            "com1_standby": lambda: d.com1_standby(float(expected)),
            "ap_altitude_ft": lambda: d.altitude(float(expected)),
            "ap_heading_deg": lambda: d.heading_bug(float(expected)),
            "kohlsman_hpa": lambda: d.kohlsman(self._altimeter_hpa(expected)),
            "flaps_index": lambda: self._checklist_flaps(state, expected),
            "spoilers": lambda: d.spoilers(min(1.0, float(expected))),
            "fuel_pump_on": lambda: (
                _ck_ie("INSTRUMENT_CUSTOM_FUEL_SWITCH_PUMP_1",
                       1.0 if want_on else 0.0)
                or _ck_ie("INSTRUMENT_CARSWITCH_IE_FUEL_TRANSFER_1",
                          1.0 if want_on else 0.0)
                or d.write("GENERAL ENG FUEL PUMP SWITCH:1",
                           1.0 if want_on else 0.0)),
            "generator_on": lambda: (want_on or parked) and d.write(
                "GENERAL ENG GENERATOR SWITCH:1", 1.0 if want_on else 0.0),
            "alternator_on": lambda: (want_on or parked) and (
                _ck_ie("ELECTRICAL_ALTERNATOR_1", 1.0 if want_on else 0.0)
                or d.write("GENERAL ENG MASTER ALTERNATOR:1",
                           1.0 if want_on else 0.0)),
            "ignition_on": lambda: (
                _ck_ie("ENGINE_IGNITION_1", 1.0 if want_on else 0.0)
                or d.write("TURB ENG IGNITION SWITCH:1",
                           1.0 if want_on else 0.0)),
            "starter_active": lambda: self._starter(d, state, want_on),
            "magneto_pos": lambda: (want_on or parked) and self._magneto(d, 1, expected),
            "carb_heat_pct": lambda: d.write("GENERAL ENG ANTI ICE POSITION:1",
                                             float(expected) / 100.0),
            "exits_open_pct": lambda: self._write_indexed(d, "EXIT OPEN", float(expected), 4),
            "brake_left_pct": lambda: d.write("BRAKE LEFT POSITION", float(expected), unit="Percent"),
            "brake_right_pct": lambda: d.write("BRAKE RIGHT POSITION", float(expected), unit="Percent"),
            "yaw_damper_on": lambda: d.write("AUTOPILOT YAW DAMPER", 1.0 if want_on else 0.0),
            "antiskid_on": lambda: d.write("ANTISKID BRAKES ACTIVE", 1.0 if want_on else 0.0),
            "autobrake_pos": lambda: d.write(
                "AUTO BRAKE SWITCH CB",
                0.0 if (op == "ne" and float(expected) == 1.0)
                else float(expected)),
            "speedbrake_pct": lambda: d.write("SPOILERS HANDLE POSITION", float(expected)),
            "apu_on": lambda: d.write("APU SWITCH", 1.0 if want_on else 0.0),
            "apu_gen_on": lambda: d.write("APU GENERATOR SWITCH", 1.0 if want_on else 0.0),
            "apu_bleed_on": lambda: d.write("BLEED AIR APU", 1.0 if want_on else 0.0),
            "pack_left_on": lambda: d.write("APU PACKS", 1.0 if want_on else 0.0),
            "pack_right_on": lambda: d.write("PACK_RIGHT_SET", 1.0 if want_on else 0.0),
            "bleed_air_on": lambda: (
                (_ck_ie("INSTRUMENT_CAR_SWITCH_BLEEDAIR_L", 1.0 if want_on else 0.0)
                 or _ck_ie("INSTRUMENT_CAR_SWITCH_BLEEDAIR_R", 1.0 if want_on else 0.0))
                or d.write("BLEED AIR ENGINE:1", 1.0 if want_on else 0.0)),
            "engine_anti_ice_on": lambda: d.write("ENG ANTI ICE:1", 1.0 if want_on else 0.0),
            "wing_deice_on": lambda: d.write("STRUCTURAL DEICE SWITCH", 1.0 if want_on else 0.0),
            "window_heat_on": lambda: d.write("WINDSHIELD DEICE SWITCH", 1.0 if want_on else 0.0),
            "prop_deice_on": lambda: d.write("PROP DEICE SWITCH:1", 1.0 if want_on else 0.0),
            "aoa_heat_on": lambda: d.write("PANEL ANTI ICE SWITCH", 1.0 if want_on else 0.0),
            "hydraulic_pump_on": lambda: self._write_indexed(
                d, "HYDRAULIC SWITCH", 1.0 if want_on else 0.0, 4),
            "cabin_altitude_goal_ft": lambda: d.write(
                "PRESSURIZATION CABIN ALTITUDE GOAL", float(expected)),
            "minimums_ft": lambda: d.write("DECISION HEIGHT", float(expected)),
            "no_smoking_sign": lambda: d.write("CABIN NO SMOKING ALERT SWITCH",
                                               1.0 if want_on else 0.0),
            "oxygen_on": lambda: d.write("OXYGEN SWITCH", 1.0 if want_on else 0.0),
            "wiper_pos": lambda: d.write("WIPER SWITCH", float(expected)),
        }
        for n in range(2, 17):
            table.setdefault(
                f"eng{n}_fuel_pump_on",
                lambda n=n: (
                    _ck_ie(f"INSTRUMENT_CUSTOM_FUEL_SWITCH_PUMP_{n}",
                           1.0 if want_on else 0.0)
                    or _ck_ie(f"INSTRUMENT_CARSWITCH_IE_FUEL_TRANSFER_{n}",
                              1.0 if want_on else 0.0)
                    or d.write(f"GENERAL ENG FUEL PUMP SWITCH:{n}",
                               1.0 if want_on else 0.0)))
            table.setdefault(
                f"eng{n}_generator_on",
                lambda n=n: (want_on or parked) and d.write(
                    f"GENERAL ENG GENERATOR SWITCH:{n}",
                    1.0 if want_on else 0.0))
            table.setdefault(
                f"eng{n}_alternator_on",
                lambda n=n: (want_on or parked) and (
                    _ck_ie(f"ELECTRICAL_ALTERNATOR_{n}", 1.0 if want_on else 0.0)
                    or d.write(f"GENERAL ENG MASTER ALTERNATOR:{n}",
                               1.0 if want_on else 0.0)))
            table.setdefault(
                f"eng{n}_ignition_on",
                lambda n=n: (
                    _ck_ie(f"ENGINE_IGNITION_{n}", 1.0 if want_on else 0.0)
                    or d.write(f"TURB ENG IGNITION SWITCH:{n}",
                               1.0 if want_on else 0.0)))
            table.setdefault(
                f"eng{n}_magneto_pos",
                lambda n=n: (want_on or parked) and self._magneto(d, n, expected))
            table.setdefault(
                f"eng{n}_bleed_air_on",
                lambda n=n: d.write(f"BLEED AIR ENGINE:{n}",
                                    1.0 if want_on else 0.0))
        action = table.get(var)
        if action is None:
            return False
        try:
            return bool(action())
        except Exception:
            log.debug("checklist switch %s failed", var, exc_info=True)
            return False

    def _checklists_settled(self) -> bool:
        """No checklist is running, starting, or owed on a later pass."""
        runner = getattr(getattr(self, "crew", None), "checklists", None)
        if runner is None:
            return True
        return (not getattr(runner, "waiting", False)
                and not getattr(self, "_checklist_active", "")
                and not getattr(self.state, "checklist_deferred", []))

    def _checklist_ready(self, name: str) -> bool:
        """Whether a gate may treat the named card as complete.

        A card is ready only after the challenge-and-response runner has
        completed it or after the aircraft/rules book has been shown not to
        contain it. Merely having requested the card is not enough: the
        legacy ``checklists_completed`` set prevents duplicate starts.
        """
        if name in getattr(self.state, "checklists_finished", set()) \
                or name in getattr(self.state, "checklists_missing", set()):
            return True
        runner = getattr(getattr(self, "crew", None), "checklists", None)
        if runner is None:
            return True
        done = getattr(runner, "done", set())
        if isinstance(done, (set, frozenset, list, tuple)) and name in done:
            self.state.checklists_finished.add(name)
            return True
        book = getattr(runner, "book", None)
        try:
            cards = book.for_rules(getattr(runner, "rules", "vfr")) \
                if book is not None else {}
        except Exception:
            cards = {}
        if isinstance(cards, dict):
            if name not in cards:
                self.state.checklists_missing.add(name)
                return True
            return False
        return True

    def _checklists_ready(self, *names: str) -> bool:
        """Whether every named checklist has genuinely finished."""
        return all(self._checklist_ready(name) for name in names if name)

    def _engines_for_checklist(self, want_on: bool) -> bool:
        """The engine-running state a shutdown/start item verifies."""
        if want_on:
            return bool(self._send_event(b"ENGINE_AUTO_START", 1))
        self._shutdown_engines()
        return True

    @staticmethod
    def _starter(d, state, want_on: bool) -> bool:
        """The checklist's crank write, honouring one-at-a-time twins.

        A blanket all-engines engagement cranks both of a twin's
        starters on one battery -- half current each, both below
        combustion speed -- and fights the sequential start the phase
        logic runs. Releasing is always all engines: nothing should be
        cranking when the card says the starter is off.
        """
        if not want_on:
            return d.all_starters(False)
        count = max(1, int(getattr(state, "engine_count", 0) or 1))
        if count == 1:
            return d.all_starters(True)
        for idx in range(1, count + 1):
            running = (getattr(state, "engines_running", None)
                       if idx == 1
                       else getattr(state, f"eng{idx}_combustion", None))
            if running is False:
                return d.starter(True, idx)
        return False

    @staticmethod
    def _write_indexed(d, base: str, value: float, count: int) -> bool:
        """Write every indexed unit of a duplicated system, plus the unindexed fallback."""
        ok = False
        for index in range(1, count + 1):
            ok = d.write(f"{base}:{index}", value) or ok
        return d.write(base, value) or ok

    @staticmethod
    def _magneto(d, engine: int, expected) -> bool:
        """The magneto key's five stops on either sim."""
        pos = expected[0] if isinstance(expected, (list, tuple)) else expected
        pos = int(pos)
        if d.write(f"IGNITION_KEY:{engine}", float(pos)):
            return True
        left, right = pos in (1, 3, 4), pos in (2, 3, 4)
        wrote = False
        for name, on in ((f"RECIP ENG LEFT MAGNETO:{engine}", left),
                         (f"RECIP ENG RIGHT MAGNETO:{engine}", right)):
            wrote = d.write(name, 1.0 if on else 0.0) or wrote
        return wrote

    def _checklist_flaps(self, state, expected) -> bool:
        """The flap detent a checklist item names, behind the direction-aware speed gate."""
        detents = int(getattr(state, "flaps_detents", 0) or 0)
        top_index = max(1, detents - 1) if detents > 1 else 4
        want = min(1.0, float(expected) / top_index)
        if want > getattr(self, "_flaps_asked", 0.0) \
                and not self._flaps_allowed(state):
            return False
        self._flaps_asked = want
        d = self.director
        return bool(d.write("FLAPS HANDLE INDEX", float(expected))
                    or d.flaps(want))
