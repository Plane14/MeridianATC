"""First Officer checklist driving, verification, and phase-guarded switch execution."""

from __future__ import annotations

from ._shared import (
    _engine_check,
    ip,
    log,
)
from .ground_control import GroundControlMixin


def _want_check_on(expected, op: str = "eq") -> bool:
    if op == "max":
        return False
    if isinstance(expected, (list, tuple)):
        expected = expected[0] if expected else False
    return (expected is True) or expected == "on" \
        or (isinstance(expected, (int, float))
            and not isinstance(expected, bool) and expected > 0)


def _runner_busy(runner) -> bool:
    hw = getattr(runner, "has_work", None)
    if isinstance(hw, bool):
        return hw
    return bool(getattr(runner, "waiting", False))


class ChecklistsMixin(GroundControlMixin):
    # The checklist vars whose control is a toggle rather than a set:
    # asking twice flips the switch back off, so each is asked once.
    _TOGGLED_ONCE = frozenset(
        {"seatbelt_sign", "fuel_pump_on", "generator_on", "ignition_on"}
        | {f"eng{n}_{v}" for n in range(2, 17)
           for v in ("fuel_pump_on", "generator_on", "ignition_on")}
    )

    # -- the checklist, answered by the FO flying ---------------------------

    def _drive_checklist(self, state, now: float) -> None:
        """Work an open checklist: do the item, then answer it."""
        runner = self.crew.checklists
        if runner is None:
            return
        last_now = float(getattr(self, "_checklist_last_now", 0.0) or 0.0)
        self._checklist_last_now = now
        # Shift local timers across simulator pauses so unpausing never
        # immediately skips switch actions.
        if last_now > 0.0 and now - last_now > 5.0:
            gap = now - last_now
            for attr in ("_checklist_item_since", "_checklist_perform_since"):
                val = float(getattr(self, attr, 0.0) or 0.0)
                if val > 0.0:
                    setattr(self, attr, val + gap)
        if getattr(runner, 'manual_run', False) is True:
            self._checklist_item_id = 0
            return
        item, run_state = runner.pending()
        raw_running = getattr(runner, 'running', '')
        running = raw_running if isinstance(raw_running, str) else ''
        active = getattr(self, '_checklist_active', '')
        if item is None:
            self._checklist_item_id = 0
            if _runner_busy(runner):
                return
            if active:
                done = getattr(runner, 'done', set())
                if isinstance(done, (set, frozenset)) and active not in done:
                    self.state.checklists_completed.discard(active)
                self._checklist_active = ''
            self._start_next_checklist(runner)
            return
        if active and running and running != active:
            done = getattr(runner, 'done', set())
            if isinstance(done, (set, frozenset)) and active not in done:
                self.state.checklists_completed.discard(active)
            self._checklist_active = running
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

    def _run_checklist_for_phase(self, checklist_name: str) -> None:
        runner = getattr(getattr(self, 'crew', None), 'checklists', None)
        if runner is None:
            return
        done = getattr(runner, 'done', None)
        if isinstance(done, (set, frozenset)):
            if checklist_name in done:
                return
        elif checklist_name in self.state.checklists_completed:
            return
        if checklist_name == getattr(self, '_checklist_active', '') or checklist_name == getattr(runner, 'running', ''):
            return
        if checklist_name not in self.state.checklist_deferred:
            self.state.checklist_deferred.append(checklist_name)
        self._start_next_checklist(runner)

    def _start_next_checklist(self, runner) -> None:
        if getattr(self, '_checklist_active', '') or _runner_busy(runner):
            return
        while self.state.checklist_deferred:
            if getattr(runner, 'book', False) is None:
                return
            name = self.state.checklist_deferred.pop(0)
            titles = getattr(runner, 'titles', None)
            available = titles() if callable(titles) else None
            if isinstance(available, dict) and name not in available:
                continue
            done = getattr(runner, 'done', None)
            if isinstance(done, (set, frozenset)) and name in done:
                continue
            runner.start(name)
            # Requests live here; completion belongs to the runner's done set.
            self.state.checklists_completed.add(name)
            self._checklist_active = name
            break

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
        if check.var in getattr(state, "unavailable", ()):
            return False
        runner = self.crew.checklists
        try:
            expected = runner._expected(check)
        except Exception:
            expected = check.value
        ok, _actual = _engine_check(state, check, expected)
        if ok:
            return False
        op = getattr(check, "op", "eq") or "eq"
        if check.var in self._TOGGLED_ONCE \
                and check.var in self._checklist_sent:
            return True
        if check.var == "parking_brake" \
                and getattr(state, "parking_brake_trap", False) \
                and _want_check_on(expected, op) \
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
        running_name = getattr(runner, "running", "")
        ground_cards = ("preflight", "before_start", "after_start", "taxi",
                        "before_takeoff", "after_landing", "shutdown")
        if (start_only or running_name in ground_cards) \
                and getattr(state, "on_ground", True) is False:
            # A ground card still running because speech synthesis was slow
            # must not keep moving its controls in flight. Low idle may be
            # correct at twelve per cent Ng on the ramp; it is not correct
            # in a go-around fifteen minutes later.
            return False
        if running_name in ("preflight", "before_start") \
                and getattr(state, "engines_running", False) \
                and check.var in ("mixture_pct", "condition_pct", "magneto_pos", "fuel_selector") \
                and not _want_check_on(expected, op) and op != "ne":
            return False
        asked = self._switch_for(state, check.var, expected, op=op)
        if asked:
            self._checklist_sent.add(check.var)
        return asked

    def _switch_for(self, state, var: str, expected, op: str = "eq") -> bool:
        """The cockpit control behind a checklist variable, phase-guarded."""
        d = self.director
        want_on = _want_check_on(expected, op)
        raw = expected[0] if isinstance(expected, (tuple, list)) and expected else expected
        num_val = float(raw) if isinstance(raw, (float, int)) else float(want_on)
        if op == 'max' and not (var == 'mixture_pct' and num_val > 10):
            num_val = 0.0
        eng_count = max(1, min(16, int(getattr(state, "engine_count", 0) or 1)))
        on_ground = bool(getattr(state, "on_ground", False))
        gs = getattr(state, "ground_speed_kt", 0.0) or 0.0
        parked = on_ground and gs <= 5.0
        airborne = getattr(state, "on_ground", True) is False

        def _fuel_selector_write() -> bool:
            raw = expected[0] if isinstance(expected, (list, tuple)) and expected else expected
            pos = float(raw) if isinstance(raw, (float, int)) else float(want_on)
            if op == "ne" and pos == 0.0:
                pos = 1.0
            if pos == 0.0 and not parked:
                return False
            wrote = False
            for idx in range(1, eng_count + 1):
                wrote = d.write(f"FUEL TANK SELECTOR:{idx}", pos) or wrote
            return wrote

        def _transponder_state_write() -> bool:
            if isinstance(expected, (list, tuple)):
                pos = 4 if 4 in expected else expected[0]
            else:
                pos = expected
            return bool(d.write("TRANSPONDER STATE:1", float(pos)))

        def _apu_write() -> bool:
            ok = bool(d.write("APU SWITCH", 1.0 if want_on else 0.0))
            if want_on and float(getattr(state, "apu_pct", 0.0) or 0.0) < 80.0:
                d.send(b"APU_STARTER", 1)
            return ok

        def _magnetos() -> bool:
            wrote = False
            for idx in range(1, eng_count + 1):
                wrote = self._magneto(d, idx, expected, state) or wrote
            return wrote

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
            "seatbelt_sign": lambda: d.seatbelts(
                want_on, current_on=getattr(state, "seatbelt_sign", None)),
            "battery_master": lambda: (want_on or parked) and d.battery(want_on),
            "avionics_master": lambda: (want_on or parked) and d.avionics(want_on),
            "spoilers_armed": lambda: d.spoilers_arm(want_on),
            # Phase-guard autopilot/autothrottle writes so ground checklists do not
            # accidentally engage airborne servos while taxiing/parked.
            "autopilot": lambda: (airborne or not want_on) and d.autopilot(want_on),
            "autothrottle": lambda: ((d.autothrottle_arm()
                                      if (airborne and (int(getattr(state, "engine_type", -1) if getattr(state, "engine_type", None) is not None else -1) == 1
                                                        or bool(getattr(state, "autothrottle", False))))
                                      else False)
                                     if want_on else d.autothrottle_disconnect()),
            "gps_drives_nav1": lambda: d.write("GPS DRIVES NAV1", 1.0 if want_on else 0.0),
            "fuel_selector": lambda: _fuel_selector_write(),
            # Phase-guard engine cutoff: never cut mixture/condition/engines from a
            # checklist step while airborne.
            "mixture_pct": lambda: ((num_val > 0.0 or parked)
                                    and d.mixture(num_val / 100.0)),
            "apu_pct": lambda: _apu_write(),
            "collective_position": lambda: d.send(
                b"AXIS_COLLECTIVE_SET",
                int(-16383.0 + (0.0 if num_val <= 10.0 else num_val) / 100.0 * 32766.0)) or d.send(
                b"HELICOPTER_COLLECTIVE_SET",
                int(16384.0 * (0.0 if num_val <= 10.0 else num_val) / 100.0)),
            "rotor_brake_active": lambda: d.send(
                b"ROTOR_BRAKE_ON" if want_on else b"ROTOR_BRAKE_OFF", 0),
            "rotor_clutch_active": lambda: d.send(
                b"ROTOR_CLUTCH_SWITCH_SET", 1 if want_on else 0),
            "rotor_governor_on": lambda: d.send(
                b"ROTOR_GOV_SWITCH_ON" if want_on else b"ROTOR_GOV_SWITCH_OFF", 0),
            "engines_running": lambda: (want_on or parked) and self._engines_for_checklist(want_on),
            "condition_pct": lambda: ((num_val > 0.0 or parked)
                                      and d.condition(round(num_val / 50.0))),
            "throttle_pct": lambda: ((not on_ground or gs <= 30.0 or num_val <= 20.0)
                                     and d.throttle(min(1.0, num_val / 100.0))),
            "prop_pct": lambda: d.prop(min(1.0, num_val / 100.0)),
            "transponder_state": lambda: _transponder_state_write(),
            "transponder_code": lambda: d.transponder(str(expected)),
            "com1_standby": lambda: d.com1_standby(float(expected)),
            "ap_altitude_ft": lambda: d.altitude(float(expected)),
            "ap_heading_deg": lambda: d.heading_bug(float(expected)),
            "kohlsman_hpa": lambda: d.kohlsman(self._altimeter_hpa(expected)),
            "flaps_index": lambda: self._checklist_flaps(state, expected),
            "spoilers": lambda: d.spoilers(min(1.0, num_val)),
            "fuel_pump_on": lambda: self._write_engines(
                d, "GENERAL ENG FUEL PUMP SWITCH", 1.0 if want_on else 0.0, eng_count),
            "generator_on": lambda: (want_on or parked) and self._write_engines(
                d, "GENERAL ENG GENERATOR SWITCH", 1.0 if want_on else 0.0, eng_count),
            "alternator_on": lambda: (want_on or parked) and self._write_engines(
                d, "GENERAL ENG MASTER ALTERNATOR", 1.0 if want_on else 0.0, eng_count),
            "ignition_on": lambda: self._write_engines(
                d, "TURB ENG IGNITION SWITCH", 1.0 if want_on else 0.0, eng_count),
            "starter_active": lambda: self._starter(d, state, want_on),
            "magneto_pos": lambda: (want_on or parked) and _magnetos(),
            "thrust_vector_ratio": lambda: d.write(
                "THRUST VECTOR RATIO",
                max(0.0, min(1.0, num_val))),
            "carb_heat_pct": lambda: self._write_engines(
                d, "GENERAL ENG ANTI ICE POSITION", num_val / 100.0, eng_count),
            "exits_open_pct": lambda: self._write_indexed(d, "EXIT OPEN", num_val, 4),
            "brake_left_pct": lambda: d.write("BRAKE LEFT POSITION", num_val, unit="Percent"),
            "brake_right_pct": lambda: d.write("BRAKE RIGHT POSITION", num_val, unit="Percent"),
            "yaw_damper_on": lambda: d.write("AUTOPILOT YAW DAMPER", 1.0 if want_on else 0.0),
            "antiskid_on": lambda: d.write("ANTISKID BRAKES ACTIVE", 1.0 if want_on else 0.0),
            "autobrake_pos": lambda: d.write(
                "AUTO BRAKE SWITCH CB",
                0.0 if (op == "ne" and float(expected) == 1.0)
                else num_val),
            "speedbrake_pct": lambda: d.write("SPOILERS HANDLE POSITION", num_val),
            "apu_on": lambda: _apu_write(),
            "apu_gen_on": lambda: d.write("APU GENERATOR SWITCH", 1.0 if want_on else 0.0),
            "apu_bleed_on": lambda: d.write("BLEED AIR APU", 1.0 if want_on else 0.0),
            "pack_left_on": lambda: (d.send(b"PACK_LEFT_SET", 1 if want_on else 0)
                                     or d.write("APU PACKS", 1.0 if want_on else 0.0)),
            "pack_right_on": lambda: (d.send(b"PACK_RIGHT_SET", 1 if want_on else 0)
                                      or d.write("APU PACKS", 1.0 if want_on else 0.0)),
            "bleed_air_on": lambda: self._write_engines(
                d, "BLEED AIR ENGINE", 1.0 if want_on else 0.0, eng_count),
            "engine_anti_ice_on": lambda: self._write_engines(
                d, "ENG ANTI ICE", 1.0 if want_on else 0.0, eng_count),
            "wing_deice_on": lambda: d.write("STRUCTURAL DEICE SWITCH", 1.0 if want_on else 0.0),
            "window_heat_on": lambda: d.write("WINDSHIELD DEICE SWITCH", 1.0 if want_on else 0.0),
            "prop_deice_on": lambda: self._write_engines(
                d, "PROP DEICE SWITCH", 1.0 if want_on else 0.0, eng_count),
            "aoa_heat_on": lambda: d.write("PANEL ANTI ICE SWITCH", 1.0 if want_on else 0.0),
            "hydraulic_pump_on": lambda: self._write_indexed(
                d, "HYDRAULIC SWITCH", 1.0 if want_on else 0.0,
                max(1, min(16, int(getattr(state, "engine_count", 0) or 4)))),
            "cabin_altitude_goal_ft": lambda: d.write(
                "PRESSURIZATION CABIN ALTITUDE GOAL", float(expected)),
            "minimums_ft": lambda: d.write("DECISION HEIGHT", float(expected)),
            "no_smoking_sign": lambda: d.write("CABIN NO SMOKING ALERT SWITCH",
                                               1.0 if want_on else 0.0),
            "oxygen_on": lambda: d.write("OXYGEN SWITCH", 1.0 if want_on else 0.0),
            "wiper_pos": lambda: d.write("WIPER SWITCH", num_val),
        }
        for n in range(2, 17):
            table.setdefault(
                f"eng{n}_fuel_pump_on",
                lambda n=n: d.write(f"GENERAL ENG FUEL PUMP SWITCH:{n}",
                                    1.0 if want_on else 0.0))
            table.setdefault(
                f"eng{n}_generator_on",
                lambda n=n: (want_on or parked) and d.write(
                    f"GENERAL ENG GENERATOR SWITCH:{n}",
                    1.0 if want_on else 0.0))
            table.setdefault(
                f"eng{n}_alternator_on",
                lambda n=n: (want_on or parked) and d.write(
                    f"GENERAL ENG MASTER ALTERNATOR:{n}",
                    1.0 if want_on else 0.0))
            table.setdefault(
                f"eng{n}_ignition_on",
                lambda n=n: d.write(f"TURB ENG IGNITION SWITCH:{n}",
                                    1.0 if want_on else 0.0))
            table.setdefault(
                f"eng{n}_magneto_pos",
                lambda n=n: (want_on or parked) and self._magneto(d, n, expected, state))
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

    def _reset_approach_checklists(self) -> None:
        names = {'approach', 'before_landing'}
        runner = getattr(getattr(self, 'crew', None), 'checklists', None)
        if runner is not None and hasattr(runner, 'invalidate'):
            runner.invalidate(names)
        for cards in (self.state.checklists_completed, self.state.checklists_finished, self.state.checklists_missing):
            cards.difference_update(names)
        self.state.checklist_deferred[:] = [n for n in self.state.checklist_deferred if n not in names]
        if getattr(self, '_checklist_active', '') in names:
            self._checklist_active = ''
            self._checklist_item_id = 0

    def _checklists_settled(self) -> bool:
        """No checklist is running, starting, or owed on a later pass."""
        runner = getattr(getattr(self, "crew", None), "checklists", None)
        if runner is None:
            return True
        return (not _runner_busy(runner)
                and not getattr(self, "_checklist_active", "")
                and not getattr(self.state, "checklist_deferred", []))

    def _checklist_ready(self, name: str) -> bool:
        """Whether a gate may treat the named card as complete.

        The runner's ``done`` set is authoritative. The finished/missing
        sets are evidence, never credit: a reset, a fresh flight, or a book
        or rules change cannot leave them bypassing a real card.
        """
        runner = getattr(getattr(self, "crew", None), "checklists", None)
        if runner is None:
            return True
        self.state.checklists_missing.discard(name)
        self.state.checklists_finished.discard(name)
        book = getattr(runner, "book", None)
        rules = getattr(runner, "rules", "vfr")
        done = getattr(runner, "done", set())
        if isinstance(done, (set, frozenset, list, tuple)) and name in done:
            self.state.checklists_finished.add(name)
            return True
        if book is None:
            return False
        try:
            cards = book.for_rules(rules)
        except Exception:
            return False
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
    def _write_engines(d, base: str, value: float, count: int) -> bool:
        """Write every active engine index ``1..count`` for a per-engine switch."""
        ok = False
        for index in range(1, max(1, count) + 1):
            ok = d.write(f"{base}:{index}", value) or ok
        return ok

    @staticmethod
    def _magneto(d, engine: int, expected, state=None) -> bool:
        """The magneto key's five stops on either sim."""
        pos = expected[0] if isinstance(expected, (list, tuple)) else expected
        pos = int(pos)
        source = str(getattr(state, "source", "") or "").lower() if state is not None else ""
        if source != "simconnect" and d.write(f"IGNITION KEY:{engine}", float(pos)):
            return True
        left, right = pos in (1, 3, 4), pos in (2, 3, 4)
        wrote = False
        for name, on in ((f"RECIP ENG LEFT MAGNETO:{engine}", left),
                         (f"RECIP ENG RIGHT MAGNETO:{engine}", right)):
            wrote = d.write(name, 1.0 if on else 0.0) or wrote
        return wrote

    def _checklist_flaps(self, state, expected) -> bool:
        """The flap detent a checklist item names, behind the direction-aware speed gate."""
        from ..flaps import flap_detent_count, snap_flap

        detents = flap_detent_count(state)
        top_index = max(1, detents - 1) if detents > 1 else 4
        idx = max(0, min(top_index, int(expected)))
        _snap_idx, want = snap_flap(idx / float(top_index), detents)
        if want > getattr(self, "_flaps_asked", 0.0) \
                and not self._flaps_allowed(state):
            return False
        self._flaps_asked = want
        d = self.director
        done = bool(d.write("FLAPS HANDLE INDEX", float(idx))
                    or d.flaps(want))
        if done:
            self._flaps_commanded = want
        return done
