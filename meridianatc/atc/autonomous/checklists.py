"""First Officer checklist driving, verification, and phase-guarded switch execution."""

from __future__ import annotations

from ...sim.adapters.rotorcraft import send_collective, source_is_xplane
from ...sim.state import combustion
from ._shared import (
    _engine_check,
    ip,
    log,
    time,
)
from .ground_control import GroundControlMixin


def _want_check_on(expected, op: str = "eq") -> bool:
    if op == "max":
        return False
    if isinstance(expected, (list, tuple)):
        expected = expected[0] if expected else False
    on = (expected is True) or expected == "on" \
        or (isinstance(expected, (int, float))
            and not isinstance(expected, bool) and expected > 0)
    if op == "ne":
        return not on
    return on


def _runner_busy(runner) -> bool:
    hw = getattr(runner, "has_work", None)
    if isinstance(hw, bool):
        return hw
    return bool(getattr(runner, "waiting", False))


class ChecklistsMixin(GroundControlMixin):
    _FULL_RANGE_VARS = frozenset({"mixture_pct", "prop_pct"})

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
        if self._fixed_turbine_state(state) \
                and any(bool(flag) for flag in combustion(state)) \
                and self._fixed_turbine_power_low(state):
            if not getattr(self, "_fixed_turbine_idle_since", 0.0):
                self._fixed_turbine_idle_since = now
        else:
            self._fixed_turbine_idle_since = 0.0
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
            if self._rotor_shutdown_cool_hold(state, item, running or active) \
                    or self._fixed_turbine_cutoff_hold(state, item, running or active) \
                    or self._shutdown_battery_hold(state, item, running or active):
                self._checklist_item_since = now
                return
            if self._rotor_shutdown_cool_item(state, item, running or active):
                if self._perform_check_item(state, item) \
                        and now - self._checklist_perform_since < 4.0:
                    self._checklist_item_since = now
                    return
                if now - self._checklist_item_since >= 2.0:
                    runner.fo_answer()
                    self._checklist_item_since = now
                return
            if now - self._checklist_item_since > 4.0:
                runner.hear(ip.Said(who=ip.FIRST_OFFICER, what=ip.CONTINUE))
                self._checklist_item_since = now
            return
        if run_state not in ("waiting", "queued"):
            return
        if self._rotor_shutdown_cool_hold(
                state, item, running or active) \
                or self._fixed_turbine_cutoff_hold(
                    state, item, running or active) \
                or self._shutdown_battery_hold(
                    state, item, running or active):
            # The rotorcraft shutdown card's idle cool-down line is a real
            # timed procedural step, not a line to narrate and leave; hold
            # it until the controller's cool-down clock has elapsed.
            self._checklist_item_since = now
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
        if op == 'min' and var in self._FULL_RANGE_VARS:
            num_val = 100.0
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
            xplane = str(getattr(state, "source", "") or "").lower() == "xplane"
            if want_on:
                starting = float(getattr(state, "apu_pct", 0.0) or 0.0) < 80.0
                ok = bool(d.write("APU SWITCH", 2.0 if xplane and starting else 1.0))
                if starting:
                    d.send(b"APU_STARTER", 1)
                return ok
            ok = bool(d.write("APU SWITCH", 0.0))
            if not xplane:
                ok = bool(d.send(b"APU_OFF_SWITCH", 0)) or ok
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
            "spoilers_armed": lambda: d.spoilers_arm(want_on),
            # Phase-guard autopilot/autothrottle writes so ground checklists do not
            # accidentally engage airborne servos while taxiing/parked.
            "autopilot": lambda: (airborne or not want_on) and d.autopilot(want_on),
            "elev_trim_control": lambda: d.write(
                "AUTOPILOT ELECTRIC TRIM", 1.0 if want_on else 0.0),
            "autothrottle": lambda: ((d.autothrottle_arm()
                                      if (airborne and (int(getattr(state, "engine_type", -1) if getattr(state, "engine_type", None) is not None else -1) == 1
                                                        or bool(getattr(state, "autothrottle", False))))
                                      else False)
                                     if want_on else d.autothrottle_disconnect()),
            "gps_drives_nav1": lambda: d.write("GPS DRIVES NAV1", 1.0 if want_on else 0.0),
            "fuel_selector": lambda: _fuel_selector_write(),
            # Phase-guard engine cutoff: never cut mixture/condition/engines from a
            # checklist step while airborne.
            "battery_master": lambda: (
                self._checklist_battery_allowed(state, want_on)
                and (want_on or parked) and d.battery(want_on)),
            "avionics_master": lambda: (
                self._checklist_electrical_allowed(state, want_on)
                and (want_on or parked) and d.avionics(want_on)),
            "mixture_pct": lambda: (
                self._checklist_cutoff_allowed(state, num_val)
                and (num_val > 0.0 or parked)
                and d.mixture(num_val / 100.0)),
            "apu_pct": lambda: _apu_write(),
            "collective_position": lambda: send_collective(
                d.send,
                0.0 if num_val <= 10.0 else num_val,
                xplane=source_is_xplane(self, state)),
            "rotor_brake_active": lambda: self._checklist_rotor_brake(
                state, want_on),
            "rotor_clutch_active": lambda: d.send(
                b"ROTOR_CLUTCH_SWITCH_SET", 1 if want_on else 0),
            "rotor_governor_on": lambda: d.send(
                b"ROTOR_GOV_SWITCH_ON" if want_on else b"ROTOR_GOV_SWITCH_OFF", 0),
            "engines_running": lambda: (
                (want_on or parked)
                and self._engines_for_checklist(want_on, state)),
            "condition_pct": lambda: (
                self._checklist_cutoff_allowed(state, num_val)
                and (num_val > 0.0 or parked)
                and d.condition(max(1.0, round(num_val / 50.0))
                               if num_val > 0.0 else 0.0)),
            "throttle_pct": lambda: ((not on_ground or gs <= 30.0 or num_val <= 20.0)
                                     and d.throttle(min(1.0, num_val / 100.0))),
            "prop_pct": lambda: d.prop(min(1.0, num_val / 100.0)),
            "transponder_state": lambda: _transponder_state_write(),
            "transponder_code": lambda: d.transponder(str(expected)),
            "com1_standby": lambda: d.com1_standby(num_val),
            "ap_altitude_ft": lambda: d.altitude(num_val),
            "ap_heading_deg": lambda: d.heading_bug(num_val),
            "kohlsman_hpa": lambda: d.kohlsman(self._altimeter_hpa(expected)),
            "flaps_index": lambda: self._checklist_flaps(state, expected),
            "spoilers": lambda: d.spoilers(min(1.0, num_val)),
            "fuel_pump_on": lambda: self._write_engines(
                d, "GENERAL ENG FUEL PUMP SWITCH", 1.0 if want_on else 0.0, eng_count),
            "generator_on": lambda: (
                self._checklist_electrical_allowed(state, want_on)
                and (want_on or parked) and self._write_engines(
                    d, "GENERAL ENG GENERATOR SWITCH",
                    1.0 if want_on else 0.0, eng_count)),
            "alternator_on": lambda: (
                self._checklist_electrical_allowed(state, want_on)
                and (want_on or parked) and self._write_engines(
                    d, "GENERAL ENG MASTER ALTERNATOR",
                    1.0 if want_on else 0.0, eng_count)),
            "ignition_on": lambda: self._write_engines(
                d, "TURB ENG IGNITION SWITCH", 1.0 if want_on else 0.0, eng_count),
            "starter_active": lambda: self._starter(d, state, want_on),
            "magneto_pos": lambda: (want_on or parked) and _magnetos(),
            "magneto1_left": lambda: (want_on or parked) and self._magneto_side(
                d, 1, True, want_on, state),
            "magneto1_right": lambda: (want_on or parked) and self._magneto_side(
                d, 1, False, want_on, state),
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
                0.0 if (op == "ne" and num_val == 1.0)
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
                "PRESSURIZATION CABIN ALTITUDE GOAL", num_val),
            "minimums_ft": lambda: d.write("DECISION HEIGHT", num_val),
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
                lambda n=n: self._checklist_electrical_allowed(state, want_on) \
                    and (want_on or parked) and d.write(
                    f"GENERAL ENG GENERATOR SWITCH:{n}",
                    1.0 if want_on else 0.0))
            table.setdefault(
                f"eng{n}_alternator_on",
                lambda n=n: self._checklist_electrical_allowed(state, want_on) \
                    and (want_on or parked) and d.write(
                    f"GENERAL ENG MASTER ALTERNATOR:{n}",
                    1.0 if want_on else 0.0))
            table.setdefault(
                f"eng{n}_condition_pct",
                lambda n=n: self._checklist_cutoff_allowed(state, num_val) \
                    and (num_val > 0.0 or parked) \
                    and d.write(f"TURB ENG CONDITION LEVER POSITION:{n}",
                                max(1.0, round(num_val / 50.0)) if num_val > 0.0 else 0.0,
                                unit="Enum"))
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

    def _is_rotorcraft_state(self, state) -> bool:
        if getattr(self, "_heli", None) is not None \
                or getattr(self, "_is_helicopter", False):
            return True
        if state is None:
            return False
        if str(getattr(state, "category", "") or "").lower() == "helicopter":
            return True
        code = str(getattr(state, "type_code", "") or "").strip().upper()
        if code:
            try:
                from .. import aircraft_class as ac
                canon = ac.canonical_type(code)
                desc = ac.DOC_8643.get(canon, "")
                if desc.startswith("H") or ac.classify(
                        canon,
                        title=str(getattr(state, "title", "") or "")).name \
                        == ac.HELICOPTER:
                    return True
            except Exception:
                pass
        # A bare SimpleNamespace in a test/real snapshot may carry rotor
        # fields without a type code; recognise those as rotorcraft too.
        d = getattr(state, "__dict__", None)
        return bool(
            isinstance(d, dict) and type(state).__name__ != "AircraftState"
            and any(k in d for k in ("rotor_rpm_pct", "rotor_brake_active",
                                     "rotor_clutch_active",
                                     "collective_position")))

    def _rotor_shutdown_clock(self, state=None) -> float:
        heli = getattr(self, "_heli", None)
        candidates = (
            getattr(getattr(heli, "state", None), "shutdown_at", 0.0),
            getattr(getattr(self, "state", None), "shutdown_at", 0.0),
            getattr(state, "shutdown_at", 0.0),
        )
        for raw in candidates:
            try:
                value = float(raw or 0.0)
            except (TypeError, ValueError):
                value = 0.0
            if value != 0.0:
                # Zero is the unset sentinel; a negative monotonic reading is
                # still a reading (Windows monotonic time starts near boot,
                # and its epoch is deliberately unspecified).
                return value
        return 0.0

    def _fixed_turbine_state(self, state) -> bool:
        """Whether this is a fixed-wing turbine for shutdown cooling."""
        if self._is_rotorcraft_state(state):
            return False
        probe = getattr(self, "_is_turbine", None)
        if callable(probe):
            try:
                return bool(probe(state))
            except Exception:
                pass
        try:
            from .. import aircraft_class as ac
            cls = ac.of_state(state).name if state is not None else ""
            return cls in (ac.TURBOPROP_SINGLE, ac.TURBOPROP_TWIN,
                           ac.BUSINESS_JET, ac.AIRLINER, ac.POWERED_LIFT)
        except Exception:
            return False

    def _fixed_turbine_cooldown_s(self, state) -> float:
        """Published cooling time by fixed-wing turbine class.

        King Air/PT6 normal procedures call for ITT stabilised at minimum
        for one minute; Airbus and Boeing FCOMs call for three minutes at
        or near idle after reverse/high thrust, with taxi time counting.
        Business jets publish stabilisation rather than one universal
        number, so the conservative middle value is used there.
        """
        try:
            from .. import aircraft_class as ac
            cls = ac.of_state(state).name if state is not None else ""
        except Exception:
            cls = ""
        if cls in ("turboprop_single", "turboprop_twin"):
            return 60.0
        if cls == "airliner":
            return 180.0
        return 120.0

    def _fixed_turbine_shutdown_clock(self, state=None) -> float:
        owner = getattr(self, "state", None)
        candidates = (
            getattr(owner, "turbine_cooldown_at", 0.0),
            getattr(state, "turbine_cooldown_at", 0.0),
            getattr(owner, "shutdown_at", 0.0),
            getattr(state, "shutdown_at", 0.0),
            getattr(self, "_fixed_turbine_idle_since", 0.0),
        )
        for raw in candidates:
            try:
                value = float(raw or 0.0)
            except (TypeError, ValueError):
                value = 0.0
            if value != 0.0:
                return value
        return 0.0

    def _fixed_turbine_shutdown_cooled(self, state, now: float | None = None) -> bool:
        clock = self._fixed_turbine_shutdown_clock(state)
        if clock == 0.0:
            return False
        current = time.monotonic() if now is None else now
        return current - clock >= self._fixed_turbine_cooldown_s(state)

    def _fixed_turbine_power_low(self, state) -> bool:
        """Whether every reported power lever is at or near idle."""
        unavailable = tuple(getattr(state, "unavailable", ()) or ())
        values = []
        if "throttle_pct" not in unavailable:
            values.append(getattr(state, "throttle_pct", None))
        count = max(1, min(16, int(getattr(state, "engine_count", 0) or 1)))
        for idx in range(2, count + 1):
            name = f"eng{idx}_throttle_pct"
            if name not in unavailable:
                values.append(getattr(state, name, None))
        for raw in values:
            if raw is None:
                continue
            try:
                if float(raw) > 20.0:
                    return False
            except (TypeError, ValueError):
                pass
        return True

    def _fixed_turbine_shutdown_allowed(self, state, now: float | None = None) -> bool:
        """Whether a fixed-wing turbine fuel cutoff is procedurally due."""
        if not self._fixed_turbine_shutdown_cooled(state, now=now):
            return False
        return self._fixed_turbine_power_low(state)

    def _fixed_turbine_cutoff_item(self, state, item, card_name: str) -> bool:
        """Whether this shutdown item physically cuts a fixed-wing turbine."""
        if str(card_name or "") != "shutdown" \
                or not self._fixed_turbine_state(state):
            return False
        for check in getattr(item, "checks", None) or ():
            var = str(getattr(check, "var", "") or "")
            is_fuel_lever = var in ("condition_pct", "mixture_pct") or (
                var.startswith("eng") and var.endswith(("_condition_pct", "_mixture_pct"))
            )
            if var != "engines_running" and not is_fuel_lever:
                continue
            try:
                expected = getattr(check, "value", None)
                if var == "engines_running" and expected is False:
                    return True
                if is_fuel_lever:
                    raw = expected[0] if isinstance(expected, (list, tuple)) and expected else expected
                    if raw is None or float(raw) <= 10.0:
                        return True
            except (TypeError, ValueError):
                return True
        return False

    def _fixed_turbine_cutoff_hold(self, state, item, card_name: str,
                                   now: float | None = None) -> bool:
        return self._fixed_turbine_cutoff_item(state, item, card_name) \
            and not self._fixed_turbine_shutdown_allowed(state, now=now)

    def _rotor_shutdown_context(self, state) -> bool:
        heli_state = getattr(getattr(self, "_heli", None), "state", None)
        owner_state = getattr(self, "state", None)
        card = str(getattr(getattr(getattr(self, "crew", None),
                                   "checklists", None),
                          "running", "") or
                   getattr(self, "_checklist_active", "") or "")
        if card == "shutdown":
            return True
        if str(getattr(heli_state, "stage", "") or "") == "shutdown":
            return True
        phase = getattr(owner_state, "phase", None)
        if str(getattr(phase, "value", phase) or "").lower() == "shutdown":
            return True
        return self._rotor_shutdown_clock(state) != 0.0

    def _rotor_shutdown_cooled(self, state, now: float | None = None) -> bool:
        from ..autonomous_heli import SHUTDOWN_COOLDOWN_S
        clock = self._rotor_shutdown_clock(state)
        if clock == 0.0:
            return False
        current = time.monotonic() if now is None else now
        # Rotor brake spool-down and a cool ITT are evidence after cutoff,
        # not substitutes for the POH's timed idle stabilization before it.
        return current - clock >= SHUTDOWN_COOLDOWN_S

    def _rotor_shutdown_allowed(self, state, now: float | None = None) -> bool:
        """Engine-cutoff interlock for a rotorcraft shutdown checklist item."""
        if not self._is_rotorcraft_state(state):
            return True
        from ..autonomous_heli import SHUTDOWN_ENGINE_COLLECTIVE_PCT
        if not self._rotor_shutdown_cooled(state, now=now):
            return False
        unavailable = tuple(getattr(state, "unavailable", ()) or ())
        pos = getattr(state, "collective_position", None)
        if pos is not None and "collective_position" not in unavailable:
            try:
                if float(pos) > SHUTDOWN_ENGINE_COLLECTIVE_PCT:
                    return False
            except (TypeError, ValueError):
                pass
        heli = getattr(self, "_heli", None)
        commanded = getattr(heli, "_collective_last_pct", None)
        if commanded is not None:
            try:
                if float(commanded) > SHUTDOWN_ENGINE_COLLECTIVE_PCT:
                    return False
            except (TypeError, ValueError):
                pass
        return True

    def _checklist_cutoff_allowed(self, state, num_val: float) -> bool:
        if float(num_val) > 5.0:
            return True
        if not self._rotor_shutdown_context(state):
            return True
        if self._is_rotorcraft_state(state):
            return self._rotor_shutdown_allowed(state)
        if self._fixed_turbine_state(state):
            return self._fixed_turbine_shutdown_allowed(state)
        return True

    def _shutdown_battery_hold(self, state, item, card_name: str) -> bool:
        """Hold a shutdown battery item until combustion is actually out."""
        if str(card_name or "") != "shutdown":
            return False
        for check in getattr(item, "checks", None) or ():
            if str(getattr(check, "var", "") or "") != "battery_master":
                continue
            expected = getattr(check, "value", None)
            if expected is False and any(bool(flag) for flag in combustion(state)):
                return True
        return False

    def _checklist_battery_allowed(self, state, want_on: bool) -> bool:
        """Battery cutoff is after combustion and rotor spool-down."""
        if want_on:
            return True
        if any(bool(flag) for flag in combustion(state)):
            return False
        if self._is_rotorcraft_state(state):
            unavailable = tuple(getattr(state, "unavailable", ()) or ())
            raw_rpm = getattr(state, "rotor_rpm_pct", None)
            if raw_rpm is not None and "rotor_rpm_pct" not in unavailable:
                try:
                    if float(raw_rpm) > 1.0:
                        return False
                except (TypeError, ValueError):
                    pass
        return True

    def _checklist_electrical_allowed(self, state, want_on: bool) -> bool:
        if want_on or not self._is_rotorcraft_state(state):
            return True
        if any(bool(flag) for flag in combustion(state)):
            return False
        unavailable = tuple(getattr(state, "unavailable", ()) or ())
        raw_rpm = getattr(state, "rotor_rpm_pct", None)
        if raw_rpm is not None and "rotor_rpm_pct" not in unavailable:
            try:
                if float(raw_rpm) > 1.0:
                    return False
            except (TypeError, ValueError):
                pass
        return True

    def _checklist_rotor_brake(self, state, want_on: bool) -> bool:
        d = self.director
        if not want_on:
            return bool(d.send(b"ROTOR_BRAKE_OFF", 0))
        # Never engage the rotor brake against an actively running engine.
        if any(bool(flag) for flag in combustion(state)):
            return False
        from ..autonomous_heli import ROTOR_BRAKE_BELOW_PCT
        if getattr(state, "rotor_brake_available", None) is not True:
            return False
        unavailable = tuple(getattr(state, "unavailable", ()) or ())
        raw_rpm = getattr(state, "rotor_rpm_pct", None)
        if raw_rpm is None or "rotor_rpm_pct" in unavailable:
            return False
        try:
            if float(raw_rpm) >= ROTOR_BRAKE_BELOW_PCT:
                return False
        except (TypeError, ValueError):
            return False
        return bool(d.send(b"ROTOR_BRAKE_ON", 0)
                    or d.send(b"ROTOR_BRAKE", 1))

    def _rotor_shutdown_cool_item(self, state, item, card_name: str) -> bool:
        if str(card_name or "") != "shutdown" \
                or not self._is_rotorcraft_state(state):
            return False
        parts = []
        for method, plain in (("challenge_in", "challenge"),
                              ("response_in", "response")):
            text = ""
            read = getattr(item, method, None)
            if callable(read):
                try:
                    text = str(read("en") or "")
                except Exception:
                    text = ""
            if not text:
                text = str(getattr(item, plain, "") or "")
            parts.append(text)
        text = " ".join(parts).lower()
        if "cool" not in text and "idle" not in text:
            return False
        return self._rotor_shutdown_clock(state) != 0.0

    def _rotor_shutdown_cool_hold(self, state, item, card_name: str,
                                  now: float | None = None) -> bool:
        return self._rotor_shutdown_cool_item(state, item, card_name) \
            and not self._rotor_shutdown_cooled(state, now=now)

    def _engines_for_checklist(self, want_on: bool, state=None) -> bool:
        """The engine-running state a shutdown/start item verifies."""
        if want_on:
            return bool(self._send_event(b"ENGINE_AUTO_START", 1))
        if state is None:
            state = getattr(self, "_last_state", None)
            if state is None:
                getter = getattr(self, "get_state", None)
                if callable(getter):
                    try:
                        state = getter()
                    except Exception:
                        state = None
        if state is not None and self._is_rotorcraft_state(state) \
                and not self._rotor_shutdown_allowed(state):
            return False
        if state is not None and self._fixed_turbine_state(state) \
                and self._rotor_shutdown_context(state) \
                and not self._fixed_turbine_shutdown_allowed(state):
            return False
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
        seen_any = False
        for idx in range(1, count + 1):
            running = (getattr(state, "engines_running", None)
                       if idx == 1
                       else getattr(state, f"eng{idx}_combustion", None))
            if running is not None:
                seen_any = True
            if running is False:
                return d.starter(True, idx)
        if not seen_any:
            return d.starter(True, 1)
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
    def _magneto_side(d, engine: int, left: bool, want_on: bool, state=None) -> bool:
        """One magneto half of the key, preserving the other half."""
        source = str(getattr(state, "source", "") or "").lower() if state is not None else ""
        if source != "simconnect":
            other_name = f"magneto{engine}_{'right' if left else 'left'}"
            other = bool(getattr(state, other_name, False)) if state is not None else True
            l_on, r_on = (want_on, other) if left else (other, want_on)
            if l_on and r_on:
                pos = 3.0
            elif l_on:
                pos = 1.0
            elif r_on:
                pos = 2.0
            else:
                pos = 0.0
            return bool(d.write(f"IGNITION KEY:{engine}", pos))
        name = f"RECIP ENG {'LEFT' if left else 'RIGHT'} MAGNETO:{engine}"
        return bool(d.write(name, 1.0 if want_on else 0.0))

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
        detent_expected = (expected[0] if isinstance(expected, (list, tuple)) and expected
                           else expected)
        idx = max(0, min(top_index, int(detent_expected)))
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
