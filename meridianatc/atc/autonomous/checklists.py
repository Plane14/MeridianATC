"""First Officer checklist driving, verification, and phase-guarded switch execution."""

from __future__ import annotations

import re
from contextlib import suppress

from ...sim.adapters.rotorcraft import send_collective, source_is_xplane
from ...sim.state import combustion
from ._shared import (
    AutonomousPhase,
    _reported_slots,
    engine_number_from_text,
    holds,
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

    def _service_open_checklist_items(self, state, now: float) -> None:
        """Re-command physical items left open after their card finished.

        A switch can miss in a real simulator as well as in the no-sim
        fixture. Once the card has moved on, reconciliation can observe the
        correction but nothing used to make that correction, leaving gates
        such as a before-takeoff transponder permanently blocked. Re-issue
        the exact indexed row at a modest cadence; the runner's reconcile
        pass owns closing it once the aeroplane agrees.
        """
        runner = getattr(getattr(self, "crew", None), "checklists", None)
        if runner is None or getattr(runner, "book", None) is None:
            return
        open_items = getattr(runner, "open_items", None)
        refs_by_card = getattr(runner, "open_item_refs", None)
        reconcile_by_card = getattr(runner, "open_item_reconcile", None)
        if not isinstance(open_items, dict) or not open_items:
            return
        if now - float(getattr(self, "_open_item_service_at", 0.0) or 0.0) < 3.0:
            return
        self._open_item_service_at = now
        try:
            cards = runner.book.for_rules(getattr(runner, "rules", "vfr"))
        except Exception:
            return
        for card_name, refs in list((refs_by_card or {}).items()):
            checklist = cards.get(card_name)
            if checklist is None:
                continue
            try:
                items = checklist.for_rules(getattr(runner, "rules", "vfr"))
            except Exception:
                continue
            reconcile = list((reconcile_by_card or {}).get(card_name, ()))
            labels = list(open_items.get(card_name, ()))
            for index, may_reconcile, _label in zip(refs, reconcile, labels, strict=False):
                if not may_reconcile or not (0 <= int(index) < len(items)):
                    continue
                key = (card_name, int(index))
                tried = getattr(self, "_open_item_service_tried", {})
                if now - float(tried.get(key, 0.0) or 0.0) < 4.0:
                    continue
                tried[key] = now
                self._open_item_service_tried = tried
                self._perform_check_item(state, items[int(index)])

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
        self._service_open_checklist_items(state, now)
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
        if self._shutdown_cooldown_pending(runner, item, now):
            # A cooling line is a clock, not merely a throttle position
            # that is already true. Hold the card there for the published
            # time so the cutoff step cannot be read early.
            return
        if self._engine_start_condition_pending(runner, item, state):
            # A condition lever at twelve percent or a starter cut at
            # fifty-one is not wrong while the engine is still motoring
            # below that point. Hold the line there; answering it early
            # both opens a false disagreement and lets the procedure run
            # ahead of the card that owns it.
            self._checklist_item_since = now
            self._checklist_perform_since = now
            return
        if self._phase_condition_pending(runner, item, state):
            # Takeoff cards often include the positive-climb gear or the
            # autopilot engagement line. Those are not disagreements while
            # the aeroplane is still on the runway; hold the card at the
            # line until its procedure time instead of opening it.
            self._checklist_item_since = now
            self._checklist_perform_since = now
            return
        if self._reference_unresolved(runner, item):
            # Clearance-derived MCP/FCU targets are often the last input
            # to arrive during cockpit preparation. The line must wait for
            # that clearance rather than fail strict verification or be
            # answered before there is a target to set.
            self._checklist_item_since = now
            self._checklist_perform_since = now
            return
        if self._flight_control_check_pending(
                state, item, running or active, now):
            # "Flight controls ... free and correct" is a flown physical
            # check, not a voice answer. The sweep owns the axes until the
            # independent surface/control readbacks prove full travel in
            # the correct direction.
            self._checklist_item_since = now
            self._checklist_perform_since = now
            return
        if self._perform_check_item(state, item) \
                and now - self._checklist_perform_since < 4.0:
            self._checklist_item_since = now
            return
        control_checked = getattr(self, "_flight_control_check_completed_item", None) == id(item)
        answer_after = 0.0 if control_checked else (
            3.5 if getattr(item, "execution", "") == "manual" else 2.0)
        if now - self._checklist_item_since >= answer_after:
            runner.fo_answer()
            self._checklist_item_since = now

    @staticmethod
    def _item_text(item) -> str:
        try:
            return (item.challenge_in("en") + " " + item.response_in("en")).lower()
        except Exception:
            return (str(getattr(item, "challenge", "")) + " "
                    + str(getattr(item, "response", ""))).lower()

    @staticmethod
    def _percent_thresholds(text: str) -> list[float]:
        """Numeric or written turbine-percent thresholds in one line."""
        found = []
        for match in re.finditer(
                r"(\d+(?:\.\d+)?)(?:\s*[-–]\s*\d+(?:\.\d+)?)?\s*(?:%|percent)",
                text):
            found.append((match.start(), float(match.group(1))))
        normalized = re.sub(r"[^a-z0-9%]+", " ", text.replace("-", " "))
        words = {
            "ten": 10.0, "twelve": 12.0, "thirteen": 13.0,
            "fifteen": 15.0, "twenty": 20.0, "twenty five": 25.0,
            "forty": 40.0, "forty five": 45.0, "fifty": 50.0,
            "fifty one": 51.0, "fifty two": 52.0, "fifty six": 56.0,
            "sixty": 60.0, "sixty three": 63.0, "sixty five": 65.0,
        }
        phrases = sorted(words, key=len, reverse=True)
        pattern = r"\b(" + "|".join(re.escape(p) for p in phrases) + r")\s*(?:percent|%)\b"
        for match in re.finditer(pattern, normalized):
            found.append((match.start(), words[match.group(1)]))
        return [value for _pos, value in sorted(found)]

    @classmethod
    def _percent_threshold(cls, text: str, completion: bool = False) -> float:
        """A start threshold written as 12%/twelve percent in a line."""
        thresholds = cls._percent_thresholds(text)
        if not thresholds:
            return 0.0
        # In a combined "fuel at twenty, cutout at fifty-one" line the
        # checklist milestone is not complete at the first figure.
        return thresholds[-1] if completion else thresholds[0]

    @staticmethod
    def _check_engine_and_base(check, item_engine):
        var = str(getattr(check, "var", "") or "")
        engine = getattr(check, "engine", None) or item_engine
        indexed = re.match(r"^eng([2-9]|1[0-6])_(.+)$", var)
        if indexed:
            if engine is None:
                engine = int(indexed.group(1))
            return engine, indexed.group(2)
        return engine or 1, var

    def _start_spool_pct(self, state, engine: int, text: str) -> float:
        words = re.sub(r"[^a-z0-9]+", " ", text.replace("-", " "))
        high_spool = re.search(r"\bn\s*(?:2|two|3|three)\b|\bhp\s*rpm\b", words)
        spool = "n2" if high_spool else "n1"
        measure = getattr(self, "_engine_turbine_pct", None)
        if callable(measure):
            return float(measure(state, engine, spool) or 0.0)
        attr = f"eng_{spool}_pct" if engine == 1 else f"eng{engine}_{spool}_pct"
        try:
            return float(getattr(state, attr, 0.0) or 0.0)
        except (TypeError, ValueError):
            return 0.0

    def _engine_start_condition_pending(self, runner, item, state) -> bool:
        """A start line whose threshold or engine-running time is not yet."""
        if getattr(runner, "running", "") != "engine_start":
            return False
        text = self._item_text(item)
        completion_words = re.search(
            r"\b(?:cutout|cut\s*off|cutoff|off|release(?:d)?|extinguished|disengaged?)\b",
            text)
        threshold = self._percent_threshold(
            text, completion=bool(completion_words))
        item_engine = self._item_engine(item)
        procedure = getattr(self, "_engine_start_procedure", None) or {}
        try:
            procedure_engine = int(procedure.get("engine", 0) or 0) or None
        except (TypeError, ValueError, AttributeError):
            procedure_engine = None
        explicit_engine = None
        for check in getattr(item, "checks", ()) or ():
            try:
                explicit_engine = int(getattr(check, "engine", 0) or 0) or None
            except (TypeError, ValueError):
                explicit_engine = None
            if explicit_engine:
                break
            indexed = re.match(r"^eng([2-9]|1[0-6])_",
                               str(getattr(check, "var", "") or ""))
            if indexed:
                explicit_engine = int(indexed.group(1))
                break
        threshold_engine = item_engine or explicit_engine or procedure_engine or 1

        def procedure_owns(engine: int) -> bool:
            return bool(procedure) and (
                procedure_engine is None or procedure_engine == engine)

        if threshold and procedure_owns(threshold_engine) \
                and self._start_spool_pct(state, threshold_engine, text) \
                < threshold - 0.2:
            # This hold is deliberately independent of whether inference
            # found a simvar for the line. Many authoritative cards read
            # "fuel lever open at fifteen percent N2" as an observational
            # step; reading it after a fixed few seconds is still racing
            # the engine even when there is nothing to verify. It applies
            # only while the start procedure owns an attempt: after that
            # procedure finishes, a late checklist answer is already after
            # the milestone rather than a race, and an add-on with no N1/N2
            # telemetry must not deadlock the card.
            return True
        expected_of = getattr(runner, "_expected", None)
        for check in getattr(item, "checks", ()) or ():
            try:
                expected = expected_of(check) if callable(expected_of) else getattr(check, "value", None)
            except Exception:
                expected = getattr(check, "value", None)
            engine, base = self._check_engine_and_base(check, item_engine)
            op = getattr(check, "op", "eq")
            positive = _want_check_on(expected, op)
            fuel_introduced = base in {"condition_pct", "mixture_pct", "fuel_valve_on"} \
                or base.endswith(("_condition_pct", "_mixture_pct", "_fuel_valve_on"))
            if fuel_introduced and positive and threshold \
                    and procedure_owns(engine) \
                    and self._start_spool_pct(state, engine, text) < threshold - 0.2:
                return True
            starter_cut = base in {"ignition_on", "starter_active"} \
                or base.endswith(("_ignition_on", "_starter_active"))
            if starter_cut and not positive and threshold \
                    and procedure_owns(engine) \
                    and self._start_spool_pct(state, engine, text) < threshold - 0.2:
                return True
            if base == "generator_on" and positive:
                running = getattr(state, "engines_running", None) if engine == 1 \
                    else getattr(state, f"eng{engine}_combustion", None)
                if running is False:
                    return True
        return False

    def _shutdown_cooldown_pending(self, runner, item, now: float) -> bool:
        """A shutdown cooling line whose published dwell is still running."""
        if getattr(runner, "running", "") != "shutdown":
            return False
        try:
            text = (item.challenge_in("en") + " " + item.response_in("en")).lower()
        except Exception:
            text = (str(getattr(item, "challenge", "")) + " "
                    + str(getattr(item, "response", ""))).lower()
        if "cooldown" not in text and "cool down" not in text \
                and not re.search(
                    r"\bidle\b[^.]*\b(?:for|at)\b[^.]*\b(?:minute|min|second|sec)\b",
                    text):
            return False
        words = {"one": 1, "two": 2, "three": 3, "four": 4, "five": 5,
                 "1": 1, "2": 2, "3": 3, "4": 4, "5": 5}
        amount = 0.0
        for word, number in words.items():
            if re.search(rf"\b{word}\s*(?:minute|min)s?\b", text):
                amount = float(number) * 60.0
                break
            if re.search(rf"\b{word}\s*(?:second|sec)s?\b", text):
                amount = float(number)
                break
        if not amount:
            amount = 60.0 if "cool" in text else 0.0
        if not amount:
            return False
        since = float(getattr(self, "_checklist_item_since", now) or now)
        return now - since < amount

    def _phase_condition_pending(self, runner, item, state) -> bool:
        """A verified line whose procedure time has not arrived yet."""
        expected_of = getattr(runner, "_expected", None)
        on_ground = bool(getattr(state, "on_ground", False))
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        for check in getattr(item, "checks", ()) or ():
            try:
                expected = expected_of(check) if callable(expected_of) else getattr(check, "value", None)
            except Exception:
                expected = getattr(check, "value", None)
            if getattr(check, "var", "") == "gear_down" and expected is False:
                try:
                    vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
                except (TypeError, ValueError):
                    vs = 0.0
                # Positive climb is part of the gear-up call, not merely
                # weight-off-wheels. Where the sim does not publish a useful
                # rate yet, fifty feet AGL is the conservative evidence of it.
                if on_ground or (vs < 100.0 and agl < 50.0):
                    return True
            running = getattr(runner, "running", "")
            if (getattr(check, "var", "") == "flaps_index"
                    and expected == 0
                    and running in {"takeoff", "after_takeoff", "go_around"}
                    and (on_ground or agl < 400.0)):
                return True
            if getattr(check, "var", "") == "autopilot" and expected is True:
                try:
                    text = (item.challenge_in("en") + " " + item.response_in("en")).lower()
                except Exception:
                    text = ""
                ap_agl = 400.0 if "400" in text else 100.0 if "100" in text else 300.0
                if on_ground or agl < ap_agl:
                    return True
                if running in {"takeoff", "after_takeoff"}:
                    # The takeoff card's autopilot line is the end of the
                    # hand-flown initial climb, not a 300-foot interrupt in
                    # the middle of it. The initial-climb controller owns a
                    # continuous-hold stability gate and engages the AP when
                    # it hands the aeroplane over; answering the line merely
                    # because the height window opened captures a transient
                    # zero rate/speed and leaves the simple plant level while
                    # the phase machine is still waiting for the handover.
                    if getattr(self.state, "phase", None) in (
                            AutonomousPhase.TAKEOFF,
                            AutonomousPhase.LINE_UP,
                            AutonomousPhase.HOLDING_SHORT):
                        return True
        return False

    @staticmethod
    def _reference_unresolved(runner, item) -> bool:
        """A clearance-derived target is pending, not wrong or absent."""
        expected = getattr(runner, "_expected", None)
        if not callable(expected):
            return False
        # ``$frequency`` is deliberately absent: the descent card's own
        # note says there is nothing to check when no next frequency was
        # given, so a broadcast-only arrival must not wait for one for
        # ever. Altitude, heading, runway and squawk are different: they
        # are clearance inputs the item cannot honestly be answered
        # without.
        references = {"$altitude", "$heading", "$runway", "$squawk"}
        for check in getattr(item, "checks", ()) or ():
            value = getattr(check, "value", None)
            values = value if isinstance(value, (list, tuple, set, frozenset)) else (value,)
            if any(isinstance(one, str) and one in references for one in values):
                try:
                    if expected(check) is None:
                        return True
                except Exception:
                    return True
        return False

    def _run_checklist_for_phase(self, checklist_name: str) -> None:
        runner = getattr(getattr(self, 'crew', None), 'checklists', None)
        if runner is None:
            return
        done = getattr(runner, 'done', None)
        open_items = getattr(runner, 'open_items', {})
        if not isinstance(open_items, dict):
            open_items = {}
        if isinstance(done, (set, frozenset)):
            # A completed card can legitimately reopen when clearance data
            # arrives after it -- the squawk is the common case. Treating
            # done as final then leaves the reopened item unperformed while
            # the readiness gate correctly refuses to accept the card.
            if checklist_name in done and not open_items.get(checklist_name):
                return
        elif checklist_name in self.state.checklists_completed \
                and not open_items.get(checklist_name):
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
            open_items = getattr(runner, 'open_items', {})
            if not isinstance(open_items, dict):
                open_items = {}
            if isinstance(done, (set, frozenset)) and name in done \
                    and not open_items.get(name):
                continue
            runner.start(name)
            self._flight_control_check = None
            self._flight_control_check_completed_item = 0
            self._flight_control_check_active = False
            # Requests live here; completion belongs to the runner's done set.
            self.state.checklists_completed.add(name)
            self._checklist_active = name
            break

    @staticmethod
    def _item_engine(item) -> int | None:
        """The one engine a line names, or None for a several/all-engines line."""
        try:
            text = item.challenge_in('en') + ' ' + item.response_in('en')
        except Exception:
            text = str(getattr(item, 'challenge', '')) + ' ' + str(getattr(item, 'response', ''))
        return engine_number_from_text(text)

    def _flight_control_check_item(self, state, item, card: str) -> bool:
        """Whether this checklist line is the real free-and-correct check."""
        if card not in {"preflight", "before_start", "taxi", "before_takeoff"}:
            return False
        text = self._item_text(item)
        if self._is_rotorcraft_state(state):
            if card not in {"preflight", "before_start"}:
                return False
            control_named = ("cyclic" in text or "collective" in text
                             or "pedal" in text or "flight control" in text)
            return (control_named
                    and ("full" in text or "free" in text or "travel" in text))
        return (card in {"taxi", "before_takeoff"}
                and "flight control" in text
                and not any(word in text for word in ("lock", "gust")))

    @staticmethod
    def _control_check_steps(rotorcraft: bool, throttle: bool = False):
        if rotorcraft:
            return (
                ("collective_up", {"collective": 100.0}, "collective_up"),
                ("collective_down", {"collective": 0.0}, "collective_down"),
                ("cyclic_right", {"aileron": 1.0}, "roll_right"),
                ("cyclic_left", {"aileron": -1.0}, "roll_left"),
                ("cyclic_aft", {"elevator": 1.0}, "pitch_up"),
                ("cyclic_forward", {"elevator": -1.0}, "pitch_down"),
                ("pedal_right", {"rudder": 1.0}, "yaw_right"),
                ("pedal_left", {"rudder": -1.0}, "yaw_left"),
            ) + ((
                # Piston rotorcraft prove the twist-grip throttle through
                # full travel before start; turbine throttle detents are
                # mode controls and are not swept.
                ("throttle_open", {"throttle": 1.0}, "throttle_open"),
                ("throttle_closed", {"throttle": 0.0}, "throttle_closed"),
            ) if throttle else ()) + (
                ("centre", {}, None),
            )
        return (
            ("centre", {}, None),
            ("roll_right", {"aileron": 1.0}, "roll_right"),
            ("roll_left", {"aileron": -1.0}, "roll_left"),
            ("pitch_up", {"elevator": 1.0}, "pitch_up"),
            ("pitch_down", {"elevator": -1.0}, "pitch_down"),
            ("rudder_right", {"rudder": 1.0}, "yaw_right"),
            ("rudder_left", {"rudder": -1.0}, "yaw_left"),
            ("centre", {}, None),
        )

    @staticmethod
    def _control_positions(state):
        return {
            "left": float(getattr(state, "left_aileron_deflection_deg", 0.0) or 0.0),
            "right": float(getattr(state, "right_aileron_deflection_deg", 0.0) or 0.0),
            "elevator": float(getattr(state, "elevator_deflection_deg", 0.0) or 0.0),
            "rudder": float(getattr(state, "rudder_deflection_deg", 0.0) or 0.0),
            "control_roll": float(getattr(state, "control_roll_ratio", 0.0) or 0.0),
            "control_pitch": float(getattr(state, "control_pitch_ratio", 0.0) or 0.0),
            "control_yaw": float(getattr(state, "control_yaw_ratio", 0.0) or 0.0),
            "collective": float(getattr(state, "collective_position", 0.0) or 0.0),
            "throttle": float(getattr(state, "throttle_pct", 0.0) or 0.0),
        }

    def _control_direction_correct(self, kind: str, positions, baseline,
                                   rotorcraft: bool) -> bool:
        """The real-world direction test against independent readbacks.

        State surface angles are normalised to positive trailing-edge down
        for aileron/elevator and positive trailing-edge right for rudder.
        Thus right roll is left surface down/right surface up; a pull is
        elevator trailing-edge up; right pedal is rudder trailing-edge right.
        Rotorcraft have no fixed surface readback, so their cyclic/pedal
        travel is verified at the cockpit input channels and collective at
        its own lever channel.
        """
        if rotorcraft:
            limit = 0.8
            return {
                "roll_right": positions["control_roll"] >= limit,
                "roll_left": positions["control_roll"] <= -limit,
                "pitch_up": positions["control_pitch"] >= limit,
                "pitch_down": positions["control_pitch"] <= -limit,
                "yaw_right": positions["control_yaw"] >= limit,
                "yaw_left": positions["control_yaw"] <= -limit,
                "collective_up": positions["collective"] >= 80.0,
                "collective_down": positions["collective"] <= 20.0,
                "throttle_open": positions["throttle"] >= 80.0,
                "throttle_closed": positions["throttle"] <= 20.0,
            }.get(kind, True)
        threshold = 5.0
        dl = positions["left"] - baseline.get("left", 0.0)
        dr = positions["right"] - baseline.get("right", 0.0)
        de = positions["elevator"] - baseline.get("elevator", 0.0)
        drud = positions["rudder"] - baseline.get("rudder", 0.0)
        return {
            "roll_right": dl >= threshold and dr <= -threshold,
            "roll_left": dl <= -threshold and dr >= threshold,
            "pitch_up": de <= -threshold,
            "pitch_down": de >= threshold,
            "yaw_right": drud >= threshold,
            "yaw_left": drud <= -threshold,
        }.get(kind, True)

    def _write_control_check_step(self, state, commands) -> None:
        d = self.director
        aileron = float(commands.get("aileron", 0.0))
        elevator = float(commands.get("elevator", 0.0))
        rudder = float(commands.get("rudder", 0.0))
        d.aileron(aileron, immediate=True)
        d.elevator(elevator, immediate=True)
        d.rudder(rudder, immediate=True)
        if "collective" in commands:
            send_collective(d.send, float(commands["collective"]),
                            xplane=source_is_xplane(self, state))
        if "throttle" in commands:
            d.throttle(float(commands["throttle"]))

    def _flight_control_check_pending(self, state, item, card: str,
                                      now: float) -> bool:
        """Drive and verify the physical control sweep for this line.

        Completion is physical evidence, not the FO's voice: fixed-wing
        lines wait for independent surface deflection in the correct
        direction through both sides of the travel, and rotorcraft lines
        wait for full collective/cyclic/pedal travel at the control
        channels. A control that never moves, or moves the wrong way,
        leaves the line open because the aircraft is not airworthy.
        """
        if not self._flight_control_check_item(state, item, card):
            self._flight_control_check_active = False
            return False
        rotorcraft = self._is_rotorcraft_state(state)
        key = (card, id(item), rotorcraft)
        check = getattr(self, "_flight_control_check", None)
        if not isinstance(check, dict) or check.get("key") != key:
            check = {
                "key": key, "step": 0, "since": now, "done": False,
                "failed": "", "baseline": {},
            }
            self._flight_control_check = check
        if check.get("done"):
            self._flight_control_check_active = False
            return False
        steps = self._control_check_steps(
            rotorcraft,
            throttle=(rotorcraft and card == "before_start"
                      and state.engine_type == 0))
        index = int(check.get("step", 0))
        if index >= len(steps):
            check["done"] = True
            self._flight_control_check_completed_item = id(item)
            self._flight_control_check_active = False
            self._write_control_check_step(state, {})
            # Centring is also the simulator control handback: on X-Plane
            # the sweep writes through joystick overrides, and leaving
            # them latched at zero would make the pilot's yoke dead even
            # though every surface was proved free and correct.
            self.director.center_controls()
            if any(step_name == "throttle_open" for step_name, _cmd, _verify in steps):
                # The piston rotorcraft's throttle travel check uses the
                # same X-Plane lever override as every other throttle
                # write. Unlike the fixed stick axes, centring does not
                # hand that lever back; leaving it latched would make the
                # pilot's twist grip dead after a successful check.
                controls = getattr(self.director.sim, "_controls", None)
                release = getattr(controls, "release_override", None)
                if callable(release):
                    release("override_throttles")
            return False
        name, commands, verify = steps[index]
        self._flight_control_check_active = True
        self._write_control_check_step(state, commands)
        elapsed = now - float(check.get("since", now) or now)
        positions = self._control_positions(state)
        if index == 0 and not rotorcraft:
            # First centre the controls and capture the trim/neutral
            # offsets. Correct direction is judged relative to that
            # neutral, not to an assumed zero surface angle.
            if elapsed < 0.7:
                return True
            check["baseline"] = positions
            check["step"] = 1
            check["since"] = now
            return True
        if elapsed >= 0.8:
            correct = verify is None or self._control_direction_correct(
                verify, positions, check.get("baseline", {}), rotorcraft)
            if correct:
                check["step"] = index + 1
                check["since"] = now
                return True
        if elapsed < 3.0:
            return True
        if verify is not None and not check.get("failed"):
            check["failed"] = str(verify)
            with suppress(Exception):
                self._emit(
                    "warning",
                    f"Flight-control check failed: {str(verify).replace('_', ' ')} did not move correctly; holding the checklist",
                    key="flight-control-check")
            log.warning("flight-control check failed at %s", verify)
        # A failed control check is a real unairworthy condition: do not
        # silently answer the line and continue towards takeoff.
        return True

    def _perform_check_item(self, state, item) -> bool:
        """Move the control an item verifies or explicitly owns."""
        checks = list(getattr(item, "checks", None) or ())
        # no_check means the add-on does not publish the state for
        # verification; it does not mean the cockpit control is imaginary.
        # The stripped condition survives as an action so the FO still
        # performs the physical step instead of merely narrating it.
        for action in getattr(item, "actions", None) or ():
            if not any(action.var == check.var
                       and getattr(action, "engine", None) == getattr(check, "engine", None)
                       for check in checks):
                checks.append(action)
        if not checks:
            return False
        engine = self._item_engine(item)
        asked_any = False
        for check in checks:
            target_engine = getattr(check, "engine", None) or engine
            if self._move_for_check(state, check, engine=target_engine):
                asked_any = True
        return asked_any

    def _move_for_check(self, state, check, engine: int | None = None) -> bool:
        if engine is None:
            engine = getattr(check, "engine", None)
        runner = self.crew.checklists
        try:
            expected = runner._expected(check)
        except Exception:
            expected = check.value
        if expected is None:
            return False
        # Control execution is stricter than the old unknown-is-agreement
        # verification rule: an unread or unpublished switch is not already
        # in the required position. Try the documented control even when
        # the add-on cannot read it back; verification remains strict in
        # the runner, while no_check items survive as unverified actions.
        slots = _reported_slots(state, check.var,
                                getattr(check, "engine", None) or engine)
        if slots:
            try:
                if all(getattr(state, name, None) is not None
                       and holds(check, getattr(state, name), expected)
                       for name in slots):
                    return False
            except (TypeError, ValueError):
                pass
        op = getattr(check, "op", "eq") or "eq"
        sent_key = f"{check.var}#{engine or 0}"
        if check.var in self._TOGGLED_ONCE \
                and sent_key in self._checklist_sent:
            return True
        if check.var == "parking_brake" \
                and getattr(state, "parking_brake_trap", False) \
                and _want_check_on(expected, op) \
                and sent_key in self._checklist_sent:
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
        if running_name == "engine_start":
            stem = check.var
            if stem.startswith("eng_"):
                stem = stem[4:]
            else:
                for engine_no in range(2, 17):
                    prefix = f"eng{engine_no}_"
                    if stem.startswith(prefix):
                        stem = stem[len(prefix):]
                        break
            procedure_owned = stem in {
                "engines_running", "combustion", "throttle_pct", "prop_pct",
                "starter_active", "ignition_on", "magneto_pos",
                "fuel_pump_on", "fuel_selector",
            } or stem.startswith("magneto")
            if stem in {"condition_pct", "mixture_pct"}:
                # Low idle/rich are the procedure's fuel-introduction
                # positions. High/flight idle afterwards belongs to the
                # checklist line itself: the start procedure is complete
                # before that line and must not block it forever.
                try:
                    procedure_owned = float(expected) in (50.0, 95.0, 100.0)
                except (TypeError, ValueError):
                    procedure_owned = True
            if procedure_owned:
                # The engine-start procedure owns priming, motoring, fuel
                # introduction and starter cut. The card verifies those
                # lines; it must not drag the condition lever or mixture
                # forward before the published N1/N2. This is not a
                # checklist control write, so it also must not add the
                # four-second movement hold: transient positions such as
                # ignition START are verified while the procedure is in
                # that stage, not after it has already released to BOTH.
                return False
        ground_cards = ("preflight", "before_start", "engine_start", "after_start",
                        "taxi", "before_takeoff", "after_landing", "shutdown")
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
        asked = self._switch_for(state, check.var, expected, op=op, engine=engine)
        if asked:
            self._checklist_sent.add(sent_key)
        return asked

    def _switch_for(self, state, var: str, expected, op: str = "eq",
                    engine: int | None = None) -> bool:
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
        if engine is not None and 1 <= engine <= eng_count:
            engine_indexes = (engine,)
        else:
            engine_indexes = tuple(range(1, eng_count + 1))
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
            for idx in engine_indexes:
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
            for idx in engine_indexes:
                wrote = self._magneto(d, idx, expected, state) or wrote
            return wrote

        def _cowl_flaps() -> bool:
            wrote = False
            for idx in engine_indexes:
                wrote = d.cowl_flaps(num_val / 100.0, engine=idx) or wrote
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
                and (d.write(f"GENERAL ENG MIXTURE LEVER POSITION:{engine}", num_val)
                     if engine is not None else d.mixture(num_val / 100.0))),
            "prop_pct": lambda: (
                d.write(f"GENERAL ENG PROPELLER LEVER POSITION:{engine}", num_val)
                if engine is not None else self._write_engines(
                    d, "GENERAL ENG PROPELLER LEVER POSITION", num_val, eng_count)),
            "condition_pct": lambda: (
                self._checklist_cutoff_allowed(state, num_val)
                and (num_val > 0.0 or parked)
                and ((d.write(
                    f"TURB ENG CONDITION LEVER POSITION:{engine}",
                    max(1.0, round(num_val / 50.0)) if num_val > 0.0 else 0.0,
                    unit="Enum"))
                     if engine is not None else self._write_engines(
                    d, "TURB ENG CONDITION LEVER POSITION",
                    max(1.0, round(num_val / 50.0)) if num_val > 0.0 else 0.0,
                    eng_count))),
            "throttle_pct": lambda: (
                d.write(f"GENERAL ENG THROTTLE LEVER POSITION:{engine}", num_val)
                if engine is not None else self._write_engines(
                    d, "GENERAL ENG THROTTLE LEVER POSITION", num_val, eng_count)),
            "apu_pct": lambda: _apu_write(),
            "collective_position": lambda: send_collective(
                d.send,
                0.0 if num_val <= 10.0 else num_val,
                xplane=source_is_xplane(self, state)),
            "rotor_collective_ratio": lambda: send_collective(
                d.send,
                0.0 if num_val <= 0.5 else num_val * 100.0,
                xplane=source_is_xplane(self, state)),
            "rotor_brake_active": lambda: self._checklist_rotor_brake(
                state, want_on),
            "rotor_clutch_active": lambda: d.send(
                b"ROTOR_CLUTCH_SWITCH_SET", 1 if want_on else 0),
            "rotor_governor_on": lambda: d.send(
                b"ROTOR_GOV_SWITCH_ON" if want_on else b"ROTOR_GOV_SWITCH_OFF", 0),
            "rotor_cyclic_friction_ratio": lambda: d.write(
                "ROTOR CYCLIC FRICTION RATIO",
                1.0 if want_on else 0.01),
            "engines_running": lambda: (
                (want_on or parked)
                and self._engines_for_checklist(want_on, state)),
            "condition_pct": lambda: (
                self._checklist_cutoff_allowed(state, num_val)
                and (num_val > 0.0 or parked)
                and (d.write("TURB ENG CONDITION LEVER POSITION:"
                             f"{engine}",
                             max(1.0, round(num_val / 50.0)) if num_val > 0.0 else 0.0,
                             unit="Enum")
                     if engine is not None else d.condition(
                         max(1.0, round(num_val / 50.0)) if num_val > 0.0 else 0.0))),
            "throttle_pct": lambda: ((not on_ground or gs <= 30.0 or num_val <= 20.0)
                                     and (d.write("GENERAL ENG THROTTLE LEVER POSITION:"
                                                  f"{engine}", num_val)
                                          if engine is not None
                                          else d.throttle(min(1.0, num_val / 100.0)))),
            "prop_pct": lambda: (
                d.write(f"GENERAL ENG PROPELLER LEVER POSITION:{engine}", num_val)
                if engine is not None else d.prop(min(1.0, num_val / 100.0))),
            "transponder_state": lambda: _transponder_state_write(),
            "transponder_code": lambda: d.transponder(str(expected)),
            "com1_standby": lambda: d.com1_standby(num_val),
            "ap_altitude_ft": lambda: d.altitude(num_val),
            "ap_heading_deg": lambda: d.heading_bug(num_val),
            "kohlsman_hpa": lambda: d.kohlsman(self._altimeter_hpa(expected)),
            "flaps_index": lambda: self._checklist_flaps(state, expected),
            "spoilers": lambda: d.spoilers(min(1.0, num_val)),
            "fuel_pump_on": lambda: (
                d.write(f"GENERAL ENG FUEL PUMP SWITCH:{engine}", 1.0 if want_on else 0.0)
                if engine is not None else self._write_engines(
                    d, "GENERAL ENG FUEL PUMP SWITCH", 1.0 if want_on else 0.0, eng_count)),
            "generator_on": lambda: (
                self._checklist_electrical_allowed(state, want_on)
                and (want_on or parked) and (
                    d.write(f"GENERAL ENG GENERATOR SWITCH:{engine}",
                            1.0 if want_on else 0.0)
                    if engine is not None else self._write_engines(
                        d, "GENERAL ENG GENERATOR SWITCH",
                        1.0 if want_on else 0.0, eng_count))),
            "alternator_on": lambda: (
                self._checklist_electrical_allowed(state, want_on)
                and (want_on or parked) and (
                    d.write(f"GENERAL ENG MASTER ALTERNATOR:{engine}",
                            1.0 if want_on else 0.0)
                    if engine is not None else self._write_engines(
                        d, "GENERAL ENG MASTER ALTERNATOR",
                        1.0 if want_on else 0.0, eng_count))),
            "ignition_on": lambda: (
                d.write(f"TURB ENG IGNITION SWITCH:{engine}", 1.0 if want_on else 0.0)
                if engine is not None else self._write_engines(
                    d, "TURB ENG IGNITION SWITCH", 1.0 if want_on else 0.0, eng_count)),
            "starter_active": lambda: (
                d.starter(want_on, engine) if engine is not None
                else self._starter(d, state, want_on)),
            "magneto_pos": lambda: (want_on or parked) and (
                self._magneto(d, engine, expected, state)
                if engine is not None else _magnetos()),
            "magneto1_left": lambda: (want_on or parked) and self._magneto_side(
                d, 1, True, want_on, state),
            "magneto1_right": lambda: (want_on or parked) and self._magneto_side(
                d, 1, False, want_on, state),
            "thrust_vector_ratio": lambda: d.write(
                "THRUST VECTOR RATIO",
                max(0.0, min(1.0, num_val))),
            "carb_heat_pct": lambda: self._write_engines(
                d, "GENERAL ENG ANTI ICE POSITION", num_val / 100.0, eng_count),
            "eng_cowl_pct": lambda: _cowl_flaps(),
            "elevator_trim_pct": lambda: d.trim_elevator(num_val / 100.0),
            "aileron_trim_pct": lambda: d.trim_aileron(num_val / 100.0),
            "rudder_trim_pct": lambda: d.trim_rudder(num_val / 100.0),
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
                f"eng{n}_mixture_pct",
                lambda n=n: self._checklist_cutoff_allowed(state, num_val) \
                    and (num_val > 0.0 or parked) \
                    and d.write(f"GENERAL ENG MIXTURE LEVER POSITION:{n}",
                                num_val))
            table.setdefault(
                f"eng{n}_throttle_pct",
                lambda n=n: d.write(
                    f"GENERAL ENG THROTTLE LEVER POSITION:{n}", num_val))
            table.setdefault(
                f"eng{n}_prop_pct",
                lambda n=n: d.write(
                    f"GENERAL ENG PROPELLER LEVER POSITION:{n}", num_val))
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

        The runner's ``done`` set is authoritative, and a card done with
        open items is not ready. The finished/missing sets are evidence,
        never credit: a reset, a fresh flight, or a book or rules change
        cannot leave them bypassing a real card.
        """
        runner = getattr(getattr(self, "crew", None), "checklists", None)
        if runner is None:
            return True
        try:
            gates = self.config.immersion.first_officer.checklist_gates
        except Exception:
            gates = True
        if not gates:
            return True
        self.state.checklists_missing.discard(name)
        self.state.checklists_finished.discard(name)
        book = getattr(runner, "book", None)
        rules = getattr(runner, "rules", "vfr")
        done = getattr(runner, "done", set())
        open_items = getattr(runner, "open_items", {})
        if not isinstance(open_items, dict):
            open_items = {}
        if isinstance(done, (set, frozenset, list, tuple)) and name in done:
            if not open_items.get(name):
                self.state.checklists_finished.add(name)
                return True
            self.state.checklists_finished.discard(name)
            return False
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

    def _shutdown_checklist_allows_cutoff(self) -> bool:
        """Whether the shutdown card has reached its engine-cutoff step.

        The phase controller must not overtake the card and cut fuel while
        the FO is still working the securing items ahead of it. Once the
        card reaches the type's cutoff/off step, the controller may help
        that step physically; the step then verifies and the card owns the
        remaining electrics-off order.
        """
        runner = getattr(getattr(self, "crew", None), "checklists", None)
        if runner is None:
            return True
        if self._checklist_ready("shutdown"):
            return True
        done = getattr(runner, "done", set())
        if isinstance(done, (set, frozenset, list, tuple)) and "shutdown" in done:
            return False
        if getattr(runner, "running", "") != "shutdown":
            return False
        try:
            item, _state = runner.pending()
        except Exception:
            item = None
        if item is None:
            return False
        try:
            challenge = item.challenge_in("en").lower()
            response = item.response_in("en").lower()
        except Exception:
            challenge = str(getattr(item, "challenge", "")).lower()
            response = str(getattr(item, "response", "")).lower()
        text = f"{challenge} {response}"
        # A cooldown line names the engine but is exactly what the cutoff
        # must wait for. Only the fuel/ignition cutoff step itself lets
        # the controller help: start or fuel-control levers, condition
        # levers, mixture cutoff, an explicitly shut-down engine, or the
        # ignition-off line on a card with no separate fuel lever step.
        if (("cooldown" in text or "cool down" in text)
                and not re.search(r"cut\s*-?\s*off|cutoff", text)):
            return False
        if re.search(r"cut\s*-?\s*off|cutoff|shut\s*-?\s*down", text):
            return True
        if re.search(r"\b(start|fuel control|condition)\s+levers?\b", text):
            return True
        if "mixture" in challenge and re.search(r"off|idle|cut", response):
            return True
        return bool(re.search(r"\b(magnetos?|ignition)\b", challenge)
                    and re.search(r"\boff\b", response))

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
                if not getattr(state, "is_electric", False):
                    return True
        return False

    def _checklist_battery_allowed(self, state, want_on: bool) -> bool:
        """Battery cutoff is after combustion and rotor spool-down."""
        if want_on:
            return True
        if any(bool(flag) for flag in combustion(state)):
            # An electric powertrain has no combustion cycle: the
            # battery contactor *is* the power cutoff, so gating the
            # cutoff on combustion being out holds the card forever.
            if not getattr(state, "is_electric", False):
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
            # A checklist verification must never be satisfied by the
            # simulator's all-engines autostart shortcut. Ask the phase
            # controller's typed start procedure for the engine instead;
            # it owns prime/motoring, fuel introduction and starter cut.
            if state is not None and hasattr(self, "_start_engines"):
                self._start_engines(state)
                return True
            return False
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
