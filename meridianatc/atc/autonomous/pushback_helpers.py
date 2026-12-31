from __future__ import annotations

import contextlib
import re

from ._shared import (
    AutonomousPhase,
    FlightSession,
    Phase,
    engine_number_from_text,
    log,
    real_adapter,
    time,
)


class PushbackHelpersMixin:
    # -- helpers kept from the original ----------------------------------------

    def _compute_aircraft_performance(self, session: FlightSession) -> None:
        """Compute aircraft range and performance for chain flight planning."""
        type_code = session.aircraft.type_code.upper()
        self.state.aircraft_type = type_code
        self.state.aircraft_floats = bool(
            getattr(session.aircraft, "on_floats", False))

        ranges = {
            "C152": 350, "C172": 550, "C182": 750, "C208": 800,
            # X-Plane 12's small natives and BETA's electric powered
            # lift: chain planning figures, not traffic-table rows.
            "A103": 100, "L5": 250, "ALIA": 250, "A250": 250,
            "PA18": 300, "R22": 300, "RV10": 700, "BE9L": 1000,
            "EVOT": 900, "SF50": 1000, "F4": 1400, "F14": 1600,
            "MD82": 2000,
            "PA28": 500, "PA34": 700, "DA40": 600, "DA42": 800,
            "SR22": 700, "BE36": 800, "TB20": 700,
            "TBM9": 1500, "PC12": 1300, "AT76": 800, "DH8D": 900,
            "C25A": 1200, "C25C": 1400, "C700": 1800,
            "C525": 1500, "C560": 1800, "C680": 2200, "C750": 2500,
            "E55P": 1500, "E50P": 1800, "F2TH": 2000, "F900": 2500,
            "GLEX": 3500, "GLF5": 3500, "GLF6": 4000, "G280": 2000,
            "H25B": 1800, "LJ45": 1800, "LJ60": 2000,
            "A319": 3200, "A320": 3000, "A321": 3000, "A20N": 3500, "A21N": 3500,
            "B737": 2800, "B738": 3000, "B739": 3000, "B38M": 3500, "B39M": 3500,
            "B752": 3500, "B753": 3300,
            "A332": 5500, "A333": 5500, "A339": 6000, "A343": 6500, "A346": 7000,
            "A359": 7000, "A35K": 8000, "A388": 8000,
            "B763": 5500, "B764": 5500, "B772": 5500, "B77W": 7500, "B77L": 8500,
            "B77X": 8000, "B788": 7500, "B789": 7500, "B78X": 6500,
            "B744": 7000, "B748": 7500,
            "CRJ7": 1500, "CRJ9": 1500, "CRJX": 1500,
            "E170": 1800, "E175": 1800, "E190": 2200, "E195": 2200,
        }

        # The perftable's own row first -- it is the maintained source of
        # still-air ranges -- then the local list, which carries the
        # business jets and heavies the perftable does not. The class
        # figure is last: a profile says what the flight looks like, not
        # what the aeroplane is, and an airliner flight on a piston twin
        # used to give the Baron two and a half thousand miles of legs.
        from .. import perftable

        perf = perftable.type_perf(type_code)
        range_nm = perf.range_nm if perf else 0.0
        if not range_nm:
            range_nm = ranges.get(type_code, 0)
        if not range_nm:
            for prefix, r in ranges.items():
                if type_code.startswith(prefix):
                    range_nm = r
                    break
        if not range_nm:
            # A type nobody lists takes the class figure -- but the class
            # of airframe the simulator says it is, not the flight's
            # profile: an unknown piston twin or rotorcraft does not fly
            # an airliner's legs.
            from .. import aircraft_class as ac

            cls = ""
            try:
                state = self.get_state()
                if state is not None:
                    cls = ac.of_state(state).name
            except Exception:
                pass
            if not cls:
                # No-sim sessions often have no connected simulator state at
                # the moment chain planning runs. The type designator is still
                # hard evidence; without it every unknown type fell through as
                # a 2,500-mile "airliner", PA-18 and King Air alike.
                cls = ac.classify(type_code).name
            light = cls in (ac.PISTON_SINGLE, ac.PISTON_TWIN, ac.HELICOPTER,
                             ac.POWERED_LIFT)
            range_nm = perftable.range_for(type_code, light=light)
            if cls in (ac.TURBOPROP_SINGLE, ac.TURBOPROP_TWIN):
                range_nm = min(range_nm, 1200.0)

        self.state.aircraft_range_nm = range_nm
        log.info("Aircraft %s: estimated range %d NM", type_code, range_nm)

    def _transition(self, new_phase: AutonomousPhase, *, reason: str = "deterministic") -> None:
        """Transition to a new autonomous phase, with its provenance."""
        log.info("Autonomous phase: %s -> %s (%s)",
                 self.state.phase.value, new_phase.value, reason)
        try:
            from ...logs import decision
            decision("autonomous_phase", previous=self.state.phase.value,
                     phase=new_phase.value, reason=reason)
        except Exception:
            pass
        self.state.phase_reason = reason
        self.state.previous_phase = self.state.phase
        leaving_pushback = (
            getattr(self.state.phase, "value", self.state.phase) == "pushback"
            and getattr(new_phase, "value", new_phase) != "pushback")
        self.state.phase = new_phase
        if leaving_pushback:
            self.state.push_direction = "straight"
            self.state.push_target_heading = -1.0
            session = getattr(self, "session", None)
            if session is not None:
                session.pushback_direction = "straight"
                session.pushback_target_heading = -1.0
        self.state.phase_entered_at = time.monotonic()
        if new_phase == AutonomousPhase.TAXI_IN:
            # Reverse/high-thrust rollout is behind the aeroplane by the
            # time this transition is taken; the POH/FCOM cooling clock
            # includes the idle or ordinary taxi-power time from here.
            self.state.turbine_cooldown_at = self.state.phase_entered_at
        elif new_phase in (AutonomousPhase.TAKEOFF, AutonomousPhase.CLIMB):
            self.state.turbine_cooldown_at = 0.0
        elif new_phase == AutonomousPhase.TAXI_OUT:
            # Strobes and the landing light belong to a departure or a
            # runway occupancy, and their state survives both sessions
            # and checklist cards that never switch them back: a taxi
            # out that is neither starts dark. Anything legitimately lit
            # (a crossing grant, a takeoff clearance, the strip itself)
            # gets relit by the clearance strobes on its own tick.
            session = getattr(self, "session", None)
            lit_reason = session is not None and (
                getattr(session, "lined_up", False)
                or getattr(session, "cleared_takeoff", False)
                or getattr(session, "phase", None) in (
                    Phase.LINED_UP, Phase.TAKEOFF)
                or bool(getattr(session, "crossing_granted", ""))
                or bool(getattr(session, "occupying_runway", "")))
            if not lit_reason:
                self.director.strobes(False)
                self.director.landing_light(False)
        elif new_phase in (AutonomousPhase.PARKED, AutonomousPhase.SHUTDOWN):
            # Nothing burns on the ramp: the takeoff set left lit by an
            # interrupted flow (rejected roll, killed app) otherwise
            # reaches the next flight still on -- the shutdown cards own
            # the switches but most have no light items at all.
            self.director.strobes(False)
            self.director.landing_light(False)
            self.director.taxi_light(False)
        if new_phase == AutonomousPhase.LANDING:
            # The strip this landing was committed to, locked at the
            # handover: the session's clearance can still move -- a
            # tower re-clears the reciprocal end on a wind shift -- and
            # the landing phase reads the difference as a go-around.
            from ...navdata.db import normalize_runway
            session = getattr(self, "session", None)
            self.state.landing_runway = normalize_runway(
                getattr(session, "arrival_runway", "") or "") \
                if session is not None else ""
        self.state.sub = ""
        self.state.sub_entered_at = time.monotonic()
        # A blank sub is read by the phase handler as its default sub
        # without calling _goto_sub, so run the default's hand-state
        # resets here too -- taxi memory must not survive line-up/takeoff.
        phase_key = str(getattr(new_phase, "value", new_phase) or "")
        default_sub = getattr(self, "_PHASE_ENTRY_SUB", {}).get(phase_key, "")
        if default_sub:
            if hasattr(self, "_apply_sub_resets"):
                self._apply_sub_resets(default_sub)
            self._blank_sub_reset_key = (new_phase, default_sub)
        else:
            self._blank_sub_reset_key = None
        d = getattr(self, "_dir", None)
        adapter = real_adapter(d) if d is not None else None
        if adapter is not None:
            with contextlib.suppress(Exception):
                adapter.on_phase(new_phase.value, state=getattr(self, "_last_state", None))
        self._emit("info", f"Autonomous: {new_phase.value}", f"autonomous.phase.{new_phase.value}")

    def _set_error(self, message: str) -> None:
        """Set error state, with the deterministic fallback named."""
        self.state.error_message = message
        self.state.error_count += 1
        rotorcraft = bool(getattr(self, "_is_helicopter", False)
                          or getattr(self, "_heli", None) is not None)
        airborne = self.state.phase not in (
            AutonomousPhase.PREFLIGHT, AutonomousPhase.PUSHBACK,
            AutonomousPhase.REQUEST_CLEARANCE, AutonomousPhase.TAXI_OUT,
            AutonomousPhase.HOLDING_SHORT, AutonomousPhase.LINE_UP,
            AutonomousPhase.PARKED, AutonomousPhase.SHUTDOWN)
        try:
            from ..assurance import choose_fallback
            fallback = choose_fallback(
                rotorcraft=rotorcraft, airborne=airborne,
                rotor_failed="rotor" in message.lower(),
                engine_failed="engine" in message.lower())
            self.state.fallback_action = fallback.name
            try:
                from ...logs import decision
                decision("autonomous_fallback", phase=self.state.phase.value,
                         rotorcraft=rotorcraft, airborne=airborne,
                         action=fallback.name, intent=fallback.intent,
                         reason=message)
            except Exception:
                pass
            log.error("autonomous flight error in %s: %s; fallback=%s",
                      self.state.phase.value, message, fallback.name)
        except Exception:
            log.error("autonomous flight error in %s: %s",
                      self.state.phase.value, message)
        self._transition(AutonomousPhase.ERROR, reason="error_fallback")

    def _emit(self, kind: str, text: str, key: str = "") -> None:
        """Emit an event."""
        # An event the pilot sees is not a log line: a rejected takeoff's
        # reason used to reach the panel and leave nothing in the log to
        # explain why the aeroplane stopped.
        if kind in ("error", "warning"):
            log.warning("%s", text)
        self.on_event(kind, text, "Autonomous", key=key)

    def _ensure_systems_on(self, state, avionics: bool = True) -> None:
        """Ensure battery and essential systems, with avionics when due."""
        adapter = real_adapter(self.director)
        if adapter is not None and adapter.ensure_systems(
                state, powered=bool(getattr(state, "battery_master", False))):
            return
        if not getattr(state, "battery_master", False):
            self._send_event(b"MASTER_BATTERY_SET", 1)
        self.director.battery(True)
        if avionics:
            self.director.avionics(True)

    @staticmethod
    def _engine_combustion(state, engine: int):
        return (getattr(state, "engines_running", None) if engine == 1
                else getattr(state, f"eng{engine}_combustion", None))

    @staticmethod
    def _engine_measure(state, engine: int, base: str):
        return (getattr(state, f"eng_{base}", None) if engine == 1
                else getattr(state, f"eng{engine}_{base}", None))

    def _engine_turbine_pct(self, state, engine: int, spool: str = "n1"):
        value = self._engine_measure(state, engine, f"{spool}_pct")
        if value is not None:
            try:
                return float(value)
            except (TypeError, ValueError):
                pass
        other = self._engine_measure(
            state, engine, "n2_pct" if spool == "n1" else "n1_pct")
        if other is not None:
            try:
                return float(other)
            except (TypeError, ValueError):
                pass
        rpm = self._engine_measure(state, engine, "rpm")
        rated = float(getattr(state, "max_rated_rpm", 0.0) or 0.0)
        if rpm is not None and rated > 0.0:
            try:
                return float(rpm) * 100.0 / rated
            except (TypeError, ValueError, ZeroDivisionError):
                pass
        return 0.0

    @staticmethod
    def _engine_lever_write(d, root: str, engine: int, value: float,
                            unit: str | None = None) -> bool:
        return bool(d.write(f"{root}:{engine}", float(value), unit=unit))

    def _start_procedure(self, kind: str, engine: int):
        proc = getattr(self, "_engine_start_procedure", None)
        if not isinstance(proc, dict) \
                or proc.get("kind") != kind or proc.get("engine") != engine:
            proc = {"kind": kind, "engine": engine, "stage": "prepare",
                    "at": time.monotonic(), "attempt": 0, "failed": False}
            self._engine_start_procedure = proc
        return proc

    def _procedural_start_engine(self, state, kind: str, order) -> int:
        """The engine whose start procedure must run now.

        Combustion is light-off, not completion: a turboprop or jet still
        has to stabilize and cut its starter after the combustion flag
        appears. Scanning only for the next non-burning engine at that
        point abandons the active procedure just before the cutoff, which
        is exactly how a twin can leave both ignition/start switches on.
        """
        active = getattr(self, "_engine_start_procedure", None)
        if isinstance(active, dict) and active.get("kind") == kind:
            try:
                engine = int(active.get("engine", 0) or 0)
            except (TypeError, ValueError):
                engine = 0
            if engine in order:
                return engine
        for idx in order:
            if self._engine_combustion(state, idx) is not True:
                return idx
        return 0

    def _finish_start_engine(self, proc) -> None:
        proc["stage"] = "done"
        proc["at"] = time.monotonic()
        self._engine_start_procedure = None

    def _starter_resting(self, proc, now: float, crank_s: float = 15.0,
                         rest_s: float = 20.0) -> bool:
        """True while a failed cranking attempt is being rested."""
        if proc.get("stage") != "rest":
            return False
        if now - float(proc.get("at", now)) < rest_s:
            return True
        if int(proc.get("attempt", 0) or 0) >= 4:
            proc["failed"] = True
            self._phase_overdue(
                "start", now - self.state.engines_started_at, 1.0,
                "Engine start failed after several attempts; starter rested")
            return True
        proc["stage"] = "prepare"
        proc["at"] = now
        return False

    def _begin_start_rest(self, proc, now: float) -> None:
        self.director.all_starters(False)
        engine = int(proc.get("engine", 0) or 0)
        if engine and proc.get("kind") in {"turboprop", "jet"}:
            # An aborted motoring attempt is secured, not left with the
            # igniters and fuel/condition lever live while the starter
            # cools. Boost pumps are type-specific enough that the before-
            # start card, not this abort cleanup, owns them.
            self._engine_lever_write(
                self.director, "TURB ENG IGNITION SWITCH", engine, 0.0)
            if proc.get("kind") == "turboprop":
                self._engine_lever_write(
                    self.director, "TURB ENG CONDITION LEVER POSITION",
                    engine, 0.0, unit="Enum")
            else:
                self._engine_lever_write(
                    self.director, "GENERAL ENG MIXTURE LEVER POSITION",
                    engine, 0.0)
                self._engine_lever_write(
                    self.director, "GENERAL ENG FUEL VALVE", engine, 0.0)
        proc["attempt"] = int(proc.get("attempt", 0) or 0) + 1
        proc["stage"] = "rest"
        proc["at"] = now

    def _engine_start_item(self):
        """The active engine-start checklist item, or None when none."""
        runner = getattr(getattr(self, "crew", None), "checklists", None)
        if runner is None:
            return None
        if (getattr(runner, "running", "") != "engine_start"
                and getattr(self, "_checklist_active", "") != "engine_start"):
            return None
        try:
            item, _run_state = runner.pending()
        except Exception:
            item = None
        return item

    def _engine_start_line(self) -> str:
        """The active engine-start checklist line, or empty when none."""
        runner = getattr(getattr(self, "crew", None), "checklists", None)
        if runner is None:
            return ""
        if (getattr(runner, "running", "") != "engine_start"
                and getattr(self, "_checklist_active", "") != "engine_start"):
            return ""
        try:
            item, _run_state = runner.pending()
        except Exception:
            item = None
        if item is None:
            return ""
        try:
            return (item.challenge_in("en") + " " + item.response_in("en")).lower()
        except Exception:
            return (str(getattr(item, "challenge", "")) + " "
                    + str(getattr(item, "response", ""))).lower()

    @staticmethod
    def _start_line_side(text: str) -> int | None:
        return engine_number_from_text(text)

    @staticmethod
    def _start_line_positive(text: str) -> bool:
        return not re.search(
            r"\b(?:off|cut\s*off|cutoff|cutout|disengaged?|release(?:d)?|out|feather|shut|closed)\b",
            text)

    def _item_start_positive(self, item) -> bool:
        """The first commanded direction of a start line.

        Responses such as "on for two seconds, then off" are activation
        lines even though they also mention the later release. Looking at
        the response first prevents the noun "start switch" in the challenge
        from turning a release line back into an activation line.
        """
        try:
            response = item.response_in("en").lower()
        except Exception:
            response = str(getattr(item, "response", "")).lower()
        try:
            challenge = item.challenge_in("en").lower()
        except Exception:
            challenge = str(getattr(item, "challenge", "")).lower()
        positive = re.search(
            r"\b(?:on|start|run|open|engage|press|push|idle|up|ignition)\b",
            response)
        negative = re.search(
            r"\b(?:off|cut\s*off|cutoff|cutout|disengaged?|release(?:d)?|out|feather|shut|closed)\b",
            response)
        if positive and (not negative or positive.start() < negative.start()):
            return True
        if negative:
            return False
        return self._start_line_positive((challenge + " " + response).lower())

    def _engine_start_waits_for_line(self, *words: str, engine: int | None = None,
                                     positive: bool | None = None) -> bool:
        """Whether a procedural transition must wait for its checklist line.

        Only an upcoming line of the same control direction and engine side
        is a synchronization target. A line already passed is evidence that
        this attempt may proceed again, not a reason to deadlock a retry;
        a later OFF line is likewise not the ON line that arms cranking.
        """
        active = False
        runner = getattr(getattr(self, "crew", None), "checklists", None)
        if runner is not None:
            active = getattr(runner, "running", "") == "engine_start"
        active = active or getattr(self, "_checklist_active", "") == "engine_start"
        if not active:
            return True
        if self._engine_start_item() is None:
            # The card has finished (or has not published its first line
            # yet); there is no later line left to synchronise with.
            return True

        def item_text(item) -> str:
            try:
                return (item.challenge_in("en") + " " + item.response_in("en")).lower()
            except Exception:
                return (str(getattr(item, "challenge", "")) + " "
                        + str(getattr(item, "response", ""))).lower()

        def word_matches(word: str, text: str) -> bool:
            if word == "engine master":
                if re.search(r"\b(?:feather|cut\s*off|cutoff|off)\b", text):
                    return False
                return bool(re.search(
                    r"\beng(?:ine)?\s*(?:\d+|one|two|three|four|five|six|seven|eight)?\s*master\b",
                    text) and re.search(r"\b(?:on|run|start)\b", text))
            if word == "starter":
                if positive is False:
                    if re.search(r"\bmaster\b", text):
                        return False
                    return bool(re.search(r"\bstarter\b", text))
                if re.search(
                        r"\b(?:air supply|pressure|annunciator|light|duty|"
                        r"disengag\w*|master|monitor(?:ing|ed)?)\b", text):
                    return False
                return bool(re.search(
                    r"(?:\bstarter\b.*\b(?:engage|on|start|press|push|hold|motor|energiser)\b|"
                    r"\b(?:engage|press|push|hold)\b.*\bstarter\b)", text))
            if word == "engine start":
                # Start controls are named very differently across the
                # type cards. Monitor/announcement lines mention the same
                # words but are not the control that arms cranking.
                if re.search(
                        r"\b(?:monitor(?:ing|ed)?|announc(?:e|ed)|clearance|"
                        r"stabilis(?:ed|ing)?|parameter|indication|flag|bleed|source|before)\b", text):
                    return False
                if ("selector" in text or "rotary" in text) and ("ign" in text or "norm" in text):
                    return False
                numbered = r"(?:\d+|one|two|three|four|five|six|seven|eight)"
                control = re.search(
                    r"\b(?:engines?\s+" + numbered + r"(?:\s*[,/]\s*" + numbered + r")*[-\s]+start|"
                    r"engine\s+start|start[-\s]gen\s+switch|start\s+push|"
                    r"(?:engine\s+start|starting)\s+selector|start\s+key|start\s+knob|"
                    r"eng(?:ine)?\s+main\s+switch|"
                    r"start\s*/\s*stop\s+(?:selector|knob)|"
                    r"eng\s+start(?:\s+button)?|eng\s+crank|eng(?:ine)?\s*(?:\d+|one|two|three|four)?\s*run\s+switch|engine\s+switch\s+start|"
                    r"push\s+operating)\b", text)
                repeat = re.search(
                    r"\b(?:repeat\s+(?:the\s+)?(?:start\s+)?(?:sequence|steps)|"
                    r"perform\s+normal\s+engine\s+start|"
                    r"start\s*,\s*same\s+procedure)\b", text)
                return bool(control or repeat)
            if word == "ign":
                return bool(re.search(r"\bign\b", text))
            if word in {"ignition", "magneto"} and positive is True:
                if re.search(r"\b(?:both|check|test)\b", text):
                    return False
                return word in text and bool(re.search(
                    r"\b(?:start|engage|crank)\b", text))
            if word == "fuel flow":
                if not re.search(r"\bfuel flow\b", text):
                    return False
                if re.search(r"\b(?:zero|none|no fuel flow)\b", text):
                    return False
                return bool(re.search(
                    r"(?:\d+\s*%|percent|\bcutout\b|\brising\b|\bincreasing\b)",
                    text))
            if word == "throttle_fuel":
                control = re.search(
                    r"\b(?:throttles?|thrust lever|power lever|hp cock|hp fuel valve)\b",
                    text)
                if not control:
                    return False
                if re.search(r"\b(?:throttles?|power levers?)\b", text) \
                        and not re.search(r"(?:\d+\s*%|percent|\bfuel\b|cut\s*off|cutoff)", text):
                    # Power/throttle lever idle positioning before the start
                    # is not the fuel-introduction action. A plain throttle
                    # only counts when the card ties it to a spool percent or
                    # explicitly calls it fuel/cutoff, as the TBM card does.
                    return False
                return bool(re.search(
                    r"(?:\d+\s*%|percent|\bidle\b|\brun\b|\bopen\b|\bstart\b)",
                    text))
            return word in text

        def candidate(item) -> bool:
            text = item_text(item)
            if not any(word_matches(word, text) for word in words):
                return False
            polarity = self._item_start_positive(item)
            if positive is True and re.search(
                    r"\b(?:cut\s*off|cutoff|off)\s+(?:to|then)\s+"
                    r"(?:fuel\s+)?(?:idle|run|on|open)\b", text):
                # "Cut off to idle" is fuel introduction, not a cutoff:
                # the cockpit control leaves cutoff and ends at RUN/IDLE.
                polarity = True
            combined_fuel_cut = re.search(r"\bfuel flow\b", text) \
                and re.search(r"(?:\d+\s*%|percent)", text) \
                and re.search(r"\b(?:cutout|cut\s*off|cutoff|off)\b", text)
            if positive is True and not polarity and combined_fuel_cut:
                # Some cards combine the whole automatic sequence in one
                # line: "fuel flow and ignition at twenty percent, cutout
                # at fifty-one". That line is the fuel-introduction cue as
                # well as the later starter-cut cue.
                polarity = True
            elif positive is False and polarity and combined_fuel_cut:
                polarity = False
            if positive is not None and polarity != positive:
                return False
            side = self._start_line_side(text)
            return engine is None or side is None or side == engine

        line_item = self._engine_start_item()
        if line_item is not None and candidate(line_item):
            return True
        # A sparse or differently worded card must not deadlock the start
        # procedure. Wait only for a matching line still ahead of the card.
        book = getattr(runner, "book", None)
        try:
            cards = book.for_rules(getattr(runner, "rules", "vfr")) if book is not None else {}
            card = cards.get("engine_start") if isinstance(cards, dict) else None
        except Exception:
            card = None
        items = list(getattr(card, "items", ()) or ())
        run = getattr(runner, "_run", None)
        try:
            current_index = int(getattr(run, "index", 0) or 0)
        except (TypeError, ValueError):
            current_index = 0
        matching = []
        for index, item in enumerate(items):
            if candidate(item):
                matching.append(index)
        if not matching:
            return True
        return not any(index > current_index for index in matching)

    def _engine_start_card_threshold(self, engine: int, positive: bool) -> float:
        """The percent threshold published on this card's fuel/cut line."""
        runner = getattr(getattr(self, "crew", None), "checklists", None)
        book = getattr(runner, "book", None)
        try:
            cards = book.for_rules(getattr(runner, "rules", "vfr")) if book is not None else {}
            card = cards.get("engine_start") if isinstance(cards, dict) else None
        except Exception:
            card = None
        fuel_words = re.compile(
            r"\b(?:condition lever|fuel control|fuel lever|start lever|"
            r"eng(?:ine)?\s*(?:\d+\s*)?master|hp cock|hp fuel valve|"
            r"thrust lever)\b")
        weak_fuel_words = re.compile(r"\b(?:throttles?|power levers?|fuel flow)\b")
        cut_words = re.compile(
            r"\b(?:ignition|ign|starter|start switch)\b")
        stable_words = re.compile(
            r"\b(?:light[-\s]?up|idle parameters|engine running|engines stabilised|engines stabilized|"
            r"engines?\s*(?:\d+|one|two|three|four)?\s*[- ]\s*idle|stable at idle)\b")
        pending_spool = 0.0
        for item in getattr(card, "items", ()) or ():
            try:
                text = (item.challenge_in("en") + " " + item.response_in("en")).lower()
            except Exception:
                text = (str(getattr(item, "challenge", "")) + " "
                        + str(getattr(item, "response", ""))).lower()
            if positive and stable_words.search(text):
                # A stabilised first engine closes its automatic-start
                # monitor window even when the scan is looking for the next
                # engine's own control line.
                pending_spool = 0.0
            side = engine_number_from_text(text)
            if side is not None and engine is not None and side != engine:
                continue
            parser = getattr(self, "_percent_thresholds", None)
            if callable(parser):
                try:
                    thresholds = list(parser(text))
                except Exception:
                    thresholds = []
            else:
                thresholds = [float(match.group(1)) for match in re.finditer(
                    r"(\d+(?:\.\d+)?)(?:\s*[-–]\s*\d+(?:\.\d+)?)?\s*(?:%|percent)",
                    text)]
            polarity = self._item_start_positive(item)
            spool_watch = re.search(
                r"\b(?:n1|n2|n3|ng|gas generator|hp rpm)\b", text)
            fuel_control = bool(fuel_words.search(text))
            if not fuel_control and weak_fuel_words.search(text) \
                    and (thresholds or pending_spool):
                # A throttle/power lever is merely a prestart lever position
                # on several turboprops. Treat it as fuel introduction only
                # when the card ties it to a spool milestone, as the TBM's
                # "when Ng around 13%" line does.
                fuel_control = True
            if spool_watch and thresholds and not fuel_control:
                pending_spool = float(thresholds[0])
            if positive:
                if not fuel_control and stable_words.search(text):
                    # Once the card says the first engine is running, later
                    # power/condition lines are after-start positioning, not
                    # that engine's fuel-introduction cue.
                    break
                if spool_watch and thresholds and not fuel_control:
                    continue
                off_to_on = re.search(
                    r"\b(?:cut\s*off|cutoff|off)\s+(?:to|then)\s+"
                    r"(?:fuel\s+)?(?:idle|run|on|open)\b", text)
                if not polarity and not re.search(r"\bfuel flow\b", text) and not off_to_on:
                    continue
                if not fuel_control:
                    continue
                if not thresholds:
                    return pending_spool
                return float(thresholds[0])
            combined_fuel_cut = re.search(r"\bfuel flow\b", text) \
                and thresholds \
                and re.search(r"\b(?:cutout|cut\s*off|cutoff|off)\b", text)
            if (polarity and not combined_fuel_cut) or not cut_words.search(text):
                continue
            if not thresholds:
                return pending_spool
            return float(thresholds[-1])
        if engine is not None:
            # Several cards detail the first engine fully and then say only
            # "second engine: repeat"; the symmetric procedure still owns
            # the later engine even though its number is not repeated.
            return self._engine_start_card_threshold(None, positive)
        return 0.0

    def _engine_start_motoring_requirement(self, engine: int) -> tuple[float, float]:
        """(spool percent, seconds) an explicit motoring line requires."""
        runner = getattr(getattr(self, "crew", None), "checklists", None)
        book = getattr(runner, "book", None)
        try:
            cards = book.for_rules(getattr(runner, "rules", "vfr")) if book is not None else {}
            card = cards.get("engine_start") if isinstance(cards, dict) else None
        except Exception:
            card = None
        for item in getattr(card, "items", ()) or ():
            try:
                text = (item.challenge_in("en") + " " + item.response_in("en")).lower()
            except Exception:
                text = (str(getattr(item, "challenge", "")) + " "
                        + str(getattr(item, "response", ""))).lower()
            if "motoring" not in text:
                continue
            side = engine_number_from_text(text)
            if side is not None and engine is not None and side != engine:
                continue
            percent = 0.0
            parser = getattr(self, "_percent_thresholds", None)
            if callable(parser):
                try:
                    values = list(parser(text))
                except Exception:
                    values = []
                percent = float(values[0]) if values else 0.0
            seconds = re.search(r"(\d+(?:\.\d+)?)\s*(?:seconds?|secs?\b)", text)
            return percent, float(seconds.group(1)) if seconds else 0.0
        if engine is not None:
            return self._engine_start_motoring_requirement(None)
        return 0.0, 0.0

    def _engine_start_order(self, count: int, descending: bool = False):
        """Engine start order, led by the type card when it names one."""
        preferred = 0
        runner = getattr(getattr(self, "crew", None), "checklists", None)
        book = getattr(runner, "book", None)
        card = None
        if book is not None:
            try:
                cards = book.for_rules(getattr(runner, "rules", "vfr"))
                card = cards.get("engine_start") if isinstance(cards, dict) else None
            except Exception:
                card = None
        for item in getattr(card, "items", ()) or ():
            try:
                side = self._item_engine(item)
            except Exception:
                side = None
            if side in range(1, count + 1):
                preferred = side
                break
        rest = list(range(1, count + 1))
        if preferred:
            rest.remove(preferred)
            rest.sort(reverse=descending)
            return [preferred] + rest
        return list(range(count, 0, -1) if descending else range(1, count + 1))

    def _start_piston_procedural(self, state, count: int) -> bool:
        """Prime, crank, enrich and release a piston engine in order."""
        d = self.director
        source = str(getattr(state, "source", "") or "").lower()
        now = time.monotonic()
        order = self._engine_start_order(count)
        engine = self._procedural_start_engine(state, "piston", order)
        if not engine:
            return False
        proc = self._start_procedure("piston", engine)
        if proc.get("failed") or self._starter_resting(proc, now):
            return True
        stage = proc.get("stage", "prepare")
        elapsed = now - float(proc.get("at", now) or now)
        self._engine_lever_write(
            d, "FUEL TANK SELECTOR", engine, 1.0)
        self._prop_levers()
        if stage == "prepare":
            # C172-style cold start: avionics protected while the starter
            # loads the bus, throttle cracked, mixture initially idle
            # cut-off, then a short pump-on prime. On types without a
            # pump/primer the writes are inert but the order remains the
            # published one.
            d.avionics(False)
            d.throttle(0.25)
            self._crank_throttle_cracked = True
            self._engine_lever_write(
                d, "GENERAL ENG MIXTURE LEVER POSITION", engine, 0.0)
            self._engine_lever_write(
                d, "GENERAL ENG FUEL PUMP SWITCH", engine, 1.0)
            if elapsed >= 0.5 and self._engine_start_waits_for_line(
                    "mixture", "prime", engine=engine, positive=True):
                proc["stage"] = "prime"
                proc["at"] = now
            return True
        if stage == "prime":
            self._engine_lever_write(
                d, "GENERAL ENG FUEL PUMP SWITCH", engine, 1.0)
            self._engine_lever_write(
                d, "GENERAL ENG MIXTURE LEVER POSITION", engine, 100.0)
            if elapsed >= 3.0:
                self._engine_lever_write(
                    d, "GENERAL ENG MIXTURE LEVER POSITION", engine, 0.0)
                self._engine_lever_write(
                    d, "GENERAL ENG FUEL PUMP SWITCH", engine, 0.0)
                proc["stage"] = "crank_ready"
                proc["at"] = now
            return True
        if stage == "crank_ready":
            self._engine_lever_write(
                d, "GENERAL ENG MIXTURE LEVER POSITION", engine, 0.0)
            self._engine_lever_write(
                d, "GENERAL ENG FUEL PUMP SWITCH", engine, 0.0)
            if elapsed >= 0.5 and self._engine_start_waits_for_line(
                    "ignition", "starter", "magneto", "start switch",
                    engine=engine, positive=True):
                proc["stage"] = "crank"
                proc["at"] = now
            return True
        if stage == "crank":
            self._engine_lever_write(
                d, "GENERAL ENG FUEL PUMP SWITCH", engine, 0.0)
            d.throttle(0.25)
            self._crank_throttle_cracked = True
            if source == "simconnect":
                with contextlib.suppress(Exception):
                    d.send(f"MAGNETO{engine}_START".encode(), 0)
            else:
                d.write(f"IGNITION KEY:{engine}", 4.0)
            d.starter(True, engine)
            rpm = self._engine_measure(state, engine, "rpm") or 0.0
            if self._engine_combustion(state, engine) is True or rpm > 300.0:
                proc["stage"] = "enrich"
                proc["at"] = now
            elif elapsed >= 15.0:
                if source != "simconnect":
                    d.write(f"IGNITION KEY:{engine}", 3.0)
                d.starter(False, engine)
                self._begin_start_rest(proc, now)
            return True
        if stage == "enrich":
            # Smoothly means staged here rather than one instantaneous write.
            self._engine_lever_write(
                d, "GENERAL ENG MIXTURE LEVER POSITION", engine,
                50.0 if elapsed < 0.5 else 100.0)
            if source == "simconnect":
                with contextlib.suppress(Exception):
                    d.send(f"MAGNETO{engine}_BOTH".encode(), 0)
            else:
                d.write(f"IGNITION KEY:{engine}", 3.0)
            d.starter(False, engine)
            if elapsed >= 1.0:
                d.avionics(True)
            if elapsed >= 3.0:
                self._finish_start_engine(proc)
            return True
        return True

    def _start_turboprop_procedural(self, state, count: int) -> bool:
        """Crank on the starter, then introduce fuel at the published Ng."""
        d = self.director
        now = time.monotonic()
        order = self._engine_start_order(count, descending=count > 1)
        engine = self._procedural_start_engine(state, "turboprop", order)
        if not engine:
            return False
        proc = self._start_procedure("turboprop", engine)
        if proc.get("failed") or self._starter_resting(proc, now):
            return True
        stage = proc.get("stage", "prepare")
        elapsed = now - float(proc.get("at", now) or now)
        n1 = self._engine_turbine_pct(state, engine, "n1")
        if stage == "prepare":
            d.avionics(False)
            d.throttle(0.0)
            d.prop(1.0)
            self._engine_lever_write(
                d, "TURB ENG CONDITION LEVER POSITION", engine, 0.0,
                unit="Enum")
            self._engine_lever_write(
                d, "TURB ENG IGNITION SWITCH", engine, 0.0)
            if elapsed >= 1.0 and self._engine_start_waits_for_line(
                    "starter", "start switch", "engine start", "engine master",
                    engine=engine, positive=True):
                proc["stage"] = "crank"
                proc["at"] = now
            return True
        if stage == "crank":
            self._engine_lever_write(
                d, "TURB ENG IGNITION SWITCH", engine, 1.0)
            d.starter(True, engine)
            fuel_pct = self._engine_start_card_threshold(engine, positive=True) or 12.0
            if n1 >= fuel_pct and self._engine_start_waits_for_line(
                    "condition lever", "fuel control", "fuel lever",
                    "fuel flow", "throttle_fuel",
                    engine=engine, positive=True):
                # King Air procedure: condition lever to low idle only
                # after the turbine is motoring at roughly twelve percent.
                self._engine_lever_write(
                    d, "TURB ENG CONDITION LEVER POSITION", engine, 1.0,
                    unit="Enum")
                proc["stage"] = "lightoff"
                proc["at"] = now
            elif elapsed >= 20.0:
                d.starter(False, engine)
                self._begin_start_rest(proc, now)
            return True
        if stage == "lightoff":
            self._engine_lever_write(
                d, "TURB ENG CONDITION LEVER POSITION", engine, 1.0,
                unit="Enum")
            if self._engine_combustion(state, engine) is True or n1 >= 40.0:
                proc["stage"] = "stabilize"
                proc["at"] = now
            elif elapsed >= 20.0:
                d.starter(False, engine)
                self._begin_start_rest(proc, now)
            return True
        if stage == "stabilize":
            cut_pct = self._engine_start_card_threshold(engine, positive=False) or 50.0
            cut_ready = (n1 >= cut_pct or elapsed >= 20.0) \
                and self._engine_start_waits_for_line(
                    "ignition", "ign", "starter", "start switch",
                    engine=engine, positive=False)
            if cut_ready:
                d.starter(False, engine)
                self._engine_lever_write(
                    d, "TURB ENG IGNITION SWITCH", engine, 0.0)
            self._engine_lever_write(
                d, "TURB ENG CONDITION LEVER POSITION", engine, 1.0,
                unit="Enum")
            if elapsed >= 1.0:
                d.avionics(True)
            if elapsed >= 4.0 and cut_ready:
                self._finish_start_engine(proc)
            return True
        return True

    @staticmethod
    def _jet_start_profile(state) -> tuple[float, float]:
        """(fuel-introduction N2, starter-cut N2) for the airframe.

        Airbus/FADEC types introduce fuel with the engine master at the
        start of the automatic sequence (zero here), the BAE 146/Avro RJ
        procedure calls for fuel at ten percent N2, and the 737NG procedure
        calls for the start lever at twenty-five percent N2 with the start
        switch off at fifty-six. Other jets use the common twenty/forty
        motoring profile rather than the old all-engines autostart.
        """
        code = str(getattr(state, "type_code", "") or "").upper()
        title = str(getattr(state, "title", "") or "").lower()
        if code.startswith(("A3", "A2")) or "airbus" in title \
                or "toliss" in title or "inibuilds" in title:
            return 0.0, 50.0
        if code.startswith(("B46", "RJ")) or "bae 146" in title \
                or "avro" in title:
            return 10.0, 45.0
        if code.startswith(("B73", "B38", "B39")) or "737" in title:
            return 25.0, 56.0
        if code.startswith(("B744", "B747", "B748")) or "747" in title:
            # The Laminar 747 script opens the pneumatic start valve and
            # cuts the starter/switch at 50% N2.
            return 20.0, 50.0
        if code.startswith("SF50") or "vision sf50" in title \
                or "vision jet" in title:
            # The stock SF50 XLua sequence keeps the starter until 54% N2
            # and only then turns its continuous igniter off.
            return 20.0, 54.0
        if code.startswith(("CL", "BD")) or "challenger" in title \
                or "global" in title:
            return 0.0, 45.0
        return 20.0, 40.0

    def _start_jet_procedural(self, state, count: int) -> bool:
        """Motor, introduce fuel at N2, light off, then cut the starter."""
        d = self.director
        now = time.monotonic()
        engine = 0
        # Airbus and Challenger cards start the right side first; the
        # X-Plane 737 reference numbers engine one first. Treat the type's
        # published order as part of the procedure rather than using one
        # transport-jet habit for every airframe.
        code = str(getattr(state, "type_code", "") or "").upper()
        title = str(getattr(state, "title", "") or "").lower()
        ascending = code.startswith(("B73", "B38", "B39")) or "737" in title
        order = self._engine_start_order(count, descending=not ascending)
        engine = self._procedural_start_engine(state, "jet", order)
        if not engine:
            return False
        proc = self._start_procedure("jet", engine)
        if proc.get("failed") or self._starter_resting(
                proc, now, crank_s=30.0, rest_s=30.0):
            return True
        stage = proc.get("stage", "prepare")
        elapsed = now - float(proc.get("at", now) or now)
        n1 = self._engine_turbine_pct(state, engine, "n1")
        n2 = self._engine_turbine_pct(state, engine, "n2")
        motoring = max(n2, n1 * 0.8)
        fuel_at, starter_cut = self._jet_start_profile(state)
        fuel_at = self._engine_start_card_threshold(engine, positive=True) or fuel_at
        starter_cut = self._engine_start_card_threshold(engine, positive=False) or starter_cut
        if stage == "prepare":
            d.throttle(0.0)
            self._engine_lever_write(
                d, "GENERAL ENG MIXTURE LEVER POSITION", engine, 0.0)
            self._engine_lever_write(
                d, "TURB ENG IGNITION SWITCH", engine, 0.0)
            if elapsed >= 1.0 and self._engine_start_waits_for_line(
                    "starter", "start switch", "engine start", "engine master",
                    engine=engine, positive=True):
                proc["stage"] = "motor"
                proc["at"] = now
            return True
        if stage == "motor":
            self._engine_lever_write(
                d, "TURB ENG IGNITION SWITCH", engine, 1.0)
            d.starter(True, engine)
            motor_pct, motor_seconds = self._engine_start_motoring_requirement(engine)
            if motor_pct and motoring >= motor_pct and not proc.get("motor_ready_at"):
                proc["motor_ready_at"] = now
            motoring_done = not motor_seconds or (
                proc.get("motor_ready_at")
                and now - float(proc.get("motor_ready_at")) >= motor_seconds)
            if (fuel_at <= 0.0 or motoring >= fuel_at) \
                    and motoring_done \
                    and self._engine_start_waits_for_line(
                        "start lever", "fuel control", "fuel lever",
                        "engine master", "hp cock", "thrust lever",
                        "fuel flow", "throttle_fuel",
                        engine=engine, positive=True):
                # Airbus/FADEC types take the master lever at the start of
                # the automatic sequence; the BAE 146/Avro RJ introduces
                # fuel at ten percent N2 and the 737NG at twenty-five.
                self._engine_lever_write(
                    d, "GENERAL ENG MIXTURE LEVER POSITION", engine, 100.0)
                self._engine_lever_write(
                    d, "GENERAL ENG FUEL VALVE", engine, 1.0)
                proc["stage"] = "lightoff"
                proc["at"] = now
            elif elapsed >= 30.0:
                d.starter(False, engine)
                self._begin_start_rest(proc, now)
            return True
        if stage == "lightoff":
            self._engine_lever_write(
                d, "GENERAL ENG MIXTURE LEVER POSITION", engine, 100.0)
            self._engine_lever_write(
                d, "GENERAL ENG FUEL VALVE", engine, 1.0)
            if self._engine_combustion(state, engine) is True or n1 >= 40.0:
                proc["stage"] = "stabilize"
                proc["at"] = now
            elif elapsed >= 30.0:
                d.starter(False, engine)
                self._begin_start_rest(proc, now)
            return True
        if stage == "stabilize":
            spool = max(n2, n1)
            cut_ready = (spool >= starter_cut or elapsed >= 30.0) \
                and self._engine_start_waits_for_line(
                    "start switch", "ignition", "starter",
                    engine=engine, positive=False)
            if cut_ready:
                d.starter(False, engine)
            if cut_ready:
                self._engine_lever_write(
                    d, "TURB ENG IGNITION SWITCH", engine, 0.0)
            if elapsed >= 4.0 and cut_ready:
                self._finish_start_engine(proc)
            return True
        return True

    def _start_engines(self, state) -> None:
        """Start engines using fuel, ignition, and starter controls."""
        out, seen = self._engines_out(state)
        lit = seen - out
        if lit > int(getattr(self, "_crank_lit_count", 0) or 0):
            # Progress resets the episode: the attempt budget is per
            # engine, not per airframe -- otherwise a quad whose first
            # engine took three attempts would leave one attempt for
            # the remaining three.
            self.state.crank_attempts = 0
            self.state.crank_engaged = False
            self.state.crank_cycle_at = 0.0
        self._crank_lit_count = lit
        if seen and not out:
            # Running engines close any cranking episode wherever it
            # left off -- including the one a restart after a taxi-in
            # shutdown would otherwise inherit. They do not close an
            # active typed start procedure: combustion is light-off, and
            # the procedure still owns stabilization and the starter cut.
            self.state.crank_attempts = 0
            self.state.crank_engaged = False
            self.state.crank_cycle_at = 0.0
            if getattr(self, "_crank_throttle_cracked", False):
                # The crack the cranking wrote is start power, not
                # idle: left standing it creeps the aircraft against
                # its brakes while the tug is still being waited for.
                self.director.throttle(0.0)
                self._crank_throttle_cracked = False
            if not isinstance(getattr(self, "_engine_start_procedure", None), dict):
                self._engine_start_procedure = None
                return
        adapter = real_adapter(self.director)
        if adapter is not None and adapter.start_engines(state):
            return
        from .. import aircraft_class as ac
        from ..aircraft_catalog import profile_for

        if profile_for(
            icao=str(getattr(state, "type_code", "") or ""),
            title=str(getattr(state, "title", "") or ""),
            state=state,
        ).propulsion == "glider":
            return

        cls = getattr(self, "_aircraft_class", "")
        count = max(1, min(16, int(getattr(state, "engine_count", 0) or 1)))
        source = str(getattr(state, "source", "") or "").lower()
        d = self.director
        if cls in (ac.PISTON_SINGLE, ac.PISTON_TWIN) \
                and self._start_piston_procedural(state, count):
            return
        if cls in (ac.TURBOPROP_SINGLE, ac.TURBOPROP_TWIN) \
                and self._start_turboprop_procedural(state, count):
            return
        if cls in (ac.AIRLINER, ac.BUSINESS_JET) \
                and self._start_jet_procedural(state, count):
            return
        # Ensure fuel pumps and magnetos/ignition are energized directly rather than
        # relying exclusively on async checklists when immersion is disabled.
        for idx in range(1, count + 1):
            d.write(f"GENERAL ENG FUEL PUMP SWITCH:{idx}", 1.0)
            # The selector is crew plumbing the checklists are too
            # fragile to trust with the start: left closed there is no
            # fuel flow at all, which is exactly what an entire
            # validation campaign cranked against. In X-Plane the
            # write becomes the panel command that opens the lever;
            # the click is absorbed once open, so repeating it every
            # pass here is safe.
            d.write(f"FUEL TANK SELECTOR:{idx}", 1.0)
        if cls in (ac.PISTON_SINGLE, ac.PISTON_TWIN):
            self._prop_levers()
            for idx in range(1, count + 1):
                if source != "simconnect":
                    d.write(f"IGNITION KEY:{idx}", 3.0)
                d.write(f"RECIP ENG LEFT MAGNETO:{idx}", 1.0)
                d.write(f"RECIP ENG RIGHT MAGNETO:{idx}", 1.0)
        elif cls in (ac.TURBOPROP_SINGLE, ac.TURBOPROP_TWIN):
            # Low idle (detent 1.0; 2.0 is high idle) while cranking.
            d.prop(1.0)
            d.condition(1.0)
            for idx in range(1, count + 1):
                d.write(f"TURB ENG IGNITION SWITCH:{idx}", 1.0)
        else:
            self._prop_levers()
        # A starter is a two-hundred-amp load with a duty cycle, not a
        # switch to be left on: held continuously it flattens the ship
        # battery in minutes, the bus collapses under it, the cranking
        # slows below what combustion needs, and the spiral is
        # self-sealing -- the live X-Plane Baron cranked a fresh battery
        # to zero volts across two aircraft reloads without ever firing.
        # A pilot cranks for a counted number of seconds, then rests the
        # starter for twice that while the battery surface charge
        # recovers and the starter cools -- and after a few such cycles
        # stops and finds out why, rather than cranking the aircraft
        # dead. The alternator of any engine that does light breaks the
        # cycle for the rest, so only the cranking itself is rationed.
        import time as _time
        now = _time.monotonic()
        cycle_at = float(getattr(self.state, "crank_cycle_at", 0.0) or 0.0)
        engaged = bool(getattr(self.state, "crank_engaged", False))
        attempts = int(getattr(self.state, "crank_attempts", 0) or 0)
        if not engaged and not attempts:
            # The first attempt begins at once; the first rest never
            # gates it. The autostart event is re-armed with the
            # episode: an episode that ended before its first rest
            # never cleared the flag, and a chained flight's cold
            # cockpit would otherwise crank without the sequence.
            engaged = True
            self.state.crank_engaged = True
            self.state.crank_cycle_at = now
            self.state.crank_attempts = 1
            self._crank_event_sent = False
        elif engaged and now - cycle_at >= 12.0:
            d.all_starters(False)
            self.state.crank_engaged = False
            self.state.crank_cycle_at = now
            self._crank_event_sent = False
            engaged = False
        elif not engaged and now - cycle_at >= 24.0:
            if attempts >= 4:
                # Four honest attempts is a diagnosis, not a start: the
                # battery is protected by stopping here, and the crew
                # says so rather than cranking the ship flat.
                self._phase_overdue(
                    "start", now - self.state.engines_started_at,
                    1.0,
                    "Engines will not start after several attempts; "
                    "starter rested to save the battery")
                return
            engaged = True
            self.state.crank_engaged = True
            self.state.crank_cycle_at = now
            self.state.crank_attempts = attempts + 1
        if not engaged:
            return
        # Crank with the throttle cracked open: a fuel-injected engine
        # does not fire on a fully closed throttle, and every pass
        # that holds the aircraft stationary otherwise stomps the
        # lever to zero. Written here too, because caller ordering
        # decides which write the frame keeps.
        if not (hasattr(self, "_on_water") and self._on_water(state)):
            d.throttle(0.25)
            self._crank_throttle_cracked = True
        # Twins and 3+ engine non-jet aircraft start one engine at a time
        # so starters do not split battery current across multiple engines.
        sequential = count > 1 and (
            cls in (ac.PISTON_TWIN, ac.TURBOPROP_TWIN)
            or (count >= 3 and cls not in (ac.AIRLINER, ac.BUSINESS_JET))
        )
        if out >= seen:
            # The autostart event is a sequence, not a state: fired
            # once at the top of the window it runs the crank the
            # window then protects, where firing it every pass would
            # restart the sequence against itself. The starter writes
            # below it are the renewal the simulators that expire them
            # actually hold the crank with.
            autostart = not sequential
            if autostart and not getattr(self, "_crank_event_sent", False):
                self._send_event(b"ENGINE_AUTO_START", 1)
                self._crank_event_sent = True
            if autostart:
                d.all_starters(True)
            # A light twin is started one engine at a time, never both
            # at once -- and never through the autostart event, which is
            # itself an all-engines sequence: two starters on one
            # battery split the current and each engine cranks at half
            # speed -- the live Baron turned both at 30-40 RPM, below
            # combustion speed, until the duty cycle gave up. The
            # individual branch below cranks the first unlit engine
            # only, so falling through to it is the whole fix.
        if out < seen or sequential:
            # Start the first unlit engine individually via write + starters
            # (never re-firing ENGINE_AUTO_START or extra toggle events over lit engines).
            cranked = False
            for idx in range(1, count + 1):
                running = (
                    getattr(state, "engines_running", None)
                    if idx == 1 else getattr(state, f"eng{idx}_combustion", None)
                )
                if running is False:
                    d.starter(True, idx)
                    cranked = True
                    break
            if not cranked and sequential and seen == 0:
                d.starter(True, 1)
            # No all-engines starter here: the one write above is the
            # whole point of the branch. A blanket engagement cranks
            # the starter of the engine already running against its own
            # combustion -- the grind a pilot is trained never to make
            # -- every renewing pass, exactly when the twin's second
            # engine is the slow one.


    def _pushback_skippable(self) -> bool:
        """Whether this aeroplane can leave the stand under its own power
        when no tug ever answers: a light single or twin (or SF50 VLJ) on a
        ramp taxis straight out, where an airliner nose-in at a gate cannot."""
        from .. import aircraft_class as ac
        tcode = str(getattr(getattr(self, "state", None), "aircraft_type", "") or "").upper()
        if tcode == "SF50":
            return True
        return getattr(self, "_aircraft_class", "airliner") in (
            ac.PISTON_SINGLE, ac.PISTON_TWIN, ac.TURBOPROP_SINGLE,
            ac.HELICOPTER)

    def _pushback_tailwheel(self, state) -> bool:
        """Whether the tug is handling a conventional-gear aeroplane.

        MSFS's guided tug heading models the tug on a nosewheel: pushed
        backwards from the nose, pointing left of the nose swings it right.
        A taildragger has no nosewheel and its tailwheel/tow geometry is
        not that model, so the conservative policy is a straight push (no
        directional tug heading) rather than steering it with the wrong
        sign or pivot.
        """
        if state is None:
            return False
        from .. import tailwheel
        return tailwheel.is_tailwheel(state)

    def _powerout_possible(self, state) -> bool:
        """Whether a light aeroplane can drive forward out of this stand.

        Most GA tie-downs and ramp marks are not airliner gates: nobody
        calls a tug for a Cirrus whose first taxiway node is already in
        front of it. X-Plane's own push commands are explicitly airliner
        pushbacks, so waiting for that service at such a stand waits on
        equipment the operation never had. The graph, not the mere
        aircraft class, makes the decision: the stand must be a ramp or
        tie-down, and its first taxi node must lie within the forward
        quarter-sphere the pilot can turn into while rolling out. A
        nose-in mark, a gate, or a missing layout still uses the tug
        path.
        """
        if hasattr(self, "_on_water") and self._on_water(state):
            return True
        if not self._pushback_skippable():
            return False
        lat = getattr(state, "latitude", None)
        lon = getattr(state, "longitude", None)
        heading = getattr(state, "heading_true", None)
        if lat is None or lon is None or heading is None:
            return False
        airport = (getattr(self.session, "departure", None)
                   or self._get_current_airport())
        runway = getattr(self.session, "departure_runway", "") or ""
        brain = getattr(self, "brain", None)
        ask = getattr(brain, "ground_layout", None)
        if airport is None or self.navdb is None or not callable(ask):
            return False
        try:
            from ...navdata.build import bearing_deg
            from .. import taxi as taxiplan
            layout = ask(airport.ident)
            if layout is None:
                return False
            x, z = layout.to_xy(float(lat), float(lon))
            stand = taxiplan.stand_under(layout, x, z)
            if stand is None or stand.gate:
                return False
            points = []
            if runway:
                lines = taxiplan.runway_lines(
                    layout, self.navdb.runways(airport.ident))
                plan, why = taxiplan.plan_departure(
                    layout, float(lat), float(lon), runway, lines)
                points = list(getattr(plan, "points", ()) or ())
                if plan is None or len(points) < 2:
                    return False
            else:
                # A VFR departure has often not been told its runway when
                # the engines come on: the clearance is a departure out of
                # the zone, not "runway 15". Power-out is a property of the
                # stand, not of that runway, so use the stand's own first
                # taxi link.
                edges = layout.edges.get(("k", stand.index), ())
                for node, _length, is_runway, _name in edges:
                    if is_runway or node not in layout.xy:
                        continue
                    nlat, nlon = layout.to_latlon(*layout.xy[node])
                    points = [(float(lat), float(lon)), (nlat, nlon)]
                    break
                if len(points) < 2:
                    return False
            bearing = bearing_deg(float(lat), float(lon),
                                  points[1][0], points[1][1])
            turn = abs(((bearing - float(heading) + 540.0) % 360.0)
                       - 180.0)
            # A free-castering light aeroplane can power out through a
            # much tighter turn than a steerable gear can make without
            # dragging the nosewheel: the inside brake pivots it in its
            # own length. Salzburg's ramp 1 puts the first taxi node
            # about 135 degrees off the SR22's nose, and that is still
            # an ordinary GA power-out on an open apron, not an airliner
            # tug job. A steerable aeroplane keeps the forward-quarter
            # rule: without the castering pivot a turn that large is as
            # likely to be a nose-in mark as a way out.
            from .. import tailwheel
            limit = (150.0 if (tailwheel.is_castoring(state)
                               or tailwheel.is_tailwheel(state)) else 75.0)
            return turn <= limit
        except Exception:
            log.debug("could not decide a power-out departure", exc_info=True)
            return False

    def _plan_pushback(self, state) -> None:
        """Brief the push from the taxiway geometry before the tug is called.

        Real crews are given -- or agree -- how the push ends: facing which
        way, and roughly where the tug lets go. The departure taxi route is
        not issued yet, but the same airport graph and departure runway are
        enough to plan the first taxi leg. The first point beyond the stand
        is the release point; the next leg is the nose direction. Without a
        usable graph there is no honest direction to invent: the push stays
        straight and ends on distance clear of the stand, not on a clock.
        """
        s = self.state
        if s.push_end_lat or s.push_end_lon or s.push_target_heading >= 0.0:
            return
        lat = getattr(state, "latitude", None)
        lon = getattr(state, "longitude", None)
        heading = getattr(state, "heading_true", None)
        if lat is None or lon is None:
            return
        tailwheel_plan = self._pushback_tailwheel(state)
        s.push_start_lat = float(lat)
        s.push_start_lon = float(lon)
        s.push_direction = "straight"
        s.push_target_heading = -1.0
        # A safe push length where no stand geometry exists: enough for a
        # light aeroplane to be wholly off the parking mark, and for an
        # airliner gate to be clear of the stand box. It is a physical
        # distance, unlike the old fixed thirty-second shove.
        s.push_distance_m = 22.0 if self._pushback_skippable() else 45.0
        airport = (getattr(self.session, "departure", None)
                   or self._get_current_airport())
        runway = getattr(self.session, "departure_runway", "") or ""
        brain = getattr(self, "brain", None)
        if airport is not None and not runway and brain is not None:
            # At an uncontrolled or advisory field nobody has issued the
            # departure runway yet, but the crew still briefs the push for
            # the runway it expects to use. Use the field's one runway-in-use
            # answer rather than inventing a second wind calculation here.
            try:
                weather_for = getattr(brain, "weather_for", None)
                decide = getattr(brain, "_departure_runway", None)
                weather = weather_for(airport.ident) if callable(weather_for) else None
                if callable(decide):
                    runway = decide(airport, weather)
            except Exception:
                log.debug("could not choose a runway for the pushback brief",
                          exc_info=True)
        ask = getattr(brain, "ground_layout", None)
        if airport is None or not runway or self.navdb is None \
                or not callable(ask):
            return
        try:
            from ...navdata.build import bearing_deg, haversine_nm
            from .. import taxi as taxiplan
            layout = ask(airport.ident)
            if layout is None:
                return
            lines = taxiplan.runway_lines(
                layout, self.navdb.runways(airport.ident))
            plan, _why = taxiplan.plan_departure(
                layout, float(lat), float(lon), runway, lines)
            points = list(getattr(plan, "points", ()) or ())
            if plan is None or len(points) < 2:
                self.session.pushback_direction = "straight"
                self.session.pushback_target_heading = -1.0
                return
            end_lat, end_lon = points[1]
            # When not parked on a marked stand, points[1] ahead of the nose
            # indicates a pull-through/ramp rather than a nose-in gate.
            if (getattr(plan, "stand", None) is None and heading is not None):
                brg = bearing_deg(float(lat), float(lon), end_lat, end_lon)
                diff = abs(((brg - float(heading) + 540.0) % 360.0) - 180.0)
                if diff <= 75.0:
                    s.push_direction = "straight"
                    s.push_target_heading = float(heading) % 360.0
                    self.session.pushback_direction = "straight"
                    self.session.pushback_target_heading = s.push_target_heading
                    return
            s.push_end_lat = float(end_lat)
            s.push_end_lon = float(end_lon)
            s.push_distance_m = max(
                12.0,
                haversine_nm(float(lat), float(lon), end_lat, end_lon)
                * 1852.0)
            if len(points) >= 3:
                target = bearing_deg(end_lat, end_lon,
                                     points[2][0], points[2][1])
            elif heading is not None:
                target = float(heading)
            else:
                return
            s.push_target_heading = float(target) % 360.0
            if heading is None:
                return
            turn = ((s.push_target_heading - float(heading) + 540.0)
                    % 360.0) - 180.0
            if tailwheel_plan:
                # Stock guided-tug steering assumes a nosewheel pivot;
                # a taildragger is pushed straight rather than steered
                # through a geometry/sign it does not share.
                s.push_direction = "straight"
            elif turn >= 20.0:
                s.push_direction = "nose_right"
            elif turn <= -20.0:
                s.push_direction = "nose_left"
            # The controller/ramp path and the FO's own fallback both read
            # the same brief: an approval that calls the tug cannot lose
            # the direction merely because the radio, not the FO, started it.
            self.session.pushback_direction = s.push_direction
            self.session.pushback_target_heading = s.push_target_heading
        except Exception:
            log.debug("could not plan the pushback direction", exc_info=True)

    def _pushback_complete(self, state) -> bool:
        """Whether the tug has reached the briefed release point.

        Completion is positional and directional, never elapsed time. Where
        the graph named a release point, arriving inside a few metres of it
        completes the push; where it did not, the planned stand-clear
        distance is the release. The distance overshoot bound is only a
        geometry fallback for a curved tug path whose endpoint estimate was
        poor -- the aeroplane is never let go merely because seconds passed.
        """
        s = self.state
        lat = getattr(state, "latitude", None)
        lon = getattr(state, "longitude", None)
        if (lat is None or lon is None or s.push_start_lat is None
                or (s.push_start_lat == 0.0 and s.push_start_lon == 0.0)):
            return False
        try:
            from ...navdata.build import haversine_nm
            travelled = haversine_nm(s.push_start_lat, s.push_start_lon,
                                     float(lat), float(lon)) * 1852.0
            planned = max(12.0, float(s.push_distance_m or 0.0))
            if s.push_end_lat or s.push_end_lon:
                remaining = haversine_nm(float(lat), float(lon),
                                         s.push_end_lat, s.push_end_lon) * 1852.0
                there = remaining <= 10.0 or travelled >= planned
            else:
                there = travelled >= planned
            if not there:
                return False
            # The release is both where and facing the way the crew briefed.
            # A push at the point but still swinging keeps turning; one whose
            # tug path cannot quite make the briefed heading is still let go
            # after a modest geometric overshoot rather than held forever.
            heading = getattr(state, "heading_true", None)
            if s.push_direction in ("nose_left", "nose_right") \
                    and s.push_target_heading >= 0.0 and heading is not None:
                error = abs(((s.push_target_heading - float(heading) + 540.0)
                            % 360.0) - 180.0)
                return error <= 35.0 or (error <= 60.0 and travelled >= planned * 1.35)
            return True
        except Exception:
            log.debug("could not measure pushback completion", exc_info=True)
            return False

    def _request_pushback(self, state=None) -> None:
        """Request pushback through the ramp, then the simulator's own tug."""
        if state is not None:
            self._plan_pushback(state)
        direction = self.state.push_direction
        heading = (self.state.push_target_heading
                   if self.state.push_target_heading >= 0.0 else None)
        probe = state if state is not None else getattr(self, "_last_state", None)
        if probe is not None and self._pushback_tailwheel(probe):
            direction = "straight"
            heading = None
        # The tug cannot move the aeroplane with the parking brake set,
        # but a tug still on its way is no reason to release it: the brake
        # that held the start holds the wait too, and comes off only once
        # the tug is attached -- an idling aeroplane creeps without it.
        # The brake goes back on again after the push has stopped.
        ground = getattr(self.brain, "ground", None)
        if ground is not None:
            try:
                try:
                    said = ground.start_pushback(
                        direction=direction, heading=heading)
                except TypeError:
                    said = ground.start_pushback()
            except Exception as e:
                log.debug("ramp pushback request failed: %s", e)
            else:
                if said:
                    log.info("autonomous pushback: %s", said)
                    self._emit("info", said, "autonomous.pushback")
                    return
        if self.sim is not None and getattr(self.sim, "connected", False):
            try:
                start = self.sim.pushback
                try:
                    started = start(direction=direction, heading=heading)
                except TypeError:
                    started = start()
                if started:
                    log.info("autonomous pushback: simulator tug %s",
                             direction)
                return
            except Exception as e:
                log.debug("simulator pushback failed: %s", e)
        # Only native simulator pushback remains; no made-up fallback.

    def _request_clearance_via_fo(self) -> bool:
        """The clearance or the release the flight's rules need, asked
        for through the first officer. True when the call went out on
        the frequency; a refused one is asked again."""
        return self._fo_say("clearance" if self.session.ifr else "vfr")

    def _engage_climb(self, state) -> None:
        """The climb's guidance, once the initial climb is flown."""
        now = time.monotonic()
        target = self._altitude_target(state)
        assigned_hdg = self.session.assigned_heading
        speed = self._speed_target(state)
        ap_on = bool(getattr(state, "autopilot", False))
        self.state.ap_wanted = True
        self.state.ap_requested_at = now
        self.state.ap_engaged_seen = ap_on
        self.state.ap_fallback_active = False
        self.state.ap_retry_count = 0
        self.state.ap_dropout_since = 0.0
        climb_fpm = float(getattr(self.performance, "climb_fpm", 0.0) or 1500.0)
        if (not getattr(self.state, "vs_bug_at", 0.0)
                or float(getattr(self.state, "vs_bug_cmd", 0.0) or 0.0) <= 0.0):
            vs_now = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
            seed_vs = (max(200.0, min(climb_fpm, vs_now))
                       if vs_now > 0.0 else climb_fpm)
            self.state.vs_bug_cmd = seed_vs
            self.state.vs_bug_at = now
        if self._ap_mode == "managed":
            d = self.director
            d.autopilot(True)
            self.state.ap_master = ap_on
            if assigned_hdg is not None:
                self.state.ap_hdg_mode = bool(d.heading(assigned_hdg))
            else:
                own = self._route_lateral(state)
                runway_hdg = float(getattr(self.state, "runway_heading", 0.0)
                                   or 0.0)
                if runway_hdg > 0.0 and getattr(
                        self.session, "runway_heading", False):
                    # The tower's "fly runway heading" is the lateral
                    # clearance until departure explicitly turns the
                    # flight on course; the first AP bug must not be the
                    # FO's own shortcut toward the route.
                    own = (self._magnetic(runway_hdg, state)
                           if getattr(state, "has_position", False)
                           else runway_hdg)
                if own >= 0.0:
                    self.state.ap_hdg_mode = bool(d.heading(own))
            d.speed(speed)
            eng_type = int(getattr(state, "engine_type", -1) if getattr(state, "engine_type", None) is not None else -1)
            has_at = (eng_type == 1 or bool(getattr(state, "autothrottle", False))
                      or (eng_type not in (0, 2, 3, 4, 5) and float(getattr(self.performance, "cruise_kt", 0.0) or 0.0) >= 280.0))
            if has_at and not getattr(self, "_at_distrusted", False):
                d.airspeed_hold(True)
                if not getattr(state, "autothrottle", False):
                    d.autothrottle_arm()
            if target:
                d.altitude(target)
            if getattr(self.sim, "flc_pitch_only", False) is True:
                # X-Plane's level-change is a pitch-for-speed mode, not a
                # vertical path hold. Leaving the first seconds after
                # engagement to it hands the aeroplane a mode probe while
                # the stick has already been centred -- the shallow or
                # negative climb seen at liftoff. Clear ALT hold first
                # so pitch_sync does not cancel vertical_speed_pre_sel,
                # then engage VS with the bumplessly seeded target.
                d.alt_hold(False)
                self.state.ap_alt_mode = False
                vs_cmd = float(self.state.vs_bug_cmd or climb_fpm)
                d.vertical_speed(vs_cmd)
                self.state.ap_vs_mode = bool(d.vs_hold(True))
                if target:
                    # The takeoff engagement path bypasses the shared
                    # vertical-mode writer; capture still has to be armed
                    # while VS owns the pitch or the first clearance level
                    # is flown straight through.
                    d.altitude_arm()
            else:
                d.level_change(True)
            self._manage_throttle(state, speed)
        else:
            lateral = assigned_hdg
            if lateral is None:
                lateral = self._route_lateral(state)
                runway_hdg = float(getattr(self.state, "runway_heading", 0.0)
                                   or 0.0)
                if runway_hdg > 0.0 and getattr(
                        self.session, "runway_heading", False):
                    lateral = self._magnetic(runway_hdg, state)
            self._apply_flight_director(
                state, altitude=target,
                vs_fpm=climb_fpm,
                heading=lateral,
                speed_kt=speed)

    def _level_off_at_cruise(self, state) -> None:
        """Level off at cruise altitude."""
        # FLCH off first, before the holds go on: the mode left engaged
        # past altitude capture keeps the levers at the climb/descent
        # extremes it was flying -- idle where it levelled off -- and
        # the speed decays toward the stall before the holds pull the
        # aeroplane out of it (the mode is for the level *change*; the
        # cruise belongs to ALT + SPD).
        self.director.level_change(False)
        # Release the rate mode before asserting the level hold. X-Plane's
        # vertical modes share one axis: the reverse order can cancel the
        # capture the same tick it was won.
        self.director.vs_hold(False)
        self.director.alt_hold(True)
        session = getattr(self, "session", None)
        assigned = getattr(session, "assigned_heading", None)
        if assigned is not None:
            # A heading vector is the lateral clearance: preserve it and
            # do not arm NAV or replace it with the route's own course.
            self.director.heading(assigned)
            self.state.ap_hdg_mode = True
            self.state.ap_nav_mode = False
        else:
            own = self._route_lateral(state)
            if own >= 0.0:
                self.director.heading(own)
                self.state.ap_hdg_mode = True
        eng_type = int(getattr(state, "engine_type", -1) if getattr(state, "engine_type", None) is not None else -1)
        has_at = (eng_type == 1 or bool(getattr(state, "autothrottle", False))
                  or (eng_type not in (0, 2, 3, 4, 5) and float(getattr(self.performance, "cruise_kt", 0.0) or 0.0) >= 280.0))
        self.director.speed(self._speed_target(state))
        at_on = bool(has_at and not getattr(self, "_at_distrusted", False))
        if at_on:
            self.director.airspeed_hold(True)
            if not getattr(state, "autothrottle", False):
                self.director.autothrottle_arm()
        self.state.ap_alt_mode = True
        self.state.ap_vs_mode = False
        self.state.ap_speed_mode = at_on
        self._flc_asked_at = 0.0

    def _shutdown_engines(self) -> None:
        """Shutdown engines cleanly across piston, turboprop, jet, and custom models."""
        d = self.director
        state = getattr(self, "_last_state", None)
        adapter = real_adapter(d)
        if adapter is not None:
            try:
                if adapter.shutdown_engines(state):
                    return
            except Exception:
                pass
        count = max(1, min(16, int(getattr(state, "engine_count", 0) or 1))) if state is not None else 2
        source = str(getattr(state, "source", "") or "").lower() if state is not None else ""
        d.throttle_cut()
        d.throttle_idle()
        d.mixture(0.0)
        d.condition(0.0)
        for idx in range(1, count + 1):
            # The cutoff is the procedure, not a whole-aircraft magic
            # shutdown event: fuel/condition/mixture first, then the
            # pumps and ignition sources in the type's electrical order.
            d.write(f"GENERAL ENG FUEL VALVE:{idx}", 0.0)
            d.write(f"GENERAL ENG FUEL PUMP SWITCH:{idx}", 0.0)
            if source != "simconnect":
                d.write(f"IGNITION KEY:{idx}", 0.0)
            d.write(f"RECIP ENG LEFT MAGNETO:{idx}", 0.0)
            d.write(f"RECIP ENG RIGHT MAGNETO:{idx}", 0.0)
            d.write(f"TURB ENG IGNITION SWITCH:{idx}", 0.0)

    def _send_event(self, event_name: bytes, value: int) -> bool:
        """Send a SimConnect event."""
        if not self.sim or not self.sim.connected:
            return False
        try:
            return self.sim._send(event_name, value)
        except Exception as e:
            warned = getattr(self, "_event_warned", None)
            if warned is None:
                warned = self._event_warned = set()
            if event_name not in warned:
                warned.add(event_name)
                log.warning("Failed to send event %s: %s", event_name, e,
                            exc_info=True)
            return False


