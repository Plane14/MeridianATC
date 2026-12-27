from __future__ import annotations

from ._shared import *
from ._shared import (
    _Pending,
)

_OUTBOUND_PHASES = frozenset({
    "preflight", "cleared", "pushback", "taxi_out", "holding_short",
    "lined_up", "takeoff", "departure",
})
_INBOUND_PHASES = frozenset({
    "enroute", "descent", "approach", "landing", "landed", "taxi_in",
    "parked",
})


def _crew_runway(session, state=None) -> str:
    """The runway the crew should name for this end of the flight.

    The session phase decides: pre-departure and outbound phases name the
    departure runway, while enroute, approach, landing and taxi-in name
    the arrival runway. Where a phase is absent, an airborne aeroplane is
    already on the arrival.
    """
    if session is None:
        return ""
    departure = str(getattr(session, "departure_runway", "") or "")
    arrival = str(getattr(session, "arrival_runway", "") or "")
    if not departure:
        return arrival
    if not arrival:
        return departure
    phase = getattr(session, "phase", None)
    outbound = getattr(phase, "outbound", None)
    if isinstance(outbound, bool):
        return departure if outbound else arrival
    name = str(getattr(phase, "value", phase) or "").strip().lower()
    if name in _OUTBOUND_PHASES:
        return departure
    if name in _INBOUND_PHASES:
        return arrival
    if state is not None:
        on_ground = getattr(state, "on_ground", None)
        if on_ground is False:
            return arrival
    return departure or arrival


class CalloutsMixin:
    # ------------------------------------------------------------------
    # the callouts
    # ------------------------------------------------------------------

    # Whose callouts are in English whatever the crew speak: their
    # operators' SOPs are.
    ENGLISH_CALLOUTS = frozenset({aircraft_class.TURBOPROP_TWIN,
                                  aircraft_class.BUSINESS_JET,
                                  aircraft_class.AIRLINER})

    def _callout_language(self) -> str:
        if self._class is not None and self._class.name in self.ENGLISH_CALLOUTS:
            return "en"
        return ""

    def _runway_words(self, runway: str, language: str = "") -> str:
        """"24L" as the first officer says it: "two four left"."""
        language = language or self._language
        digits = CHECKLIST_DIGITS.get(language, CHECKLIST_DIGITS["en"])
        words = FIRST_OFFICER_WORDS.get(language, FIRST_OFFICER_WORDS["en"])
        out = []
        for ch in (runway or "").upper():
            if ch.isdigit():
                out.append(digits[int(ch)])
            elif ch in "LRC":
                out.append(words[{"L": "left", "R": "right",
                                  "C": "centre"}[ch]])
        return " ".join(out)

    def _where_in_the_circuit(self):
        if self.circuit is None:
            return None
        try:
            return self.circuit()
        except Exception:
            log.debug("could not place the aeroplane in the circuit",
                      exc_info=True)
            return None

    def _situation(self, state, session) -> Situation:
        name = self._class.name if self._class else aircraft_class.PISTON_SINGLE
        type_code = (getattr(state, "type_code", "") or self._type or "")
        speeds = vspeeds.speeds_for(
            type_code, name, stated=self._stated,
            min_rotation_kt=getattr(state, "min_rotation_kt", 0.0) or 0.0,
            design_takeoff_kt=getattr(state, "design_takeoff_kt", 0.0) or 0.0)
        where = self._where_in_the_circuit()
        field = None
        if self.here is not None:
            try:
                field = self.here()
            except Exception:
                field = None
        elevation = getattr(field, "elev_ft", None)
        return Situation(
            aircraft_class=name, type_code=type_code,
            rules="vfr" if session.visual else "ifr", speeds=speeds,
            phase=session.phase,
            assigned_altitude_ft=session.assigned_altitude_ft or 0.0,
            minimums=self.callout_minimums,
            field_elevation_ft=(float(elevation) if elevation is not None
                                else None),
            runway=(session.arrival_runway or session.departure_runway
                    or ""),
            cleared_to_land=bool(session.cleared_landing),
            leg=getattr(where, "leg", "") or "",
            stage=getattr(where, "stage", "") or "",
            flare=bool(self.config.immersion.first_officer.flare_callouts))

    def _run_callouts(self, previous, state, session) -> None:
        """One pass of the callouts. The decision runs whatever is switched
        off, so a call switched back on mid-flight knows where it is."""
        self.callouts.deviation_every_s = float(
            self.config.immersion.first_officer.deviation_every_s)
        try:
            calls = self.callouts.watch(previous, state,
                                        self._situation(state, session))
        except Exception:
            log.debug("the callouts raised", exc_info=True)
            return
        self._say_calls(calls, session, state)

    def _say_calls(self, calls, session, state) -> None:
        language = self._callout_language()
        for call in calls:
            extra, cue = {}, call.cue
            if "runway" in call.values:
                runway = self._runway_words(call.values["runway"], language)
                if runway:
                    extra["runway"] = runway
                else:
                    # No runway known: "final, cleared", not a gap.
                    cue = f"{cue}_plain"
            CREW.write("callout", cue=cue, why=call.why,
                       aircraft_class=getattr(self._class, "name", ""))
            self._fire(cue, session, state, again=True,
                       language=language, extra=extra)

    def heard_on_the_radio(self, text: str) -> None:
        """A transmission the pilot made to a controller. A go-around
        reported to the tower is also the call on the flight deck."""
        folded = interphone.fold(text)
        if any(phrase in folded for phrase in
               ("go around", "going around", "remise de gaz",
                "remise des gaz", "durchstarten", "doorstarten")):
            self._go_around()

    def _go_around(self) -> None:
        state = self._now
        if state is not None and getattr(state, "on_ground", False):
            return
        if self._session is None:
            return
        self.notices.go_around()
        self._say_calls(self.callouts.go_around(), self._session, state)

    def _say_now(self, text: str, cue: str, language: str = "") -> None:
        """A line of the first officer's own, answering the pilot."""
        at = time.monotonic() + self.CHECKLIST_AFTER_S
        line = Line(FIRST_OFFICER, text, INTERCOM,
                    language="" if language == self._language else language)
        with self._lock:
            self.state.queue.append(_Pending(at=at, line=line, cue=cue,
                                             expires=at))
            self.state.queue.sort(key=lambda p: p.at)
        CREW.write("ask", answered=True, who=FIRST_OFFICER, what=cue,
                   text=text)

    def _told(self, said) -> bool:
        """The pilot telling the first officer something outside a
        checklist. True when it was that."""
        what = said.what
        language = self._callout_language() or self._language
        words = FIRST_OFFICER_WORDS.get(language, FIRST_OFFICER_WORDS["en"])
        digits = CHECKLIST_DIGITS.get(language, CHECKLIST_DIGITS["en"])

        def figure(value) -> str:
            rounded = int(round(value))
            prefix = "minus " if rounded < 0 else ""
            return prefix + " ".join(digits[int(c)] for c in str(abs(rounded)))

        if what in (interphone.QUIET, interphone.CALLOUTS_ONLY,
                    interphone.NORMAL):
            self.cockpit = {interphone.QUIET: "quiet",
                            interphone.CALLOUTS_ONLY: "callouts",
                            interphone.NORMAL: "normal"}[what]
            if self.cockpit != "normal":
                # What was still to be said goes with the request.
                with self._lock:
                    self.state.queue = [
                        p for p in self.state.queue
                        if p.line.who != FIRST_OFFICER
                        or (self.cockpit == "callouts"
                            and CUE_GROUPS.get(p.cue) == "callouts")]
            key = {"quiet": "quiet", "callouts": "callouts_only",
                   "normal": "normal"}[self.cockpit]
            self._say_now(words[key], "cockpit", language)
            return True
        if what == interphone.SPEEDS:
            given = dict(said.speeds)
            self._stated = vspeeds.Stated(
                v1=given.get("v1", self._stated.v1),
                vr=given.get("vr", self._stated.vr),
                v2=given.get("v2", self._stated.v2),
                vapp=given.get("vapp", self._stated.vapp))
            parts = [words[name].format(**{name: figure(given[name])})
                     for name in ("v1", "vr", "v2", "vapp") if name in given]
            if parts:
                text = ", ".join(parts)
                self._say_now(text[:1].upper() + text[1:] + ".", "speeds",
                              language)
            return True
        if what == interphone.MINIMUMS:
            self.callout_minimums = float(said.value)
            self._say_now(words["minimums"].format(value=figure(said.value)),
                          "minimums", language)
            # The checklist's own item, if that is the one waiting.
            if "minim" in self.checklists.current_item.lower():
                self.checklists.hear(interphone.Said(
                    who=interphone.FIRST_OFFICER, what=interphone.ANSWER,
                    text=said.text, answers=("value", "set"),
                    value=said.value))
            return True
        if what == interphone.GO_AROUND:
            self._go_around()
            return True
        if what == interphone.QUESTION:
            self._answer(said, language)
            return True
        if what == interphone.HANDOVER:
            self._take_the_radio(said, language)
            return True
        if what == interphone.RESERVE:
            value = float(said.value)
            # By volume against the gallons, by weight against the pounds.
            self.reserve_gal = {"gal": value, "l": value / 3.785}.get(
                said.unit, 0.0)
            self.reserve_lb = {"lb": value, "kg": value * 2.20462}.get(
                said.unit, 0.0)
            self._say_now(words["reserve"], "reserve", language)
            return True
        return False

    # ------------------------------------------------------------------
    # the pilot asks, and hands over the radio
    # ------------------------------------------------------------------

    def _figures(self, value, language: str) -> str:
        digits = CHECKLIST_DIGITS.get(language, CHECKLIST_DIGITS["en"])
        decimal = CHECKLIST_WORDS.get(language, CHECKLIST_WORDS["en"])["decimal"]
        return " ".join(digits[int(c)] if c.isdigit() else decimal
                        for c in str(value) if c.isdigit() or c == ".")

    def _answer(self, said, language: str) -> None:
        """A question, answered from what the flight already knows."""
        words = FIRST_OFFICER_ANSWERS.get(language,
                                          FIRST_OFFICER_ANSWERS["en"])
        session = self._session
        asked = said.asked
        text = ""
        if asked == "squawk":
            code = str(getattr(session, "squawk", "") or "").strip()
            text = (words["squawk"].format(
                value=self._figures(code.zfill(4), language))
                if code else words.get("no_squawk", words["squawk"].format(value="")))
        elif asked == "qnh":
            qnh = self._reference("$qnh")
            text = (words["qnh"].format(value=self._figures(
                self._pressure(qnh), language)) if qnh else words["no_qnh"])
        elif asked == "runway":
            runway = _crew_runway(session, self._now)
            text = (words["runway"].format(
                value=self._runway_words(runway, language)) if runway
                else words["no_runway"])
        elif asked == "said":
            last = [t for _at, who, t in getattr(session, "log", [])
                    if who == "atc"]
            text = (words["said"].format(value=last[-1]) if last
                    else words["nothing_said"])
        elif asked == "clearance":
            text = getattr(session, "last_clearance", "") or \
                words["no_clearance"]
        elif asked == "circuit":
            where = self._where_in_the_circuit()
            runway = (getattr(session, "arrival_runway", "")
                      or getattr(session, "departure_runway", ""))
            if where is None or not getattr(where, "in_circuit", False):
                text = words["not_in_circuit"]
            else:
                legs = LEG_WORDS.get(language, LEG_WORDS["en"])
                leg = legs.get(where.leg, where.leg)
                stage = legs.get(where.stage, where.stage)
                place = (legs["_order"].format(stage=stage, leg=leg)
                         if stage else leg)
                text = words["circuit"].format(
                    where=place[:1].upper() + place[1:],
                    runway=self._runway_words(runway, language))
        elif asked == "frequency":
            found = None
            if self.frequency_for is not None and said.name:
                try:
                    found = self.frequency_for(said.name)
                except Exception:
                    log.debug("could not look the frequency up", exc_info=True)
            text = (words["frequency"].format(
                station=found[0],
                value=self._figures(f"{found[1]:.3f}".rstrip("0").rstrip("."),
                                    language)) if found
                else words["no_frequency"])
        elif asked == "distance":
            found = None
            if self.distance_to_field is not None:
                try:
                    found = self.distance_to_field()
                except Exception:
                    log.debug("could not work out the distance", exc_info=True)
            if found:
                figure = self._figures(int(round(found[1])), language)
                text = words["distance"].format(
                    value=figure[:1].upper() + figure[1:], place=found[0])
            else:
                text = words["no_distance"]
        if text:
            text = self._advised(text, said, session, language)
            self._say_now(text, f"answer_{asked}", language)

    def _advised(self, text, said, session, language) -> str:
        """A model-worded version of the first officer's answer, or the
        answer itself.

        The draft is kept only while every fact in it was already in the
        answer or the flight's own data, so the officer can sound like a
        person without ever telling the pilot something new.
        """
        advisor = self.advisor
        if advisor is None or language not in ("en", ""):
            return text
        last_atc = [t for _at, who, t in getattr(session, "log", [])
                    if who == "atc"]
        facts = " ".join(str(part) for part in (
            getattr(session, "squawk", "") or "",
            getattr(session, "departure_runway", "") or "",
            getattr(session, "arrival_runway", "") or "",
            getattr(session, "last_clearance", "") or "",
            last_atc[-1] if last_atc else "",
        ) if part)
        return advisor.draft(
            "first_officer", getattr(said, "text", "") or "", facts, text,
            persona="the first officer on the flight deck, answering the "
                    "captain", wait_s=1.5)

    def _take_the_radio(self, said, language: str) -> None:
        """ONE call, handed over in so many words, then the radio back."""
        words = FIRST_OFFICER_ANSWERS.get(language,
                                          FIRST_OFFICER_ANSWERS["en"])
        if not self.config.immersion.first_officer.radio \
                or self.radio_call is None or self.transmit is None:
            CREW.write("radio_call", made=False, call=said.call,
                       why="immersion.first_officer.radio")
            self._say_now(words["radio_yours"], "radio_call_refused", language)
            return
        try:
            text, why = self.radio_call(said.call)
        except Exception as exc:
            log.debug("the first officer could not build the call",
                      exc_info=True)
            text, why = "", str(exc)
        if not text:
            CREW.write("radio_call", made=False, call=said.call, why=why)
            if why == "readback":
                key, values = "readback_yours", {}
            elif why.startswith("not_on"):
                key, values = "not_on", {"station": words["ground"]}
            elif why == "which":
                key, values = "which_call", {}
            else:
                key, values = "radio_yours", {}
            self._say_now(words[key].format(**values), "radio_call_refused",
                          language)
            return
        CREW.write("radio_call", made=True, call=said.call, text=text)
        at = time.monotonic() + self.CHECKLIST_AFTER_S
        with self._lock:
            self.state.queue.append(_Pending(
                at=at, line=Line(FIRST_OFFICER, text, INTERCOM),
                cue="radio_call", expires=at))
            self.state.queue.sort(key=lambda p: p.at)

    # How far ahead of the line's measured end the call may go out: the
    # player's own report that it has finished is what is waited for.
    CALL_SLACK_S = 0.05
    # And how long it may wait for the frequency once it has been heard.
    # A call keyed over somebody else's turn is lost anyway, and one that
    # outlives the exchange it belonged to is handed back rather than
    # answered a conversation later.
    CALL_WAIT_S = 45.0

    def _send_the_call(self) -> None:
        due = self._radio_call_at
        # Once it has been heard: the cabin player has finished with it (the
        # clock's own resolution is coarser than a short line on Windows).
        if due is None or self.player.busy \
                or time.monotonic() < due[0] - self.CALL_SLACK_S:
            return
        language = self._callout_language() or self._language
        words = FIRST_OFFICER_ANSWERS.get(language,
                                          FIRST_OFFICER_ANSWERS["en"])
        if self._radio_is_live_for_call():
            # Somebody else has the frequency: the call waits its turn,
            # the way any voice does -- but not past the moment the call
            # would still be an answer to.
            if time.monotonic() <= due[0] + self.CALL_WAIT_S:
                return
            self._radio_call_at = None
            CREW.write("radio_call", made=False, call=due[1],
                       why="the frequency stayed busy")
            self._say_now(words["radio_yours"], "radio_call_refused",
                          language)
            return
        self._radio_call_at = None
        try:
            self.transmit(due[1])
        except Exception:
            log.warning("the first officer's call failed", exc_info=True)
            CREW.write("radio_call", made=False, call=due[1],
                       why="the transmit failed")
        else:
            CREW.write("radio_call", made=True, call=due[1], text=due[1])
        self._say_now(words["your_radio"], "your_radio", language)

    # ------------------------------------------------------------------
    # the second pair of eyes
    # ------------------------------------------------------------------

    def _watching(self, state, session) -> Watching:
        book = self.checklists.book
        flaps = None
        if book is not None and "before_takeoff" in book.checklists:
            for item in book.checklists["before_takeoff"].items:
                flaps = flaps or next(
                    (c for c in item.checks if c.var == "flaps_index"), None)
        qnh = float(getattr(session, "altimeter", 0.0) or 0.0)
        if qnh != self._qnh_seen:
            self._qnh_seen, self._qnh_at = qnh, time.monotonic()
        station = getattr(session, "handoff_pending", None)
        where = self._where_in_the_circuit()
        ident = self._field_ident()
        try:
            transition = float(transition_altitude(ident)) if ident else 18000.0
        except Exception:
            transition = 18000.0
        given_at = float(getattr(session, "handoff_offered_at", 0.0) or 0.0)
        if given_at:
            pending = getattr(session, "pending", None)
            if pending is not None \
                    and getattr(pending, "readback_required", False) \
                    and not getattr(pending, "read_back", False) \
                    and "frequency" in (getattr(pending, "values", None)
                                        or {}):
                # The handoff is still being read back: the clock the "not
                # tuned" notice runs on starts when the pilot has answered
                # it, the way the altimeter's starts when the figure is
                # applied -- never while the exchange itself is still open.
                given_at = time.monotonic()
        return Watching(
            aircraft_class=(self._class.name if self._class
                            else aircraft_class.PISTON_SINGLE),
            phase=session.phase, leg=getattr(where, "leg", "") or "",
            unchecked=(book.unchecked if book is not None else frozenset()),
            takeoff_flaps=flaps, qnh=qnh, qnh_given_at=self._qnh_at,
            transition_altitude_ft=transition,
            frequency=float(getattr(station, "mhz", 0.0) or 0.0),
            frequency_given_at=given_at,
            reserve_gal=self.reserve_gal, reserve_lb=self.reserve_lb)

    def _run_notices(self, previous, state, session) -> None:
        try:
            calls = self.notices.watch(previous, state,
                                       self._watching(state, session))
        except Exception:
            log.debug("the notices raised", exc_info=True)
            return
        calls = self._advised_notices(calls, session, state)
        language = self._callout_language()
        spoken = language or self._language
        digits = CHECKLIST_DIGITS.get(spoken, CHECKLIST_DIGITS["en"])
        sides = NOTICE_WORDS.get(spoken, NOTICE_WORDS["en"])
        decimal = CHECKLIST_WORDS.get(spoken, CHECKLIST_WORDS["en"])["decimal"]

        def figure(text: str) -> str:
            return " ".join(digits[int(c)] if c.isdigit() else decimal
                            for c in text if c.isdigit() or c == ".")

        for call in calls:
            extra = {}
            if "qnh" in call.values:
                extra["qnh"] = figure(self._pressure(call.values["qnh"]))
                extra["set"] = figure(self._pressure(
                    call.values["set"], like=call.values["qnh"]))
            if "frequency" in call.values:
                extra["frequency"] = figure(
                    f"{call.values['frequency']:.3f}".rstrip("0").rstrip("."))
            if "side" in call.values:
                extra["side"] = sides[call.values["side"]]
            live = self._radio_is_live()
            refused = self.refused(call.cue)
            CREW.write("notice", cue=call.cue, said=not (live or refused),
                       why=(refused or ("waiting: the radio was live"
                                        + (f" ({call.why})" if call.why
                                           else "")) if live else call.why))
            self._fire(call.cue, session, state, again=True,
                       language=language, extra=extra)

    def _advised_notices(self, calls, session, state) -> list:
        """Which of the due notices the first officer says this pass.

        Without the advisor, everything due is said, as always. With it,
        the model picks the one notice worth a mention now -- the choice
        only, from a list the engine just enumerated, asked at most once
        per :data:`NOTICE_REASK_S` per unchanged set. A notice it does
        not pick is deferred, not dropped (:meth:`Notices.defer`): it
        stays due while its condition still holds. A safety notice is
        never held behind the pick, and a notice a setting has refused
        is never offered to the model at all.
        """
        gateway = getattr(self, "decision_gateway", None)
        gateway_mode = (gateway.mode("crew.notice_priority")
                        if gateway is not None else "off")
        if gateway is not None and gateway_mode == "off":
            return calls
        if self.advisor is None and gateway is None:
            return calls
        if any(call.cue in SAFETY_NOTICES for call in calls):
            # Something urgent is already due: safety calls first, the
            # rest behind them, and nothing waits on the model. A shadow
            # advisor only observes: the deterministic order stands.
            if gateway is not None:
                if gateway_mode == "shadow":
                    return calls
            elif getattr(self.advisor, "shadow", False):
                return calls
            return sorted(calls, key=lambda c: c.cue not in SAFETY_NOTICES)
        refused = [call for call in calls if self.refused(call.cue)]
        rest = [call for call in calls if call not in refused]
        if not rest:
            return calls
        if gateway is None and not getattr(self.advisor, "model_available", True):
            # The provider is failing: back to saying everything due, not
            # to a decline cached while it still answered.
            return calls
        signature = tuple(sorted(call.cue for call in rest))
        now = time.monotonic()
        cached = self._notice_pick
        if cached is not None and cached[0] == signature                 and now - cached[2] < NOTICE_REASK_S:
            picked = cached[1]
        else:
            options = [call.cue.replace("_", " ")
                       + (f" ({call.why})" if call.why else "")
                       for call in rest]
            where = (session.phase.name.lower() if session.phase is not None
                     else "in flight")
            question = (f"You are the first officer; the aeroplane is {where}, "
                        f"{int(state.altitude_ft or 0)} feet"
                        f"{', on the ground' if state.on_ground else ''}. Which of "
                        "these, if any, do you mention to the captain now?")
            if gateway is not None:
                from ..decisioning import select_candidate
                candidates = [{"id": "all_due",
                               "label": "mention everything that is due"}]
                candidates.extend(
                    {"id": call.cue,
                     "label": call.cue.replace("_", " ")
                              + (f" ({call.why})" if call.why else ""),
                     "safety_critical": call.cue in SAFETY_NOTICES}
                    for call in rest)
                chosen = select_candidate(
                    gateway, "crew.notice_priority", question,
                    {"phase": where, "altitude_ft": int(state.altitude_ft or 0),
                     "on_ground": bool(state.on_ground),
                     "notice_count": len(rest)},
                    candidates, "all_due",
                    "crew.notices:" + ";".join(signature),
                    state_version=hash(signature) & 0x7fffffff,
                    timeout_s=1.0, allow_none=True)
                if chosen == "all_due":
                    picked = None
                elif chosen == "none":
                    picked = -1
                else:
                    picked = next((i for i, call in enumerate(rest)
                                   if call.cue == chosen), None)
            else:
                picked = self.advisor.pick(
                    "fo_notice", question, options,
                    allow_none=True, default=None, wait_s=1.0)
            self._notice_pick = (signature, picked, now)
        if picked is None:
            # Model absent, slow, or shadowing: everything due is said.
            return calls
        if picked < 0:
            for call in rest:
                self.notices.defer(call.cue)
            CREW.write("notice", cue=";".join(c.cue for c in rest),
                       said=False, why="the first officer said nothing "
                                      "was worth a mention")
            return refused
        chosen = rest[picked]
        for call in rest:
            if call is not chosen:
                self.notices.defer(call.cue)
        return refused + [chosen]

    @staticmethod
    def _pressure(value, like=None) -> str:
        """An altimeter setting as it is said: four figures of hectopascals,
        or of inches without the point -- in the unit of ``like``."""
        value = float(value)
        inches = (like if like is not None else value) < 100.0
        if inches and value > 100.0:
            value = value / 33.8639
        return f"{round(value * 100):d}" if inches else f"{round(value):d}"

