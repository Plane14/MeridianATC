from __future__ import annotations

from ._shared import (
    _ASKS_FOR_RUNWAY,
    _REPORT_WORD,
    FlightSession,
    Intent,
    ParsedIntent,
    Phase,
    Reply,
    Station,
    Weather,
    _airborne,
    decision,
    language_of,
    log,
    re,
    station_key,
)


class DispatchMixin:
    # ------------------------------------------------------------------
    # entry point
    # ------------------------------------------------------------------

    def respond(
        self,
        parsed: ParsedIntent,
        session: FlightSession,
        station: Station,
        weather: Weather,
        state=None,
    ) -> Reply:
        """Produce the controller's reply to one pilot transmission."""
        language = getattr(parsed, "language", "en")
        p = self.for_station(station, language)
        aircraft = session.aircraft
        # The callsign is spoken differently in each language, so the aircraft
        # is told which one this exchange is in before any template runs.
        aircraft.language = language_of(p)
        self._hear_procedure(parsed, session)
        self._current_runway_heard(parsed, session, station)

        # A VFR departure asking for the side it leaves the circuit on --
        # said with the taxi call or to the tower when ready, and approved
        # with the takeoff clearance either way.
        turnout = getattr(parsed, "values", {}).get("departure_turnout")
        if turnout and not session.ifr:
            session.vfr_turnout = turnout

        # An aerodrome traffic frequency has nobody on it, so nothing is said
        # on it -- including "say again". Answering only the transmissions it
        # failed to parse was the worst of both: silence when the pilot got it
        # right, and a voice when they did not.
        if not self.staffed(station):
            return Reply("", station, silent=True)

        if session.pending is not None and session.pending.station_key != station_key(station):
            # A readback owed to the frequency the pilot just left cannot be
            # accepted by this controller; apply only if the pilot explicitly
            # read back those matching items, otherwise drop pending cleanly.
            pending = session.pending
            if (parsed.intent is Intent.READBACK and pending.values
                    and not pending.mismatches(parsed.readback_items)):
                session.apply(pending.values, pending.kind)
            session.clear_pending()

        # A distress call is answered by whoever hears it, before anything
        # else is considered -- including an outstanding readback, and
        # including whether the request makes sense for the position. It used
        # to fall through every handler to the not-understood reply.
        if parsed.intent in (Intent.EMERGENCY, Intent.URGENCY,
                             Intent.MINIMUM_FUEL):
            session.establish(station)
            return self._emergency(parsed, session, station, weather, p, state)

        # The answer to the controller's questions after a MAYDAY or PAN.
        # Kept, and answered with the priority and the runway -- it used to
        # fall through to the list of calls the controller was "expecting".
        if parsed.intent is Intent.EMERGENCY_DETAILS:
            session.establish(station)
            session.emergency_details.update({
                key: parsed.values[key] for key in ("souls", "fuel_minutes")
                if key in parsed.values})
            # The answer to "state the nature" names it here rather than
            # in the declaration itself.
            from ..intents import extract_emergency_nature
            heard = (getattr(parsed, "normalized", "") or
                     getattr(parsed, "text", "") or "")
            nature = extract_emergency_nature(heard)
            if nature:
                session.emergency_detail = nature
            if not session.emergency:
                if re.search(r"\bmayday\b", heard):
                    session.emergency = Intent.EMERGENCY.value
                elif re.search(r"\b(panpan|pan pan)\b", heard):
                    session.emergency = Intent.URGENCY.value
            if not session.emergency:
                return Reply(p.roger(aircraft), station)
            runway = self._emergency_runway(session, station, weather, state)
            return Reply(p.emergency_priority(
                aircraft, runway,
                equipment=nature != "medical",
                nature=nature), station)

        # The reporting point an arrival was asked to report, named on its own
        # ("Whiskey"), is that report; no rule table knows a field's points.
        if (not getattr(parsed, "understood", True) and session.expected_vrp
                and self._mentions(parsed, session.expected_vrp, p)):
            parsed.intent = Intent.POSITION_REPORT
        if (not getattr(parsed, "understood", True) and session.expected_exit
                and self._mentions(parsed, session.expected_exit, p)):
            parsed.intent = Intent.POSITION_REPORT

        # "Say again the fix" is answered by the fix alone ("LECO"): the
        # word is the direct the pilot asked for, re-read as the request.
        # Any understood transmission -- or a bare word read as the fix --
        # ends the expectation.
        if getattr(session, "expected_fix", False):
            fix = _fix_answer(parsed, session.aircraft)
            if fix and not getattr(parsed, "understood", True):
                parsed.intent = Intent.REQUEST_DIRECT
                parsed.values["fix"] = fix
                parsed.confidence = 0.6
            if fix or parsed.understood:
                session.expected_fix = False

        # The rules the pilot says they are flying under, to any station.
        self._note_rules(session, parsed)

        # Another of this field's positions, called on this one's frequency.
        elsewhere = self._called_elsewhere(session, station, parsed, p)
        if elsewhere is not None:
            return elsewhere

        if self._checking_in_after_handoff(session, station, parsed):
            parsed.intent = Intent.CHECK_IN

        answered = self._altitude_answered(session, station, parsed, p, state)
        if answered is not None:
            return answered

        # A transmission we could not understand gets a "say again", exactly as
        # it would on a real frequency. Guessing would be worse.
        if not getattr(parsed, "understood", True) and parsed.intent is not Intent.READBACK:
            if not parsed.normalized.strip():
                return Reply("", station, silent=True)
            # A readback owed here, garbled: ask for it again by name. The
            # list of calls the controller was "expecting" is the answer to a
            # pilot who has said nothing useful, not to one reading back.
            pending = session.pending
            if (pending is not None and pending.readback_required
                    and pending.station_key == station_key(station)):
                session.establish(station)
                # Unrecognised, but carrying exactly what is owed: that is
                # the readback, whatever words came with it.
                heard = parsed.readback_items
                if heard and pending.owed_items and not pending.mismatches(heard):
                    return self._check_readback(parsed, session, station, p, state)
                return self._insist(session, station, p)
            # The callsign was heard, so somebody is on frequency and has
            # called: that is two-way contact, whatever the rest was. Without
            # it an unreadable first call ("descending flight level eight
            # zero" before it was parsed) never counted, and every arrival
            # call that waits for a check-in waited for ever.
            if parsed.callsign_matched:
                session.establish(station)
                return Reply(p.say_again(aircraft), station)
            return self._not_understood(session, station, p, state, parsed=parsed)

        # "Final, runway two four" carries a runway and no request verb, so it
        # parses as a readback -- and with nothing waiting to be read back it
        # was answered "roger" on every frequency, the tower's included.
        # With nothing pending, a call that names a leg is where the
        # aeroplane is.
        if (parsed.intent is Intent.READBACK and session.pending is None
                and parsed.get("pattern_leg")
                and not _REPORT_WORD.search(parsed.normalized)):
            parsed.intent = Intent.POSITION_REPORT

        # A readback is checked before anything else, because an incorrect one
        # has to be corrected before the flight moves on.
        if parsed.intent is Intent.READBACK:
            if session.pending is not None:
                return self._check_readback(parsed, session, station, p, state)
            # Reading back something we never issued: acknowledge rather than
            # asking them to say again, which would be a pointless loop.
            #
            # Except that some of those are not readbacks at all. "Request
            # runway three zero" carries a runway and no request verb the
            # rules know, so it lands here -- and a bare "roger" to it is
            # indistinguishable from not having heard it. Nothing is pending,
            # so nothing here can be a readback of anything; a transmission
            # that asks for a runway in as many words is asking for one.
            session.establish(station)
            if _ASKS_FOR_RUNWAY.search(parsed.normalized):
                self._note_runway(parsed, session, station, asked=True)
                runway = (session.departure_runway if session.phase.outbound
                          else session.arrival_runway)
                if runway:
                    return Reply(p.roger_runway(aircraft, runway), station)
            return Reply(p.roger(aircraft), station)

        # An outstanding readback is settled before any new request is worked.
        # A pilot who has been told to hold short of a runway and answers with
        # "request taxi" has not been told to hold short in any sense that
        # matters, and a controller does not move on until they have said it.
        #
        # This comes before "say again" on purpose. German uses "wiederholen
        # Sie" for both "read back" and "say again", so a pilot echoing a
        # correction was heard as asking the controller to repeat itself and
        # the exchange could not be ended. A transmission carrying the values
        # a readback is waiting for is a readback, whatever else those words
        # could have meant.
        insisted = self._settle_pending(parsed, session, station, p, state)
        if insisted is not None:
            session.establish(station)
            return insisted

        if parsed.intent is Intent.REQUEST_PUSHBACK \
                and (state is None or getattr(state, "on_ground", True)) \
                and station.position in ("DEL", "GND", "RMP", "TWR"):
            surface = (self.controller_at(station.ident, "GND")
                       or self.controller_at(station.ident, "RMP"))
            tower_works_surface = station.position == "TWR" and surface is None
            if not self.ground_control or tower_works_surface:
                reason = (self._stuck_on_the_stand()
                          if hasattr(self, "_stuck_on_the_stand") else "")
                if reason:
                    session.tell_to_wait(hold=True)
                    return Reply(
                        p.hold_position(session.aircraft)
                        + f" You are {reason}.", station)
                session.establish(station)
                return Reply(p.pushback_approved(session.aircraft), station,
                             ground="pushback")

        # "Say again" from the pilot asks this controller to repeat itself,
        # which it can do exactly, because it wrote down what it said. What it
        # cannot do is repeat somebody else's transmission: the last
        # instruction of the flight may have come from a frequency the
        # aeroplane has left, and reading it out here would be saying again
        # something that was never said on this one.
        if parsed.intent is Intent.SAY_AGAIN:
            here = station_key(station)
            last = session.pending or session.last_instruction
            if last is not None and last.text and last.station_key == here:
                return Reply(self._repeat(last, station, p, aircraft),
                             station)
            return self._not_understood(session, station, p, state, parsed=parsed)

        # A runway the pilot asked for, before any handler decides which one
        # they are getting. After the readback handling above, so reading back
        # the runway you were just given is never mistaken for asking for a
        # different one.
        self._note_runway(parsed, session, station)

        # The answer to a traffic call. In sight is the end of it -- and for a
        # VFR flight that is all it is: see-and-avoid is its own business, so
        # it is not told to maintain visual separation, which is what an IFR
        # flight is given (FAA JO 7110.65 7-2-1). Looking, or not seeing it,
        # is acknowledged, and the watch says when it is no factor.
        if parsed.intent in (Intent.REPORT_TRAFFIC_IN_SIGHT,
                             Intent.REPORT_TRAFFIC_LOOKING,
                             Intent.REPORT_TRAFFIC_NOT_IN_SIGHT):
            state_word = {Intent.REPORT_TRAFFIC_IN_SIGHT: "seen",
                          Intent.REPORT_TRAFFIC_LOOKING: "looking",
                          Intent.REPORT_TRAFFIC_NOT_IN_SIGHT: "negative"}[parsed.intent]
            # The answer names no traffic, so it belongs to the call still
            # open -- the most recent one: two called contacts are not both
            # in sight because one report said so.
            open_calls = [name for name, said
                          in session.traffic_called.items()
                          if said in ("called", "looking", "negative")]
            if open_calls:
                session.traffic_called[open_calls[-1]] = state_word
            if parsed.intent is Intent.REPORT_TRAFFIC_IN_SIGHT and session.ifr and open_calls:
                session.establish(station)
                return Reply(p.maintain_visual_separation(aircraft), station)
            if open_calls or not session.ifr:
                session.establish(station)
                return Reply(p.roger(aircraft), station)

        # A VFR flight plan is flight service's to close. A controller asked
        # to close one passes it on; an information service closes it itself
        # (afis), so it is not answered here.
        if (parsed.intent is Intent.CLOSE_FLIGHT_PLAN
                and station.position not in ("INFO", "CTAF")):
            session.establish(station)
            if not session.flight_plan_open:
                return Reply(p.roger(aircraft), station)
            session.flight_plan_open = False
            decision("flight_plan", station=station.callsign, said="relayed_close")
            return Reply(p.flight_plan_relayed(aircraft), station)

        # The departure over the point it was released by, or saying it is
        # leaving: the last thing the tower wanted from it, so it is let go.
        if (session.expected_exit and station.position == "TWR"
                and self.realism.reporting_points and _airborne(state)
                and (parsed.intent is Intent.REPORT_LEAVING
                     or self._mentions(parsed, session.expected_exit, p))):
            decision("vrp", airport=station.ident, use="exit_reported",
                     point=session.expected_exit)
            session.expected_exit = ""
            # Let go: the level it was kept under went with the zone.
            session.vfr_ceiling_ft = 0.0
            session.establish(station)
            return Reply(p.frequency_change_approved(aircraft), station)

        # A full stop ends the circuits. Asking for them set the flag and
        # nothing ever cleared it, so "downwind, full stop" was answered on
        # final with "cleared for the option" and the tower never cleared the
        # aeroplane to land of its own accord.
        if session.pattern_work and parsed.get("full_stop"):
            session.pattern_work = False
            decision("circuits_ended", airport=station.ident, why="pilot",
                     said=parsed.normalized)

        handler = {
            "DEL": self._delivery,
            "GND": self._ground,
            "RMP": self._ground,
            "TWR": self._tower,
            "DEP": self._radar,
            "APP": self._radar,
            "CTR": self._radar,
            "CTAF": self._ctaf,
            "INFO": self._info,
        }.get(station.position)

        if handler is None:
            return Reply("", station, silent=True)
        if parsed.intent is Intent.REPORT_RUNWAY_VACATED:
            vacated = session.occupying_runway
            session.occupying_runway = ""
            if session.crossing_granted or (
                    vacated and session.pending_crossing() == vacated):
                session.spend_crossing()
            destination = session.destination
            if (self.realism.tower_continue and station.position == "GND"
                    and destination is not None
                    and station.ident == destination.ident
                    and session.phase in (Phase.LANDING, Phase.LANDED,
                                          Phase.TAXI_IN)):
                # An arrival off the runway on Ground's frequency wants its
                # stand: given the taxi in, where "roger" left it sitting
                # on the taxiway with nothing to do (the IFR plan, 5 (e)).
                decision("ground", event="taxi in on vacating",
                         station=station.callsign)
                parsed.intent = Intent.REQUEST_TAXI_TO_PARKING
            else:
                # Acknowledged by whoever is listening: a report, not a
                # request.
                session.establish(station)
                return Reply(p.roger(session.aircraft), station)
        # Special VFR is the zone's: whoever releases or joins a VFR flight
        # there gives it -- never an information service (AFIS/FIS/FSS).
        if (parsed.intent is Intent.REQUEST_SPECIAL_VFR
                and self.issues_clearances(station)
                and (station.position in ("DEL", "GND", "TWR")
                     or _airborne(state))):
            if station.position in ("DEL", "GND") and _airborne(state):
                sent = self._send_on(session, station, p, "TWR", "APP")
                if sent is not None:
                    session.establish(station)
                    return sent
            # On a radar position the request can only come from the
            # air, and the airborne half of _special_vfr is the join
            # into the zone -- a ground position answers the out half.
            handler = self._special_vfr

        # "Affirm"/"negative" answers an open offer of assistance on any
        # frequency but ground's, where the taxi offer is answered with the
        # new route itself.
        if session.assistance_offered("flight"):
            if parsed.intent is Intent.AFFIRMATIVE:
                session.answer_assistance()
                return Reply(p.roger(session.aircraft), station)
            if parsed.intent is Intent.NEGATIVE:
                session.answer_assistance()
                return Reply(p.roger(session.aircraft), station)

        # The pressure setting can be asked of whoever is on the
        # frequency: it is not an instruction, and the answer is the
        # weather, not the position.
        if parsed.intent is Intent.REQUEST_ALTIMETER:
            value = (p.pressure_value(weather)
                     if hasattr(p, "pressure_value")
                     else (weather.altimeter_inhg if p.dialect == "faa"
                           else weather.qnh_hpa))
            session.establish(station)
            decision("request", asked="altimeter", value=value,
                     station=station.callsign)
            return Reply(p.altimeter_setting(session.aircraft, value),
                         station)

        # Two-way contact is only established *after* this transmission has
        # been handled: the reply to a first call uses the full callsign and,
        # for a radar position, opens with "radar contact".
        self._circuit_logged = False
        reply = handler(parsed, session, station, weather, p, state)
        if reply.speak and not self._circuit_logged:
            self.note_circuit(session, station, state,
                              reply.instruction.kind if reply.instruction
                              else parsed.intent.value)
        if reply.speak:
            told = self._old_information(parsed, session, station, p)
            if told:
                reply.text = f"{reply.text} {told[0].upper()}{told[1:]}"
        session.establish(station)
        if reply.instruction is not None and not reply.instruction.from_intent:
            reply.instruction.from_intent = parsed.intent.value
        return reply

    # Set by the engine: ``(ident, language) -> AtisReport | None``, the
    # broadcast the field is putting out now. Unset, an ATIS letter in a call
    # is not checked against anything, which is what tests and a field
    # without an engine get.
    atis = None

    def _old_information(self, parsed, session, station, p) -> str:
        """The current ATIS letter, when the pilot reported another.

        The letter in a first call was parsed, kept, and never compared with
        anything, so a pilot holding a broadcast an hour old was worked on its
        runway and its pressure setting without a word.
        """
        heard = str(parsed.get("atis_letter") or "").strip().upper()
        if not heard or self.atis is None:
            return ""
        if station.position == "DEP":
            field = session.departure
        elif station.position in ("APP", "CTR"):
            field = session.destination
        else:
            field = self.navdb.airport(station.ident)
        # Only where there is a broadcast to have heard. A letter reported at
        # a field without one is not wrong; it is the pilot's own business.
        if field is None or self.navdb.station_for(field.ident, "ATIS") is None:
            return ""
        try:
            report = self.atis(field.ident, language_of(p))
        except Exception:
            log.debug("could not read the ATIS for %s", field.ident,
                      exc_info=True)
            return ""
        if report is None or not report.letter or report.letter.upper() == heard:
            return ""
        weather = report.weather
        pressure = (p.pressure_value(weather)
                    if hasattr(p, "pressure_value")
                    else (weather.altimeter_inhg if p.dialect == "faa"
                          else weather.qnh_hpa))
        decision("atis_letter_old", airport=field.ident, heard=heard,
                 current=report.letter)
        return p.information_current(report.letter, pressure)


# Words that are not the fix, when the fix is the answer to "say again the
# fix": the grammar of the answer, and the words of the question.
_FIX_ANSWER_WORDS = frozenset(
    "a again an and are at be by did do does for from has have i in is it "
    "me my no not now of oh on or our please said say so that the their "
    "then there they this to was we what who will with you your".split())


def _fix_answer(parsed: ParsedIntent, aircraft) -> str:
    """The fix a pilot names answering "say again the fix", on its own.

    The parser only reads a fix out of a "direct ..." phrasing; the answer
    to the controller's question is the bare word, so it is found here --
    the last word left once the callsign and the grammar are removed.
    """
    heard = (parsed.get("fix") or "").strip()
    if heard:
        return heard.upper()
    text = f" {parsed.normalized or ''} "
    for form in getattr(aircraft, "variants", lambda: ())() or ():
        form = form.lower()
        if form:
            text = text.replace(f" {form} ", " ")
    words = [w for w in re.findall(r"\b[^\W\d_]{2,7}\b", text)
             if w not in _FIX_ANSWER_WORDS]
    return words[-1].upper() if words else ""

