from __future__ import annotations

from ._shared import *
from ._shared import (
    _airline_code,
    _airline_from,
    _cabin_names,
    _clock_now,
    _duration,
    _join,
    _level,
    _Pending,
    _place,
    _say,
    _service,
)
from .callouts import _crew_runway


class ChecklistsMixin:
    # ------------------------------------------------------------------
    # the checklists, run with the pilot
    # ------------------------------------------------------------------

    # How often the checklist files are looked at again, so one a pilot
    # saves mid-flight counts at the next checklist without a restart.
    BOOK_EVERY_S = 2.0
    # How long after the pilot's answer the next item comes. The pilot has
    # just let go of the button; less than the cabin's answer delay,
    # because a checklist is a quick exchange.
    CHECKLIST_AFTER_S = 0.6

    def _fo_flies(self) -> bool:
        """Whether the autonomous first officer has the aeroplane.

        The flag the panel's engage sets: while it is on, a call meant
        for a pilot who is flying -- "your transponder's on standby",
        "checklist when you're ready?" -- is addressed to nobody, since
        the person meant to answer is the machine making the call.
        """
        return bool(getattr(self.config.immersion, "autonomous_flight",
                            False))

    def _checklists_refused(self, manual: bool = False) -> str:
        """What stops the first officer running checklists, or ""."""
        manual_run = getattr(self.checklists, "manual_run", False) is True
        if not self._fo_flies() and not manual and not manual_run:
            settings = self.config.immersion
            for name in ("enabled", "copilot", "checklists"):
                if not getattr(settings, name):
                    return f"immersion.{name}"
        if self._class is not None and not self._class.checklists:
            return f"no checklists for a {self._class.name.replace('_', ' ')}"
        return ""

    def ensure_book(self, state, session) -> None:
        """Load or refresh the aircraft's checklist book on demand."""
        if session is None:
            return
        self._session = session
        self._know_the_aeroplane(state, session)

    def _profile(self) -> flight_profile.FlightProfile:
        return getattr(self._session, "profile", None) or flight_profile.DEFAULT

    def _know_the_aeroplane(self, state, session) -> None:
        """The class, inside the pilot's profile, and its checklist files."""
        aircraft = getattr(session, "aircraft", None)
        type_code = (getattr(state, "type_code", "") or
                     getattr(aircraft, "type_code", "") or self._type)
        title = (getattr(state, "title", "")
                 or getattr(aircraft, "title", "") or "")
        engine_type = getattr(state, "engine_type", -1)
        profile = getattr(session, "profile", None) or flight_profile.DEFAULT
        reported = aircraft_class.classify(
            type_code, engine_type=None if engine_type < 0 else engine_type,
            engines=getattr(state, "engine_count", 0),
            category=getattr(state, "category", ""),
            title=title,
            airline=profile.airliner)
        found = profile.within(reported)
        question = profile.questioned(reported)
        if question and not getattr(self, "profile_question", ""):
            self.profile_question = question
            CREW.write("profile_questioned", profile=profile.kind,
                       suggested=question, type=type_code,
                       aircraft_class=reported.name, why=reported.why)
        now = time.monotonic()
        simulator = getattr(state, "source", "")
        if simulator in ("", "none", "manual", "replay"):
            simulator = getattr(getattr(self.config, "sim", None), "simulator", "")
        changed = (self._class is None or found.name != self._class.name
                   or title != self._title
                   or type_code != getattr(self, "_type_code", "")
                   or simulator != getattr(self, "_simulator", ""))
        self._title = title
        self._type_code = type_code
        self._simulator = simulator
        rules = "ifr" if getattr(session, "ifr", False) else "vfr"
        if not changed and now - self._book_read_at < self.BOOK_EVERY_S:
            if self.checklists.rules != rules:
                self.checklists.use(self.checklists.book, rules=rules)
            return
        if changed:
            CREW.write("aircraft_class", type=type_code,
                       aircraft_class=found.name, why=found.why)
        self._class = found
        self._book_read_at = now
        book = None
        if found.checklists:
            try:
                book = checklist_files.load(
                    found.name, type_code, title=title,
                    simulator=simulator)
            except Exception as exc:
                CREW.write("checklist_file", problem=str(exc),
                           aircraft_class=found.name, type=type_code)
        self.checklists.use(book, rules=rules, language=self._language)

    def _run_checklists(self, state, session) -> None:
        # The class is the callouts' and the notices' as much as the
        # checklists', so it is kept up whether they run or not: with the
        # checklists off it was the first guess for the whole flight.
        self._know_the_aeroplane(state, session)
        refused = self._checklists_refused()
        if refused:
            if self.checklists.running:
                self.checklists.drop()
                self._note("checklist", refused)
            return
        self.checklists.configure(self.config.immersion.first_officer)
        # Asked-for checklists run in either mode; offers only when the
        # pilot has not asked for a quieter cockpit and is the one flying
        # -- the "checklist when you're ready?" offer is a question for
        # the pilot, and an autonomous FO is already running it.
        self.checklists.offers = self.cockpit == "normal" \
            and not self._fo_flies()
        self.checklists.aircraft_title = getattr(state, "title", "") or ""
        self.checklists.tick(state, session=session,
                             height_ft=self._height(state))

    def _say_checklist(self, text: str) -> None:
        """One first officer line from the checklists, into the queue."""
        at = time.monotonic() + self.CHECKLIST_AFTER_S
        with self._lock:
            self.state.queue.append(_Pending(
                at=at, line=Line(FIRST_OFFICER, text, INTERCOM),
                cue="checklist", expires=at))
            self.state.queue.sort(key=lambda p: p.at)

    def _checklist_quiet(self) -> bool:
        """Everything the first officer said has been heard, and nobody is
        talking: the moment the wait for the pilot's answer starts."""
        with self._lock:
            if any(p.cue == "checklist" for p in self.state.queue):
                return False
        return not self.player.busy

    def _nobody_talking(self) -> bool:
        """Nothing queued for anybody, nothing playing, the radio quiet: the
        only moment an unprompted offer is made."""
        with self._lock:
            if self.state.queue:
                return False
        return not self.player.busy and not self._radio_is_live()

    def _fresh_value(self, var: str):
        if self.fresh is None:
            return None
        try:
            return self.fresh(var)
        except Exception:
            log.debug("could not read %s again", var, exc_info=True)
            return None

    def _field_ident(self) -> str:
        if self.here is not None:
            try:
                airport = self.here()
            except Exception:
                airport = None
            if getattr(airport, "ident", ""):
                return airport.ident
        session = self._session
        for airport in (getattr(session, "departure", None),
                        getattr(session, "destination", None)):
            if getattr(airport, "ident", ""):
                return airport.ident
        return ""

    def _reference(self, name: str, said=None):
        """What a checklist check's ``$name`` stands for, or None when
        nothing is known -- which leaves the item unchecked."""
        if name == "$said":
            return said
        session = self._session
        if session is None:
            return None
        if name == "$squawk":
            code = str(getattr(session, "squawk", "") or "")
            if session.ifr:
                if session.clearance_issued and code:
                    return code
                # At a broadcast-only field there is no ground IFR
                # clearance to wait for. The transponder still gets the
                # field's VFR conspicuity code until a discrete code is
                # issued after departure.
                if getattr(session, "clearance_broadcast_departure", False) and code:
                    return code
                return None
            if code and code not in ("1200", "1400", "7000"):
                return code
            # Nothing assigned: the VFR code the controller would say
            # here -- the field's own (1200 in Canada or Australia, which
            # are not FAA wording). A pinned region changes the wording,
            # not the code the session and the controller hold.
            from ...navdata.db import vfr_squawk_code
            return vfr_squawk_code(self._field_ident() or "")
        if name == "$qnh":
            if getattr(session, "altimeter", 0.0):
                return session.altimeter
            ident = self._field_ident()
            if ident and self.weather_for is not None:
                try:
                    weather = self.weather_for(ident)
                except Exception:
                    weather = None
                qnh = getattr(weather, "qnh_hpa", 0.0)
                if qnh:
                    return qnh
            return None
        if name == "$altitude":
            return (session.assigned_altitude_ft
                    or getattr(session, "cruise_altitude_ft", 0.0) or None)
        if name == "$heading":
            return session.assigned_heading
        if name == "$runway":
            runway = _crew_runway(session, self._now)
            return runway or None
        if name == "$frequency":
            station = getattr(session, "handoff_pending", None)
            if station is not None and getattr(station, "mhz", 0.0):
                return station.mhz
            last = getattr(session, "last_instruction", None)
            return (last.values.get("frequency")
                    if last is not None else None)
        return None

    def _purge_checklist_queue(self) -> None:
        """Remove queued checklist lines when a run is dropped, reset, or invalidated."""
        with self._lock:
            self.state.queue = [p for p in self.state.queue
                                if p.cue != "checklist"]

    def waiting_for_the_pilot(self) -> bool:
        """Whether the first officer is waiting on the pilot: a bare answer
        may be theirs (the engine adds the readback and who spoke last)."""
        manual_run = getattr(self.checklists, "manual_run", False) is True
        return (not self._checklists_refused()
                and (manual_run or not self._fo_flies())
                and self.checklists.waiting)

    def offering(self) -> str:
        return "" if self._checklists_refused() else self.checklists.offering

    def checklist_titles(self) -> dict[str, tuple[str, ...]]:
        return self.checklists.titles()

    def spoke_after(self, moment: float) -> bool:
        """Whether the first officer's last checklist line was played after
        this (or at the same tick)."""
        return self._checklist_said_at >= moment

    def first_officer_names(self) -> tuple[str, ...]:
        """What the first officer is called, so the pilot can say it.

        From the same pools and seed as the cabin, never one of theirs.
        """
        if not self._first_officer_name:
            book = FIRST_NAMES.get(self._language) or FIRST_NAMES["en"]
            gender = self._gender_for(FIRST_OFFICER)
            pool = book.get(gender) or book["m" if self._seed & 1 else "f"]
            taken = set(self.names())
            choices = [n for n in pool if n not in taken] or list(pool)
            self._first_officer_name = choices[(self._seed >> 7)
                                               % len(choices)]
        return (self._first_officer_name,)

    # ------------------------------------------------------------------
    # answering the flight deck
    # ------------------------------------------------------------------

    def names(self) -> tuple[str, ...]:
        """What the people in the back are called on this flight.

        Read by the parser, so that a pilot can call the cabin manager by the
        name they introduced themselves with. Cast here if nothing has needed
        them yet: they come out of the same seed whenever they are asked for,
        and a pilot who addresses the cabin before the cabin has said anything
        should not be the one transmission that goes to the controller.
        """
        if not self.state.named:
            self.state.named = _cabin_names(self._seed, self._language,
                                            self._gender_for(PURSER))
        return self.state.named

    def ask(self, said, answer: str = "") -> bool:
        """Somebody in the aeroplane answers something the pilot just said.

        ``said`` is what :mod:`meridianatc.atc.interphone` made of the
        transmission. ``answer`` overrides which reply is used, which is how
        the ramp says it could not do the thing it was asked for: the words
        are the same table, the choice is the caller's, because only the
        caller knows whether the tug actually came.

        Nothing here is a cue. A cue happens once a flight because the flight
        reached a point; this happens as often as it is asked for, and two
        coffees on one flight is not a bug.
        """
        settings = self.config.immersion
        if not settings.enabled or said is None:
            return False
        if not settings.interphone:
            return False
        # The cabin switch silences the cabin, including its answers. The
        # ground crew are not the cabin and are not the other seat, so they
        # are only ever behind the immersion switch itself.
        if said.who == interphone.CABIN and not settings.cabin:
            CREW.write("ask", answered=False, who=said.who, what=said.what,
                       why="immersion.cabin")
            return False
        if said.who == interphone.FIRST_OFFICER:
            if not settings.copilot:
                CREW.write("ask", answered=False, who=said.who,
                           what=said.what, why="immersion.copilot")
                return False
            if self._told(said):
                return True
            # The checklists take whatever is theirs; an address with
            # nothing after it, and no checklist waiting, is answered below.
            if said.what != interphone.ATTENTION or self.checklists.waiting:
                refused = self._checklists_refused()
                if refused:
                    CREW.write("ask", answered=False, who=said.who,
                               what=said.what, why=refused)
                    return False
                self.checklists.hear(said)
                CREW.write("ask", answered=True, who=said.who,
                           what=said.what, checklist=said.checklist,
                           answers=list(said.answers), value=said.value,
                           heard=said.text, addressed=said.addressed)
                return True
            self.checklists.spoken_to()

        key = answer or f"{said.who}_{said.what}"
        book = ANSWERS.get(self._language, ANSWERS["en"])
        script = book.get(key) or ANSWERS["en"].get(key)
        if not script:
            # Addressed, understood, and nothing written for it. Better to
            # answer the address than to leave a pilot talking to a cabin
            # that does not react at all.
            key = f"{said.who}_{interphone.ATTENTION}"
            script = book.get(key) or ANSWERS["en"].get(key)
        if not script:
            CREW.write("ask", answered=False, who=said.who, what=said.what,
                       why="there are no words for it")
            return False

        index = self.state.variants.get(key)
        index = (self._seed >> 5) % len(script) if index is None else (
            (index + 1) % len(script))
        self.state.variants[key] = index

        try:
            words = self._words(self._session, self._now)
        except Exception:
            # The crew are scenery. A flight with no session yet, or an
            # airport lookup that raised, is not a reason to leave the pilot
            # talking to an aeroplane that does not answer.
            log.debug("could not fill in the crew's words", exc_info=True)
            words = {}
        at = time.monotonic() + self.ANSWER_DELAY_S
        with self._lock:
            for line in script[index]:
                at += line.after_s
                try:
                    text = line.text.format(**words)
                except (KeyError, IndexError):
                    text = line.text
                self.state.queue.append(
                    _Pending(at=at, line=replace(line, text=text), cue=key,
                             expires=at + line.patience_s))
                at += 1.2 + len(text.split()) / 2.6
            self.state.queue.sort(key=lambda p: p.at)
        CREW.write("ask", answered=True, who=said.who, what=said.what,
                   key=key, heard=said.text, addressed=said.addressed,
                   language=self._language)
        log.info("crew: answering %s", key, extra={"key": key})
        return True

    # How long the aeroplane takes to answer. Not instant: the pilot has just
    # let go of the transmit bar, and a reply that begins before they have
    # sounds like a machine that was waiting rather than a person who was
    # listening.
    ANSWER_DELAY_S = 1.2

    # ------------------------------------------------------------------
    # what the other seat says about a clearance
    # ------------------------------------------------------------------

    def confirm(self, instruction) -> None:
        """The first officer reads the numbers back to you, off the radio.

        Not a readback. The controller is still waiting for one; this is the
        pilot monitoring saying what they heard so that two people in the
        aeroplane have the same number. It is the single most useful thing a
        first officer does and it is why the setting exists.
        """
        settings = self.config.immersion
        if not (settings.enabled and settings.copilot and settings.confirmations):
            return
        if instruction is None or not getattr(instruction, "values", None):
            return
        text = confirmation(instruction, self._language)
        if not text:
            return
        with self._lock:
            # A moment behind the controller, so it lands after the
            # transmission rather than under it.
            self.state.queue.append(_Pending(
                at=time.monotonic() + 2.5,
                line=Line(FIRST_OFFICER, text, INTERCOM),
                cue="confirm", instruction=instruction))
            self.state.queue.sort(key=lambda p: p.at)

    # ------------------------------------------------------------------
    # the words that go into the words
    # ------------------------------------------------------------------

    def _words(self, session, state, language: str = "") -> dict[str, str]:
        """What fills the blanks in a line, in ``language`` (the crew's own
        when empty).

        The people keep their names in any language. The English repeat of a
        French welcome is the same cabin manager, not a second one with an
        English name.
        """
        settings = self.config.immersion
        # Either may be missing: an answer to the pilot is built off the
        # situation loop, and the crew can be spoken to before the first
        # aircraft state has arrived.
        session = session if session is not None else self._session
        state = state if state is not None else self._now
        callsign = session.aircraft.callsign if session else None
        destination = session.destination if session else None
        departure = session.departure if session else None

        language = language or self._language
        airline = settings.airline.strip() or _airline_from(callsign, language)
        # Where the flight is going. Failing a filed destination, the field
        # the aeroplane is actually at -- which is what makes "welcome to
        # {destination}" work on landing for a flight nobody filed a plan
        # for, and it is right far more often than "our destination" is.
        arrival = destination
        if arrival is None and self.here is not None:
            try:
                arrival = self.here()
            except Exception:
                log.debug("could not find the field below", exc_info=True)
        where = _place(arrival, language)
        temperature, local = self._destination_weather(arrival, language)

        # Who is in the back, and what they are called. Written down as well
        # as spoken: once the cabin manager has said their name, a pilot may
        # use it to call them, and the parser is given this list to match on.
        crew = _cabin_names(self._seed, self._language,
                            self._gender_for(PURSER))
        self.state.named = crew

        return {
            "airline": airline,
            "service": _service(callsign, airline, language),
            "origin": _place(departure, language),
            "destination": where,
            # The pilot's own captain, where they have said who that is.
            # Said exactly as it was typed: "Captain {captain}" is how every
            # line is written, so a full name reads correctly and so does a
            # surname on its own.
            "captain": (settings.captain_name.strip()
                        or CAPTAIN_NAMES[self._seed % len(CAPTAIN_NAMES)]),
            "purser": crew[0],
            "crew": _join(crew[1:], language),
            # Against the region the flight is in, so the captain and the
            # controller call the same level by the same name.
            "cruise": _level(getattr(state, "altitude_ft", 0.0), language,
                             transition_altitude(
                                 getattr(departure, "ident", "")
                                 or getattr(arrival, "ident", ""))),
            "time": _duration(session, state, language),
            "local": local,
            "temperature": temperature,
            "runway": (_crew_runway(session, state)
                       or _say(language, "in_use")),
            # The notices' figures, which always come with the notice
            # (_run_notices); empty here so no line can reach the speaker
            # with a brace in it.
            "qnh": "", "set": "", "frequency": "", "side": "",
        }

    def _destination_weather(self, airport,
                             language: str = "") -> tuple[str, str]:
        """Temperature and local time at the far end, if either is known."""
        language = language or self._language
        temperature = _say(language, "pleasant")
        if airport is not None and self.weather_for is not None:
            try:
                weather = self.weather_for(airport.ident)
                temperature = _say(language, "degrees",
                                   degrees=round(weather.temperature_c))
            except Exception:
                log.debug("no weather for the arrival announcement",
                          exc_info=True)
        return temperature, _clock_now(language, self._local_hour(airport))

    def _gender_for(self, position: str) -> str:
        """The sex the settings ask for in one seat, or "" for either.

        The first officer's setting is the first officer's. It used to be
        the captain's as well, and so was the pinned voice, which is how the
        captain's welcome came out in the first officer's voice from the back
        of the aeroplane: the co-pilot making the cabin's announcements.

        A pinned voice that cannot speak the crew's language is replaced by
        an automatic cast, and keeps its sex: a pilot who picked a woman
        still hears one.
        """
        settings = self.config.immersion
        if position == FIRST_OFFICER:
            wanted, pinned = settings.copilot_gender, self._pinned(position)
        elif position in (PURSER, CABIN):
            wanted, pinned = settings.cabin_gender, self._pinned(position)
        else:
            # The captain and the ground crew. Nobody has a setting for
            # either, so they are cast from the aeroplane and left alone.
            return ""
        if wanted in ("m", "f"):
            return wanted
        return voice_gender(pinned) if pinned else ""

    def _pinned(self, position: str) -> str:
        """The voice the settings name for one seat, as the settings say it.

        One person each. The cabin voice is the cabin manager's: the crew
        member who answers them is somebody else, and giving them the same
        pin made the purser call the doors and then answer herself.
        """
        settings = self.config.immersion
        if position == FIRST_OFFICER:
            key = settings.copilot_voice
        elif position == PURSER:
            key = settings.cabin_voice
        else:
            return ""
        key = (key or "").strip()
        return "" if key == "auto" else key

    def _voice_for(self, position: str) -> str:
        """The pinned voice for one seat, able to speak the crew's language.

        A Supertonic speaker is the same person in any language, so the pin
        follows the crew into it. Anything else speaks one language, and a
        pin that cannot speak this crew's is set aside for an automatic cast
        rather than being made to read words it has no model for -- an
        English voice with French phonemes pushed through it is not a French
        purser, it is an accent nobody can place.
        """
        key = self._pinned(position)
        if not key:
            return ""
        spoken = in_language(key, self._language)
        if not spoken and key not in self._unspoken:
            self._unspoken.add(key)
            CREW.write("voice", who=position, voice=key,
                       why=f"it does not speak {self._language}, which the "
                           f"crew speak on this flight",
                       language=self._language)
        return spoken

    def _taken_by_others(self, position: str) -> tuple[str, ...]:
        """Voices another seat already speaks in, which this one must not draw.

        The two pinned seats avoid each other's pins. The two that are never
        pinned, the captain and the cabin crew member, are cast after them
        and avoid whoever everybody before them turned out to be: a French
        crew has so few voices that the purser and the crew member answering
        her both drew the same one, and so did the first officer and the
        captain.
        """
        if position in (FIRST_OFFICER, PURSER):
            other = PURSER if position == FIRST_OFFICER else FIRST_OFFICER
            key = self._voice_for(other)
            return (key,) if key else ()
        if position not in (CAPTAIN, CABIN):
            return ()
        before = [FIRST_OFFICER, PURSER] + ([CAPTAIN] if position == CABIN
                                            else [])
        cast = getattr(self.synth, "cast", None)
        taken: list[str] = []
        for seat in before:
            key = self._voice_for(seat)
            if not key and cast is not None:
                try:
                    key = cast(self._callsign or "crew", seat,
                               self._callsign or "crew",
                               language=self._language,
                               gender=self._gender_for(seat),
                               accent=self._accent(),
                               # What that seat's own render will avoid, so
                               # the answer here is the voice it gets.
                               avoid=(self._taken_by_others(seat)
                                      if seat != CAPTAIN else tuple(taken)))
                except Exception:
                    log.debug("could not cast the %s", seat, exc_info=True)
                    key = ""
            if key:
                taken.append(key)
        return tuple(taken)

    def _accent(self) -> str:
        """Which accent pool the crew are cast from.

        Their own. A crew speaking their own language are never an accent
        produced by substituting phonemes -- that is for a controller
        speaking English at a foreign field -- so a French crew are French
        voices and an English-speaking one is British or American. American
        where the airline is, or the registration, or the field it left from;
        British everywhere else.

        This used to be the callsign, read as though it were an airport: SWR
        is not in Portugal and THY is not in Spain, but that is where their
        crews' accents came from.
        """
        language = self._language
        if language != "en":
            return language
        code = _airline_code(self._callsign)
        if code:
            try:
                from ..operators import by_icao

                found = by_icao(code)
            except Exception:                            # pragma: no cover
                found = None
            if found is not None and found.home:
                home = accent_for(found.home[0].ljust(4, "X"))
                return home if home in ("us", "gb") else "gb"
        if self._callsign.upper().startswith("N"):
            return "us"
        departure = getattr(self._session, "departure", None)
        field = accent_for(getattr(departure, "ident", "") or "")
        return field if field in ("us", "gb") else "gb"

