from __future__ import annotations

from ._shared import *
from ._shared import (
    _ORIG_BOARDING_BED,
    _about_how_long,
    _after_dark,
    _airline_code,
    _cached_boarding_bed,
    _manner,
    _Pending,
    _speaker_for,
    _stable_number,
    _warm_boarding_bed,
)


class CabinMixin:
    def __init__(self, config, synth, player, emit=None, weather_for=None,
                 here=None, announcements=None, radio_busy=None, ground=None,
                 fo_radio_busy=None, fresh=None):
        self.config = config
        self.synth = synth
        self.player = player
        # Whether the frequency is in use. The cabin has its own audio path so
        # that a controller never queues behind a safety demonstration, and
        # the price of that is two people talking at once -- which is what a
        # pilot actually hears, and it is worse than either of them waiting.
        # So the path stays separate and the cabin yields: the flight deck and
        # the cabin hold their tongue while the radio is live, and the radio
        # never has to wait for them.
        self.radio_busy = radio_busy or (lambda: False)
        # The call on the frequency itself uses the narrower answer: AI
        # traffic being synthesised is not yet a voice the crew can hear,
        # while controller and pilot renders still are transmissions to
        # wait behind. Without the distinction a busy field's render lane
        # can hold the first officer off through silence after silence.
        self.fo_radio_busy = fo_radio_busy or self.radio_busy
        self.emit = emit or (lambda *a, **k: None)
        self.weather_for = weather_for
        # The pilot's own recordings, if they have put any anywhere.
        self.announcements = (announcements if announcements is not None
                              else AnnouncementLibrary())
        # The airport the aeroplane is at, when anything can say. Used only
        # to fill in a destination nobody filed.
        self.here = here
        # What the ground handling is doing, if anything is reading it. Read
        # and never written: the cabin does not call tugs, it only wants to
        # know when the one outside has finished, because that is when the
        # manager picks up the handset.
        self.ground = ground
        self.state = CrewState()
        self._lock = threading.Lock()
        # One simulator variable read now rather than when the rotation
        # reaches it, or None: what the first officer looks at before saying
        # the aeroplane disagrees with the pilot. Read only, ever.
        self.fresh = fresh
        # The checklists, run with the pilot (meridianatc.atc.checklist). Their
        # lines go through the queue below, so they wait for the radio like
        # everything else in here.
        self.checklists = ChecklistRunner(
            say=self._say_checklist, quiet=self._checklist_quiet,
            fresh=self._fresh_value, references=self._reference,
            free=self._nobody_talking, settle_s=OFFER_SETTLE_S,
            on_clear=self._purge_checklist_queue)
        # The class of aeroplane the checklists are for, and when the files
        # were last looked at (they are read again when they change).
        self._class: aircraft_class.AircraftClass | None = None
        self._book_read_at = 0.0
        self.profile_question = ""
        # The simulator's title for the model, which a study-level add-on's
        # checklist file is matched on.
        self._title = ""
        # The callouts (meridianatc.atc.callouts), and what the pilot said that
        # they depend on: their speeds, their minimums, and how much they
        # want to hear ("normal", "quiet", "callouts").
        self.callouts = Callouts()
        self.cockpit = "normal"
        self._stated = vspeeds.Stated()
        self.callout_minimums: float | None = None
        # Where the circuit puts the aeroplane, when the engine can say:
        # ``() -> circuit.Position | None``.
        self.circuit = None
        # The second pair of eyes (meridianatc.atc.notices): the reserve the
        # pilot stated, and when the controller's QNH was last seen to
        # change, which is when the altimeter starts being late.
        self.notices = Notices()
        # What the engine can tell the first officer, for the pilot's
        # questions: ``(name) -> (callsign, mhz) | None`` and
        # ``() -> (place, nm) | None``.
        self.frequency_for = None
        self.distance_to_field = None
        # The radio, handed over (Phase 4.2): the engine builds the call,
        # ``(kind) -> (text, why_not)``, and sends it, ``(text) -> None``.
        # The call waits in the queue like any line of the first officer's;
        # it is sent once it has been heard, then the radio is handed back.
        self.radio_call = None
        self.transmit = None
        # The model advisor (meridianatc.llm.decisions), when the engine
        # wires one in: it may word the answers above, never decide them.
        self.advisor = None
        # The pick it last made over a set of due notices: (signature,
        # answer, when), so a standing condition is not re-asked every pass.
        self._notice_pick = None
        self._radio_call_at: tuple[float, str] | None = None
        self.reserve_gal = 0.0
        self.reserve_lb = 0.0
        self._qnh_seen = 0.0
        self._qnh_at = 0.0
        # When a checklist line of the first officer's was last played, so a
        # bare "say again" after the controller has spoken is the controller's.
        self._checklist_said_at = 0.0
        self._first_officer_name = ""
        # A stable per-flight number, so the captain, the casting and the
        # choice of wording are the same on a re-fly of the same aeroplane.
        self._seed = 0
        self._callsign = ""
        self._language = "en"
        # What the flight was begun in, kept so that a settings change in
        # the middle of it can work the crew's language out again.
        self._language_heard = "en"
        # Pinned voices already reported as unable to speak the crew's
        # language, so the log says it once rather than on every line.
        self._unspoken: set[str] = set()
        # Which voice each seat was actually cast in, in the crew's own
        # language, so the English repeat can be the same person when the
        # engine has one who speaks both.
        self._cast: dict[str, str] = {}
        self._type = ""
        # When the flight was paused, if it is. Everything on the clock is
        # pushed along by however long that lasts.
        self._held_at: float | None = None
        # The last aircraft state seen, which is what a queued line is checked
        # against when it comes due rather than when it was queued.
        self._now: object = None
        # And the flight it belongs to, kept for the same reason: an answer
        # to something the pilot just said is built outside the situation
        # loop and has no state handed to it.
        self._session: object = None
        # Since when the queue has been held, and when that was last written
        # down. A cabin that cannot get a word in is the failure with no error
        # in it, so it is timed rather than left to be inferred.
        self._blocked_since = 0.0
        self._blocked_said = 0.0
        # Said once per session: a synthesiser that cannot render a crew line
        # will not render the next one either.
        self._render_reported = False
        # The failure a lane render left behind, for _rendered to report.
        self._last_render_error = None
        # Which (cue, reason) pairs have already been written down, so a
        # refusal that is true on every pass of the situation loop is one row
        # rather than four a second.
        self._noted: set[tuple[str, str]] = set()

    # ------------------------------------------------------------------
    # setup
    # ------------------------------------------------------------------

    @property
    def enabled(self) -> bool:
        return bool(self.config.immersion.enabled)

    @property
    def language(self) -> str:
        """Which language the crew are speaking on this flight.

        Read from outside as well: what the pilot says to the cabin is
        matched against the language the cabin is answering in, not the one
        the controller works.
        """
        return self._language

    def begin(self, session: FlightSession, language: str = "en") -> None:
        """A new flight: forget everything the last crew did."""
        with self._lock:
            self.state = CrewState()
            self._noted.clear()
        self._session = session
        self._callsign = session.aircraft.callsign.written if session else ""
        self._seed = _stable_number(self._callsign or "meridianatc")
        self._language_heard = language
        self._unspoken.clear()
        self._cast.clear()
        self._language = self._spoken_language(language)
        self._held_at = None
        self._radio_call_at = None
        self._now = None
        self._blocked_since = 0.0
        self._type = session.aircraft.type_code if session else ""
        self._first_officer_name = ""
        self._class = None
        # The profile the simulator's aeroplane suggests instead of the one
        # the pilot chose, once per flight, for the panel to ask about.
        self.profile_question = ""
        self._book_read_at = 0.0
        self._checklist_said_at = 0.0
        self.callouts.begin()
        self.notices.begin()
        self._notice_pick = None
        self.reserve_gal = self.reserve_lb = 0.0
        self._qnh_seen = self._qnh_at = 0.0
        self.cockpit = "normal"
        self._stated = vspeeds.Stated()
        self.callout_minimums = None
        self.checklists.begin(None, language=self._language,
                              advisor=self.advisor)
        self._know_the_aeroplane(None, session)
        CREW.write("flight", callsign=self._callsign, type=self._type,
                   language=self._language,
                   first_officer=self.first_officer_names()[0],
                   copilot=self._voice_for(FIRST_OFFICER),
                   cabin=self._voice_for(PURSER),
                   settings={
                       name: getattr(self.config.immersion, name)
                       for name in ("enabled", "copilot", "cabin", "callouts",
                                    "checklists", "briefings", "announcements",
                                    "service", "chimes", "boarding_music",
                                    "recordings", "verbosity", "volume")
                   })

    def _spoken_language(self, language: str) -> str:
        """Which language the crew speak on this flight.

        Three answers, in order, and only ever one there are lines for.

        *A pinned voice.* Picking a German first officer is a pilot saying
        what they want to hear, and answering them in English is the setting
        doing nothing at all -- with a text-driven engine like Supertonic it
        is doing *literally* nothing, because the German and the English
        catalogue entries are the same ten speakers and differ only in the
        language they are asked to read.

        *The operator.* A crew belong to the airline, not to the ground
        underneath them, and they do not change at a border: a Swiss crew
        flying Zurich to Prague speaks German for the whole flight, including
        the arrival announcement. That is the opposite of the rule the
        *controller* follows -- see :func:`meridianatc.atc.language.reply_language`,
        which does hand you to an English-speaking Prague -- and it is the same
        rule the other aeroplanes on the frequency already use, in
        :data:`meridianatc.atc.operators.OPERATORS`.

        *The field the flight starts at.* For a private registration, which
        has no operator to belong to. This was the whole of the rule, and it
        is what made a Czech Airlines departure from Zurich come with a German
        cabin crew.

        Naming a Spanish voice does not invent a Spanish cabin: there are no
        Spanish lines, so the crew keep their own language and that voice
        speaks it, which is a foreign-sounding first officer rather than a
        silent one.

        Two things go ahead of all three. ``immersion.language``, when it is
        set, is the pilot saying which language outright, and it used to be
        read by nothing at all. And a pinned voice only decides the language
        if the *other* pinned voice can speak it too. A French first officer
        and a British purser used to make a French crew, and the purser --
        an English model with no French in it -- was then quietly dropped for
        an automatic French cast, so changing the cabin voice changed
        nothing. A Supertonic speaker is the same person in every language
        and bends to the other pin; a Kokoro or Piper voice is one language
        and cannot, so it is the one that decides.
        """
        settings = self.config.immersion
        chosen = (settings.language or "auto").strip().lower()[:2]
        if chosen in SCRIPTS:
            return chosen
        pins = [key for key in (settings.copilot_voice, settings.cabin_voice)
                if key and key != "auto" and voice_language(key)]
        for key in pins:
            spoken = voice_language(key)
            if spoken in SCRIPTS and all(in_language(other, spoken)
                                         for other in pins):
                return spoken
        order = self._cabin_order(say_skipped=True)
        if order:
            return order[0]
        return language if language in SCRIPTS else "en"

    def _cabin_order(self, say_skipped: bool = False) -> tuple[str, ...]:
        """The airline's announcement languages this crew can actually read.

        English last; () for something that is not an airline. A language
        with no lines, or that no installed engine can speak, is left out --
        never replaced, because the replacement would be English and English
        is already at the end. ``say_skipped`` logs what was left out, once
        when the crew are chosen rather than on every announcement.
        """
        from ..operators import cabin_languages

        readable, skipped = [], []
        for code in cabin_languages(_airline_code(self._callsign)):
            why = self._unreadable(code)
            if why:
                skipped.append(f"{code} ({why})")
            else:
                readable.append(code)
        if skipped and say_skipped:
            log.info("crew: %s skips %s; announcing in %s", self._callsign,
                     ", ".join(skipped), ", ".join(readable) or "nothing")
        return tuple(readable)

    def _unreadable(self, code: str) -> str:
        """Why the cabin cannot announce in this language, or ""."""
        if code not in SCRIPTS:
            return "no crew lines"
        speaks = getattr(self.synth, "speaks", None)
        if callable(speaks):
            try:
                if speaks(code) is False:
                    return "no voice speaks it"
            except Exception:                            # pragma: no cover
                log.debug("could not ask about %s", code, exc_info=True)
        return ""

    def voices_changed(self) -> None:
        """A crew voice, sex or language was changed in the settings.

        Heard on the next line rather than at the next flight. What is
        already rendered is thrown away, since it was rendered in the old
        voice, and if the change moves the crew into another language, what
        is still queued goes too: it was written in the old one, and French
        read by the English voice just picked is the accent this was fixing.
        """
        if self._session is None:
            return
        language = self._spoken_language(self._language_heard)
        with self._lock:
            if language != self._language:
                self.state.queue = [p for p in self.state.queue
                                    if p.recording is not None]
                self.state.named = ()
                self._first_officer_name = ""
            for pending in self.state.queue:
                pending.voice = None
            self._cast.clear()
        was, self._language = self._language, language
        self.checklists.use(self.checklists.book, language=language)
        CREW.write("voices", language=language, was=was,
                   copilot=self._voice_for(FIRST_OFFICER),
                   cabin=self._voice_for(PURSER))

    def stop(self) -> None:
        """Silence the cabin, now. Used when the switch is turned off."""
        self.checklists.drop()
        with self._lock:
            self.state.queue.clear()
            self.state.applause_at = self.state.applause_until = 0.0
        self.music(False)
        try:
            self.player.clear()
        except Exception:
            log.debug("could not clear the cabin player", exc_info=True)

    def hold(self) -> None:
        """Stop talking, but do not forget what was still to be said.

        For a simulator that has been paused or a pilot who has gone into the
        menus. Unlike :meth:`stop` the queue survives, because the flight
        has not ended -- it is waiting. What is cut is the line in the middle
        of being spoken, since finishing a cabin announcement into a menu
        screen is exactly the thing being fixed.

        The clock is pushed along with the pause. Without that, a queue held
        for ten minutes comes back due all at once and the cabin says six
        things in a row on the first tick after the menu closes.
        """
        now = time.monotonic()
        with self._lock:
            if self._held_at is None:
                self._held_at = now
        self.checklists.pause()
        # The music goes too. A paused simulator is a paused aeroplane, and a
        # bed looping over a menu screen is the same complaint as a purser
        # doing it -- except that this one would run for as long as the pilot
        # was away. It comes back with the rest of the queue on the resume.
        self._bed(False)
        try:
            self.player.clear()
        except Exception:
            log.debug("could not clear the cabin player", exc_info=True)

    def _resume(self) -> None:
        """Give back the time that passed while nothing was happening."""
        with self._lock:
            if self._held_at is None:
                return
            held, self._held_at = self._held_at, None
            waited = max(0.0, time.monotonic() - held)
            for pending in self.state.queue:
                pending.at += waited
                if getattr(pending, "expires", 0.0):
                    pending.expires += waited
                if getattr(pending, "stale_at", 0.0):
                    pending.stale_at += waited
            if self.state.levelled_at:
                self.state.levelled_at += waited
            if self.state.last_chatter:
                self.state.last_chatter += waited
            # The push, likewise. A pause while the tug is attached would
            # otherwise come back as an aeroplane that has been standing
            # still for ten minutes, and the cabin would welcome everybody
            # aboard in the middle of the push.
            if self.state.still_since:
                self.state.still_since += waited
            # Only if it had not already begun. Music that was playing when
            # the pause started is due again the moment the pause ends;
            # pushing its time along would leave the cabin silent for as long
            # as the pilot had been in the menus.
            if self.state.music_at > held:
                self.state.music_at += waited

    # ------------------------------------------------------------------
    # what is switched on
    # ------------------------------------------------------------------

    def wants(self, cue: str) -> bool:
        """Whether this cue is switched on at all."""
        return not self.refused(cue)

    def refused(self, cue: str) -> str:
        """Which setting stops this cue, by name, or "" if nothing does.

        The name rather than a yes or no, because "the first officer said
        nothing" has eleven possible answers here and ten of them are a switch
        the pilot could turn on. Answering with the switch is the difference
        between a bug report and a setting.
        """
        settings = self.config.immersion
        if not settings.enabled:
            return "immersion.enabled"
        group = CUE_GROUPS.get(cue, "")
        if not group:
            return "unknown cue"
        # There is no cabin in a light aeroplane or a helicopter: no purser,
        # no passengers to address, no boarding music. It used to be the
        # switches alone, and a C172 got the safety demonstration.
        if GROUP_SIDE.get(group) == "cabin" and not self._profile().cabin:
            return "flight.profile"
        # The one cue with a switch of its own. It is in the announcements
        # group because that is where the moment belongs, but it is not
        # somebody speaking, and a pilot who wants the purser and not the
        # music has to be able to say so without losing the purser.
        if cue == "boarding_music" and not settings.boarding_music:
            return "immersion.boarding_music"
        side = GROUP_SIDE.get(group, "copilot")
        if side == "copilot" and not settings.copilot:
            return "immersion.copilot"
        if side == "cabin" and not settings.cabin:
            return "immersion.cabin"
        for name in ("callouts", "checklists", "briefings", "announcements",
                     "service"):
            if group == name and not getattr(settings, name):
                return f"immersion.{name}"
        if group == "chatter" and settings.verbosity != "chatty":
            return "immersion.verbosity is not chatty"
        if settings.verbosity == "quiet" and group not in ("callouts",
                                                           "notices"):
            return "immersion.verbosity is quiet"
        if self._fo_flies():
            # The aeroplane's own first officer is at the controls. A
            # notice for the pilot about a switch the FO owns is a note
            # it is writing to itself, and a piece of chatter is noise
            # over the calls it is actually making. The safety notices
            # stay: they report the aeroplane, whoever flies it, and one
            # of them is how the flight deck learns the FO forgot.
            if group == "notices" and cue not in SAFETY_NOTICES:
                return "the first officer is flying"
            if group == "chatter":
                return "the first officer is flying"
        # "Taxi checklist complete" about a checklist nobody ran. Where the
        # first officer runs them with the pilot, it offers instead.
        if cue in self.RUN_WITH_THE_PILOT and not self._checklists_refused():
            return "the first officer runs this checklist with the pilot"
        # What the pilot asked for on the flight deck.
        if group == "notices" and not settings.first_officer.notices:
            return "immersion.first_officer.notices"
        # A quiet cockpit is broken for what is unsafe, as a sterile one is.
        if side == "copilot" and self.cockpit == "quiet" \
                and cue not in SAFETY_NOTICES:
            return "the pilot asked for a quiet cockpit"
        if side == "copilot" and self.cockpit == "callouts" \
                and group not in ("callouts", "notices"):
            return "the pilot asked for callouts only"
        # Spoilers and reversers are an airliner's.
        if cue == "touchdown" and self._class is not None \
                and self._class.name != aircraft_class.AIRLINER:
            return "the rollout calls are an airliner's"
        return ""

    # The cues that recite a checklist as done.
    RUN_WITH_THE_PILOT = frozenset({"taxi", "before_takeoff", "after_takeoff",
                                    "approach", "taxi_in"})

    # ------------------------------------------------------------------
    # the flight, watched
    # ------------------------------------------------------------------

    def _has_queued(self) -> bool:
        """Whether the cabin still has lines waiting to be spoken."""
        with self._lock:
            return bool(self.state.queue)

    def follow(self, previous, state, session: FlightSession | None) -> None:
        """One pass over the aircraft state. Called from the situation loop."""
        if session is None:
            return
        self._session = session
        if not self.enabled:
            if self.state.music_on:
                self.stop()
            if state.paused:
                self.hold()
                return
            self._resume()
            # Always keep aircraft class and checklist book synced even when cabin announcements are off.
            self._know_the_aeroplane(state, session)
            if self._fo_flies() or getattr(self.checklists, "has_work", False):
                self._drain()
                self._send_the_call()
                self._run_checklists(state, session)
            elif self._has_queued():
                self.stop()
            return

        if state.paused:
            # Nothing is happening in the aeroplane, so nobody in it has
            # anything to say about it.
            self.hold()
            return
        self._resume()

        self._watch_switches(state)
        self._drain()
        self._send_the_call()
        self._run_checklists(state, session)
        self._run_music()
        self._run_applause(state)
        if previous is None:
            return

        if state.altitude_ft is not None:
            self.state.highest_ft = max(self.state.highest_ft, state.altitude_ft)

        self._watch_ground(previous, state, session)
        self._watch_push(previous, state, session)
        self._watch_takeoff(previous, state, session)
        self._watch_climb(previous, state, session)
        self._watch_cruise(state, session)
        self._watch_descent(previous, state, session)
        self._watch_landing(previous, state, session)
        self._run_callouts(previous, state, session)
        self._run_notices(previous, state, session)
        self._relay_notes(session, state)

    def _relay_notes(self, session, state) -> None:
        """What the controller's watches want said in the cockpit.

        The watches queue (cue, substitutions) pairs on the session's
        ``crew_notes`` when they see something coming -- a conflict
        predicted, a number in the queue, the tower at the hold. One is
        fired a pass so they pace like speech rather than a burst, and
        ``again=True`` because "number two" becoming "number three" is a
        new remark, not a repeat.
        """
        notes = getattr(session, "crew_notes", None)
        if not notes:
            return
        cue, extra = notes.pop(0)
        self._fire(cue, session, state, again=True, extra=extra)

    def _watch_switches(self, state) -> None:
        """Keep the aeroplane itself, and note which switches it really has.

        Only ever adds. A sign that was on during the taxi and is off in the
        cruise has still been seen, and it is the *seen* that says this
        aeroplane models one -- which is what the cabin needs to know before
        it will believe an off.
        """
        self._now = state
        if getattr(state, "seatbelt_sign", False):
            self.state.switches.add("seatbelt")
        if getattr(state, "beacon_light", False):
            self.state.switches.add("beacon")

    # -- on the ground, before it moves ---------------------------------

    def _watch_ground(self, previous, state, session) -> None:
        phase = session.phase
        # Any of the phases that mean "still on the stand", not only the
        # first. Taking an IFR clearance moves the flight to CLEARED, and a
        # pilot who asks for their clearance early -- which is most of them --
        # was out of PREFLIGHT before anybody had finished boarding, and lost
        # the welcome and the music along with it.
        if phase in AT_THE_STAND and state.engines_running:
            self._fire("boarding", session, state)
            # Under the welcome, and then the call that everybody is aboard.
            # A pilot's own recording is played the way any other is; failing
            # one, the music is a bed rather than a queue item, because it
            # runs until the aeroplane moves rather than for its own length.
            self._fire("boarding_music", session, state, delay=30.0)
            self._fire("boarding_complete", session, state, delay=150.0)
        if previous.parking_brake and not state.parking_brake and state.on_ground:
            self.state.off_stand = True
            off_at_the_stand = phase in AT_THE_STAND
            # The brakes are off, so the aeroplane is going somewhere and
            # boarding is over. The music stops here rather than at the end
            # of its loop: the whole point of it was the wait, and the wait
            # is finished.
            self.music(False)
            self._fire("doors_closed", session, state)
            if off_at_the_stand:
                self._fire("pushback", session, state, delay=8.0)
            # The captain, once the push is actually under way. Late enough
            # that the first officer has called the brakes released and the
            # purser has armed the doors, because a captain who welcomes you
            # aboard before the crew have closed up is a captain talking over
            # his own cabin.
            self._fire("captain_welcome", session, state, delay=26.0)
        if phase in (Phase.TAXI_OUT, Phase.PUSHBACK) and state.ground_speed_kt > 5:
            self._fire("taxi", session, state)
            # The cabin manager's welcome, if the push did not already
            # produce it. Most flights are pushed and it belongs to the end
            # of that; a flight that taxis off its own stand is not a flight
            # with no cabin, and this is when a real crew would make it.
            self._fire("cabin_welcome", session, state, delay=4.0)
            # The demonstration runs while the aeroplane taxis, which is when
            # it happens and is also the only part of a flight with four
            # uninterrupted minutes in it.
            self._fire("pre_safety_briefing", session, state, delay=18.0)
            self._fire("safety_briefing", session, state, delay=25.0)
        if phase in (Phase.HOLDING_SHORT, Phase.LINED_UP):
            self._fire("cabin_secure", session, state)
            self._fire("cabin_secure_reply", session, state, delay=12.0)
            # Lights down for a night departure, which is a thing a recording
            # says and a written template cannot.
            if _after_dark(self._local_hour()):
                self._fire("cabin_dim", session, state, delay=6.0)
        if session.cleared_takeoff and state.on_ground:
            self._fire("before_takeoff", session, state)

    # How long the aeroplane has to have been stationary before a push is
    # over. A tug stops and starts -- for a turn, for a marshaller, for the
    # engine start -- and a welcome announcement made into one of those
    # pauses is made over the top of the rest of the push.
    PUSH_SETTLED_S = 6.0
    # Above this it is moving. Below it, the number is drift and rounding.
    ROLLING_KT = 0.6

    def _watch_push(self, previous, state, session) -> None:
        """The cabin manager's welcome, once the aeroplane is off the stand.

        The end of a push is a moment nothing reports. The phase machine does
        not have one -- PUSHBACK runs on into TAXI_OUT when the aeroplane
        starts moving forwards, which is after this -- and the simulator has
        no variable that says a tug has been disconnected.

        So it is watched rather than asked for, two ways. GSX knows, when GSX
        is there and something can read it. Failing that, an aeroplane whose
        brakes came off at the stand, which then rolled, and which has been
        still for a few seconds since, has been pushed and is now sitting
        waiting to taxi -- and that is exactly when the announcement is made.
        """
        if not state.on_ground:
            return
        # Nothing before the brakes have come off at the stand: an aeroplane
        # shunted around the apron before anybody boarded is not a departure.
        if not self.state.off_stand:
            return

        ground = self._ground()
        if ground is not None and getattr(ground, "being_pushed", False):
            self.state.pushing = True
        if abs(state.ground_speed_kt) > self.ROLLING_KT:
            self.state.pushing = True
            self.state.still_since = 0.0
            return
        if not self.state.pushing:
            return

        now = time.monotonic()
        if not self.state.still_since:
            self.state.still_since = now
        settled = (now - self.state.still_since) >= self.PUSH_SETTLED_S
        if ground is not None and getattr(ground, "pushback_done", False):
            settled = True
        if settled:
            # A breath after the tug has gone, not the instant it stops.
            self._fire("cabin_welcome", session, state, delay=6.0)

    def _ground(self):
        """What the ground handling is doing, or None if nobody is reading it.

        Wrapped because the cabin must never be the thing that raises: the
        source is somebody else's integration and the worst it may cost here
        is one announcement arriving off a clock instead of off a tug.
        """
        if self.ground is None:
            return None
        try:
            return self.ground()
        except Exception:
            log.debug("could not read the ground handling", exc_info=True)
            return None

    # -- the roll and the climb -----------------------------------------

    # What the crew say on the ground and nowhere else.
    #
    # A departure is more words than a short taxi has room for: the
    # demonstration alone is six paragraphs, and at a field where the holding
    # point is two minutes from the stand the cabin can still be on the
    # lifejackets when the wheels leave the ground. Said in the right order
    # and whole, it is then a purser pointing out the floor-level lighting at
    # three thousand feet -- which is the same complaint arriving by a
    # different road.
    #
    # So what has not been said by the time the aeroplane rotates has been
    # overtaken by the flight, exactly as a callout is, and it goes the same
    # way. Only what is still queued: a line already on the speaker is played
    # out rather than cut off, because a cabin announcement that stops
    # mid-sentence is a fault and a cabin announcement that stops between
    # paragraphs is a crew who ran out of taxi.
    AT_THE_STAND_ONLY = frozenset({
        "boarding", "boarding_complete", "boarding_music", "doors_closed",
        "pushback", "captain_welcome", "cabin_welcome", "pre_safety_briefing",
        "safety_briefing", "cabin_dim", "taxi", "cabin_secure",
        "cabin_secure_reply", "before_takeoff",
    })

    def _watch_takeoff(self, previous, state, session) -> None:
        if not state.on_ground and previous.on_ground:
            self._abandon(self.AT_THE_STAND_ONLY,
                          "the aeroplane left the ground")
            self._fire("after_takeoff", session, state, delay=22.0)

    def _watch_climb(self, previous, state, session) -> None:
        if state.on_ground:
            return
        if (state.altitude_ft >= TEN_THOUSAND_FT
                and previous.altitude_ft < TEN_THOUSAND_FT
                and state.vertical_speed_fpm > -200):
            self._fire("ten_thousand_up", session, state)

    # -- the cruise ------------------------------------------------------

    def _watch_cruise(self, state, session) -> None:
        if state.on_ground or session.phase is not Phase.ENROUTE:
            self.state.levelled_at = self.state.levelled_at or 0.0
            return
        level = abs(state.vertical_speed_fpm) < 300
        if not level:
            return
        now = time.monotonic()
        if not self.state.levelled_at:
            self.state.levelled_at = now
            return
        since = now - self.state.levelled_at
        if since >= WELCOME_DELAY_S:
            self._fire("welcome", session, state)
        if since >= GALLEY_DELAY_S:
            self._fire("service_cockpit", session, state)
        if since >= SERVICE_DELAY_S:
            self._fire("service", session, state)
        if (since >= CHATTER_EVERY_S
                and now - self.state.last_chatter >= CHATTER_EVERY_S):
            self.state.last_chatter = now
            self._fire("cruise_chat", session, state, again=True)

    # -- coming down -----------------------------------------------------

    # How far the aeroplane has to be going down before anything is treated
    # as a descent. A level cruise wanders by a couple of hundred feet a
    # minute and none of that is the top of descent.
    DESCENDING_FPM = -500.0

    def _height(self, state) -> float:
        """Height above the ground, or the best stand-in there is for it.

        Not every aircraft in every simulator reports a height above ground,
        and the ones that do not report zero -- which reads as being on the
        runway. Every callout below hangs off this number, so believing a
        zero at thirty-five thousand feet is how a cruise ends up being told
        to take its seats for landing.
        """
        if state.altitude_agl_ft > 0:
            return state.altitude_agl_ft
        # With no AGL the field's elevation under them is the next best
        # answer: a mile above Denver is not a mile above sea level.
        if self.here is not None:
            try:
                airport = self.here()
            except Exception:
                airport = None
            elevation = getattr(airport, "elev_ft", 0.0) or 0.0
            if elevation:
                return max(0.0, state.altitude_ft - elevation)
        return max(0.0, state.altitude_ft)

    def _watch_descent(self, previous, state, session) -> None:
        if state.on_ground:
            return
        descending = state.vertical_speed_fpm < self.DESCENDING_FPM
        high = self.state.highest_ft > TEN_THOUSAND_FT
        height = self._height(state)

        if descending and high and session.phase in (Phase.DESCENT,
                                                     Phase.APPROACH,
                                                     Phase.ENROUTE):
            self._fire("top_of_descent", session, state)
        if (state.altitude_ft <= TEN_THOUSAND_FT
                and previous.altitude_ft > TEN_THOUSAND_FT
                and state.vertical_speed_fpm < 0):
            self._fire("ten_thousand_down", session, state)

        # Everything from here is on the way down, and has to say so. A
        # climbing aeroplane at two thousand feet with the gear still out is
        # not on approach, and running the landing checklist at it thirty
        # seconds after takeoff is the most obviously wrong thing the crew
        # could do.
        if not (descending or session.phase in (Phase.APPROACH, Phase.LANDING)):
            return
        if ((session.phase is Phase.APPROACH or height < 3000)
                and (high or session.phase is Phase.APPROACH)):
            self._fire("cabin_ready", session, state)
            self._fire("cabin_ready_reply", session, state, delay=12.0)
        if state.gear_down and height < 2500:
            self._fire("approach", session, state)

    # -- on the ground again ---------------------------------------------

    # How long after the wheels touch the cabin starts clapping, and how long
    # it will wait for the speaker and the frequency before the moment has
    # gone. People clap once they are sure the aeroplane is staying down,
    # which is a second or two, and nobody claps at the taxiway.
    APPLAUSE_AFTER_S = 1.8
    APPLAUSE_PATIENCE_S = 15.0

    def _watch_landing(self, previous, state, session) -> None:
        if state.on_ground and not previous.on_ground:
            self._fire("touchdown", session, state)
            self._fire("landed", session, state, delay=45.0)
            self._arm_applause(previous, state)
        if session.phase is Phase.TAXI_IN:
            self._fire("taxi_in", session, state)
        if session.phase is Phase.PARKED or (
                state.on_ground and state.parking_brake
                and not state.engines_running
                and self.state.highest_ft > 1000):
            self._fire("parked", session, state)
            self._fire("disembark", session, state, delay=25.0)

    # -- the cabin, pleased ----------------------------------------------

    def _arm_applause(self, previous, state) -> None:
        """Clap for a touchdown gentler than :data:`APPLAUSE_FPM`.

        Only at the end of a flight: a hop along the runway or a sim placed
        on the ground from the menus is a change of the on-ground flag, not
        a landing anybody sat through.
        """
        rate = touchdown_rate(previous, state)
        why = self.refused_applause()
        if not why and self.state.highest_ft <= 1000.0:
            why = "the aeroplane never really left the ground"
        if not why and rate <= APPLAUSE_FPM:
            why = f"{rate:.0f} fpm is not gentle enough"
        if not why and self.state.applause_at:
            why = "already clapping"
        if why:
            CREW.write("applause", playing=False, fpm=round(rate), why=why)
            return
        now = time.monotonic()
        with self._lock:
            self.state.applause_at = now + self.APPLAUSE_AFTER_S
            self.state.applause_until = (now + self.APPLAUSE_AFTER_S
                                         + self.APPLAUSE_PATIENCE_S)
        CREW.write("applause", playing=False, fpm=round(rate), why="waiting",
                   delay=self.APPLAUSE_AFTER_S)

    def refused_applause(self) -> str:
        """Which setting stops the applause, or "" if none does."""
        for name in ("enabled", "cabin", "applause"):
            if not getattr(self.config.immersion, name, True):
                return f"immersion.{name}"
        if not self._profile().cabin:
            return "flight.profile"
        return ""

    def _run_applause(self, state) -> None:
        """Start the applause once it is due. Called from the situation loop."""
        with self._lock:
            at, until = self.state.applause_at, self.state.applause_until
        if not at:
            return
        now = time.monotonic()
        if now < at:
            return
        why = ""
        if not state.on_ground:
            why = "the aeroplane is off the ground again"
        elif now > until:
            why = "the moment passed waiting for the speaker"
        elif self.refused_applause():
            why = self.refused_applause()
        elif self.player.busy or self._radio_is_live():
            # The cabin waits for the radio, and the passengers wait for the
            # first officer to finish calling the reversers.
            return
        with self._lock:
            self.state.applause_at = self.state.applause_until = 0.0
        if why:
            CREW.write("applause", playing=False, why=why)
            return
        try:
            audio = applause(self._seed, APPLAUSE_RATE)
            self.player.volume = max(
                0.0, min(1.5, float(self.config.immersion.volume)))
            self.player.play(audio, APPLAUSE_RATE, label="applause")
        except Exception as exc:
            CREW.write("applause", playing=False, why=f"it raised: {exc}")
            log.warning("the applause could not be played: %s", exc,
                        exc_info=True)
            return
        CREW.write("applause", playing=True,
                   seconds=round(len(audio) / float(APPLAUSE_RATE), 2),
                   volume=self.player.volume)
        log.info("crew: the cabin applauds the landing")

    # ------------------------------------------------------------------
    # saying it
    # ------------------------------------------------------------------

    def _fire(self, cue: str, session, state, delay: float = 0.0,
              again: bool = False, language: str = "",
              extra: dict | None = None) -> None:
        """Queue a cue, once.

        Every way out of this method writes a row to the crew log, including
        the ways that say nothing. A cue that was switched off, a cue that had
        already happened and a cue with no words behind it are three different
        reasons for silence and they used to be indistinguishable.
        """
        refused = self.refused(cue)
        if refused:
            self._note(cue, refused)
            return
        with self._lock:
            done = not again and cue in self.state.said
            if not done:
                self.state.said.add(cue)
        # Outside the lock. ``_note`` takes it too, and this one is not
        # reentrant -- writing the row from in here deadlocked the situation
        # loop on the first cue that had already happened, which is every cue
        # from the second pass onwards.
        if done:
            self._note(cue, "already said on this flight")
            return

        # A recording the pilot supplied replaces the written lines outright.
        # One file is one announcement: half a recording followed by half a
        # synthesised one would be worse than either.
        if self._play_recording(cue, delay):
            return

        # The music is the one cue with no words behind it. Where the pilot
        # has no recording of their own it becomes the synthesised bed, which
        # is not a queued line: it has no length, nothing waits for it, and it
        # ends when the aeroplane moves rather than when it runs out.
        if cue == "boarding_music":
            self.music(True, delay)
            return

        # A callout on a turboprop twin or a jet is in English whatever the
        # crew speak; everything else in the crew's language.
        if language == self._language:
            language = ""
        script = SCRIPTS.get(language or self._language,
                             SCRIPTS["en"]).get(cue)
        if not script:
            script = SCRIPTS["en"].get(cue)
        if not script:
            self._note(cue, "it exists only as a recording, and there is none")
            return

        # Which wording. Stable per flight, and stepped on for a cue that is
        # allowed to fire again.
        index = self.state.variants.get(cue)
        if index is None:
            index = (self._seed >> 3) % len(script)
        else:
            index = (index + 1) % len(script)
        self.state.variants[cue] = index

        words = self._words(session, state)
        words.update(extra or {})
        lines = list(script[index])
        if language:
            lines = [replace(line, language=language) for line in lines]
        else:
            lines = self._with_english(cue, lines, session, state)
        callout = CUE_GROUPS.get(cue) == "callouts"
        late = float(self.config.immersion.first_officer.callout_late_s)
        at = time.monotonic() + max(0.0, delay)
        with self._lock:
            at = max(at, self._behind_the_queue(cue))
            for line in lines:
                # A cue can have both halves of the aeroplane in it -- the
                # purser calls the cabin secure and the first officer
                # answers -- so the switches are applied line by line as
                # well as cue by cue. Which side a line belongs to is where
                # it comes out of: the interphone is the flight deck and the
                # address system is the cabin.
                if not self._audible(line):
                    continue
                at += line.after_s
                if line.language and not language:
                    # Already filled in, in its own language.
                    text = line.text
                else:
                    try:
                        text = line.text.format(**words)
                    except (KeyError, IndexError):
                        text = line.text
                self.state.queue.append(
                    _Pending(at=at, line=replace(line, text=text), cue=cue,
                             expires=at + line.patience_s,
                             stale_at=at + late if callout else 0.0))
                # A line's own length has to be allowed for, or a sequence
                # arrives on top of itself. Nothing has been rendered yet, so
                # this is only the order and a first guess at the spacing.
                # What the pilot actually hears between two lines is set by
                # :meth:`_close_up` once the real length is known.
                at += _about_how_long(text)
            self.state.queue.sort(key=lambda p: p.at)
            queued = sum(1 for p in self.state.queue if p.cue == cue)
        CREW.write("cue", cue=cue, fired=True, lines=queued,
                   language=self._language, delay=round(delay, 1),
                   waiting=len(self.state.queue))
        log.info("crew: %s queued %d line(s)", cue, queued,
                 extra={"cue": cue, "lines": queued})

    # How long after a line its English repeat begins. A breath, not a
    # paragraph: the two are one announcement in two languages.
    ENGLISH_AFTER_S = 0.6

    def _repeat_languages(self) -> list[str]:
        """The languages the cabin reads an announcement in after its own.

        The airline's order where it has one -- Brussels Airlines reads
        Dutch, French, English -- less the crew's own language and any there
        are no lines or no voice for. English is always last and never twice.
        A crew whose language was chosen another way (a pinned voice, a
        private aeroplane) repeats in English if its own is not English.
        """
        order = list(self._cabin_order())
        if self._language not in order:
            return [] if self._language == "en" else ["en"]
        # Only what comes after: an Air France crew pinned to English has
        # nothing left to say, rather than a French repeat after the English.
        return order[order.index(self._language) + 1:]

    def _with_english(self, cue: str, lines: list, session, state) -> list:
        """The lines of a cue, with the cabin's other languages woven in.

        Only the address system is repeated. The flight deck and the cabin
        on the interphone share a language already, and a first officer who
        said every callout twice would be two first officers.

        Paired paragraph by paragraph where the scripts have the same number
        of paragraphs, which is how a crew read the safety demonstration --
        each part in every language while it is being shown. Where they do
        not, each whole announcement follows the one before, which is the
        other way airlines do it. Either way the chime is rung once, at the
        start.
        """
        settings = self.config.immersion
        if (not getattr(settings, "bilingual", False)
                or not any(line.path == CABIN_PA for line in lines)):
            return lines
        spoken = [n for n, line in enumerate(lines) if line.path == CABIN_PA]
        if not spoken:
            return lines
        blocks = []
        for language in self._repeat_languages():
            block = self._repeat_in(language, cue, session, state)
            if block:
                blocks.append(block)
        if not blocks:
            return lines

        if all(len(block) == len(spoken) for block in blocks):
            out = []
            for n, line in enumerate(lines):
                out.append(line)
                if n in spoken:
                    at = spoken.index(n)
                    out.extend(block[at] for block in blocks)
            return out
        # After the last line of the announcement, so a reply on the
        # interphone that ends the cue still comes after every language
        # rather than between them.
        last = spoken[-1] + 1
        return (lines[:last] + [line for block in blocks for line in block]
                + lines[last:])

    def _repeat_in(self, language: str, cue: str, session, state) -> list:
        """One cue's address lines in another language, filled in."""
        script = SCRIPTS.get(language, {}).get(cue)
        if not script:
            return []
        index = self.state.variants.get(cue, 0) % len(script)
        words = self._words(session, state, language)
        out = []
        for line in script[index]:
            if line.path != CABIN_PA:
                continue
            try:
                text = line.text.format(**words)
            except (KeyError, IndexError):
                text = line.text
            out.append(replace(line, text=text, language=language, chime="",
                               after_s=self.ENGLISH_AFTER_S))
        return out

    def _faltered(self, line: Line, language: str) -> str:
        """The line as the synthesiser gets it: with the odd "uh" in it.

        Seeded by the flight and the words, so the same line on the same
        flight stalls in the same place -- the render is cached by its text,
        and the text is what this changes.
        """
        manner = _manner(line)
        if language != self._language:
            manner = manner.scaled(aboard.SECOND_LANGUAGE)
        rng = rng_for(self._seed ^ _stable_number(line.text), salt=7)
        return aboard.falter(line.text, language, manner, rng)

    def _abandon(self, cues, why: str) -> None:
        """Drop whatever of these cues is still waiting to be said.

        Written down line by line rather than dropped quietly. "The safety
        briefing stopped after the exits" is a pilot's report, and the answer
        to it is four rows saying which paragraphs the takeoff took and why --
        not a silence that looks exactly like a cabin that never worked.
        """
        with self._lock:
            keep, gone = [], []
            for pending in self.state.queue:
                (gone if pending.cue in cues else keep).append(pending)
            self.state.queue = keep
        for pending in gone:
            CREW.write("line", said=False, cue=pending.cue, why=why,
                       text=pending.line.text)
        if gone:
            log.info("crew: dropped %d line(s) because %s", len(gone), why,
                     extra={"lines": len(gone), "why": why})

    def _behind_the_queue(self, cue: str) -> float:
        """Roughly when there will be nobody left talking. Lock held.

        A cue's ``delay`` is how long after the *event* a real crew would
        start, and several cues come off one event: the doors, the push and
        the captain's welcome are all hung on the parking brake coming off,
        and the taxi checklist, the cabin manager's welcome and the safety
        demonstration are all hung on the aeroplane starting to roll. Laid
        out from the event alone, each of them was dated as though the ones
        in front of it took no time to say -- and the first announcement of a
        departure is forty seconds of words. So the welcome was dated inside
        the captain's announcement and the briefing inside the welcome, and
        what came out of the speaker was the three of them interleaved, a
        paragraph each, in an order no crew has ever used.

        The delay therefore means "not before this", and an announcement
        starts when the one in front of it has finished.

        Not the callouts. "Eighty knots" is about a moment rather than a
        piece of writing: it is either said then or it is dropped
        (:meth:`still_true`), and putting one behind a safety briefing would
        turn a call that is quietly discarded into one that arrives two
        minutes late.
        """
        if CUE_GROUPS.get(cue) == "callouts":
            return 0.0
        end = 0.0
        for pending in self.state.queue:
            end = max(end, pending.at + _about_how_long(pending.line.text))
        return end

    def _note(self, cue: str, why: str) -> None:
        """Write down why a cue said nothing, once per flight.

        Once, because the situation loop runs four times a second and every
        cue that has already happened is refused on every pass. Written
        straight through, that is several hundred rows a minute of "already
        said", and a log nobody can read is the same as no log -- which is
        what this whole file exists to stop.
        """
        with self._lock:
            if (cue, why) in self._noted:
                return
            self._noted.add((cue, why))
        CREW.write("cue", cue=cue, fired=False, why=why)

    def _play_recording(self, cue: str, delay: float) -> bool:
        """Queue the pilot's own recording for a cue, if there is one."""
        settings = self.config.immersion
        if not settings.recordings:
            return False
        event = CUE_RECORDINGS.get(cue) or RECORDED_ONLY.get(cue)
        if not event:
            return False
        try:
            found = self.announcements.pick(event, self._flight())
        except Exception:
            log.debug("could not choose a recording for %s", event,
                      exc_info=True)
            return False
        if found is None:
            return False

        # Recorded announcements go out on the address system whichever cue
        # asked for them: a sound pack is a cabin, and there is nothing in one
        # that belongs on the flight deck interphone.
        #
        # Who it is credited to follows the written lines for the same cue,
        # where there are any. Nearly always that is the purser, which is why
        # this used to say so outright -- but the captain's welcome is a cue
        # with a recording and a captain, and announcing it in the transcript
        # as the cabin manager would be this program contradicting the voice
        # the pilot is listening to.
        who = _speaker_for(cue)
        if not self._audible(Line(who, "", CABIN_PA)):
            return False
        with self._lock:
            self.state.queue.append(_Pending(
                at=time.monotonic() + max(0.0, delay),
                line=Line(who, event, CABIN_PA),
                cue=cue, recording=found))
            self.state.queue.sort(key=lambda p: p.at)
        CREW.write("cue", cue=cue, fired=True, recording=str(found.path.name),
                   who=who, delay=round(delay, 1))
        log.info("crew: %s is playing %s", cue, found.path.name,
                 extra={"cue": cue, "recording": found.path.name})
        return True

    # ------------------------------------------------------------------
    # the music under the boarding
    # ------------------------------------------------------------------

    def music(self, on: bool, delay: float = 0.0) -> None:
        """Ask for the boarding bed, or take it away.

        Not a queued line. A line has a length and the queue waits for it;
        this has neither -- it starts when boarding is under way, it runs for
        as long as that takes, and it ends when the brakes come off. Which
        also means it must never make the player report busy, or the crew
        would have nothing to say for the whole of the boarding.
        """
        if not on:
            with self._lock:
                wanted, self.state.music_at = self.state.music_at, 0.0
            if wanted:
                CREW.write("music", playing=False, why="the flight moved")
            self._bed(False)
            return
        with self._lock:
            if self.state.music_at:
                return
            self.state.music_at = time.monotonic() + max(0.0, delay)
        CREW.write("music", playing=False, why="waiting",
                   delay=round(delay, 1))

    def _run_music(self) -> None:
        """Start the bed once it is due. Called from the situation loop."""
        with self._lock:
            due = (self.state.music_at
                   and not self.state.music_on
                   and time.monotonic() >= self.state.music_at)
        if not due:
            return
        for name in ("enabled", "boarding_music", "cabin"):
            if not getattr(self.config.immersion, name):
                CREW.write("music", playing=False, why=f"immersion.{name}")
                return
        if not self._profile().cabin:
            CREW.write("music", playing=False, why="flight.profile")
            return
        self._bed(True)

    def _bed(self, on: bool) -> None:
        """Put the loop on the cabin path, or take it off.

        The player is asked rather than told: a player without a bed is a
        player that plays announcements and no music, which is a degraded
        cabin rather than a broken one, and the crew are scenery.
        """
        setter = getattr(self.player, "bed", None)
        if setter is None:
            CREW.write("music", playing=False,
                       why="this player has no bed to put it on")
            return
        try:
            if not on:
                setter(None)
                with self._lock:
                    self.state.music_on = False
                return
            self.player.volume = max(
                0.0, min(1.5, float(self.config.immersion.volume)))
            if boarding_bed is _ORIG_BOARDING_BED:
                waveform = _cached_boarding_bed(BOARDING_RATE)
                if waveform is None:
                    _warm_boarding_bed(BOARDING_RATE)
                    return
            else:
                waveform = boarding_bed(BOARDING_RATE)
            setter(waveform, BOARDING_RATE)
            with self._lock:
                self.state.music_on = True
            CREW.write("music", playing=True, rate=BOARDING_RATE,
                       volume=self.player.volume)
            log.info("crew: boarding music on")
        except Exception as exc:
            CREW.write("music", playing=False, why=f"it raised: {exc}")
            log.warning("the boarding music could not be started: %s", exc,
                        exc_info=True)

    def _local_hour(self, airport=None) -> float:
        """The hour where the aeroplane is, solar: UTC plus longitude.

        The crew's clock is the field's, not the computer's -- a purser
        reading the host's timezone said "good evening" at a field where
        it was three in the morning. The aeroplane's own longitude is the
        best answer; the airport it is being talked about is next; the
        PC's clock is only what is left when neither can say.
        """
        state = self._now
        lon = getattr(state, "longitude", None) if state is not None else None
        if lon is None and airport is not None:
            lon = getattr(airport, "lon", None)
        if lon is None:
            departure = getattr(self._session, "departure", None)
            lon = getattr(departure, "lon", None)
        if lon is None:
            return host_hour()
        return field_hour(float(lon))

    def _flight(self) -> Flight:
        """What a recording is being chosen for."""
        return Flight(
            airline=_airline_code(self._callsign),
            aircraft=(self._type or "").upper(),
            hour=int(self._local_hour()),
            seed=self._seed,
        )

    def _audible(self, line: Line) -> bool:
        """Whether this particular line is switched on.

        By who is speaking rather than by where it comes out. The two are the
        same for nearly every line -- the flight deck talk on the interphone
        and the cabin talk on the address system -- but not for the purser
        calling the flight deck to ask whether anybody wants a coffee, which
        came out of the interphone and was therefore switched off with the
        first officer. A pilot who turns the cabin off means the cabin.
        """
        settings = self.config.immersion
        if line.who in (FIRST_OFFICER, CAPTAIN) and line.path == INTERCOM:
            return bool(settings.copilot)
        if line.who in (PURSER, CABIN) or line.path == CABIN_PA:
            return bool(settings.cabin)
        # The ground crew, who are neither, and who never say anything that
        # was not asked for.
        return True

    def still_true(self, line: Line) -> bool:
        """Whether the aeroplane still matches what this line says about it.

        A cue fires on an event and its lines are spoken over the following
        seconds, so what was true when the queue was written need not be true
        when the words come out. "V one, rotate" to an aeroplane already five
        hundred feet up is the clearest case, and the seatbelt sign is the
        commonest: ten thousand feet is when the sign usually goes off, not
        when it must.

        Nothing is checked for a line that makes no claim, which is nearly all
        of them, and nothing is checked before the first aircraft state has
        arrived -- an unknown aeroplane is not evidence against anything.
        """
        if not line.needs or self._now is None:
            return True
        check = CONDITIONS.get(line.needs)
        if check is None:
            return True
        try:
            return bool(check(self._now, self.state.switches))
        except Exception:
            log.debug("could not check %s", line.needs, exc_info=True)
            return True

    def _floor(self) -> str:
        """Which announcement has begun and has not finished. Lock held.

        An announcement is several lines and the queue is one list of lines,
        so the drain used to take the earliest due line whoever it belonged
        to. Two announcements whose schedules overlapped therefore came out
        of the speaker a paragraph each: "on behalf of Captain Doyle, welcome
        aboard", "we ask for your attention while we point out the safety
        features", "my name is Fiona and looking after you today I have", "your
        seatbelt fastens like this". Each announcement was complete and in
        order, and what the pilot heard was neither.

        :meth:`_behind_the_queue` stops the schedules overlapping in the first
        place; this stops them being interleaved when they overlap anyway --
        a render that took longer than the guess, a pilot who transmitted in
        the middle, a recording whose length nothing knew in advance.

        It cannot stick. The floor is only ever held by a cue that has already
        had a line played, so its remaining lines are spaced off a real
        playback rather than off the clock, and the one kind of line that can
        wait indefinitely -- one holding out for a switch -- hands the floor
        back, because that is the wait the drain is explicitly allowed to walk
        past.
        """
        cue = self.state.saying
        if not cue:
            return ""
        rest = [p for p in self.state.queue if p.cue == cue]
        if not rest:
            return ""
        if not self.still_true(min(rest, key=lambda p: p.at).line):
            return ""
        return cue

    def _answered(self, pending: _Pending) -> bool:
        """Whether the instruction a "confirm" was repeating has already
        been answered: read back, or no longer the one a readback is owed
        on because a newer instruction took its place. An advisory asks
        for no readback, so there is nothing for it to be late for.
        """
        instruction = pending.instruction
        if instruction is None \
                or not getattr(instruction, "readback_required", False):
            return False
        if getattr(instruction, "read_back", False):
            return True
        session = getattr(self, "_session", None)
        current = getattr(session, "pending", None)
        return current is not None and current is not instruction

