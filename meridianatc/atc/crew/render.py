from __future__ import annotations

from ...audio.voices import VoicesMissing
from ._shared import *
from ._shared import (
    _SPEAKER_NAMES,
    _peak,
    _Pending,
    _spoken_name,
)


class RenderMixin:
    def _drain(self) -> None:
        """Say whatever is due, one line at a time.

        A line whose condition has not come true is held rather than said, and
        the queue is walked past it: one announcement waiting five minutes for
        the seatbelt sign must not keep the top of descent behind it.

        An announcement that has *begun*, though, is not walked past. It used
        to be: the earliest due line won whoever it belonged to, so two
        announcements whose schedules overlapped came out of the speaker
        spliced into each other -- see :meth:`_floor`.

        Nothing is said over the top of something else, and the wait for the
        speaker is spent rendering the next line rather than idling and then
        rendering it in the silence afterwards. That silence is what a
        continuous announcement was arriving in chunks through: the safety
        briefing is six paragraphs, and every one of them used to be
        synthesised only once the paragraph before it had stopped.
        """
        now = time.monotonic()
        live = self._radio_is_live()
        fo_live = self._radio_is_live_for_call()
        # A traffic render still on the lane is radio time to the cabin,
        # but not yet a voice the first officer can be stepping on. In
        # that narrow gap only the radio call itself may come forward;
        # the ordinary announcements still wait for the frequency.
        calls_only = live and not fo_live
        with self._lock:
            checklist_waiting = any(pending.cue == "checklist"
                                    for pending in self.state.queue)
        if self.player.busy or (live and not calls_only
                                and not checklist_waiting):
            # Somebody is already talking. Waiting is the whole of the fix for
            # two voices at once, and the wait is spent rendering what comes
            # next rather than idling through it.
            #
            # Recorded rather than passed over. A queue that is never drained
            # because something is permanently busy is one of the two ways the
            # cabin goes silent with nothing wrong anywhere, and it is
            # invisible from outside: everything is queued, everything is
            # rendered, nothing is ever played.
            if self.player.busy:
                self._blocked("the cabin player", self.BLOCKED_PLAYER_S)
                self._prepare()
                return
            self._blocked("the frequency to clear", self.BLOCKED_FREQUENCY_S)
            if not self._yield_over(now):
                self._prepare()
                return
        if not live:
            self._blocked_since = 0.0
        due = None
        dropped: list[str] = []
        with self._lock:
            # Only ever one per pass: the queue is a script, not a mixer.
            floor = self._floor()
            keep: list[_Pending] = []
            late: list[_Pending] = []
            for pending in self.state.queue:
                if pending.stale_at and now > pending.stale_at:
                    # Its moment has gone: a "rotate" the radio held back
                    # is not said at an aeroplane already climbing.
                    late.append(pending)
                elif pending.cue == "confirm" and self._answered(pending):
                    # The numbers went out on the air before the first
                    # officer could repeat them in here; confirming them
                    # now is an exchange late, and it is how a clearance
                    # gets said twice.
                    dropped.append(pending.cue)
                elif due is not None or pending.at > now:
                    keep.append(pending)
                elif not self.still_true(pending.line):
                    # Waiting for a switch, or overtaken by the flight. Both
                    # are judged whoever holds the floor, so a callout the
                    # aeroplane has left behind still dies on time rather
                    # than sitting in the queue until the purser finishes.
                    if now < pending.expires:
                        keep.append(pending)
                    else:
                        dropped.append(pending.cue)
                elif floor and pending.cue != floor \
                        and CUE_GROUPS.get(pending.cue) in self._FLOOR_GROUPS:
                    keep.append(pending)      # somebody is mid-announcement
                elif calls_only and pending.cue != "radio_call":
                    keep.append(pending)      # still nobody audible to talk over
                elif live and not calls_only and pending.cue != "checklist":
                    keep.append(pending)      # intercom checklists do not wait for ATC
                elif pending.cue == "radio_call" and fo_live:
                    # The one line the yield cannot be lifted for: a call
                    # goes out on the frequency itself, and a busy one
                    # leaves it no room however long it has waited. The
                    # narrower radio answer is the call's own: a traffic
                    # render still being made is not yet a voice on it.
                    keep.append(pending)
                else:
                    due = pending
            self.state.queue = keep
            if due is not None:
                self.state.saying = due.cue
        for cue in dropped:
            CREW.write("line", said=False, cue=cue,
                       why="the flight overtook it")
        for pending in late:
            CREW.write("line", said=False, cue=pending.cue,
                       text=pending.line.text,
                       why="too late: the frequency or the speaker was busy "
                           "past its moment")
        if due is None:
            self._prepare()
            return
        if due.recording is not None:
            spoken_s = self.play(due.recording, due.line.who)
        elif due.failed:
            CREW.write("line", said=False, cue=due.cue, text=due.line.text,
                       why="the synthesiser could not render it")
            spoken_s = 0.0
        elif due.voice is None:
            # The render is on the lane, or is about to be asked for: the
            # line goes back and waits rather than the loop going to the
            # synthesiser for the seconds a render takes. The floor stays
            # where it was set when the line was taken -- an announcement
            # whose first paragraph is still being made is still the
            # announcement that has begun.
            with self._lock:
                due.at = time.monotonic() + 0.25
                self.state.queue.append(due)
                self.state.queue.sort(key=lambda p: p.at)
            self._prepare()
            return
        else:
            spoken_s = (self.say(due.line, due.voice, shown=False)
                        if due.cue == "radio_call"
                        else self.say(due.line, due.voice))
            if due.cue == "radio_call":
                # On the air once it has been said in here.
                self._radio_call_at = (time.monotonic() + spoken_s,
                                       due.line.text)
            if due.cue == "checklist":
                # When it was heard, not when it was queued: the queue can
                # hold it behind the controller.
                self._checklist_said_at = time.monotonic()
        self._close_up(due, spoken_s)

    # How long the cabin may be held before the log says so, and how often it
    # repeats afterwards. The situation loop runs four times a second, so a
    # row per pass would be four a second of "still waiting" and the file
    # would be unreadable.
    #
    # Two thresholds, because the two waits mean opposite things. Waiting for
    # the frequency should be seconds -- a transmission is short, and a wait
    # that outlasts one is a transmit state that has stuck, which is the
    # failure this whole file was written for. Waiting for the cabin's own
    # player is ordinary: a safety demonstration is six paragraphs and a
    # recorded boarding announcement can run for minutes, and a queue sitting
    # patiently behind one of those is the system working.
    BLOCKED_FREQUENCY_S = 30.0
    # A callout's whole window is seconds -- the cabin cannot afford the
    # full patience a briefing can for a live frequency, or an "eighty"
    # outlives its stale window before it is ever tried.
    BLOCKED_CALLOUT_S = 5.0

    # Groups the announcement floor binds: other announcements, which must
    # not interleave. A callout, a checklist line or a radio call is taken
    # between an announcement's paragraphs instead -- "eighty knots"
    # inside a safety briefing is still the same briefing afterwards, but
    # an unsaid "eighty" is gone for good.
    _FLOOR_GROUPS = ("announcements", "briefings", "service", "chatter")
    BLOCKED_PLAYER_S = 240.0
    BLOCKED_EVERY_S = 120.0

    def _blocked(self, why: str, after_s: float) -> None:
        """Note that the queue could not be drained, without saying so often.

        This is the row that answers the worst version of the report. If the
        radio never goes quiet, or the cabin player never stops reporting
        busy, then every announcement of the flight is queued, rendered and
        never played -- and nothing anywhere is in an error state. One line
        saying the cabin has been waiting four minutes for the frequency is
        the whole diagnosis.
        """
        now = time.monotonic()
        with self._lock:
            if not self.state.queue:
                self._blocked_since = 0.0
                return
            if not self._blocked_since:
                self._blocked_since = now
                self._blocked_said = 0.0
            waited = now - self._blocked_since
            if waited < after_s:
                return
            if self._blocked_said and now - self._blocked_said < self.BLOCKED_EVERY_S:
                return
            self._blocked_said = now
            waiting = len(self.state.queue)
        CREW.write("silence", why=why, waited_s=round(waited, 1),
                   waiting=waiting)
        log.warning("the cabin has been waiting %.0fs for %s, with %d line(s) "
                    "to say", waited, why, waiting,
                    extra={"why": why, "waited_s": round(waited, 1)})

    def _yield_over(self, now: float) -> bool:
        """Whether the cabin stops holding its tongue for the frequency.

        The yield is a courtesy, not a law: a frequency live without a
        break past the blocked row's threshold has had the cabin's
        patience, and the answer to a purser who can never start is to
        start anyway -- the player's own ducking keeps the transmission
        on top. A radio call does not count: it goes out on the frequency
        itself, and a busy one leaves it no room.
        """
        if not self._blocked_since:
            return False
        with self._lock:
            due = [p for p in self.state.queue
                   if p.at <= now and p.cue != "radio_call"]
            if not due:
                return False
            # A line with a stale window -- a callout -- cannot wait the
            # cabin's whole patience; it is said over the frequency's tail
            # or it is not said at all.
            threshold = (self.BLOCKED_CALLOUT_S
                         if any(p.stale_at for p in due)
                         else self.BLOCKED_FREQUENCY_S)
        return now - self._blocked_since >= threshold

    def _radio_is_live(self) -> bool:
        """Whether the frequency is busy, so nobody in here speaks over it.

        A missing answer is a quiet frequency. The crew are scenery and must
        never be the reason a transmission is lost, so a callable that raises
        is read as "go ahead" rather than as a reason to go silent.
        """
        try:
            return bool(self.radio_busy())
        except Exception:
            log.debug("could not read the radio", exc_info=True)
            return False

    def _radio_is_live_for_call(self) -> bool:
        """Whether a first-officer radio call must keep waiting its turn."""
        try:
            busy = getattr(self, "fo_radio_busy", None) or self.radio_busy
            return bool(busy())
        except Exception:
            log.debug("could not read the radio for the call", exc_info=True)
            return False

    def _prepare(self) -> None:
        """Render the next line before it is due.

        On the synthesiser's lane rather than this thread. A CPU render is
        seconds, and the pass that used to spend them here froze everything
        the loop owes a look at -- the pushback watch, the radio, the rest
        of the cabin queue -- while it worked. The submission is all that
        happens in-line now; the transmission arrives back through
        ``drain_renders`` and lands on the pending it was made for.
        """
        if not self.enabled:
            with self._lock:
                has_checklist = any(
                    p.cue == "checklist"
                    and p.recording is None
                    and p.voice is None
                    and not p.rendering
                    and not p.failed
                    for p in self.state.queue
                )
            if not (has_checklist and (self._fo_flies()
                                       or getattr(self.checklists, "manual_run", False))):
                return
        with self._lock:
            # One line in hand is all it takes to close the gap, and two is
            # the most that can be in hand at once -- the one being said next
            # and the one after it. Rendering the whole announcement the
            # moment it is queued would be several seconds of work done well
            # before anybody needs it, for lines the flight may yet drop.
            if sum(1 for p in self.state.queue
                   if p.voice is not None or p.rendering) >= 2:
                return
            # Whoever holds the floor comes next whatever the clock says, so
            # that is whose line is rendered. Without it the render went to
            # the earliest line in the queue, which during a long paragraph
            # is some other cue's line that will not be said until this
            # announcement has finished -- and the gap the rendering exists
            # to close opened again inside the announcement.
            floor = self._floor()
            nxt = None
            for pending in self.state.queue:
                if not self.enabled and pending.cue != "checklist":
                    continue
                if (pending.recording is not None or pending.voice is not None
                        or pending.rendering or pending.failed):
                    continue
                # Not a line that is only waiting to find out whether it is
                # worth saying. A callout the flight has overtaken is dropped
                # rather than spoken, and rendering it first would be work
                # done to throw away.
                if not self.still_true(pending.line):
                    continue
                if nxt is None or ((pending.cue != floor, pending.at)
                                   < (nxt.cue != floor, nxt.at)):
                    nxt = pending
            if nxt is not None:
                nxt.rendering = True
        if nxt is None:
            return
        self.synth.render_soon(
            lambda: self._render(nxt.line),
            on_done=lambda voice, error: self._rendered(nxt, voice, error),
            priority=1)

    def _rendered(self, pending: _Pending, voice, error) -> None:
        """A lane render back on the loop: hang it on the line it is for.

        Set on the object rather than back into the queue. A line dropped
        while it was being rendered is a line nobody will ever look at
        again, so nothing has to be put back.
        """
        failed = error is not None or voice is None
        with self._lock:
            pending.rendering = False
            if failed:
                pending.failed = True
            else:
                pending.voice = voice
        if failed and not self._render_reported:
            # Loudly, and once. A synthesiser that cannot render one crew
            # line will not render the next one either, so this is the whole
            # cabin for the rest of the flight rather than one lost
            # announcement.
            self._render_reported = True
            exc = error if error is not None \
                else getattr(self, "_last_render_error", "unknown error")
            self.emit("error",
                      f"The crew cannot be synthesised, so the cabin is "
                      f"silent. The radio is unaffected. ({exc})",
                      key="log.crew_no_voice", detail=str(exc))

    def _close_up(self, spoken: _Pending, spoken_s: float) -> None:
        """Move the rest of the announcement up behind what was just said.

        The queue is written before anything has been rendered, so the space
        each line takes up in it is a guess -- roughly three words a second.
        The guess is only ever roughly right, and every line it overshoots
        adds its own error to the silence before the next one. Once a line has
        been played its length is known exactly, so the rest of that
        announcement is put where the words file asked for it: its own
        ``after_s`` after this line stops, and not a second more.

        Only that announcement moves. Another cue's timing is its own.
        """
        if spoken_s <= 0.0:
            return
        ends = time.monotonic() + spoken_s
        with self._lock:
            rest = [p for p in self.state.queue if p.cue == spoken.cue]
            if not rest:
                return
            nxt = min(rest, key=lambda p: p.at)
            shift = (ends + nxt.line.after_s) - nxt.at
            for pending in rest:
                pending.at += shift
                pending.expires += shift
            self.state.queue.sort(key=lambda p: p.at)

    def play(self, recording, who: str = PURSER) -> float:
        """Put one of the pilot's own recordings on the cabin audio path.

        Played as it was recorded: no radio chain, no cabin speaker
        colouring, no chime in front of it. Somebody who has gone to the
        trouble of supplying a real announcement has already decided how it
        should sound, and a processing chain laid over the top of that is
        this program overruling them about their own recording.

        Returns how long it will take to play, which is what the rest of the
        queue is moved up behind.
        """
        settings = self.config.immersion
        try:
            audio, rate = load_recording(recording.path)
        except Exception as exc:
            log.warning("could not read the announcement %s: %s",
                        recording.path.name, exc)
            CREW.write("line", said=False, recording=recording.path.name,
                       why=f"it could not be read: {exc}")
            return 0.0
        if not len(audio):
            CREW.write("line", said=False, recording=recording.path.name,
                       why="the file holds no audio")
            return 0.0
        self.player.volume = max(0.0, min(1.5, float(settings.volume)))
        self.player.play(audio, rate, label=recording.path.stem)
        seconds = len(audio) / float(rate or 1)
        CREW.write("line", said=True, who=who, path=CABIN_PA,
                   recording=recording.path.name, seconds=round(seconds, 2),
                   rate=rate, peak=round(_peak(audio), 4),
                   volume=self.player.volume)
        self.emit("crew", _spoken_name(recording),
                  _SPEAKER_NAMES.get(who, who), path=CABIN_PA)
        return seconds

    def _render(self, line: Line):
        """Synthesise one line, or nothing if the engine could not.

        Split out of :meth:`say` so that the identical call can be made before
        the line is due, which is the whole of what :meth:`_prepare` does.
        """
        position = line.who
        rough = bool(getattr(self.config.immersion, "realism", False))
        if line.path == CABIN_PA:
            profile = aboard.CREW_CABIN if rough else PROFILE_CABIN
        else:
            profile = aboard.CREW_INTERCOM if rough else PROFILE_INTERCOM
        language = line.language or self._language
        # In their own language they are cast from their own accent pool; in
        # a second one they keep their accent, which is what an English
        # announcement from a French purser sounds like.
        own = language == self._language
        accent = self._accent() if own else self._language
        voice_key = self._voice_for(position)
        if not own:
            # The same person where the engine has one who speaks both.
            # Failing that, an automatic cast of the same sex and accent:
            # airlines often hand the English to a colleague anyway.
            voice_key = in_language(self._cast.get(position, ""), language)
        text = self._faltered(line, language) if rough else line.text
        try:
            transmission = self.synth.speak(
                text,
                # Cast from the aeroplane rather than from an airport, so the
                # crew are this aircraft's crew and stay the same people for
                # as long as it does.
                facility=self._callsign or "crew",
                position=position,
                ident=self._callsign or "crew",
                language=language,
                profile=profile,
                radio=True,
                signal_quality=1.0,
                gender=self._gender_for(position),
                voice_key=voice_key,
                accent=accent,
                avoid=self._taken_by_others(position),
                # Nobody in this aeroplane is on a frequency. The delivery
                # shaping assumes a transmission that opens with a callsign
                # and is said into a transmit bar, and neither is true of
                # "positive rate, gear up" -- which it would read as two
                # sentences, or open with an "uh".
                shaped=False,
            )
            if own and getattr(transmission, "voice_key", ""):
                self._cast[position] = transmission.voice_key
            return transmission
        except Exception as exc:
            # Loudly, and once. A synthesiser that cannot render one crew line
            # will not render the next one either, so this is the whole cabin
            # for the rest of the flight rather than one lost announcement --
            # and it used to be a debug line nobody had the level turned up
            # far enough to see.
            CREW.write("line", said=False, who=position,
                       why=f"the synthesiser raised: {exc}",
                       voice=self._voice_for(position),
                       language=self._language)
            # The word reaches the pilot from _rendered, which is where
            # every emit now lives: this may be running on the render lane,
            # and the event stream belongs to the situation loop.
            self._last_render_error = exc
            if self._render_reported:
                log.debug("crew synthesis failed again: %s", exc)
            else:
                log.warning("the crew cannot be synthesised: %s", exc,
                            exc_info=not isinstance(exc, VoicesMissing))
            return None

    def say(self, line: Line, voice=None, shown: bool = True) -> float:
        """Put one line on the cabin audio path, and say how long it runs.

        ``voice`` is the line already rendered, which is the ordinary case:
        it was synthesised while the line before it was still playing.
        Rendering here is the fallback for the first line of an announcement
        and for anything said without going through the queue.
        """
        settings = self.config.immersion
        position = line.who
        transmission = voice if voice is not None else self._render(line)
        if transmission is None:
            return 0.0

        audio = transmission.audio
        rate = transmission.sample_rate
        if line.chime and settings.chimes:
            bell = make_chime(up=line.chime != "down", sample_rate=rate)
            audio = np.concatenate([bell, silence(0.45, rate), audio])

        self.player.volume = max(0.0, min(1.5, float(settings.volume)))
        self.player.play(audio, rate, label=f"{position}")
        seconds = len(audio) / float(rate or 1)
        # What was handed over, rather than what was asked for. A line that
        # reaches the player as three seconds of digital silence is a
        # different fault from one that never reached it, and from outside
        # the aeroplane the two are the same nothing.
        CREW.write("line", said=True, who=position, path=line.path,
                   text=line.text, seconds=round(seconds, 2),
                   rate=rate, peak=round(_peak(audio), 4),
                   volume=self.player.volume,
                   voice=getattr(transmission, "voice_key", ""))
        # A radio call the first officer makes is shown once, as their
        # transmission (Engine.first_officer_transmits), not as a crew line.
        if shown:
            self.emit("crew", line.text,
                      _SPEAKER_NAMES.get(position, position), path=line.path)
        return seconds

