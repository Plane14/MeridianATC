from __future__ import annotations

from ..sim.state import combustion
from ._shared import (
    RADIO,
    STATION_RANGE_NM,
    AircraftState,
    Candidate,
    FlightSession,
    Instruction,
    Intent,
    ParsedIntent,
    Phase,
    Station,
    UserAircraft,
    XPlaneTraffic,
    announcements_missing,
    as_written,
    capabilities,
    command_hint,
    decision,
    fittings_for,
    fuselage_length,
    handling_spots,
    hashlib,
    haversine_nm,
    leaving_departure,
    lod_windows,
    log,
    math,
    normalize_runway,
    replace,
    same_channel,
    spots_for,
    station_key,
    systems_wanted,
    threading,
    time,
    timed,
)


class WatchRunnerMixin:
    def _watch_surface(self, previous: AircraftState, state: AircraftState,
                       session: FlightSession) -> None:
        """Let the controller react to what the aircraft actually did."""
        station = self.station
        if station is None or self.stand_down:
            return
        spoken = self._language_for(station.ident, self.last_language)
        try:
            reply = self.watch.look(
                session, station, state, previous, language=spoken
            )
        except Exception:
            log.debug("surface watch failed", exc_info=True)
            return
        if reply is None or not reply.speak:
            return

        # A takeoff is one poll wide. Skipping the look while the speaker is
        # busy would lose the whole event rather than delay it, and the player
        # queues anyway, so this transmits into the queue like any other.
        self.emit("atc", reply.text, station.callsign)
        session.note("atc", as_written(reply.text))
        self.speak(reply.text, station, language=spoken)
        self._radio_unprompted(reply.text, station, "surface", spoken,
                               reply.instruction)

    def _watch_crossings(self, previous: AircraftState, state: AircraftState,
                         session: FlightSession) -> None:
        """The runway crossings the real taxi route holds the aeroplane
        short of: granted or refused as it reaches each one
        (:class:`~meridianatc.atc.watch.CrossingWatch`)."""
        station = self.station
        if station is None or self.stand_down:
            return
        spoken = self._language_for(station.ident, self.last_language)
        try:
            reply = self.crossing_watch.look(
                session, station, state, previous, language=spoken
            )
        except Exception:
            log.debug("the crossing watch raised", exc_info=True)
            return
        if reply is None or not reply.speak:
            return
        self.emit("atc", reply.text, station.callsign)
        session.note("atc", as_written(reply.text))
        self.speak(reply.text, station, language=spoken)
        self._radio_unprompted(reply.text, station, "crossing", spoken,
                               reply.instruction)

    def _work_the_departure(self, state: AircraftState,
                            session: FlightSession) -> None:
        """Clear a departure the tower has already put on the runway.

        Not behind the reminders setting, for the same reason the handoffs are
        not: an aeroplane told to line up and wait has been given half an
        instruction, and the other half is the tower's to give.
        """
        station = self.station
        if station is None or self.stand_down or not self.quiet_enough():
            return
        try:
            reply = self.departures.look(
                session, station, state, time.monotonic(),
                weather_for=self.weather_for,
                language=self._language_for(station.ident, self.last_language),
            )
        except Exception:
            log.debug("the departure watch raised", exc_info=True)
            return
        if reply is None or not reply.speak:
            return
        spoken = self._language_for(station.ident, self.last_language)
        self.emit("atc", reply.text, station.callsign)
        session.note("atc", as_written(reply.text))
        self.speak(reply.text, station, language=spoken)
        self._radio_unprompted(reply.text, station, "departure", spoken,
                               reply.instruction)

    def _work_the_climb(self, state: AircraftState,
                        session: FlightSession) -> None:
        """The next step of an IFR climb, a flight off its SID, and the
        centre's side of the route (atc/routing.py)."""
        now = time.monotonic()
        self._say_watched(state, session, "climb",
                          lambda station, spoken: self.climbs.look(
                              session, station, state, now, spoken))
        self._say_watched(state, session, "sid",
                          lambda station, spoken: self.sid_watch.look(
                              session, station, state, now, spoken))
        self._say_watched(state, session, "route",
                          lambda station, spoken: self.route_watch.look(
                              session, station, state, now, spoken))

    def _sim_contacts(self) -> list:
        """The simulator's aeroplanes, without the pilot's own."""
        if not self.config.traffic.from_simulator:
            return []
        own = (self.session.aircraft.callsign.written.upper()
               if self.session is not None else "")
        pilot = getattr(self.simwatch, "user_object_id", None)
        found = [one for one in self.simwatch.poll()
                 if one.object_id != pilot
                 and (one.callsign or "").strip().upper() != own]
        self._log_picture(found)
        return found

    # How often the controller's picture of the simulator's traffic is
    # written to the arrival log when nothing in it has changed.
    PICTURE_EVERY_S = 60.0

    def _log_picture(self, found: list) -> None:
        """A row of what the simulator's traffic feed gave the controller:
        how many, how many placed, and the nearest few with what they were
        read as. Written when the count changes and once a minute otherwise,
        so a flight's log shows whether FSLTL's and the simulator's
        aeroplanes ever reached the tower."""
        now = time.monotonic()
        count = len(found)
        last = getattr(self, "_picture_logged", None)
        if last is not None and last[0] == count and now - last[1] < self.PICTURE_EVERY_S:
            return
        self._picture_logged = (count, now)
        state = self.state
        nearest = []
        if state is not None and state.has_position:
            placed = [one for one in found if getattr(one, "positioned", True)]
            placed.sort(key=lambda one: state.distance_to(one.latitude, one.longitude))
            for one in placed[:5]:
                nearest.append(
                    f"{(one.callsign or one.registration or '?').strip()}"
                    f"/{one.type_code or '?'}"
                    f" {state.distance_to(one.latitude, one.longitude):.1f}nm"
                    f" {round(one.altitude_ft or 0)}ft"
                    f"{' gnd' if one.on_ground else ''}")
        within = (sum(1 for one in found if getattr(one, "positioned", True)
                      and state.distance_to(one.latitude, one.longitude) <= 10.0)
                  if state is not None and state.has_position else None)
        decision("picture", observed=count, within_10nm=within,
                 nearest=nearest or None)

    def _watch_traffic(self, state: AircraftState, session: FlightSession) -> None:
        """Traffic calls for a flight on radar advisories
        (:class:`~meridianatc.atc.trafficinfo.TrafficWatch`)."""
        station = self.station
        if station is None or self.stand_down or not self.quiet_enough():
            return
        spoken = self._language_for(station.ident, self.last_language)
        try:
            reply = self.traffic_watch.look(session, station, state,
                                            language=spoken)
        except Exception:
            log.debug("the traffic watch raised", exc_info=True)
            return
        if reply is None or not reply.speak:
            return
        self.emit("atc", reply.text, station.callsign)
        session.note("atc", as_written(reply.text))
        self.speak(reply.text, station, language=spoken)
        self._radio_unprompted(reply.text, station, "traffic", spoken,
                               reply.instruction)

    def _watch_points(self, state: AircraftState, session: FlightSession) -> None:
        """A reporting point flown past without a report
        (:class:`~meridianatc.atc.watch.ReportingPointWatch`)."""
        station = self.station
        if station is None or self.stand_down or not self.quiet_enough():
            return
        spoken = self._language_for(station.ident, self.last_language)
        try:
            reply = self.point_watch.look(session, station, state,
                                          language=spoken)
        except Exception:
            log.debug("the reporting-point watch raised", exc_info=True)
            return
        if reply is None or not reply.speak:
            return
        self.emit("atc", reply.text, station.callsign)
        session.note("atc", as_written(reply.text))
        self.speak(reply.text, station, language=spoken)
        self._radio_unprompted(reply.text, station, "reporting_point", spoken,
                               reply.instruction)

    def _watch_runway(self, state: AircraftState, session: FlightSession) -> None:
        """The runway in use changing with the wind
        (:class:`~meridianatc.atc.watch.RunwayWatch`)."""
        station = self.station
        if station is None or self.stand_down or not self.quiet_enough():
            return
        spoken = self._language_for(station.ident, self.last_language)
        try:
            reply = self.runway_watch.look(session, station, state,
                                           language=spoken)
        except Exception:
            log.debug("the runway watch raised", exc_info=True)
            return
        if reply is None or not reply.speak:
            return
        self.emit("atc", reply.text, station.callsign)
        session.note("atc", as_written(reply.text))
        self.speak(reply.text, station, language=spoken)
        self._radio_unprompted(reply.text, station, "runway_change", spoken,
                               reply.instruction)

    def _watch_airspace(self, state: AircraftState, session: FlightSession) -> None:
        """A VFR aeroplane about to enter a zone it needs a word for
        (:class:`~meridianatc.atc.watch.AirspaceWatch`)."""
        station = self.station
        if station is None or self.stand_down or not self.quiet_enough():
            return
        spoken = self._language_for(station.ident, self.last_language)
        try:
            reply = self.airspace_watch.look(session, station, state,
                                             language=spoken)
        except Exception:
            log.debug("the airspace watch raised", exc_info=True)
            return
        if reply is None or not reply.speak:
            return
        self.emit("atc", reply.text, station.callsign)
        session.note("atc", as_written(reply.text))
        self.speak(reply.text, station, language=spoken)
        self._radio_unprompted(reply.text, station, "airspace", spoken,
                               reply.instruction)

    def _watch_restriction(self, state: AircraftState,
                           session: FlightSession) -> None:
        """A VFR flight above the altitude radar holds it under
        (:class:`~meridianatc.atc.watch.RestrictionWatch`)."""
        self._say_watched(state, session, "restriction",
                          lambda station, spoken: self.restriction_watch.look(
                              session, station, state, time.monotonic(),
                              language=spoken))

    def _watch_radar_service(self, state: AircraftState,
                             session: FlightSession) -> None:
        """A VFR flight's radar service ended as it leaves
        (:class:`~meridianatc.atc.watch.RadarServiceWatch`)."""
        self._say_watched(state, session, "radar_service_end",
                          lambda station, spoken: self.radar_service_watch.look(
                              session, station, state, language=spoken))

    def _say_watched(self, state: AircraftState, session: FlightSession,
                     why: str, look) -> None:
        station = self.station
        if station is None or self.stand_down or not self.quiet_enough():
            return
        if not self.brain.staffed(station):
            return
        spoken = self._language_for(station.ident, self.last_language)
        try:
            reply = look(station, spoken)
        except Exception:
            log.debug("the %s watch raised", why, exc_info=True)
            return
        if reply is None or not reply.speak:
            return
        self.emit("atc", reply.text, station.callsign)
        session.note("atc", as_written(reply.text))
        self.speak(reply.text, station, language=spoken)
        self._radio_unprompted(reply.text, station, why, spoken,
                               reply.instruction)

    def _watch_transponder(self, state: AircraftState,
                           session: FlightSession) -> None:
        """The squawk the transponder shows against the assigned one
        (:class:`~meridianatc.atc.watch.TransponderWatch`)."""
        self._say_watched(state, session, "squawk",
                          lambda station, spoken: self.transponder_watch.look(
                              session, station, state, language=spoken))

    def _watch_taxi(self, state: AircraftState,
                    session: FlightSession) -> None:
        """The aeroplane off its cleared taxi route
        (:class:`~meridianatc.atc.watch.TaxiWatch`)."""
        self._say_watched(state, session, "taxi",
                          lambda station, spoken: self.taxi_watch.look(
                              session, station, state, language=spoken))

    def _watch_com2(self, state: AircraftState,
                    session: FlightSession) -> None:
        """The second radio's broadcast: tuned to an ATIS, with its audio
        switch on, it says the ATIS -- once when it is tuned, and again
        when the letter changes underneath it."""
        station2 = self.station2
        if station2 is None or station2.position != "ATIS" \
                or not getattr(state, "com2_receive", False):
            self._atis2_played = ""
            return
        try:
            report = self.atis_for(
                station2.ident,
                self._language_for(station2.ident, self.last_language))
        except Exception:
            log.debug("could not read the ATIS for %s", station2.ident,
                      exc_info=True)
            return
        key = f"{station2.ident}:{report.letter if report else ''}"
        if key == self._atis2_played:
            return
        if self.play_atis(station2.ident) is not None:
            self._atis2_played = key

    def _watch_deviation(self, state: AircraftState,
                         session: FlightSession) -> None:
        """One deviation call too many
        (:class:`~meridianatc.atc.watch.DeviationAssistWatch`)."""
        self._say_watched(state, session, "deviation",
                          lambda station, spoken: self.deviation_watch.look(
                              session, station, state, language=spoken))

    def _work_the_arrival(self, previous: AircraftState, state: AircraftState,
                          session: FlightSession) -> None:
        """Let the controller work the arrival instead of waiting to be asked.

        None of this is a reminder for a forgetful pilot, so none of it sits
        behind the setting that governs reminders. An aeroplane may not leave
        its cruising level or fly an approach without being told to, and a
        tower that has to be asked for a landing clearance is not a tower.
        """
        station = self.station
        if station is None or self.stand_down:
            return
        if session.destination is not None:
            self._ask_for_approaches(session.destination.ident)
        # Never over the top of something else: not the speaker, not the
        # pilot with the button down, not the controller working out what the
        # pilot just said, and not the cabin. Unlike a takeoff, none of these
        # is one poll wide -- an arrival eighteen miles out is still eighteen
        # miles out on the next look -- so each of them can wait for the
        # frequency to go quiet rather than talking across it.
        if not self.quiet_enough():
            return
        spoken = self._language_for(station.ident, self.last_language)
        why = "arrival"
        try:
            # The circuit first: a base the tower promised to call, and a
            # report it asked for and did not get. One transmission a look.
            reply = self.arrivals.circuit(session, station, state,
                                          language=spoken)
            if reply is not None and reply.speak:
                why = "circuit"
            else:
                reply = self.arrivals.look(
                    session, station, state, previous,
                    weather_for=self.weather_for, language=spoken,
                )
        except Exception:
            log.debug("the arrival watch raised", exc_info=True)
            return
        if reply is None or not reply.speak:
            return

        if why != "circuit":
            # The circuit's own calls log themselves; anything else the tower
            # says unprompted to a VFR flight gets the same row.
            self.brain.note_circuit(
                session, station, state,
                reply.instruction.kind if reply.instruction else why)
        self.emit("atc", reply.text, station.callsign)
        session.note("atc", as_written(reply.text))
        self.speak(reply.text, station, language=spoken)
        self._radio_unprompted(reply.text, station, why, spoken,
                               reply.instruction)

    def _watch_for_humans(self, state: AircraftState) -> None:
        """Notice a controller logging on or off the frequency in COM1."""
        if not state.com1_active:
            return
        lat, lon = ((state.latitude, state.longitude)
                    if state.has_position else (0.0, 0.0))
        found = self.online.on_frequency(state.com1_active, lat, lon)
        before = self.human
        self.human = found
        if found is not None and (before is None
                                  or before.callsign != found.callsign):
            self.emit(
                "info",
                f"{state.com1_active:.3f} - {found.describe()} is working "
                "this frequency. MeridianATC will stay quiet on it.",
                key="log.human_online", mhz=f"{state.com1_active:.3f}",
                station=found.callsign, network=found.network.upper(),
            )
        elif found is None and before is not None and self.station is not None:
            # They have logged off, so this program has the frequency again.
            self.emit(
                "info",
                f"{state.com1_active:.3f} - {self.station.callsign} "
                f"({self.station.ident}, {self.station.distance_nm:.0f} NM).",
                key="log.tuned", mhz=f"{state.com1_active:.3f}",
                station=self.station.callsign, airport=self.station.ident,
                distance=f"{self.station.distance_nm:.0f}",
            )

    def _check_announcements(self) -> None:
        """Say so if the recorded announcements were asked for and are absent.

        Two ways that happens and both used to be silent. The folder the pilot
        typed is not there under any reading of the name, or it is there and
        holds nothing this program recognises. Either way the switch is on,
        the cabin falls back to the synthesised crew, and a pilot who has just
        installed a sound pack is left listening for it.

        Once per flight, and only when the recordings were actually asked
        for: somebody who has never turned them on does not need a row about
        a folder they have never heard of.
        """
        if not (self.config.immersion.enabled
                and self.config.immersion.recordings):
            return
        missing = announcements_missing(self.config)
        if missing:
            self.emit("info",
                      f"No announcements folder called \"{missing}\". The "
                      f"cabin is using its own voices.",
                      key="log.announcements_missing", folder=missing)
            return
        try:
            found = self.announcements.count
        except Exception:
            log.debug("could not count the announcements", exc_info=True)
            return
        if not found:
            self.emit("info",
                      "Recorded announcements are switched on, but no audio "
                      "files were found. The cabin is using its own voices.",
                      key="log.announcements_empty")

    def _radio_trouble(self, detail: str) -> None:
        """The radio cannot reach the speaker. Say so rather than go quiet.

        A transmission that never finishes playing used to leave the
        frequency busy for the rest of the flight -- controllers, ATIS and
        crew all waiting their turn on a lane that never cleared.
        ``RadioPlayer.busy`` now writes off a wedged item; this is where the
        pilot hears about the device that lost it.
        """
        self.emit("error",
                  "The radio cannot reach the speaker; transmissions are "
                  f"not being heard. ({detail})",
                  key="log.radio_no_audio", detail=detail)

    def _cabin_trouble(self, detail: str) -> None:
        """The cabin cannot reach the speaker. Say so rather than go quiet.

        This is the difference between a bug report that says "the crew
        stopped working" and one that says which device refused. The cabin
        opens a second output stream alongside the radio's, and an audio stack
        can refuse that for reasons this program has no say in -- a device
        held exclusively by the simulator, a sample rate the driver will not
        take. Every one of those used to arrive as a first officer who had
        simply stopped talking, because the failure happened on the player's
        own thread and nothing was reading it.

        The radio is untouched by it, which is why this is a notice rather
        than an error: the controller still answers, and what has been lost is
        the half of the aeroplane that was optional to begin with.
        """
        self.emit("error",
                  "The cabin and the first officer cannot reach the speaker. "
                  f"The radio is unaffected. ({detail})",
                  key="log.cabin_no_audio", detail=detail)

    def _text_pipeline_active(self) -> bool:
        """True if any thread is currently inside handle_text/ptt/tune."""
        active_lock = getattr(self, "_text_active_lock", None)
        if active_lock is not None:
            with active_lock:
                if getattr(self, "_text_active", 0) > 0:
                    return True
        held = getattr(self._text_lock, "locked", None)
        if callable(held):
            return bool(held())
        return False

    def radio_busy(self) -> bool:
        """Whether the frequency is in use right now.

        The speaker, the transmit button, and the gap in between while what
        the pilot said is being recognised and answered. A method rather than
        a property because the cabin is handed it as a callable: the crew are
        given a way to ask, not a reference to the engine.
        """
        lock = getattr(self, "_radio_renders_lock", None)
        if lock is not None:
            with lock:
                renders = getattr(self, "_radio_renders", 0)
        else:
            renders = getattr(self, "_radio_renders", 0)
        return bool(self.player.busy or self.microphone.recording
                    or self._busy.locked() or self._text_pipeline_active()
                    or renders)

    def radio_busy_for_fo(self) -> bool:
        """Whether the first officer must keep waiting for the frequency.

        AI traffic counts once it is on the player, but not while it is only
        being synthesised. Otherwise a busy field's render lane can keep the
        frequency permanently "busy" through long silences nobody can hear,
        and the first officer never reaches the gap behind the transmission
        already committed. Controller and pilot renders still count: those
        are words the crew has to hear before answering them.
        """
        if (self.player.busy or self.microphone.recording
                or self._busy.locked() or self._text_pipeline_active()):
            return True
        lock = getattr(self, "_radio_renders_lock", None)
        if lock is None:
            renders = getattr(self, "_radio_renders", 0) \
                - getattr(self, "_traffic_renders", 0)
        else:
            with lock:
                renders = self._radio_renders \
                    - getattr(self, "_traffic_renders", 0)
        return renders > 0

    def quiet_enough(self) -> bool:
        """Whether an unprompted transmission can go out now.

        The radio, plus the cabin. An answer to something the pilot just said
        goes out regardless -- they asked, and they are waiting -- but nothing
        the controller volunteers is worth talking over the purser for. The
        two audio paths are separate so that neither has to queue behind the
        other, and this is what keeps that from becoming both at once.
        """
        return not (self.radio_busy() or self.cabin.busy)

    @property
    def stand_down(self) -> bool:
        """Whether a person is working this frequency, so nothing is said.

        Read before every transmission this program would otherwise make --
        an answer, an advisory, a handoff, a readback chased, the other
        aeroplanes. Talking over a real controller is the one failure that
        matters more than any of them.
        """
        return self.human is not None or not self.radio_powered

    @property
    def radio_powered(self) -> bool:
        """Whether the aeroplane's radio has power (atc/radio_power.py).

        Cold and dark, the radio is dead both ways: nothing the pilot says
        goes out and nothing on the frequency comes in -- which is why
        :attr:`stand_down`, read before every transmission, reads this too.
        Each change is a ``radio_power`` row in ``logs radio`` with what it
        was decided from, because "the controller will not answer" is a
        report that has to be answerable.
        """
        if not self.config.atc.radio_needs_power:
            return True
        from ..atc.radio_power import decide

        on, why = decide(self.state)
        if on != getattr(self, "_radio_on", None):
            first = getattr(self, "_radio_on", None) is None
            self._radio_on = on
            RADIO.write("radio_power", powered=on, why=why,
                        com1_status=getattr(self.state, "com1_status", -1),
                        bus_volts=getattr(self.state, "main_bus_volts", -1.0),
                        title=getattr(self.state, "title", ""))
            if not on:
                self.emit("info", "The radio has no power: nothing is heard "
                          "and nothing goes out until the battery and the "
                          "avionics are on.", key="log.radio_off")
            elif not first:
                self.emit("info", "The radio has power.", key="log.radio_on")
        return on

    def _copilot_reads_back(self, session: FlightSession) -> bool:
        """The first officer works the radio, if that is what you asked for.

        Off by default and deliberately slow when it is on. A pilot who is
        practising radio work must never have the transmission taken out of
        their mouth, so the aeroplane waits long enough to be sure that
        somebody who was going to answer has answered.

        What it sends goes through the ordinary text path, so the controller
        checks it exactly as it checks yours -- including finding it wrong. A
        readback that skipped the parser would be a readback nothing could
        disagree with, which is not a readback.
        """
        settings = self.config.immersion
        if not (settings.enabled and settings.copilot
                and settings.radio_readbacks):
            return False
        pending = session.pending
        station = self.station
        if pending is None or station is None or pending.read_back:
            return False
        if pending.since_prompt_s < self.COPILOT_READBACK_WAIT_S:
            return False
        if not self.quiet_enough():
            pending.hold_off()
            return False

        from ..atc.copilot import readback as build_readback

        spoken = self._language_for(station.ident, self.last_language)
        p = self.brain.for_station(station, spoken)
        session.aircraft.language = getattr(p, "language", "en")
        handoff = session.handoff_pending
        text = build_readback(
            pending, session.aircraft, p, spoken,
            station_name=(handoff.callsign_short if handoff is not None else ""),
        )
        if not text:
            return False
        self.emit("pilot", text, "First officer")
        try:
            self.handle_text(text, spoken)
        except Exception:
            log.debug("the first officer's readback failed", exc_info=True)
            return False
        return True

    def _chase_readback(self, session: FlightSession) -> None:
        """Ask again for a readback the pilot has gone quiet on."""
        station = self.station
        if not self.brain.staffed(station) or self.stand_down:
            return
        pending = session.pending
        if pending is None:
            return

        # If the other seat is working the radio, it answers before the
        # controller has to ask.
        if self._copilot_reads_back(session):
            return

        # The pilot cannot answer while the controller is still talking, while
        # they have the transmit button down, or while what they just said is
        # being recognised. The clock is restarted rather than merely paused,
        # so the wait is time the pilot actually had to reply in.
        if (self.player.busy or self.microphone.recording
                or self._busy.locked()):
            pending.hold_off()
            return
        spoken = self._language_for(station.ident, self.last_language)
        p = self.brain.for_station(station, spoken)
        session.aircraft.language = getattr(p, "language", "en")
        try:
            reply = self.brain.chase_readback(session, station, p)
        except Exception:
            log.debug("readback chase failed", exc_info=True)
            return
        if reply is None or not reply.speak:
            return
        self.emit("atc", reply.text, station.callsign)
        session.note("atc", as_written(reply.text))
        self.speak(reply.text, station, language=spoken)
        self._radio_unprompted(reply.text, station, "readback_chase", spoken,
                               reply.instruction)

