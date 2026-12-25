from __future__ import annotations

import contextlib

from ._shared import (
    AircraftState,
    AtisGenerator,
    AtisReport,
    FlightProfile,
    ManualSource,
    Phase,
    Weather,
    WeatherSample,
    XPlaneTraffic,
    at_the_surface,
    decision,
    in_the_circuit,
    log,
    merge_weather,
    near_the_field,
    parse_metar,
    replace,
    reply_language,
    threading,
    time,
    variation,
    weather_from_sim,
)


class WeatherServiceMixin:
    # ------------------------------------------------------------------
    # state and weather
    # ------------------------------------------------------------------

    def _publication_lock(self):
        lock = getattr(self, "_state_publish_lock", None)
        if lock is None:
            # Hand-built test engines do not run Engine.__init__; production
            # always assigns this before a lane can publish.
            lock = self._state_publish_lock = threading.Lock()
        return lock

    def _publish_state(self, state: AircraftState) -> None:
        """Publish one whole simulator snapshot to every runtime lane.

        The object itself is never mutated after publication: each source
        builds a fresh AircraftState for a read, so web, control and
        situation readers can use the newest whole object without a lock of
        their own. The sequence is diagnostic publication ordering.
        """
        from ..atc.local_time import publish_sim_time
        with self._publication_lock():
            self.state = state
            self._state_publication = getattr(
                self, "_state_publication", 0) + 1
            # The sim's own clock rides every snapshot onto the shared
            # local-time module, where greetings, the spawn rhythm, flow
            # windows and noise abatement read it. Keeping this inside
            # the publication lock prevents an older snapshot from
            # overwriting a newer clock.
            publish_sim_time(getattr(state, "zulu_time_sec", None),
                             getattr(state, "local_time_sec", None))

    def _update_published_state(self, **fields) -> AircraftState:
        """Publish an optimistic operator write as a new immutable snapshot.

        A radio write is confirmed by the simulator a read later, but the
        panel should answer immediately. The old code wrote onto the shared
        AircraftState itself; with telemetry, controls and the web server on
        different lanes that object must stay read-only after publication.
        The replacement is built under the publication lock so a telemetry
        snapshot cannot be overwritten by a stale optimistic copy.
        """
        with self._publication_lock():
            state = replace(self.state, **fields)
            self.state = state
            self._state_publication = getattr(
                self, "_state_publication", 0) + 1
        return state

    def _swap_published_values(self, first: str, second: str) -> AircraftState:
        """Atomically interchange two fields on the published snapshot."""
        with self._publication_lock():
            state = replace(
                self.state,
                **{first: getattr(self.state, second),
                   second: getattr(self.state, first)})
            self.state = state
            self._state_publication = getattr(
                self, "_state_publication", 0) + 1
        return state

    def _read_state_now(self) -> AircraftState:
        """A synchronous read, used before startup and by cheap manual sources."""
        io_lock = getattr(self, "_source_io_lock", None)
        src = self.source
        try:
            if io_lock is not None:
                with io_lock:
                    if self.source is not src:
                        return self.state
                    state = src.read()
                    self._publish_state(state)
            else:
                state = src.read()
                self._publish_state(state)
        except Exception as exc:
            if not getattr(self, "_state_read_failed", False):
                log.warning("state read failed; flying on the last "
                            "numbers: %s", exc, exc_info=True)
            self._state_read_failed = True
            return self.state
        if getattr(self, "_state_read_failed", False):
            log.info("state reads recovered")
        self._state_read_failed = False
        return state

    def cached_weather(self, airport_ident: str) -> Weather | None:
        """The cached weather for a field, read under the weather lock."""
        lock = getattr(self, "_weather_lock", None) or contextlib.nullcontext()
        with lock:
            return self._weather_cache.get(airport_ident)

    def refresh_state(self) -> AircraftState:
        """The newest telemetry snapshot for the situation lane.

        Once the telemetry lane is running this deliberately does not read
        the simulator again: a slow SimConnect round trip belongs off the
        ATC sequencer. Before startup (or in hand-built test engines) the
        old synchronous path is still the truthful one.
        """
        telemetry = getattr(self, "_telemetry_thread", None)
        if (telemetry is None or not telemetry.is_alive()
                or isinstance(self.source, ManualSource)):
            # Manual/no-sim callers write the aeroplane directly and then
            # refresh it synchronously; making them race a 20 ms lane would
            # turn a deterministic scripted flight into timing. Live sources
            # stay lane-owned: their reads are the expensive ones.
            return self._read_state_now()

        with self._publication_lock():
            return self.state

    def _reconcile_aircraft(self) -> None:
        """Rebuild the session when the simulator's type lands on it.

        The identification (``acf_ICAO`` on X-Plane, ``ATC TYPE`` on MSFS)
        settles a read or two after the connect: a session built before it
        answers believes the config's saved type -- the stale BE9L the
        panel announced under a Baron was the fallback never revisited --
        and it used to stay believed until a plan adoption or a retune
        happened to begin the session again. Rebuilt the first read the
        simulator names a type the session is not already believing,
        which is also how an aircraft swapped mid-flight is picked up.
        An empty answer is the string not having answered yet, not a
        type change, and asks for nothing.
        """
        session = getattr(self, "session", None)
        if session is None:
            return
        reported = (getattr(self.state, "type_code", "") or "").upper()
        believed = (getattr(getattr(session, "aircraft", None),
                            "type_code", "") or "").upper()
        if reported and reported != believed:
            self.begin_session()

    def weather_for(self, airport_ident: str) -> Weather:
        """Current weather at a field.

        The simulator reports what is around the aeroplane, so it speaks for
        a field only when the aeroplane is at it or about to touch it (see
        :func:`~meridianatc.weather.metar.near_the_field`). Everywhere else the
        field's own observation, then the nearest one, then calm and standard
        with the simulator's sea-level pressure. Laying the ambient values
        over every field read the jet stream out as a destination's surface
        wind and rolled the ATIS letter every thousand feet of descent.

        Never waits for the network: a fetch that is due is started on a
        worker and a later look picks it up.
        """
        weather_lock = getattr(self, "_weather_lock", None)
        lock = weather_lock or contextlib.nullcontext()
        now = time.monotonic()
        with lock:
            cached = self._weather_cache.get(airport_ident)
            checked = self._weather_checked.get(airport_ident)
        if cached is not None and checked is not None and (now - checked) < 60.0:
            return cached

        airport = self.navdb.airport(airport_ident)
        station = self.config.weather.station_override or (
            airport.icao if airport and airport.icao else airport_ident
        )
        own = self._plugin_metar(station)
        if own is not None:
            sample = own
        else:
            sample = self.weather_provider.metar(station, wait=False)
        if sample.source == "default" and airport is not None:
            sample = self.weather_provider.nearest_metar(
                airport.lat, airport.lon, self.navdb, wait=False)

        sim_weather = (weather_from_sim(self.state)
                       if self.config.weather.prefer_sim else None)
        # A field with no report of its own: in its circuit the simulator's
        # wind is the only one that is this field's, so it is used in the air
        # too (in_the_circuit); beyond it, the nearest observation.
        own_report = (airport is not None and sample.source in ("metar", "cache")
                      and getattr(sample, "station", "")
                      == (airport.icao or airport.ident))
        circuit = (not own_report and sim_weather is not None
                   and in_the_circuit(self.state, airport))
        if sim_weather is not None and (near_the_field(self.state, airport)
                                        or circuit):
            sample = merge_weather(sim_weather, sample,
                                   surface=bool(self.state.on_ground),
                                   wind=(at_the_surface(self.state, airport)
                                         or circuit))
        elif sample.source == "default" and sim_weather is not None:
            # Nothing observed anywhere near. Sea-level pressure is a regional
            # figure and the simulator's is as good as any; its wind and
            # temperature are the aeroplane's and are not used.
            sample = replace(sample, weather=replace(
                sample.weather, qnh_hpa=sim_weather.qnh_hpa,
                altimeter_inhg=sim_weather.altimeter_inhg))

        # A copy, always: the provider caches the object it returned, and the
        # nearest-observation fallback hands the same one to every field near
        # it -- writing this field's variation into it gave them all the last
        # field's.
        observed_utc = (sample.weather.observed_utc
                        or getattr(sample, "observed_utc", "") or "")
        weather = replace(sample.weather,
                          clouds=list(sample.weather.clouds),
                          wind_from=dict(sample.weather.wind_from or {}),
                          observed_utc=observed_utc)
        if not weather.wind_from:
            weather.wind_from = dict.fromkeys(
                ("direction", "speed", "gust"),
                f"{sample.source} {getattr(sample, 'station', '') or ''}".strip())
        if airport is not None:
            # Spoken winds are magnetic; the observation is true.
            weather.variation = variation(airport.lat, airport.lon)
        station_name = getattr(sample, "station", "") or ""
        weather.source = {
            "metar": f"metar {station_name}", "cache": f"cached {station_name}",
            "sim": f"sim {station_name}".strip(), "default": "default",
        }.get(sample.source, sample.source)
        if sample.source == "sim":
            wind_from = weather.wind_from or {}
            wind_values = [str(wind_from.get(k) or "")
                           for k in ("direction", "speed", "gust")]
            sim_wind = bool(wind_values) and all(
                value == "sim" or value.startswith("sim")
                for value in wind_values)
            if sim_wind:
                weather.source += (" (sim surface wind)"
                                   if at_the_surface(self.state, airport)
                                   else " (sim wind)")
            else:
                weather.source += " (observed wind)"
        if (airport is not None and station_name
                and station_name != (airport.icao or airport.ident)
                and sample.source in ("metar", "cache")):
            weather.source = f"nearest {station_name}"
        with lock:
            self._weather_cache[airport_ident] = weather
            # A miss is looked at again in ten seconds, because the fetch it
            # started will have landed by then; a hit is good for the minute.
            self._weather_checked[airport_ident] = (
                now if sample.source not in ("default", "cache")
                else now - 50.0)
        return weather

    def _plugin_metar(self, station: str) -> WeatherSample | None:
        """The METAR the simulator itself downloaded, through the plugin.

        X-Plane's downloaded report is the weather it is actually drawing,
        so for the ATIS it outranks a network fetch of the same station.
        None where the plugin is not connected or the sim is not in
        real-weather mode -- ``XPLMGetMETARForAirport`` answers empty then.
        """
        xp = getattr(self, "simtraffic", None)
        if not isinstance(xp, XPlaneTraffic):
            return None
        from ..weather.metar import observation_age_s, usable_metar

        raw = xp.metar(station)
        if not raw or not usable_metar(raw):
            return None
        weather = parse_metar(raw)
        return WeatherSample(weather, "metar", station,
                             observed_utc=weather.observed_utc,
                             age_s=observation_age_s(weather.observed_utc)
                             or 0.0)

    def atis_for(self, airport_ident: str,
                 language: str | None = None) -> AtisReport | None:
        """The current ATIS, in the requested language.

        A field is only broadcast in a language it actually works in, so asking
        for French at Kennedy quietly gives English rather than inventing a
        French ATIS that no such airport transmits.
        """
        airport = self.navdb.airport(airport_ident)
        if airport is None:
            return None

        # A controller on the network broadcasting their own ATIS is the
        # authority on this field: it names the runway they are actually
        # using and the letter they are actually expecting to hear back.
        # Generating one over the top would put two truths on one aerodrome.
        online = self._online_atis(airport_ident)
        if online is not None:
            return online

        language = self._language_for(airport_ident, language)
        # The pinned region is the broadcast's too: a pilot who pinned FAA
        # wording does not get ICAO from the ATIS.
        region = FlightProfile.of(self.config.flight).region
        key = (airport_ident, language, region,
               bool(self.config.atc.strict_icao_digits),
               getattr(self.state, "source", ""))
        need_approaches = False
        with self._atis_lock:
            if airport_ident in self._atis_stale:
                self._atis_stale.discard(airport_ident)
                for atis_key, stale in self._atis.items():
                    if atis_key[0] == airport_ident:
                        stale.current = None
            generator = self._atis.get(key)
            if generator is None:
                from ..atc.language import phraseology_for

                letter_key = (airport_ident, region)
                letter_state = self._atis_letters.setdefault(letter_key, {})
                generator = AtisGenerator(
                    self.navdb, airport,
                    phraseology_for(language, airport_ident,
                                    self.config.atc.strict_icao_digits,
                                    region=region),
                    letter_state=letter_state,
                )
                generator.approach_for = (
                    lambda runway, field=airport: self.brain.approach_for(
                        self.session if self.session is not None
                        and getattr(self.session.destination, "ident", "")
                        == field.ident else None,
                        field, runway, self.weather_for(field.ident)))
                generator.runway_for = (
                    lambda weather, departing, field=airport: (
                        self.brain.departure_runway(field, weather) if departing
                        else self.brain.arrival_runway(field, weather)))
                generator.runways_for = (
                    lambda weather, departing, field=airport: (
                        self.traffic.runways_in_use(field.ident, departing)
                        if self.traffic is not None else ()))
                generator.vfr_briefing = (
                    lambda runway, field=airport, p=generator.phrase:
                    self.brain.atis_briefing(field, runway, p))
                self._atis[key] = generator
                need_approaches = True
            if generator.current is not None and self._on_final_at(airport_ident):
                return generator.current
            before = generator.current
        if need_approaches:
            self._ask_for_approaches(airport.ident)
        wx = self.weather_for(airport_ident)
        with self._atis_lock:
            if generator.current is not None and self._on_final_at(airport_ident):
                return generator.current
            report = generator.update(wx)
            if report is not before:
                decision("atis", airport=airport_ident, letter=report.letter,
                         language=language, weather=report.weather.source,
                         wind_from=report.weather.wind_from or None,
                         runways=report.landing_runways[:1],
                         departing=report.departing_runways[:1],
                         approach=report.approach_in_use)
            return report

    # How far out "on final" begins, for holding the ATIS letter.
    FINAL_FOR_ATIS_NM = 15.0

    def _on_final_at(self, ident: str) -> bool:
        session = self.session
        state = self.state
        if session is None or state is None or state.on_ground:
            return False
        if session.phase not in (Phase.APPROACH, Phase.LANDING):
            return False
        field = self.navdb.airport(ident)
        if field is None or not state.has_position:
            return False
        destination = session.destination
        if destination is not None and destination.ident != field.ident \
                and (self.station is None or self.station.ident != field.ident):
            return False
        return state.distance_to(field.lat, field.lon) <= self.FINAL_FOR_ATIS_NM

    def _online_atis(self, ident: str) -> AtisReport | None:
        """The ATIS a network controller is broadcasting for this field."""
        if not self.online.enabled or not self.config.network.use_online_atis:
            return None
        found = self.online.atis_for(ident)
        if found is None or not found.atis:
            return None
        return AtisReport(
            airport=ident,
            letter=found.atis_letter or "",
            text=found.atis,
            weather=self.weather_for(ident),
        )

    def _language_for(self, ident: str, requested: str | None = None) -> str:
        """Resolve a language against what is worked at this facility."""
        wanted = (requested or self.last_language or "en").lower()[:2]
        return reply_language(ident, wanted,
                              self.pinned_languages or None)

