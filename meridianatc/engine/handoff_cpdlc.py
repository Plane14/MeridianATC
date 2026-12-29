from __future__ import annotations

from ._shared import (
    RADIO,
    STATION_RANGE_NM,
    AircraftState,
    FlightSession,
    Instruction,
    Phase,
    Station,
    as_written,
    command_hint,
    decision,
    hashlib,
    leaving_departure,
    log,
    math,
    same_channel,
    station_key,
    time,
)


class HandoffCpdlcMixin:
    # How long the first officer waits before reading a clearance back for
    # you. Shorter than the controller's own patience, so the readback lands
    # before the chase rather than after it -- and long enough that a pilot
    # who was merely thinking still gets there first.
    COPILOT_READBACK_WAIT_S = 12.0

    # How high a departure has to be before the tower is finished with it, and
    # how slow an arrival has to be before it is off the runway and the tower
    # is finished with that. Both are the point at which a real controller
    # stops watching and passes you on.
    HANDOFF_ABOVE_AGL_FT = 700.0
    HANDOFF_BELOW_KT = 35.0
    # The rollout's "when able, contact ground": slow enough that the
    # rollout is made, still on the strip. A C172 lands at sixty, and
    # the call going out the moment the wheels were on was the tower
    # talking over the flare; thirty is the brisk taxi the figure
    # intends -- fast enough the exit is near, slow enough the hands
    # are free.
    ROLLOUT_HANDOFF_BELOW_KT = 30.0

    def _hand_off_on_phase(self, state: AircraftState,
                           session: FlightSession) -> None:
        """Pass the aircraft on when the flight, not the map, says to.

        A tower hands a departure to radar as soon as it is safely climbing
        away and an arrival to ground as soon as it is clear of the runway; a
        departure sector passes the flight to the centre as it leaves the
        terminal area, and the centre passes it on again as it arrives in the
        next one. None of that is a reminder for a forgetful pilot, which is
        why none of it is behind the setting that governs reminders.

        Waiting instead until the aeroplane had flown past ninety per cent of
        the tuned station's range meant the tower never came back after
        departure, and for a centre -- two hundred and seventy miles -- meant
        the flight sat on one frequency from the climb to the flare.
        """
        station = self.station
        if station is None:
            return
        # The upstream probe: the re-entry silence had zero downstream
        # probes at all, which means the evaluation itself never ran.
        # A low close-in arrival on a radar frequency now says which of
        # the outer gates -- staffing, standing down, a busy frequency,
        # no two-way contact, the post-handoff grace -- is the one
        # keeping the tower handoff from even being considered.
        if (station.position in ("DEP", "APP", "CTR")
                and not state.on_ground
                and session.destination is not None):
            to_run_probe = state.distance_to(session.destination.lat,
                                             session.destination.lon) \
                if getattr(state, "has_position", False) else 999.0
            agl_probe = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
            if to_run_probe <= 10.0 and 0.0 < agl_probe < 2500.0:
                probed = getattr(self, "_upstream_probe_at", 0.0)
                if time.monotonic() - probed >= 20.0:
                    self._upstream_probe_at = time.monotonic()
                    decision(
                        "handoff_upstream", station=station.callsign,
                        position=station.position,
                        staffed=bool(self.brain.staffed(station)),
                        stand_down=bool(self.stand_down),
                        quiet=bool(self.quiet_enough()),
                        established=bool(session.established_with(station)),
                        grace_left_s=round(max(0.0, self.config.atc.handoff_grace_s
                                               - (time.monotonic()
                                                  - session.handoff_offered_at))),
                        phase=str(session.phase),
                        to_run_nm=round(to_run_probe, 1),
                        agl_ft=round(agl_probe))
        if not self.brain.staffed(station) \
                or self.stand_down or not self.quiet_enough():
            return
        # A station that has not been called has nobody to hand on: telling
        # an aeroplane that only tuned approach to contact the centre is a
        # controller talking to a frequency.
        if not session.established_with(station):
            return
        grace = self.config.atc.handoff_grace_s
        if time.monotonic() - session.handoff_offered_at < grace:
            return

        if station.position == "TWR":
            self._watch_the_wind(session, station)
            self._tower_hands_on(state, session, station)
        elif station.position in ("GND", "DEL"):
            self._ground_hands_on(state, session, station)
        elif station.position in ("DEP", "APP", "CTR"):
            self._radar_hands_on(state, session, station)

    def _ground_hands_on(self, state: AircraftState, session: FlightSession,
                         station: Station) -> None:
        """Send a departure to the tower as it reaches the holding point.

        Ground taxis you to the runway and then has nothing left to give you:
        the runway is the tower's. A pilot who taxied up to the hold and was
        left sitting on the ground frequency had to work out for themselves
        that the takeoff clearance was somebody else's to give, and this is
        the one handoff a real ground controller never forgets.

        Not a reminder for a forgetful pilot, so not behind the setting that
        governs reminders -- the same reasoning as the tower passing a
        departure to radar.
        """
        if session.phase is not Phase.HOLDING_SHORT:
            return
        # Its own key: "handoff:tower" is the arrival's, and spending it at
        # the holding point left every arrival on approach's frequency until
        # the pilot called the tower at six miles.
        if session.advise_once("handoff:ground_to_tower"):
            self._pass_to(session, station, "TWR",
                          runway=session.departure_runway)

    def _watch_the_wind(self, session: FlightSession,
                        station: Station) -> None:
        """"The wind is now ..." when it has moved since the clearance.

        A takeoff or landing clearance carries the wind it was issued
        with; when the field's wind moves enough that the ATIS would
        have re-issued, the tower says so -- the same materiality rule
        the ATIS itself uses, and the reason a waiting departure or an
        arrival on final hears "wind is now two five zero at one
        eight". Each issue resets the baseline, so a wind that keeps
        veering is reported again, but only by material steps.
        """
        was = session.wind_at_clearance
        if not was:
            return
        if not (session.cleared_takeoff or session.cleared_landing
                or session.cleared_option):
            session.wind_at_clearance = ()
            return
        weather = self.weather_for(station.ident)
        if weather is None:
            return
        was_dir, was_kt, was_gust = was
        moved = (
            abs(was_kt - (weather.wind_kt or 0.0)) >= 5.0
            or (abs((was_dir - (weather.wind_dir or 0.0) + 540.0)
                    % 360.0 - 180.0) >= 30.0
                and (weather.wind_kt or 0.0) >= 5.0)
            or ((weather.gust_kt or 0.0) - (weather.wind_kt or 0.0) >= 10.0
                and was_gust - was_kt < 10.0)
            # A gust that has died is a wind change too: the tower calls
            # it the same way it called the gust arriving.
            or (was_gust - was_kt >= 10.0
                and (weather.gust_kt or 0.0) - (weather.wind_kt or 0.0) < 10.0))
        if not moved:
            return
        session.wind_at_clearance = (
            float(weather.wind_dir or 0.0), float(weather.wind_kt or 0.0),
            float(weather.gust_kt or 0.0))
        decision("wind_check", airport=station.ident,
                 was=f"{int(was_dir)}/{int(was_kt)}g{int(was_gust)}",
                 now=f"{int(weather.wind_dir or 0)}/"
                     f"{int(weather.wind_kt or 0)}"
                     f"g{int(weather.gust_kt or 0)}")
        spoken = self._language_for(station.ident, self.last_language)
        p = self.brain.for_station(station, spoken)
        text = p.wind_check(weather, session.aircraft)
        self.emit("atc", text, station.callsign)
        self.speak(text, station, language=spoken)
        self._radio_unprompted(text, station, "wind_check", spoken)

    def _tower_hands_on(self, state: AircraftState, session: FlightSession,
                        station: Station) -> None:
        """Off the tower once climbing away, back to ground once clear of it."""
        airport = self.navdb.airport(station.ident)
        elevation = airport.elev_ft if airport else 0.0
        above = state.altitude_agl_ft or max(0.0, state.altitude_ft - elevation)

        # Sent round: back to whoever sequences arrivals, once climbing away.
        # Re-armed by each go-around, so a second one is handed on as well.
        # The climb is part of the test: a circling re-entry rides its
        # altitude level all the way round, and reading the flag alone
        # hands that aeroplane straight back to approach every time it
        # is handed to the tower -- the LECO ping-pong, twenty-six
        # seconds a side, the landing clearance never once issuable.
        climbing = float(getattr(state, "vertical_speed_fpm", 0.0)
                         or 0.0) > 150.0
        if (session.going_around and not state.on_ground
                and above >= self.HANDOFF_ABOVE_AGL_FT and climbing):
            if session.advise_once("handoff:missed"):
                self._pass_to(session, station, "APP", "DEP")
            return

        climbing_out = (not state.on_ground and session.phase.outbound
                        and above >= self.HANDOFF_ABOVE_AGL_FT)
        if climbing_out:
            if self._kept_by_the_tower(session, station):
                # A VFR departure with no code and no advisories is the
                # tower's until it leaves the zone, and then it is let go:
                # handed to Departure, it was a radar service nobody had
                # asked for (and nobody ended).
                if self._in_the_zone(station, state):
                    return
                if session.advise_once("handoff:departure"):
                    decision("vfr_departure", airport=station.ident,
                             said="frequency_change", why="left the zone")
                    self._pass_to_station(session, station, None)
                return
            if session.advise_once("handoff:departure"):
                # A controlled departure is not released merely because its
                # own field publishes no Departure/Approach row. The next
                # useful owner is the enroute sector (or a terminal position
                # already in reach); only where none exists is the frequency
                # genuinely released.
                self._pass_to(
                    session, station, "DEP", "APP",
                    fallback=self._departure_fallback(state, session, station))
            return

        # Slow, and off the runway: below 35 knots on the rollout is still on
        # the runway, with the next arrival a mile out, and the tower keeps
        # it until it has turned off.
        clear_of_the_runway = (
            state.on_ground and state.ground_speed_kt < self.HANDOFF_BELOW_KT
            and session.phase in (Phase.LANDED, Phase.TAXI_IN)
            and not self._on_a_runway(station.ident, state))
        # Still rolling but slow enough to be sent on: a tower that has
        # no more for the aeroplane says so during the rollout -- "when
        # able, contact ground" -- rather than making it wait at the
        # exit for a call that was always coming. Whichever of the two
        # gates fires first wins the one handoff.
        rolling_out = (
            state.on_ground
            and session.phase in (Phase.LANDED, Phase.TAXI_IN)
            and state.ground_speed_kt < self.ROLLOUT_HANDOFF_BELOW_KT
            and self._on_a_runway(station.ident, state))
        if rolling_out and session.advise_once("handoff:arrival"):
            self._pass_to(session, station, "GND", when_able=True,
                          welcome=self._welcome_to(station)
                          if session.landed_cleared else "")
        elif clear_of_the_runway and session.advise_once("handoff:arrival"):
            # And a word about where you have arrived, for an aeroplane that
            # was cleared to land here. A tower that has just had to tell
            # somebody they landed without a clearance does not then welcome
            # them to the city, so the one that was not cleared gets the
            # ordinary handoff.
            self._pass_to(session, station, "GND",
                          welcome=self._welcome_to(station)
                          if session.landed_cleared else "")

    # A field's zone where the airspace files have none for it: the radius of
    # an FAA Class D surface area, give or take.
    ZONE_NM = 4.5

    def _kept_by_the_tower(self, session: FlightSession,
                           station: Station) -> bool:
        """A VFR departure the tower does not hand to radar: no advisories
        asked for, no code given."""
        if session.ifr or session.flight_following or session.emergency:
            return False
        p = self.brain.for_station(station, self.last_language)
        return str(session.squawk) == str(p.vfr_squawk)

    def _in_the_zone(self, station: Station, state: AircraftState) -> bool:
        """Whether the aeroplane is still inside the tower's own airspace."""
        def own(volume) -> bool:
            return volume.airport == station.ident and volume.cls in ("B", "C", "D")

        try:
            if any(own(v) for v in self.navdb.airspace_volumes()):
                return any(own(v) for v in self.navdb.airspace_at(
                    state.latitude, state.longitude, state.altitude_ft))
        except Exception:
            log.debug("zone lookup failed at %s", station.ident, exc_info=True)
        where = self._station_position(station)
        return where is not None and state.distance_to(*where) < self.ZONE_NM

    def _on_a_runway(self, ident: str, state: AircraftState) -> bool:
        try:
            return bool(self.navdb.runway_at(ident, state.latitude,
                                             state.longitude))
        except Exception:
            log.debug("runway lookup failed at %s", ident, exc_info=True)
            return False

    def _departure_fallback(self, state: AircraftState,
                            session: FlightSession,
                            current: Station) -> Station | None:
        """A nearby terminal radar position for a departure whose own field has none.

        Small controlled fields often sit inside a neighbouring field's terminal
        operation rather than publishing Departure/Approach rows of their own.
        In the initial climb that terminal position is the next owner; the
        centre is the fallback once no reachable terminal position exists.
        """
        if state.has_position:
            best = None
            try:
                nearby = self.navdb.nearest_airports(
                    state.latitude, state.longitude, limit=12, max_nm=80.0)
            except Exception:
                nearby = ()
            for airport, distance in nearby:
                for position in ("DEP", "APP"):
                    found = self.brain.controller_at(airport.ident, position)
                    if found is None or not getattr(found, "mhz", 0.0):
                        continue
                    if station_key(found) == station_key(current):
                        continue
                    if not self._within_reach(found, state):
                        continue
                    if best is None or distance < best[0]:
                        best = (distance, found)
            if best is not None:
                return best[1]
        return self._next_station(state, session, current)

    # Where each radar position stops being the one working the flight. These
    # are the ordinary shape of a sector rather than anything published: a
    # departure is passed to the centre as it leaves the terminal area, and
    # the centre passes it to approach as it comes into the next one.
    #
    # A departure leaves that area by climbing out of it or by flying out of
    # it, and either will do. Requiring the climb stranded everything that
    # levels off low -- which is most of what flies VFR.
    # How long to leave it before looking again for an enroute frequency
    # there turned out not to be one of. The boundary lookup is a polygon
    # scan and a query, the situation loop runs four times a second, and the
    # ground underneath does not change that fast.
    CENTRE_RETRY_S = 60.0

    HANDOFF_TO_CENTRE_FT = 10000.0
    HANDOFF_TO_CENTRE_NM = 30.0
    HANDOFF_TO_APPROACH_NM = 60.0
    # Below an approach area's ceiling, an arrival this close is handed to
    # approach even outside a small area (after LocalTC: three miles a
    # thousand feet above the field, plus five).
    SMALL_AREA_NM_PER_1000FT = 3.0
    SMALL_AREA_SPARE_NM = 5.0
    HANDOFF_TO_TOWER_NM = 15.0
    TOWER_AT_NM = 6.0
    TOWER_MARGIN_NM = 4.0

    # The phases in which a flight still belongs to the field it left. Enroute
    # is one of them: the phase tracker sets it at ten thousand feet, before
    # anybody has said who to call next.
    _CLIMBING_OUT = (Phase.TAKEOFF, Phase.DEPARTURE, Phase.ENROUTE)

    def _climbing_out_with(self, session: FlightSession,
                           station: Station) -> bool:
        """Whether a radar position is working this flight as a departure.

        ENROUTE is one of the climbing-out phases because the tracker sets
        it at ten thousand feet, before anybody has passed the flight on --
        but it is also what an arrival is in when it checks in with its
        destination's approach a hundred miles out, and counting that as a
        climb-out handed it straight back to the centre it had just left.
        So ENROUTE is a climb-out only on a position that is not the
        destination's, unless the flight is going back where it came from.
        """
        if session.phase is not Phase.ENROUTE:
            return session.phase in self._CLIMBING_OUT
        destination = session.destination
        if destination is None or station.ident != destination.ident:
            return True
        origin = session.departure
        return origin is not None and origin.ident == destination.ident

    def _terminal_area(self, airport):
        """A field's approach area (navdata.approach_areas), when the switch
        is on and the field's coordinates fall in one; else None."""
        if airport is None or not self.brain.realism.approach_areas:
            return None
        return self.navdb.approach_area(airport.ident)

    def _arriving_in_area(self, state: AircraftState, destination,
                          to_run: float) -> str:
        """Why the destination's approach now has the flight, or "".

        Below the area's ceiling, and inside the field's approach area or
        close enough for a small one -- the area alone is not enough, since
        an arrival still at FL300 over it is the centre's. Without an area,
        the old sixty miles.
        """
        if destination is None:
            return ""
        area = self._terminal_area(destination)
        if area is not None:
            if area.contains(state.latitude, state.longitude, state.altitude_ft):
                return f"inside {area.id} below {int(area.ceiling_ft)} ft"
            # A small area and a fast arrival: handed over in time to get
            # down, three miles a thousand feet above the field and room to
            # slow and turn (after LocalTC). Heathrow Director's area is
            # twenty miles across, and without this London Control gave the
            # descent to 3,000 ft and approach took the flight at FL063.
            above = float(state.altitude_ft) - float(destination.elev_ft or 0.0)
            reach = above / 1000.0 * self.SMALL_AREA_NM_PER_1000FT \
                    + self.SMALL_AREA_SPARE_NM
            if state.altitude_ft < area.ceiling_ft and to_run <= reach:
                return (f"below {int(area.ceiling_ft)} ft, {to_run:.0f} nm "
                        f"out, within {reach:.0f} nm of a small area")
            return ""
        if to_run <= self.HANDOFF_TO_APPROACH_NM:
            return f"within {self.HANDOFF_TO_APPROACH_NM:g} nm, no approach area"
        return ""

    def _radar_hands_on(self, state: AircraftState, session: FlightSession,
                        station: Station) -> None:
        """Departure to centre, centre to approach, approach to the tower."""
        if state.on_ground:
            return

        if station.position in ("DEP", "APP") \
                and self._climbing_out_with(session, station):
            if time.monotonic() - self._centre_looked_at < self.CENTRE_RETRY_S:
                return
            home = self.navdb.airport(station.ident)
            out = state.distance_to(home.lat, home.lon) if home else 0.0
            if self.brain.realism.climb_steps and session.ifr:
                # Where departure's airspace ends (atc/climb.py), and only
                # once the flight has checked in: a handoff before the first
                # word is a frequency the pilot never spoke on.
                area = self._terminal_area(session.departure or home)
                why = leaving_departure(
                    state.altitude_agl_ft, out, state.altitude_ft,
                    state.vertical_speed_fpm, session.assigned_altitude_ft,
                    session.cruise_altitude_ft or 0,
                    in_area=(area.covers(state.latitude, state.longitude)
                             if area is not None else None),
                    area_ceiling_ft=getattr(area, "ceiling_ft", 0.0))
                leaving = bool(why) and session.established_with(station)
                if leaving and "handoff:centre" not in session.advisories:
                    decision("climb", event="handoff", station=station.callsign,
                             why=why, here_ft=round(state.altitude_ft),
                             out_nm=round(out, 1),
                             area=getattr(area, "id", None))
            else:
                leaving = (state.altitude_ft >= self.HANDOFF_TO_CENTRE_FT
                           or out >= self.HANDOFF_TO_CENTRE_NM)
            if leaving and session.advise_once("handoff:centre"):
                centre = self.navdb.center_station(
                    state.latitude, state.longitude, state.altitude_ft)
                if centre is None or not centre.mhz \
                        or station_key(centre) == station_key(station):
                    # No enroute frequency on file above this sector, which is
                    # the ordinary case over the United Kingdom and France --
                    # the open data has almost no area control frequencies in
                    # Europe. The flight stays with the radar position it is
                    # already talking to. Releasing it here is what left a
                    # departure out of Manchester with nobody at all: told
                    # "frequency change approved", handed nothing to change
                    # to, and never spoken to again.
                    #
                    # Re-armed rather than spent, because the answer changes
                    # with the ground underneath: the same flight an hour
                    # later, over Germany, does have a centre to call.
                    session.advisories.discard("handoff:centre")
                    self._centre_looked_at = time.monotonic()
                    self._no_enroute_frequency(session, centre)
                    return
                self._pass_to_station(session, station, centre)
            return

        destination = session.destination
        if not state.has_position:
            return
        to_run = (state.distance_to(destination.lat, destination.lon)
                  if destination is not None else float("inf"))

        arriving_why = self._arriving_in_area(state, destination, to_run)
        if station.position == "CTR" and not arriving_why:
            self._centre_hands_on(state, session, station)
            return
        if destination is None:
            return

        if (station.position == "CTR" and arriving_why
                and session.advise_once("handoff:approach")):
            approach = self._approach_at(destination, station)
            decision("handoff", to="approach", station=station.callsign,
                     field=destination.ident, why=arriving_why,
                     to_run_nm=round(to_run, 1),
                     altitude_ft=round(state.altitude_ft),
                     worked_by=("approach" if approach is not None
                                else "the centre: no approach control"))
            if approach is None:
                # No approach control at the field: the centre works the
                # arrival itself -- the descent, the approach clearance
                # and the handoff to the tower, which ArrivalWatch and
                # the tower handoff below give any radar position. It
                # used to say "frequency change approved" here and let
                # the flight go with nobody to call.
                return
            self._pass_to_station(session, station, approach)
            return
        # That has already been said. A field that publishes no approach
        # control is worked by the centre the whole way in, so the flight
        # falls through to the tower handoff below rather than being left
        # on a sector frequency with nobody to clear it to land.

        # The centre is in here as well as the terminal positions. Where a
        # field publishes no approach control the flight is worked by the
        # centre all the way in, and leaving it out meant that flight was
        # never passed to the tower at all -- it arrived on a sector
        # frequency with nobody to clear it to land.
        arriving = (station.position in ("APP", "DEP", "CTR")
                    and not session.phase.outbound
                    and self._on_the_way_in(state, session, destination, to_run))
        # The handoff probe: a close-in low arrival that is not being
        # handed on says exactly which gate is holding it, every twenty
        # seconds -- the second-approach silence this instruments had
        # the aeroplane cross the threshold at twenty-eight feet still
        # on approach's frequency with every static reading of the
        # gates saying it should have been handed.
        if (station.position in ("APP", "DEP", "CTR")
                and not arriving and to_run <= 10.0
                and 0.0 < float(getattr(state, "altitude_agl_ft", 0.0)
                                or 0.0) < 2500.0):
            probed = getattr(self, "_handoff_probe_at", 0.0)
            if time.monotonic() - probed >= 20.0:
                self._handoff_probe_at = time.monotonic()
                from ..atc.arrival import CLEARED_APPROACH_KEY
                decision(
                    "handoff_probe", station=station.callsign,
                    position=station.position,
                    phase=str(session.phase),
                    outbound=bool(session.phase.outbound),
                    going_around=bool(session.going_around),
                    cleared=(CLEARED_APPROACH_KEY in session.advisories),
                    tower_key_spent=("handoff:tower" in session.advisories),
                    to_run_nm=round(to_run, 1),
                    agl_ft=round(float(getattr(state, "altitude_agl_ft",
                                               0.0) or 0.0)),
                    vs_fpm=round(float(getattr(state, "vertical_speed_fpm",
                                               0.0) or 0.0)),
                    on_the_way=bool(self._on_the_way_in(
                        state, session, destination, to_run)))
        if arriving and session.advise_once("handoff:tower"):
            from ..atc.arrival import CLEARED_APPROACH_KEY

            decision("handoff", to="tower", station=station.callsign,
                     field=destination.ident, to_run_nm=round(to_run, 1),
                     why=("cleared and established on the final"
                          if CLEARED_APPROACH_KEY in session.advisories
                          and self.brain.realism.star_final
                          else "in the final's cone or close in"))
            self._pass_to(session, station, "TWR", at=destination.ident,
                          runway=session.arrival_runway)

    # How often a centre looks ahead. Ten seconds is a mile and a third at
    # cruise speed, against a handoff window two minutes wide.
    CENTRE_CHECK_S = 10.0
    # How long before the boundary a centre hands a flight on: a moment in
    # this window, the same one every time for a given flight and sector, so
    # one controller is early and the next a little later, as people are.
    HANDOFF_LEAD_S = (120.0, 240.0)
    # A sector the flight is across in less than this is coordinated by the
    # controllers either side, not handed into.
    SHORT_SECTOR_S = 240.0
    # How far ahead the centre looks: the window, a short sector, and margin.
    LOOK_AHEAD_MIN = 10.0
    # A centre does not hand a flight back to the one it has just left.
    BACK_AGAIN_S = 600.0
    # Climbing or descending faster than this towards its assigned level,
    # a flight is handed to the sector at that level.
    CHANGING_LEVEL_FPM = 500.0
    # Not switched by then, the handoff is said again, once.
    REOFFER_AFTER_S = 90.0
    # However short the time on a frequency, a flight half a minute from the
    # line is handed on.
    LAST_MOMENT_S = 30.0

    def _centre_hands_on(self, state: AircraftState, session: FlightSession,
                         station: Station) -> None:
        """Pass the flight to the next centre before it reaches the boundary.

        The sector ahead along the track (or the SimBrief route) is
        :meth:`EnRoute.crossings`'s answer; the handoff is given two to four
        minutes before the line, to the next controller in the region's
        words. It used to be given only once the aeroplane was inside the
        next sector, which is late by the whole of a real controller's
        margin, and before that it was measured from the field a frequency
        is filed at -- the circle round a country airstrip that took a
        flight across Australia on one frequency.

        A sector crossed in under four minutes is skipped; the handoff never
        goes to the station already worked, nor back to the one just left,
        nor while a readback is owed. Where the moment was missed -- the
        pilot was mid-exchange, or the data put the line closer than the
        window -- the flight is still handed on once it is inside the next
        sector, so it is never left with nobody. Every decision is a row of
        ``logs radio`` with its reason.
        """
        from ..atc.enroute import is_oceanic

        now = time.monotonic()
        if now - self._centre_checked_at < self.CENTRE_CHECK_S:
            return
        self._centre_checked_at = now
        handed = session.handoff_pending
        if handed is not None and station_key(handed) == station_key(station) \
                and session.established_with(station):
            # The flight is with the station it was sent to and has called
            # it: that handoff is done, and the next one may be given.
            session.handoff_pending = None
        self._cpdlc_housekeeping(session, station,
                                 float(getattr(state, "altitude_ft", 0.0)
                                       or 0.0))
        if self._reoffer_handoff(session, station, now):
            return
        if session.handoff_pending is not None:
            return
        pending = session.pending
        if pending is not None and pending.readback_required \
                and not pending.read_back:
            return

        enroute = self.navdb.enroute
        lat, lon, alt = state.latitude, state.longitude, state.altitude_ft
        sector = enroute.which(lat, lon, alt)
        # On the way to a level it was given, the flight belongs to the
        # sector at that level, not to each one it passes through: coming
        # down into London it was handed 135.0, 134.9 and 120.525 inside a
        # minute, one stratum after another.
        assigned = float(session.assigned_altitude_ft or 0.0)
        vs = float(state.vertical_speed_fpm or 0.0)
        if assigned and abs(vs) > self.CHANGING_LEVEL_FPM \
                and (assigned - alt) * vs > 0:
            at_level = enroute.which(lat, lon, assigned)
            if at_level is not None:
                if sector is not None and at_level.key != sector.key \
                        and session.advise_once(
                            f"enroute:to_level:{at_level.key}"):
                    decision("enroute", event="to the level",
                             sector=at_level.facility,
                             passing=sector.facility, level_ft=int(assigned))
                sector, alt = at_level, assigned
        self._note_sector(sector)

        # Already inside a sector that is not this station's: late, but
        # handed on rather than left.
        if sector is not None and sector.oceanic:
            if not is_oceanic(station):
                self._go_oceanic(session, station, sector)
                return
        elif sector is None:
            here = self.navdb.center_station(lat, lon, alt)
            if here is not None and here.mhz \
                    and not same_channel(here.mhz, station.mhz, 4):
                self._pass_to_station(session, station, here)
            return

        crossings = enroute.crossings(
            lat, lon, state.heading_true, state.ground_speed_kt, alt,
            self.LOOK_AHEAD_MIN, self._route_points())
        if not sector.oceanic and not sector.answers(station.mhz):
            # Already over the line. Into a sector the flight leaves again
            # within four minutes it is not handed at all, or the late
            # handoff hands it in and straight out again: Maastricht, Reims,
            # Maastricht inside four miles.
            if crossings and crossings[0].minutes * 60.0 < self.SHORT_SECTOR_S:
                if session.advise_once(f"enroute:skipped:{sector.key}"):
                    decision("enroute", event="skipped",
                             sector=sector.facility,
                             reason=f"left again in "
                                    f"{crossings[0].minutes:.1f} min",
                             to=crossings[0].sector.facility)
                target = self._past_short_sectors(session, crossings)
                if target.sector.oceanic:
                    self._go_oceanic(session, station, target.sector)
                else:
                    self._centre_hands_to(session, station, target.sector,
                                          minutes=0.0, late=True)
                return
            self._centre_hands_to(session, station, sector, minutes=0.0,
                                  late=True)
            return
        if not crossings:
            return
        first = crossings[0]
        if session.advise_once(f"enroute:boundary:{first.sector.key}"):
            decision("enroute", event="boundary", sector=first.sector.facility,
                     minutes=round(first.minutes, 1),
                     distance_nm=round(first.distance_nm, 1))
        lead = self._handoff_lead_s(session, first.sector)
        if first.minutes * 60.0 > lead:
            return
        held = time.monotonic() - session.with_since if session.with_since else None
        if (held is not None and held < self.SHORT_SECTOR_S
                and first.minutes * 60.0 > self.LAST_MOMENT_S):
            # Handed in early to a sector not much wider than the window,
            # and out early again, the flight was on a frequency for thirty
            # seconds: Hong Kong Radar on one number, then on another four
            # miles on. A controller who has just taken a flight keeps it
            # four minutes, or until the line is half a minute off.
            if session.advise_once(f"enroute:held:{first.sector.key}"):
                decision("enroute", event="held", station=station.callsign,
                         sector=first.sector.facility,
                         reason=f"on this frequency {held / 60.0:.1f} min")
            return

        nxt = self._past_short_sectors(session, crossings).sector
        if nxt.oceanic:
            if not is_oceanic(station):
                self._go_oceanic(session, station, nxt)
            return
        self._centre_hands_to(session, station, nxt, minutes=first.minutes)

    # Above this level the en-route centres that run CPDLC work the
    # written channel for the instructions that would otherwise fill the
    # frequency. The figure is the en-route stratum's floor in the
    # airspaces where the service really runs, not a Meridian invention.
    ENROUTE_CPDLC_FT = 24000.0

    def _cpdlc_housekeeping(self, session: FlightSession, station,
                            altitude_ft: float) -> None:
        """Open, transfer and close the domestic data link with the sector.

        Overland the link belongs to the centre whose frequency the
        flight is on: handed to the next sector, the logon transfers with
        the handoff rather than dropping, and off the centres entirely --
        down with approach, in the tower's world -- everything is said,
        so the link closes. The ocean runs its own link and is none of
        this method's business.
        """
        from ..atc import cpdlc
        from ..atc.enroute import is_oceanic

        if getattr(session, "oceanic", None) is not None:
            return
        if not getattr(self.config.immersion.controller, "cpdlc", True):
            return
        if not cpdlc.equipped(session):
            return
        link = getattr(session, "cpdlc", None)
        handed = getattr(session, "handoff_pending", None)
        authority_station = station
        if handed is not None and getattr(handed, "position", "") == "CTR" \
                and not is_oceanic(handed):
            # Between centres the frequency change is a formality the
            # crew is still finishing; the data authority does not care
            # which microphone is open, so the link rides the handoff
            # rather than dropping for the seconds it takes. The authority
            # is the centre being handed to, not the frequency still open.
            on_ctr = True
            authority_station = handed
        else:
            on_ctr = (station is not None and station.position == "CTR"
                      and not is_oceanic(station)
                      and session.established_with(station))
        if on_ctr:
            key = station_key(authority_station)
            if link is None or not link.logged:
                # Logons happen up in the en-route stratum; one that opens
                # lower would be the frequency inventing a service it does
                # not have.
                if altitude_ft >= self.ENROUTE_CPDLC_FT:
                    cpdlc.transfer(session, key)
            elif link.authority != key:
                # Handed to the next sector: the logon goes with it.
                cpdlc.transfer(session, key)
        elif link is not None:
            if link.pending is not None \
                    and link.pending.instruction is not None:
                link.pending.instruction.delivery = "voice"
            link.logged = False
            session.cpdlc = None

    def _past_short_sectors(self, session: FlightSession, crossings):
        """The first crossing whose sector the flight stays in for four
        minutes or more; those it is across sooner are logged as skipped."""
        target = crossings[0]
        for later in crossings[1:]:
            across = (later.minutes - target.minutes) * 60.0
            if across >= self.SHORT_SECTOR_S:
                break
            if session.advise_once(f"enroute:skipped:{target.sector.key}"):
                decision("enroute", event="skipped",
                         sector=target.sector.facility,
                         reason=f"crossed in {across / 60.0:.1f} min",
                         to=later.sector.facility)
            target = later
        return target

    def _centre_hands_to(self, session: FlightSession, station: Station,
                         sector, minutes: float, late: bool = False) -> None:
        """Say the handoff to ``sector``'s controller, unless it is a rule
        not to: the same station, or the one just left."""
        nxt = sector.station()
        if not nxt.mhz:
            return
        if sector.answers(station.mhz) or station_key(nxt) == station_key(station):
            if session.advise_once(f"enroute:same:{sector.key}"):
                decision("enroute", event="skipped", sector=sector.facility,
                         reason="the station already worked")
            return
        if self._handing_back(nxt):
            if session.advise_once(f"enroute:back:{station_key(nxt)}"):
                decision("enroute", event="skipped", sector=sector.facility,
                         reason="left less than ten minutes ago")
            return
        log.info("centre handoff%s, %.1f min before the line: %s %.3f -> "
                 "%s %.3f", " (late)" if late else "", minutes,
                 station.callsign, station.mhz, nxt.callsign, nxt.mhz)
        state = self.state
        here = (self.navdb.enroute.which(state.latitude, state.longitude,
                                         float(state.altitude_ft or 0.0))
                if state is not None and state.has_position else None)
        decision("enroute", event="offered", station=station.callsign,
                 to=nxt.callsign, frequency=round(nxt.mhz, 3),
                 minutes=round(minutes, 1), late=late,
                 from_sector=here.id if here is not None else None,
                 sector=sector.id,
                 source=sector.frequency_source, invented=sector.invented)
        session.left_at[station_key(station)] = time.monotonic()
        if session.oceanic is not None:
            link = session.cpdlc
            if link is not None and getattr(link, "pending", None) is not None:
                instr = getattr(link.pending, "instruction", None)
                if instr is not None:
                    instr.delivery = "voice"
                link.logged = False
            session.oceanic = None
            session.cpdlc = None  # the oceanic link closes with the ocean
        self._pass_to_station(session, station, nxt)

    def _handing_back(self, station: Station) -> bool:
        """Whether ``station`` is one the flight left under ten minutes ago."""
        session = self.session
        if session is None:
            return False
        left = session.left_at.get(station_key(station))
        return left is not None and time.monotonic() - left < self.BACK_AGAIN_S

    def _handoff_lead_s(self, session: FlightSession, sector) -> float:
        """How long before this boundary this flight is handed on.

        Seeded from the callsign and the sector, so a test flight -- or a
        pilot flying the same route twice -- meets the same controller
        habits, while two boundaries in a row are not handed on alike.
        """
        low, high = self.HANDOFF_LEAD_S
        seed = f"{session.aircraft.callsign.written}:{sector.id}:{sector.facility}"
        fraction = int(hashlib.sha1(seed.encode("utf-8")).hexdigest()[:8], 16)
        return low + (high - low) * fraction / 0xFFFFFFFF

    def _note_sector(self, sector) -> None:
        """A row in ``logs radio`` each time the flight enters a sector."""
        key = sector.key if sector is not None else None
        if key == self._sector_noted:
            return
        self._sector_noted = key
        if sector is not None:
            decision("enroute", event="entered", sector=sector.facility,
                     id=sector.id, source=sector.source,
                     frequency=round(sector.mhz, 3), invented=sector.invented)

    def _reoffer_handoff(self, session: FlightSession, station: Station,
                         now: float) -> bool:
        """Say a handoff again when the flight has not switched.

        Ninety seconds after it was given, with the flight still on this
        frequency: "did you get the frequency?", and the handoff once more.
        Once; after that it is the pilot's frequency to find. Any position,
        not only the centre's -- a "contact tower" a pilot never tuned
        would otherwise be announced exactly once and then forgotten.
        """
        handed = session.handoff_pending
        if handed is None or not handed.mhz:
            return False
        if now - session.handoff_offered_at < self.REOFFER_AFTER_S:
            return False
        if not session.advise_once(f"enroute:reoffer:{station_key(handed)}"):
            return False
        spoken = self._language_for(station.ident, self.last_language)
        p = self.brain.for_station(station, spoken)
        session.aircraft.language = getattr(p, "language", "en")
        text = p.handoff_reoffer(session.aircraft,
                                 handed.callsign_in(spoken, short=True),
                                 handed.mhz)
        decision("enroute", event="reoffered", station=station.callsign,
                 to=handed.callsign, frequency=round(handed.mhz, 3))
        self.emit("atc", text, station.callsign)
        session.note("atc", as_written(text))
        self.speak(text, station, language=spoken)
        self._radio_unprompted(text, station, "handoff_reoffer", spoken)
        session.handoff_offered_at = now
        return True

    def _route_points(self) -> list[tuple[float, float]] | None:
        """The loaded route as points, for looking ahead along it."""
        if self.route:
            return self.route.points()
        plan = self.plan
        if plan is None:
            return None
        if self._route_cache is not None and self._route_cache[0] is plan:
            return self._route_cache[1]
        from ..integrations.simbrief import route_points

        points = route_points(plan) or None
        self._route_cache = (plan, points)
        return points

    def _say_invented(self, station: Station) -> None:
        """Say once that a frequency was made up, and ask for the real one.

        A sector with no published frequency in any data this program has is
        given one rather than left silent (atc/enroute.py), and a made-up
        number that looks like a real one is a number nobody corrects.
        """
        from ..atc.enroute import is_invented

        session = self.session
        if session is None or not is_invented(station):
            return
        if not session.advise_once(f"invented:{station_key(station)}"):
            return
        mhz = f"{station.mhz:.3f}"
        self.emit("info",
                  f"No published frequency is known for {station.callsign}; "
                  f"{mhz} is invented. If you know the real one, please "
                  "report it on GitHub.",
                  key="log.invented_frequency", station=station.callsign,
                  mhz=mhz)

    def _go_oceanic(self, session: FlightSession, station: Station,
                    sector) -> None:
        """The last radar controller sends the flight to the ocean's HF station.

        Over the ocean there is no VHF radar, so the honest transmission is
        "radar service terminated, contact ... Radio", with the HF family
        where the data has one. Nothing a simulator's COM radio can tune, so
        the station is held in the session (``session.oceanic``) and taken
        over once the readback is in (:meth:`_settle_oceanic`).
        """
        oceanic = sector.station()
        spoken = self._language_for(station.ident, self.last_language)
        p = self.brain.for_station(station, spoken)
        session.aircraft.language = getattr(p, "language", "en")
        text = p.oceanic_contact(session.aircraft,
                                 oceanic.callsign_in(spoken, short=True),
                                 sector.hf_khz)
        log.info("oceanic: %s hands %s to %s (HF %s)", station.callsign,
                 session.aircraft.callsign.written, oceanic.callsign,
                 sector.hf_khz or "unknown")
        decision("enroute_oceanic", station=station.callsign,
                 to=oceanic.callsign, hf=list(sector.hf_khz))
        self.emit("atc", text, station.callsign)
        session.note("atc", as_written(text))
        self.speak(text, station, language=spoken)
        self._radio_unprompted(text, station, "oceanic", spoken)
        session.oceanic = oceanic
        session.handoff_pending = oceanic
        session.handoff_offered_at = time.monotonic()
        # The data link is how a real flight stays worked out here: where
        # the aircraft carries the box and the switch is on, the oceanic
        # authority's instructions come down CPDLC rather than HF.
        from ..atc import cpdlc
        if getattr(self.config.immersion.controller, "cpdlc", True) \
                and cpdlc.equipped(session):
            cpdlc.transfer(session, station_key(oceanic))
            log.info("oceanic: %s logged %s on to CPDLC", oceanic.callsign,
                     session.aircraft.callsign.written)
        # Nothing in it can be checked: the HF family is not a number the
        # simulator's radio takes. The first call the HF station hears --
        # the readback or a position report -- is its first contact.
        session.remember(Instruction("handoff", station_key(station), text,
                                     {"station": oceanic.callsign},
                                     readback_required=False))

    def _settle_oceanic(self, session: FlightSession) -> None:
        """Once the oceanic handoff is read back, the flight is with HF.

        There is no frequency to tune, so the readback is the switch. The
        station is established at once: a flight checks in with its first
        position report, and nothing in the ocean volunteers anything
        before it.
        """
        from ..atc.enroute import is_oceanic

        oceanic = session.oceanic
        if oceanic is None or is_oceanic(self.station):
            return
        pending = session.pending
        if pending is not None and pending.readback_required \
                and not pending.read_back:
            return
        self.station = oceanic
        session.establish(oceanic)
        log.info("now with %s on HF", oceanic.callsign)

    def cpdlc_respond(self, answer: str) -> bool:
        """The pilot's downlink: WILCO, UNABLE or ROGER on the open uplink.

        The panel POSTs here; the answer settles the instruction the way
        the spoken readback would, so everything downstream of a readback
        -- the applied values, the cleared pending -- behaves identically.
        """
        import contextlib
        lock = getattr(self, "_text_lock", None) or contextlib.nullcontext()
        with lock:
            session = self.session
            link = getattr(session, "cpdlc", None)
            if link is None or session is None:
                return False
            downlink = link.respond(answer, session)
            if downlink is None:
                return False
            log.info("cpdlc: %s answers %s to %s",
                     session.aircraft.callsign.written, answer.upper(),
                     link.authority)
            session.note("cpdlc", downlink.text)
            self.emit("cpdlc", downlink.text,
                      session.aircraft.callsign.written)
            return True

    def cpdlc_request(self, text: str) -> bool:
        """A pilot-initiated downlink: a request typed on the link rather
        than spoken on the frequency.

        The answer comes back the way the authority works: instructions
        from the data authority uplink themselves in ``remember()``, so a
        request sent here is answered on the link without anything extra.
        """
        import contextlib
        lock = getattr(self, "_text_lock", None) or contextlib.nullcontext()
        with lock:
            session = self.session
            link = getattr(session, "cpdlc", None)
            if session is None or link is None or not link.logged:
                return False
            from ..atc import cpdlc
            link.messages.append(cpdlc.Message(id=link.next_id, direction="down",
                                               text=text))
            link.next_id += 1
            log.info("cpdlc: %s requests: %s",
                     session.aircraft.callsign.written, text)
            session.note("cpdlc", text)
            self.emit("cpdlc", text, session.aircraft.callsign.written)
        self.handle_text(text, None)
        return True

    def cpdlc_view(self) -> dict:
        """The link's state for the panel, or nothing when there is none."""
        session = self.session
        link = getattr(session, "cpdlc", None)
        return link.view() if link is not None else {}

    # Close enough to the field that the tower has it whichever way it is
    # pointing. Inside this an aeroplane flying a visual circuit to the
    # runway, which is never in the cone until short final, is still passed.
    HANDOFF_ANYWAY_NM = 6.0

    def _on_the_way_in(self, state: AircraftState, session: FlightSession,
                       destination, to_run: float) -> bool:
        """Whether an arrival is where the tower takes it on.

        In the final-approach cone, within HANDOFF_TO_TOWER_NM of the
        threshold of the runway it is landing on -- not a radius round the
        field, which handed an aeroplane flying past the far side to a tower
        it was not going to land with. Very close in, anywhere.
        """
        from ..atc.arrival import CLEARED_APPROACH_KEY
        from ..atc.final import final_for

        final = final_for(self.navdb, destination.ident,
                          session.arrival_runway or "")
        if session.going_around:
            # Sent round: approach sequences it again first. Only a new
            # approach clearance and the final give it back to the tower --
            # "within six miles" handed a go-around straight back, climbing
            # out, twenty-five seconds after it had left.
            if CLEARED_APPROACH_KEY not in session.advisories:
                return False
            if final is None:
                return to_run <= self.HANDOFF_TO_TOWER_NM
            if final.in_cone(state, self.HANDOFF_TO_TOWER_NM, aligned=False):
                return True
            # The circling re-approach is never in any cone: the whole
            # visual manoeuvre happens beside the runway, and for a
            # circling-only procedure the vectoring frame itself ends
            # eighty degrees off it. Close in, low and no longer climbing
            # is the aeroplane the tower is about to see out of its
            # window -- the same substitution the tower's own clearance
            # makes.
            agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
            vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
            return (to_run <= self.HANDOFF_TO_TOWER_NM
                    and 0.0 < agl < 1500.0 and vs < 300.0)
        if self.brain.realism.vectors and session.ifr \
                and CLEARED_APPROACH_KEY not in session.advisories:
            # Vectored arrivals are cleared on the intercept; one handed to
            # the tower before that -- a downwind passes close to the field
            # -- was sent back to approach to be vectored.
            return False
        if to_run <= self.HANDOFF_ANYWAY_NM:
            return True
        if final is None:
            return to_run <= self.HANDOFF_TO_TOWER_NM
        if CLEARED_APPROACH_KEY in session.advisories \
                and self.brain.realism.star_final:
            # Cleared and established: to the tower about TOWER_AT_NM +
            # TOWER_MARGIN_NM out, lined up and tracking down the final
            # (after LocalTC: 6 + 4 nm).
            return final.in_cone(state, self.TOWER_AT_NM + self.TOWER_MARGIN_NM,
                                 aligned=True)
        return final.in_cone(state, self.HANDOFF_TO_TOWER_NM, aligned=False)

    def _no_enroute_frequency(self, session: FlightSession,
                              centre: Station | None) -> None:
        """Tell the pilot why nobody took the flight on, and how to fix it.

        The sector has a name -- the boundary data knows it is London -- and
        no frequency, because the open dataset has almost no area control
        frequencies outside North America. Staying with approach is the right
        thing to do about that and it looks exactly like a program that has
        stopped working, so it is said once, in the panel, with the command
        that adds the frequency for good.
        """
        sector = (centre.facility if centre is not None else "") or ""
        if not sector:
            # No boundary and no frequency: there is nothing to name and
            # nothing useful to say beyond what the pilot can already see.
            return
        if not session.advise_once("centre:unpublished"):
            return
        how = command_hint("freq")
        self.emit(
            "info",
            f"No enroute frequency is published for this area ({sector}). "
            "Staying with the radar controller you are on. Add one with: "
            f"{how} <ICAO> --add CTR <frequency> --name <name>",
            key="log.no_enroute_frequency", sector=sector, command=how,
        )

    def _welcome_to(self, station: Station) -> str:
        """Where the aeroplane has arrived, as a controller would name it.

        The field's spoken name rather than its ident: "welcome to Prague",
        not "welcome to LKPR". Empty where there is no name to use, which
        leaves the handoff exactly as it was.
        """
        airport = self.navdb.airport(station.ident)
        if airport is None:
            return ""
        return (getattr(airport, "municipality", "")
                or getattr(airport, "spoken", "") or "")

    def _radio_unprompted(self, text: str, station: Station, why: str,
                          language: str, instruction=None) -> None:
        """Put a transmission nobody asked for into the transcript.

        Only answers to the pilot were written, so the approach clearance,
        the handoffs and the readback chases -- the calls a pilot most often
        wants to check after a flight -- were missing from ``logs radio``.
        ``why`` is which watch said it.
        """
        RADIO.write(
            "atc", text=text, language=language, unprompted=True, why=why,
            station=station.callsign, frequency=round(station.mhz, 3),
            instruction=instruction.kind if instruction is not None else "",
            owed=instruction.owed_items if instruction is not None else [],
            values=dict(instruction.values) if instruction is not None else {},
        )

    def _approach_at(self, field, station: Station):
        """The field's approach or departure control, from this program's
        station data (never the approach area's name), or None."""
        for position in ("APP", "DEP"):
            found = self.brain.controller_at(field.ident, position)
            if found is not None and station_key(found) != station_key(station):
                return found
        return None

    def _pass_to(self, session: FlightSession, station: Station,
                 *positions: str, at: str = "", welcome: str = "",
                 runway: str = "", when_able: bool = False,
                 fallback: Station | None = None) -> None:
        """Say who to call next, or release the frequency if nobody is next.

        ``at`` is the field whose positions to look through, which is the one
        being talked to unless the flight is being handed forward to where it
        is going.

        A field with no radar and no ground has nobody to pass you to, and the
        honest answer there is "frequency change approved" rather than silence
        -- which is what the pilot got, and what looked like a program that had
        stopped working.
        """
        nxt = None
        for position in positions:
            found = self.brain.controller_at(at or station.ident, position,
                                             runway=runway)
            if found is not None and station_key(found) != station_key(station):
                nxt = found
                break
        if nxt is None and fallback is not None \
                and station_key(fallback) != station_key(station):
            nxt = fallback
        self._pass_to_station(session, station, nxt, welcome=welcome,
                              when_able=when_able)

    def _pass_to_station(self, session: FlightSession, station: Station,
                         nxt: Station | None, welcome: str = "",
                         when_able: bool = False) -> None:
        """Say the handoff, in the language the frequency is being worked in."""
        spoken = self._language_for(station.ident, self.last_language)
        p = self.brain.for_station(station, spoken)
        session.aircraft.language = getattr(p, "language", "en")

        if nxt is not None:
            # Beside a network: the human working that field's position, if
            # one is online, is who the frequency is really handed to. The
            # synthetic station would answer a call nobody hears on their
            # number, and saying "contact Heathrow Tower 118.505" when
            # Heathrow Tower is a person tonight on 118.500 is wrong in the
            # one way the pilot cannot see coming.
            human = None
            online = getattr(self, "online", None)
            if online is not None:
                try:
                    human = online.for_station(
                        nxt.ident, getattr(nxt, "position", "") or "")
                except Exception:
                    log.debug("the network could not be asked about %s",
                              getattr(nxt, "ident", ""), exc_info=True)
            mhz, who = nxt.mhz, nxt.callsign_in(spoken, short=True)
            if human is not None and human.mhz:
                mhz, who = human.mhz, who
                decision("enroute", event="network_handoff",
                         to=human.callsign, frequency=round(human.mhz, 3),
                         network=human.network)
            text = p.handoff(session.aircraft, who, mhz,
                             when=p.when_able() if when_able else "",
                             farewell=True, welcome=welcome)
            instruction = Instruction("handoff", station_key(station), text,
                                      {"frequency": mhz})
        else:
            text = p.frequency_change_approved(session.aircraft)
            instruction = Instruction("frequency_change", station_key(station),
                                      text, {}, readback_required=False)

        self.emit("atc", text, station.callsign)
        session.note("atc", as_written(text))
        self.speak(text, station, language=spoken)
        self._radio_unprompted(text, station, "handoff", spoken, instruction)
        session.handoff_pending = nxt
        session.handoff_offered_at = time.monotonic()
        session.remember(instruction)

    def _offer_handoff(self, state: AircraftState, session: FlightSession) -> None:
        """Prompt the pilot when they have flown past the controller they are on.

        Real controllers hand off before you leave their airspace. Here the
        cue is coverage: once the tuned station is out of plausible range, the
        pilot is told who to call next rather than being left talking to
        somebody who cannot hear them.
        """
        station = self.station
        if not self.brain.staffed(station) or not state.has_position:
            return
        if state.on_ground:
            # A parked aeroplane has not flown past anybody: a tuned
            # station that reads out of range from the stand is a wrong
            # dial, not a handoff to give -- and the first officer, which
            # obeys every handoff it is written down as, was being sent
            # to a radar frequency while it was still asking delivery
            # for its clearance.
            return
        if station.position == "CTR":
            # A centre hands on by sector (_centre_hands_on). Its range from
            # the field its frequency is filed at says nothing about where
            # its airspace ends.
            return
        pending = session.pending
        if pending is not None and pending.station_key == station_key(station):
            # A readback owed to this station is collected before it
            # hands the flight on; one owed to the last frequency does
            # not pin the flight inside this coverage forever.
            return
        if self.stand_down or not self.quiet_enough():
            return
        if time.monotonic() - session.handoff_offered_at < self.config.atc.handoff_grace_s:
            return
        if station.position == "INFO":
            # A VFR flight on an information service is not handed to a
            # radar position. The next information sector, or a free call.
            self._leave_information(session, station, state)
            return

        where = self._station_position(station)
        reach = STATION_RANGE_NM.get(station.position, 60.0)
        # A station the database cannot place cannot bound its own coverage:
        # treat the flight as at the edge of it, so leaving still earns the
        # handoff rather than silence.
        distance = state.distance_to(*where) if where else reach
        if distance <= reach * 0.9:
            return

        nxt = self._next_station(state, session, station)
        if nxt is None and session.flight_following and not session.ifr:
            # Out of range of the advisories with nobody to hand them on to:
            # the service ends, in the region's words, rather than going
            # quiet on a flight that thinks it is still being watched.
            if not session.advise_once(f"ff:end:{station_key(station)}"):
                return
            spoken = self._language_for(station.ident, self.last_language)
            p = self.brain.for_station(station, spoken)
            session.flight_following = False
            session.squawk = p.vfr_squawk
            text = p.radar_service_terminated(session.aircraft)
            decision("flight_following", station=station.callsign, said="terminated")
            self.emit("atc", text, station.callsign)
            self.speak(text, station, language=spoken)
            self._radio_unprompted(text, station, "flight_following_end", spoken)
            return
        if nxt is None or station_key(nxt) == station_key(station):
            return
        if (nxt.callsign == station.callsign
                and same_channel(nxt.mhz, station.mhz, 0)):
            # The same facility filed under another airport -- one approach
            # position serving several fields is a normal thing, and the
            # answer to "you have flown past me" is then the very station
            # and frequency the flight is on. Handing it to itself loops
            # forever, and overwrites a handoff that is still owed.
            return

        spoken = self._language_for(station.ident, self.last_language)
        p = self.brain.for_station(station, spoken)
        text = p.handoff(session.aircraft, nxt.callsign_short, nxt.mhz, farewell=True)
        self.emit("atc", text, station.callsign)
        self.speak(text, station, language=spoken)
        self._radio_unprompted(text, station, "handoff_reminder", spoken)
        session.handoff_pending = nxt
        session.handoff_offered_at = time.monotonic()
        session.remember(
            Instruction("handoff", station_key(station), text,
                        {"frequency": nxt.mhz})
        )

    def _leave_information(self, session: FlightSession, station: Station,
                           state: AircraftState) -> None:
        """An en-route information service letting a flight go at the edge
        of its range: to the next information sector where one can hear it,
        else "squawk 7000, frequency change approved".

        The coverage handoff above sends a flight to a centre or an
        approach, which for a VFR flight talking to Langen Information was
        a radar position that had never heard of it. An aerodrome service
        says nothing: the pilot reports leaving it.
        """
        from ..atc import afis

        if afis.kind_of(self.navdb, station) != afis.FIS:
            return
        if not session.established_with(station):
            return
        where = self._station_position(station)
        if where is None:
            return
        reach = STATION_RANGE_NM.get("INFO", 120.0)
        if state.distance_to(*where) <= reach * 0.9:
            return
        if not session.advise_once(f"fis:left:{station_key(station)}"):
            return
        spoken = self._language_for(station.ident, self.last_language)
        p = self.brain.for_station(station, spoken)
        nxt = self._next_information(station, state)
        if nxt is not None:
            text = p.handoff(session.aircraft,
                             self.brain.station_name(nxt, p, short=True),
                             nxt.mhz, farewell=True)
            session.handoff_pending = nxt
            values = {"frequency": nxt.mhz}
        else:
            session.squawk = p.vfr_squawk
            text = p.frequency_change_approved(session.aircraft,
                                               squawk=p.vfr_squawk)
            values = {}
        decision("fis", station=station.callsign, said="leaving_range",
                 next=nxt.callsign if nxt is not None else None)
        session.handoff_offered_at = time.monotonic()
        session.remember(Instruction("handoff", station_key(station), text,
                                     values, readback_required=bool(values)))
        self.emit("atc", text, station.callsign)
        self.speak(text, station, language=spoken)
        self._radio_unprompted(text, station, "handoff_reminder", spoken)

    def _next_information(self, current: Station,
                          state: AircraftState) -> Station | None:
        """The nearest other en-route information sector in reach."""
        from ..atc import afis

        best = None
        for airport, _distance in self.navdb.nearest_airports(
                state.latitude, state.longitude, limit=25, max_nm=120.0):
            for other in self.navdb.stations(airport.ident):
                if other.position != "INFO" or not other.mhz:
                    continue
                if other.facility.strip().lower() == current.facility.strip().lower():
                    continue
                if afis.kind_of(self.navdb, other) != afis.FIS:
                    continue
                if not self._within_reach(other, state):
                    continue
                distance = state.distance_to(airport.lat, airport.lon)
                if best is None or distance < best[0]:
                    best = (distance, other)
        return best[1] if best else None

    def _station_position(self, station: Station) -> tuple[float, float] | None:
        airport = self.navdb.airport(station.ident)
        return (airport.lat, airport.lon) if airport else None

    def _next_station(self, state, session, current: Station) -> Station | None:
        """Who the flight should be talking to next, and can actually reach.

        Every candidate is range-checked. Without that, a departure out of
        Manchester that had flown past Manchester Approach was told to contact
        Palma de Mallorca Approach -- correct about where the flight was going
        and nine hundred miles wrong about whether anybody there could hear
        it. Saying nothing is the right answer until the destination is in
        range, and this is called again on every pass, so the moment it is,
        the pilot is told.

        In the climb and the cruise only a centre takes the flight on, and
        the destination's approach once it is as close as the centre would
        hand it over. Falling through to whatever was near handed a flight
        at FL350 to an approach underneath it, or to Melbourne Approach from
        a hundred and fifty miles out, because both were in radio range.
        """
        # Descent is still enroute until the destination terminal area
        # actually owns the flight. Treating every descent as terminal
        # traffic made coverage handoffs hop between whatever approach
        # units happened to be underneath -- Santiago to Salamanca while
        # still far from Madrid -- rather than keeping the flight with
        # a centre or waiting for the destination approach.
        en_route = session.phase in (
            Phase.DEPARTURE, Phase.ENROUTE, Phase.DESCENT)
        if en_route:
            centre = self.navdb.center_station(
                state.latitude, state.longitude, state.altitude_ft
            )
            if centre and centre.mhz and self._within_reach(centre, state):
                return centre
            destination = session.destination
            if destination is None or not self._arriving_in_area(
                    state, destination, state.distance_to(
                        destination.lat, destination.lon)):
                return None
            found = self.brain.controller_at(destination.ident, "APP")
            if found is not None and self._within_reach(found, state):
                return found
            return None
        if session.destination is not None:
            for position in ("APP", "TWR"):
                found = self.brain.controller_at(session.destination.ident,
                                                 position)
                if found is not None and self._within_reach(found, state):
                    return found
        nearby = self.navdb.nearest_airport(
            state.latitude, state.longitude, max_nm=60.0, min_rank=2
        )
        if nearby:
            found = self.brain.controller_at(nearby.ident, "APP")
            if found is not None and self._within_reach(found, state):
                return found
        return None

    def _within_reach(self, station: Station, state: AircraftState) -> bool:
        """Whether the aeroplane could raise this station from where it is.

        The same arithmetic :meth:`~meridianatc.navdata.db.NavDB
        .candidate_stations` uses to decide who answers on a tuned frequency,
        so the station named in a handoff is one that will actually be there
        when the pilot dials it. A centre with no airport behind it -- the
        name comes from a boundary, not from a field -- is taken on trust:
        a sector is the size of a country and there is nothing to measure to.
        """
        where = self._station_position(station)
        if where is None or not state.has_position:
            return True
        distance = state.distance_to(*where)
        base = STATION_RANGE_NM.get(station.position, 40.0)
        if station.position in ("DEL", "GND"):
            return distance <= base
        los = 1.23 * math.sqrt(max(0.0, state.altitude_ft))
        return distance <= max(base, min(los, base * 4.0))

    # ------------------------------------------------------------------

    def warm(self) -> None:
        """Load models so the first transmission is not delayed."""
        ptt_mode = getattr(getattr(self.config, "ptt", None), "mode", "keyboard")
        if ptt_mode != "none":
            self.emit("info", "Loading speech recognition...",
                      key="log.loading_stt")
            from ..audio.stt import SpeechModelMissing

            try:
                self.recognizer.warm()
            except SpeechModelMissing:
                # A fresh install: the first-run setup's Downloads screen fetches
                # it, and the recogniser loads on the first transmission after.
                log.info("speech model not downloaded yet; the setup fetches it")
        # Kokoro is loaded whatever ``preload`` says: it is one model for
        # nearly every controller, and paying for it here rather than on the
        # first clearance is the difference between a two-second wait for the
        # taxi instruction and no wait at all. ``preload`` still decides
        # whether the Piper voices behind it are loaded too, because that is
        # the one that costs a gigabyte.
        self.emit("info", "Loading voices...", key="log.loading_voices")
        if self.synth.registry.hq_missing():
            # Asked for the cloned voices and cannot have them. Said here,
            # once, rather than on every transmission: the controllers will
            # answer in the ordinary voices, which is a working radio in the
            # wrong cast, and the pilot who set the tier up should know.
            self.emit(
                "warn",
                "The cloned voices are not installed, so the controllers "
                "are using the standard voices. Download the cloning model "
                f"with: {command_hint('setup --hq')}",
                key="log.hq_missing", command=command_hint("setup --hq"),
            )
        from ._shared import VoicesMissing
        try:
            self.synth.warm(piper=self.config.voice.preload)
            self.voices_missing = False
        except VoicesMissing as missing:
            self.voices_missing = True
            self._voices_reported = True
            log.warning("no controller voices: %s", missing.where())
            self.emit(
                "warn",
                "The controller voices have not been downloaded yet; running in text-only mode. "
                "Open Settings, then Components, and press Download.",
                key="log.voices_missing",
                action="setup",
            )
        self.emit("info", "Ready.", key="log.ready")
