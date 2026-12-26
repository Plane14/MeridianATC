from __future__ import annotations

from types import SimpleNamespace

from ._shared import (
    GIVE_WAY_DEG,
    GIVE_WAY_HEAD_ON_DEG,
    GIVE_WAY_HEAD_ON_M,
    GIVE_WAY_M,
    GIVE_WAY_STUCK_M,
    GIVE_WAY_STUCK_S,
    HOLD_SHORT_EVERY_S,
    INITIAL_CLIMB_FT,
    LANDING_CLEARANCE_NM,
    LIVE_BEHIND_NM,
    LIVE_GO_AROUND_NM,
    LIVE_PARKED_S,
    PARKED_RANGE_NM,
    PILOT_FINAL_NM,
    RELEASE_GAP_S,
    RUNWAY_LENGTH_NM,
    RUNWAY_WIDTH_NM,
    TAXIING_KT,
    Flight,
    _final_distance_nm,
    _on_pavement,
    _runway_key,
    _said_route,
    _spell_route,
    bearing_deg,
    decision,
    haversine_nm,
    livemod,
    offset_from_track,
    perftable,
    runway_traffic,
)


class LiveSafetyMixin:
    def _advance_observed(self, flight: Flight, now: float) -> None:
        """What the controller says to an aeroplane it cannot instruct.

        Four moments, and every one of them is a description rather than an
        order: the aeroplane is going to do this whatever is said, so the only
        way to be wrong is to say something it is not about to do. Each is said
        once per phase -- ``step`` is set by whichever branch actually speaks,
        so a phase that is not ready to be talked about yet is looked at again
        on the next pass rather than being used up.

        The landing clearance is the one with a condition on it. A controller
        with somebody on the runway would send an arrival around, and this one
        will not go around -- so nothing is said at all rather than a clearance
        that is wrong. Silence on a busy frequency is normal; a landing
        clearance over an occupied runway is not.
        """
        flight.next_at = now + 3.0
        if flight.live_held:
            return
        # A live departure's cut taxi: the rest when it is drawn there.
        self._rest_of_taxi(flight, now, inbound=False)
        if flight.step:
            return
        phase = flight.phase
        ident = (self.field.ident or "").upper()
        dest = (getattr(flight, "destination", "") or "").upper()
        orig = (getattr(flight, "origin", "") or "").upper()
        if dest and dest != ident and orig != ident:
            # Filed elsewhere: never narrate ground or tower clearances
            # for this field even if an earlier phase lingered on the strip.
            return
        if (flight.source == "live"
                and phase in ("pushback", "taxi", "lineup", "takeoff",
                              "taxi_in")
                and float(getattr(flight, "distance_nm", 0.0) or 0.0)
                > PARKED_RANGE_NM):
            # On the ground beyond this field's perimeter (e.g. a nearby
            # airport): never issue this airport's taxi or runway calls.
            return
        runway_out = flight.runway or self.field.departure_runway

        # The departure, as it happens -- for a live one half a minute
        # before it is seen to happen: its clearance and its push, its taxi
        # on the airport's own taxiways, its line-up and its takeoff. Nothing
        # it does is unannounced, and nothing announced is not then done,
        # because each is read off what the real one has just done.
        if phase == "pushback":
            flight.step = 1
            if ("DEL" in self.field.stations and flight.destination
                    and not flight.cleared):
                flight.cleared = True
                self._exchange(
                    flight, now, "DEL",
                    pilot_first=lambda p, a, s: p.request_clearance(
                        a, s, flight.destination,
                        atis_letter=self._atis_letter(flight.language),
                        type_name=self._type_of(flight)),
                    controller=lambda c, a, s: c.ifr_clearance(
                        a, s, flight.destination,
                        # An altitude, MSL -- what the model climbs to.
                        initial_altitude=(self.field.elevation_ft
                                          + INITIAL_CLIMB_FT),
                        squawk=flight.squawk,
                        departure_freq=self._freq("DEP")),
                    pilot_back=lambda p, a, s: p.clearance(
                        a, flight.destination, flight.squawk,
                        self.field.elevation_ft + INITIAL_CLIMB_FT),
                )
            self._exchange(
                flight, now, "GND" if "GND" in self.field.stations else "TWR",
                controller=lambda c, a, s: c.pushback_approved(a),
                pilot_back=lambda p, a, s: p.wilco(a),
            )
            return

        if phase == "taxi" and not flight.arriving:
            route: list[str] = []
            hold_at = ""
            if self.ground is not None:
                planned = self._plan_departure(flight)
                if planned is not None:
                    route, hold_at, flight.taxi_rest, flight.taxi_split_xy = \
                        _said_route(self.ground, planned[0], self.field.ident,
                                    inbound=False)
                if not route:
                    return
            flight.step = 1
            flight.taxi_spoken_at = now
            self._exchange(
                flight, now, "GND" if "GND" in self.field.stations else "TWR",
                controller=lambda c, a, s: c.taxi_to_runway(
                    a, s, runway_out, route, hold_short_taxiway=hold_at),
                pilot_back=lambda p, a, s: p.taxi(
                    a, runway_out, route=_spell_route(route),
                    hold_short_taxiway=_spell_route([hold_at]) if hold_at
                    else ""),
            )
            return

        if phase == "lineup":
            # The same rule the landing clearance lives by: with somebody
            # else on the strip a "line up and wait" is a clearance that is
            # wrong, so nothing is said. ``ignore=flight`` -- it is the one
            # on the runway being described.
            if self.runway_occupied(now, ignore=flight, runway=runway_out):
                return
            flight.step = 1
            occupier = self._runway_occupier(flight)
            reason = self._lineup_reason(occupier, flight.language)
            self._exchange(
                flight, now, "TWR",
                controller=lambda c, a, s: c.line_up_and_wait(
                    a, runway_out, reason=reason, station=s,
                    intersection=self._said_intersection(flight)),
                pilot_back=lambda p, a, s: p.line_up(
                    a, runway_out,
                    intersection=self._said_intersection(flight)),
            )
            return

        if phase == "takeoff":
            if self.runway_occupied(now, ignore=flight, runway=runway_out):
                return
            flight.step = 1
            self._exchange(
                flight, now, "TWR",
                controller=lambda c, a, s: c.cleared_for_takeoff(
                    a, runway_out, self.field.weather, station=s,
                    intersection=self._said_intersection(flight),
                    remaining_m=flight.remaining_m),
                pilot_back=lambda p, a, s: p.takeoff(
                    a, runway_out,
                    intersection=self._said_intersection(flight)),
            )
            return

        if phase == "inbound":
            flight.step = 1
            self._exchange(
                flight, now, "APP",
                pilot_first=lambda p, a, s: p.checking_in(
                    a, s, flight.altitude_ft,
                    climbing=(flight.vertical_rate_fpm > 300.0),
                    atis_letter=self._atis_letter(flight.language),
                    type_name=self._type_of(flight)),
                controller=lambda c, a, s: c.radar_contact(a, s),
            )
            return

        if phase == "final":
            if flight.lead_distance_nm > LANDING_CLEARANCE_NM:
                return                     # not yet close enough to clear
            runway = flight.runway or self.field.arrival_runway
            if self.runway_occupied(now, runway=runway):
                return                     # and not while somebody is on it
            flight.step = 1
            self._exchange(
                flight, now, "TWR",
                controller=lambda c, a, s: c.cleared_to_land(
                    a, runway, self.field.weather),
                pilot_back=lambda p, a, s: p.land(a, runway),
            )
            return

        if phase == "departed":
            if flight.handed_off:
                # One of ours given back to the feed on its way out:
                # already sent to the next frequency, once.
                flight.step = 1
                return
            station, mhz = self._next_station("DEP", flight.language)
            if not station:
                return
            flight.step = 1
            self._exchange(
                flight, now, "TWR",
                controller=lambda c, a, s: c.handoff(a, station, mhz),
                pilot_back=lambda p, a, s: p.contact(a, station, mhz),
            )
            flight.handed_off = True
            return

        if phase == "taxi_in":
            if flight.handed_off:
                flight.step = 1
                return
            station, mhz = self._next_station("GND", flight.language)
            if not station:
                return
            flight.step = 1
            self._exchange(
                flight, now, "TWR",
                controller=lambda c, a, s: c.handoff(
                    a, station, mhz, when=c.when_able()),
                pilot_back=lambda p, a, s: p.contact(a, station, mhz),
            )
            flight.handed_off = True
            if flight.source == "live":
                # And where it goes, which it then does: to the ramp, the
                # stand being the one it rolls onto.
                self._exchange(
                    flight, now, "GND",
                    controller=lambda c, a, s: c.taxi_to_parking(a, s, []),
                    pilot_back=lambda p, a, s: p.leaving(a),
                )
            return

    def _protect_the_pilot(self, now: float) -> None:
        """The pilot's runway, against the real aeroplanes (occupancy):

        - with the pilot on the runway, a live arrival on short final for it
          is sent around -- taken over and flown round by us, the real one's
          positions ignored from then on;
        - with the pilot on the runway or on a final inside 4 nm, a live
          departure about to go onto it is held short, and let go once the
          pilot is clear, one at a time, 90 s apart;
        - on the ground, a live aeroplane taxiing at the pilot stops and
          gives way.

        Said on the tower's frequency, where the pilot hears it only when
        tuned there, and a hold short at most once a minute. After LocalTC's
        traffic manager, which does the same three things.
        """
        hold = self.hold_live
        user_final = self._user_final_for()

        def _busy_for(runway: str) -> tuple[bool, float | None]:
            on_rwy = (self._user_on_runway(runway)
                      or self._user_on_crossing_conflict(runway))
            to_run = (user_final[1]
                      if (user_final is not None
                          and self._conflicts(
                              runway, SimpleNamespace(runway=user_final[0]),
                              ""))
                      else None)
            busy = on_rwy or (to_run is not None and to_run <= PILOT_FINAL_NM)
            return busy, to_run

        for flight in list(self.flights):
            if flight.done or not flight.observed or flight.source != "live":
                continue
            flight_runway = flight.runway or (
                self.field.arrival_runway if flight.arriving
                else self.field.departure_runway)
            on_runway = (self._user_on_runway(flight_runway)
                         or self._user_on_crossing_conflict(flight_runway))
            to_run = (user_final[1]
                      if (user_final is not None
                          and self._conflicts(
                              flight_runway,
                              SimpleNamespace(runway=user_final[0]), ""))
                      else None)
            # Arrivals: one about to land on top of the pilot goes around.
            if (flight.phase == "final" and not flight.on_ground
                    and flight.distance_nm <= LIVE_GO_AROUND_NM
                    and (on_runway or (to_run is not None
                                       and flight.distance_nm - to_run
                                       < LIVE_BEHIND_NM
                                       and flight.distance_nm > to_run))):
                self._take_over_for_a_go_around(flight, now)
                continue
            busy = on_runway or (to_run is not None and to_run <= PILOT_FINAL_NM)
            if hold is None:
                continue
            # Departures: kept off the pilot's runway, and held before the
            # runway rather than once the nose is on it -- the observed
            # "lineup" phase only exists once it is there, so a taxiing
            # departure that has reached the strip's edge is stopped while
            # the pilot is on it or turning inside its final. The strip is
            # only marked held when the drawing actually stopped -- a
            # flight the feed has already lost keeps moving whatever this
            # says, and a frozen strip about a moving aeroplane is the
            # worse lie.
            if (flight.live_held != "give way"
                    and (flight.phase in ("ready", "waiting", "lineup",
                                          "takeoff")
                         or (flight.phase in ("pushback", "taxi")
                             and self._near_departure_runway(flight)))
                    and not flight.live_held and busy
                    and not self._on_runway(flight)
                    and hold(flight.hex, True)):
                flight.live_held = "runway"
                decision("live_traffic", event="held short",
                         callsign=flight.written,
                         why="the pilot is on the runway or its final")
                if now - self._hold_short_said >= HOLD_SHORT_EVERY_S:
                    self._hold_short_said = now
                    self._exchange(
                        flight, now, "TWR",
                        controller=lambda c, a, s, f=flight:
                        c.hold_short_instruction(
                            a, f.runway or self.field.departure_runway),
                        pilot_back=lambda p, a, s: p.wilco(a),
                    )
            # On the ground: give way to the pilot taxiing.
            ahead = self._pilot_ahead(flight, now)
            if ahead and not flight.live_held and hold(flight.hex, True):
                flight.live_held = "give way"
            elif flight.live_held == "give way" and not ahead:
                flight.live_held = ""
                hold(flight.hex, False)
        # Let the held departures go once the pilot is clear of their runway:
        # one at a time.
        if hold is not None and now - self._last_release >= RELEASE_GAP_S:
            waiting = [
                f for f in self.flights
                if f.live_held == "runway" and not f.done
                and not _busy_for(f.runway or self.field.departure_runway)[0]
            ]
            if waiting:
                first = waiting[0]
                first.live_held = ""
                first.step = 0                 # its line-up is said now
                hold(first.hex, False)
                self._last_release = now
                decision("live_traffic", event="released",
                         callsign=first.written, why="the pilot is clear")

    # The last bit of taxiway before the strip -- where an observed
    # departure can still be stopped short of it.
    NEAR_DEPARTURE_RUNWAY_NM = 0.15

    def _near_departure_runway(self, flight: Flight) -> bool:
        """Whether an observed departure's taxi has brought it to the
        strip's edge -- the last moment holding it still keeps it off."""
        end = self._threshold(
            flight.runway or self.field.departure_runway)
        if end is None:
            return False
        along, across = offset_from_track(
            flight.latitude, flight.longitude, end[0], end[1], end[2])
        near = self.NEAR_DEPARTURE_RUNWAY_NM
        return (abs(across) <= RUNWAY_WIDTH_NM + near
                and -0.15 - near <= along <= RUNWAY_LENGTH_NM + near)

    def _release_held(self, flight) -> None:
        """A live aeroplane frozen for the pilot is let go as its strip
        goes: the roster keeps emitting the held pose for as long as the
        feed reports it, so an unreleased hold draws a statue forever."""
        if getattr(flight, "live_held", "") and self.hold_live is not None:
            self.hold_live(flight.hex, False)
            flight.live_held = ""

    def _release_all_held(self) -> None:
        """Every live aeroplane this injector froze, let go -- the roster
        outlives the strips, so a clear that skips this leaves statues."""
        for flight in self.flights:
            self._release_held(flight)

    def _rejoin_the_feed(self, seen, now: float) -> list:
        """The live arrivals we sent around and flew, given back to the feed
        once ours is parked (the pilot's rule, 30 Oct 2026): not before --
        the real one landed half a circuit ahead of ours -- and not never.
        Ours goes the moment the feed hears the real one; a real one the
        feed does not hear (a transponder off at the gate) leaves ours on
        the stand, as one of the parked, for LIVE_PARKED_S. Returns ``seen``
        without the feed's copies still being ignored."""
        for object_id, ours in list(self._flown_for.items()):
            if object_id in self._parked_since:
                continue
            if ours is None or (
                    all(f is not ours for f in self.flights)
                    and all(f is not ours for f in self.statics)
                    and all(f is not ours for f in self._materialising)
                    and not (ours.done or ours.static or ours.parked_at)):
                # Ours was dropped before it ever parked -- a field change
                # or the invented switch took it whole. The suppression
                # dies with it: held forever, the real aeroplane is
                # filtered out of this feed for the rest of the session.
                self._taken_over.discard(object_id)
                self._flown_for.pop(object_id, None)
            elif ours.done or ours.static or ours.parked_at:
                self._parked_since[object_id] = now
        heard = {one.object_id for one in seen
                 if getattr(one, "source", "") == "live"}
        for object_id, since in list(self._parked_since.items()):
            ours = self._flown_for.get(object_id)
            if object_id in heard:
                if ours is not None and not (
                        ours.static or ours.parked_at or ours.done):
                    # Ours parked once, was boarded and is moving again: a
                    # real aeroplane heard on the feed does not put down a
                    # live departure of ours -- the suppression stands
                    # until ours is done or parked again.
                    continue
                if ours is not None:
                    ours.done = True
                    self._used_callsigns.discard(ours.written)
                    if ours in self.statics:
                        self.statics.remove(ours)
                    decision("live_traffic", event="rejoined the feed",
                             callsign=ours.written,
                             why="ours is parked and the real one is heard")
                self._taken_over.discard(object_id)
            elif now - since > LIVE_PARKED_S:
                # Never heard again: ours stays, an ordinary parked one.
                self._taken_over.discard(object_id)
            else:
                continue
            self._flown_for.pop(object_id, None)
            self._parked_since.pop(object_id, None)
        return [one for one in seen if one.object_id not in self._taken_over]

    def _pilot_ahead(self, flight: Flight, now: float) -> bool:
        """The pilot on the ground, in a live one's path -- now or soon."""
        user = self.user
        if (user is None or not user.has_position or not user.on_ground
                or not flight.on_ground
                or flight.ground_speed_kt < TAXIING_KT
                and flight.live_held != "give way"):
            flight._nose_to_nose_at = 0.0
            return False
        distance_m = haversine_nm(flight.latitude, flight.longitude,
                                  user.latitude, user.longitude) * 1852.0
        bearing = bearing_deg(flight.latitude, flight.longitude,
                              user.latitude, user.longitude)
        moving = getattr(flight, "track", None)
        if moving is None:
            moving = flight.heading
        ahead = abs((bearing - moving + 540.0) % 360.0
                    - 180.0) <= GIVE_WAY_DEG
        # Nose-to-nose on the same lane is a conflict long before the
        # noses are there: a head-on pilot is yielded to from well ahead
        # of the meeting point, not once the noses have met.
        head_on = abs((flight.heading - user.heading + 540.0) % 360.0
                      - 180.0) > GIVE_WAY_HEAD_ON_DEG
        reach = GIVE_WAY_HEAD_ON_M if head_on else GIVE_WAY_M
        if getattr(flight, "_unstuck", False):
            # It deadlocked with this pilot once already: released to keep
            # right and pass, it is not frozen a second time in the same
            # lane -- only clear geometry re-arms the yield.
            if distance_m <= reach and ahead:
                return False
            flight._unstuck = False
        if not ahead or distance_m > reach:
            flight._nose_to_nose_at = 0.0
            return False
        if (head_on and distance_m <= GIVE_WAY_STUCK_M
                and flight.ground_speed_kt < TAXIING_KT
                and user.ground_speed_kt < TAXIING_KT):
            # Already nose to nose and nobody moving: a hold here is the
            # conflict, not its prevention.
            if not getattr(flight, "_nose_to_nose_at", 0.0):
                flight._nose_to_nose_at = now
            elif now - flight._nose_to_nose_at >= GIVE_WAY_STUCK_S:
                flight._unstuck = True
                flight._nose_to_nose_at = 0.0
                return False
        else:
            flight._nose_to_nose_at = 0.0
        return True

    def _take_over_for_a_go_around(self, flight: Flight, now: float) -> None:
        """A live arrival sent around: the real one will land, so from here
        it is ours, flown round by the flight model like any invented one,
        and the feed's copy of it is ignored -- until ours has landed and
        is parked, where the real one already is (_rejoin_the_feed)."""
        self._taken_over.add(flight.observed_id)
        self._adopted_live.add(flight.observed_id)
        self._flown_for[flight.observed_id] = flight
        self._live_stands.pop(flight.observed_id, None)
        self._release_held(flight)
        flight.observed = False
        flight.source = "taken over"
        flight.arriving = True
        final = self._final_for(flight)
        flight.runway = (final[1] if final else flight.runway
                         or self.field.arrival_runway)
        flight.performance = perftable.traffic_performance(
            flight.type_code, light=livemod.flight_category(flight)
            == livemod.GA)
        flight.airborne_model = True
        decision("live_traffic", event="sent around", callsign=flight.written,
                 why="the pilot is on the runway", to_run_nm=round(
                     flight.distance_nm, 1))
        reason = runway_traffic(flight.language)
        self._exchange(
            flight, now, "TWR",
            controller=lambda c, a, s: c.go_around(a, reason=reason),
            pilot_back=lambda p, a, s: p.going_around(a),
            command=("go_around", {}),
            urgent=True,
        )
    def _strip_ends(self, runway: str) -> list[str]:
        """The ends on the same pavement as ``runway``, as threshold names.

        "09L" and "27R" share one strip's occupancy; "09R" does not, which
        is what makes one parallel's landing not block the other's.
        """
        key = _runway_key(runway)
        ends = [name
                for name in (getattr(self.field, "thresholds", None) or {})
                if _runway_key(name) == key]
        return ends or ([runway] if runway else [])

    def _user_on_runway(self, runway: str = "") -> bool:
        """Whether the person flying is on a runway in use -- or on the
        strip ``runway`` names, when a particular one is being asked about."""
        user = self.user
        if user is None or not user.on_ground or not user.has_position:
            return False
        names = self._strip_ends(runway) if runway else self._in_use()
        for name in names:
            end = self._threshold(name)
            if end is None:
                continue
            # The pavement, not the safety strip: ninety metres off the
            # centreline counted the pilot holding short as on the runway.
            if _on_pavement(user.latitude, user.longitude, end,
                            half_width_nm=self.ON_RUNWAY_NM):
                return True
        return False

    def _user_final_for(self) -> tuple[str, float] | None:
        """``(runway, distance_nm)`` for the closest active arrival runway
        final the person flying is established on, or None."""
        user = self.user
        if user is None or user.on_ground or not user.has_position:
            return None
        best: tuple[str, float] | None = None
        names = getattr(self.field, "arrival_runways", None) \
            or [self.field.arrival_runway or self.field.departure_runway]
        for name in names:
            if not name:
                continue
            end = self._threshold(name)
            if end is None:
                continue
            to_run = _final_distance_nm(
                user.latitude, user.longitude, user.heading, end)
            if to_run is not None and (best is None or to_run < best[1]):
                best = (name, to_run)
        return best

    def _user_on_final(self) -> float | None:
        """How far the person flying has to run, if they are on final.

        Airborne, lined up with the runway to within thirty degrees, inside
        the centreline and closing. Anything else is an aeroplane in the
        circuit or somewhere else entirely, and not a reason to hold anybody.
        """
        found = self._user_final_for()
        return found[1] if found is not None else None

    @staticmethod
    def _reciprocal_runway(runway: str) -> str:
        from ._shared import _reciprocal_of
        return _reciprocal_of(runway)

    def _user_final_distance(self, runway: str) -> float | None:
        """How far the user has to run on ``runway``'s final, if they are
        established on it. The session's assigned landing runway disambiguates
        somebody merely flying near another centreline."""
        user = self.user
        if user is None or user.on_ground or not user.has_position or not runway:
            return None
        assigned = str(getattr(user, "arrival_runway", "") or "")
        if assigned and _runway_key(assigned) != _runway_key(runway):
            return None
        end = self._threshold(runway)
        if end is None:
            return None
        return _final_distance_nm(
            user.latitude, user.longitude, user.heading, end)

    def _user_crossing_final(self, runway: str):
        """``(crossing runway, distance)`` when the user is established on a
        final crossing ``runway``; otherwise None."""
        if not runway:
            return None
        try:
            from ..lahso import crossings
            hits = crossings(self.navdb, self.field.ident, runway)
        except Exception:
            return None
        for hit in hits:
            directions = [hit.runway]
            reciprocal = self._reciprocal_runway(hit.runway)
            if reciprocal:
                directions.append(reciprocal)
            for direction in directions:
                distance = self._user_final_distance(direction)
                if distance is not None:
                    return direction, distance
        return None

    def _user_lahso_protects(self, runway: str) -> bool:
        """Whether the user's read back LAHSO restriction protects ``runway``."""
        accepted = str(getattr(self.user, "lahso_runway", "") or "")
        return bool(accepted and runway
                    and _runway_key(accepted) == _runway_key(runway))

    def _user_on_crossing_conflict(self, runway: str = "") -> bool:
        """Whether the person flying occupies the conflicting part of a
        runway crossing ``runway``.

        A crossing strip is not one long blockage: once the aircraft has
        passed the shared pavement it no longer holds the other runway, but
        anywhere before that point it still does (JO 7110.65 3-9-8). The
        user has no assigned runway in the traffic model, so this is measured
        on the pavement rather than guessed from a name.
        """
        user = self.user
        if user is None or not user.on_ground or not user.has_position \
                or not runway:
            return False
        try:
            from ..circuit import runway_length_nm
            from ..final import final_for
            from ..lahso import crossings

            hits = crossings(self.navdb, self.field.ident, runway)
        except Exception:
            return False
        for hit in hits:
            final = final_for(self.navdb, self.field.ident, hit.runway)
            if final is None:
                continue
            length = runway_length_nm(self.navdb, self.field.ident, hit.runway)
            along, across = offset_from_track(
                user.latitude, user.longitude, final.lat, final.lon,
                final.course)
            if abs(across) > self.ON_RUNWAY_NM \
                    or not -0.15 <= along <= length + 0.15:
                continue
            end_err = abs((user.heading - final.course + 540.0) % 360.0 - 180.0)
            reciprocal = (final.course + 180.0) % 360.0
            rec_err = abs((user.heading - reciprocal + 540.0) % 360.0 - 180.0)
            if min(end_err, rec_err) > 60.0:
                # Crossing traffic on a taxiway through the intersection is
                # a conflict only while it is in the shared pavement.
                if abs(along - hit.other_along_nm) <= 0.03:
                    return True
                continue
            forward = end_err <= rec_err
            progress = along if forward else length - along
            intersection = (hit.other_along_nm if forward
                            else length - hit.other_along_nm)
            if progress <= intersection + 0.03:
                return True
        return False

    def runway_occupied(self, now: float, ignore: Flight | None = None,
                        runway: str = "") -> bool:
        """Whether anybody at all is on the runway -- the user included.

        :meth:`runway_is_busy` deliberately does not count the user, because
        the controller asks it whether the user may be cleared. This one is
        what the traffic asks before it rolls.

        ``runway`` names the strip being cleared: its own ends are what
        count, so an aeroplane on the parallel does not block this one the
        way two independently worked runways should not block each other.
        Without one, every end in use counts, as it always has.

        On an airport whose taxiways are driven, an aeroplane is on the
        runway because it is on it -- still rolling out, crossing, turning
        off -- and not only while a timer says so.
        """
        return (self.runway_is_busy(now, runway)
                or self._user_on_runway(runway)
                or self._user_on_crossing_conflict(runway)
                or self._somebody_on_runway(ignore, runway))

    def _somebody_on_runway(self, ignore: Flight | None = None,
                            runway: str = "") -> bool:
        names = self._strip_ends(runway) if runway else self._in_use()
        ends = [self._threshold(name) for name in names]
        ends = [end for end in ends if end is not None]
        if not ends:
            return False
        for other in self.flights:
            if other is ignore or other.done or not other.positioned:
                continue
            if not other.on_ground or not other.on_layout:
                continue
            if other.phase in ("lineup",) and other.taxi is None:
                continue          # counted as lined up, not as in the way
            for end in ends:
                # The runway itself, not the strip around it: an aeroplane
                # at the holding point is forty-five metres off the
                # centreline and counting it sent every arrival round.
                if _on_pavement(other.latitude, other.longitude, end,
                                half_width_nm=self.ON_RUNWAY_NM):
                    return True
        return False

    # Thirty metres: half a wide runway and a little more.
    ON_RUNWAY_NM = 30.0 / 1852.0

