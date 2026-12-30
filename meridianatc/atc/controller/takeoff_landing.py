from __future__ import annotations

from ._shared import (
    Instruction,
    Phase,
    Reply,
    decision,
    final_for,
    language_of,
    logging,
    normalize_runway,
    runway_length_nm,
    say_words,
    sid_first_fix,
    station_key,
    time,
)

log = logging.getLogger(__name__)



class TakeoffLandingMixin:
    IMMEDIATE_NM = 6.0
    GO_AROUND_NM = 0.6

    def landing_or_withheld(self, session, station, weather, p, airport,
                            runway: str, *, station_name: str = "",
                            sequence: str = "", caution: str = "",
                            state=None) -> Reply | None:
        """What the tower says instead of a plain landing clearance while
        somebody is on the runway, or None when it is clear.

        In daylight in the UK and the ICAO and German regions, "land after"
        the aeroplane on it (CAP 413). In the US, a departure still on the
        runway gets the anticipated-separation clearance. Otherwise, and for
        circuits, "continue approach": the clearance comes when the runway is
        free, and a go-around if it is not free in time
        (``ArrivalWatch``). Every one of them is logged with what was on the
        runway and where.
        """
        if not self.realism.conditional_clearances:
            return None
        crossing = self._lahso_landing(
            session, station, weather, p, airport, runway,
            station_name=station_name, sequence=sequence,
            caution=caution, state=state)
        if crossing is not None:
            return crossing
        from ..svfr import is_night
        from ..traffic import runway_traffic
        from ..trafficinfo import runway_wet

        occupants = self.runway_occupants(airport, runway)
        if not occupants:
            session.landing_withheld = False
            session.landing_anticipated = ""
            session.land_after_behind = ""
            clear_lahso = getattr(session, "clear_lahso", None)
            if callable(clear_lahso):
                clear_lahso()
            elif hasattr(session, "lahso_taxiway_behind"):
                session.lahso_taxiway_behind = ""
            return None
        first = occupants[0]
        single_occupant = len(occupants) == 1
        language = language_of(p)
        aircraft = session.aircraft
        abbreviated = bool(session.established_with(station))
        region = getattr(p, "region", "icao")
        final = final_for(self.navdb, airport.ident, runway)
        phase = str(getattr(first.contact, "phase", "") or "").lower()
        arriving_ahead = bool(
            getattr(first.contact, "arriving", False)
            or phase in ("final", "landed", "rollout", "taxi_in", "inbound",
                         "joining", "downwind", "base", "upwind", "crosswind",
                         "missed", "missed_hold", "go_around", "go-around"))
        # Anticipated separation is only for a departure genuinely rolling:
        # a landing rollout (or any arriving contact) is never "departing
        # prior to your arrival", and the runway stays protected.
        departing = bool(final is not None and first.moving
                         and not arriving_ahead
                         and phase in ("takeoff", "departing", "departed",
                                       "roll", "rolling")
                         and abs(((first.contact.heading
                         - final.course) + 540.0) % 360.0 - 180.0) <= 30.0
                         and first.along_nm < 0.5 * max(0.3, runway_length_nm(
                             self.navdb, airport.ident, runway)))
        log_fields = dict(airport=airport.ident, runway=runway,
                          occupant=first.written or None,
                          occupant_type=first.contact.type_code or None,
                          along_nm=round(first.along_nm, 2), moving=first.moving,
                          observed=first.contact.observed,
                          threshold_nm=(round(final.distance(state), 2)
                                        if final is not None and state is not None
                                        and getattr(state, "has_position", False)
                                        else None))
        aligned = bool(final is not None and abs(((first.contact.heading
                       - final.course) + 540.0) % 360.0 - 180.0) <= 30.0)
        long_enough = runway_length_nm(self.navdb, airport.ident, runway) >= 1.2
        # CAP 413's reduced runway separation is a UK daylight procedure
        # behind a preceding landing aircraft only. A lined-up departure, a
        # crossing aircraft or a backtracking aircraft is not cover for it.
        # An invented arrival is identifiable by its phase; an observed
        # simulator aircraft carries no intent, so it is never assumed to
        # be the landing traffic CAP 413's reduced separation depends upon.
        landing_ahead = (aligned and first.moving
                         and ((first.contact.phase or "").lower() in ("final", "landed")
                              or first.contact.arriving))
        if (single_occupant and region == "uk" and landing_ahead and long_enough
                and not runway_wet(weather) and not session.pattern_work
                and not is_night(airport.lat, airport.lon, region)):
            text = p.land_after(aircraft, runway, weather,
                                traffic=first.describe(language),
                                station=station_name, abbreviated=abbreviated,
                                caution=caution)
            session.landing_anticipated = ""
            clear_lahso = getattr(session, "clear_lahso", None)
            if callable(clear_lahso):
                clear_lahso()
            elif hasattr(session, "lahso_taxiway_behind"):
                session.lahso_taxiway_behind = ""
            session.land_after_behind = str(getattr(first, "written", "") or "")
            decision("landing_clearance", said="land_after", **log_fields)
            return self._landing_given(session, station, runway, text,
                                       weather)
        # JO 7110.65 3-10-6: anticipating separation must not be applied
        # when conducting line-up-and-wait operations. A stationary aircraft
        # aligned with the runway is exactly that -- holding in position --
        # so the anticipated clearance is only for one already rolling.
        if (single_occupant and region == "faa" and departing
                and not session.pattern_work):
            text = p.cleared_to_land(
                aircraft, runway, weather, station=station_name,
                sequence=sequence, abbreviated=abbreviated,
                caution=", ".join(c for c in (caution, p.departing_prior()) if c))
            session.land_after_behind = ""
            clear_lahso = getattr(session, "clear_lahso", None)
            if callable(clear_lahso):
                clear_lahso()
            elif hasattr(session, "lahso_taxiway_behind"):
                session.lahso_taxiway_behind = ""
            session.landing_anticipated = first.written
            decision("landing_clearance", said="anticipated", **log_fields)
            return self._landing_given(session, station, runway, text,
                                       weather)
        session.landing_withheld = True
        session.landing_anticipated = ""
        session.land_after_behind = ""
        clear_lahso = getattr(session, "clear_lahso", None)
        if callable(clear_lahso):
            clear_lahso()
        elif hasattr(session, "lahso_taxiway_behind"):
            session.lahso_taxiway_behind = ""
        session.phase = Phase.LANDING
        text = p.continue_approach(aircraft, runway_traffic(language))
        decision("landing_clearance", said="continue", **log_fields)
        instruction = session.remember(
            Instruction("continue_approach", station_key(station), text, {},
                        readback_required=False))
        return Reply(text, station, instruction=instruction)

    def _landing_given(self, session, station, runway, text,
                       weather=None) -> Reply:
        session.cleared_landing = True
        session.landing_withheld = False
        session.phase = Phase.LANDING
        session.allow_runway(runway)
        session.note_clearance_wind(weather)
        instruction = session.remember(
            Instruction("landing_clearance", station_key(station), text,
                        {"runway": runway}))
        return Reply(text, station, instruction=instruction)

    def order_go_around(self, session, station, weather, p, airport,
                        why: str) -> Reply:
        """The tower sending an arrival round because the runway is not
        clear: "go around, traffic on the runway", then what to fly (the
        circuit again, or the missed approach)."""
        from ..traffic import runway_traffic

        occupants = self.runway_occupants(airport, session.arrival_runway)
        decision("go_around_ordered", airport=getattr(airport, "ident", ""),
                 runway=session.arrival_runway, why=why,
                 occupant=occupants[0].written if occupants else None)
        session.landing_withheld = False
        session.landing_anticipated = ""
        session.land_after_behind = ""
        session.clear_lahso()
        reason = runway_traffic(language_of(p))
        # The phraseology puts the reason in its own go-around template, in
        # whichever language it speaks; no English word search is needed.
        then = self.go_around(session, station, weather, p, airport, told=True,
                              reason=reason)
        if reason and reason.lower() not in (then.text or "").lower():
            # A test double go_around may ignore the reason; keep the reason
            # in the order without duplicating the callsign or the order.
            order = p.go_around(session.aircraft, reason=reason)
            aircraft_part = session.aircraft.spoken(True)
            suffix = (then.text or "")
            if aircraft_part and suffix.lower().startswith(aircraft_part.lower()):
                suffix = suffix[len(aircraft_part):].lstrip(", .")
                then.text = f"{order.rstrip('.')}, {suffix}"
            else:
                then.text = f"{order} {suffix}"
            if then.instruction is not None:
                then.instruction.text = then.text
        return then

    def _issue_takeoff(self, session, station, weather, p, parsed,
                       state=None) -> Reply:
        airport = self.navdb.airport(station.ident)
        asked = parsed.get("runway")
        if asked and airport is not None:
            ends = {normalize_runway(name) for name, _hdg, _rw
                    in self.navdb.runway_ends(airport.ident)}
            if ends and normalize_runway(str(asked)) not in ends:
                # A runway the field does not have is not granted, and it is
                # not silently ignored either: a pilot holding short of
                # pavement that does not exist is lost, and the tower knows
                # its runways -- the correction names the one in use so the
                # answer is the way out of the mistake. No takeoff clearance
                # rides on a runway nobody is at.
                in_use = (session.departure_runway
                          or self._departure_runway(airport, weather))
                return Reply(
                    p.no_such_runway(session.aircraft, str(asked), in_use),
                    station)
        runway = (
            session.departure_runway
            or asked
            or self._departure_runway(airport, weather)
        )
        session.departure_runway = runway

        # A clearance that is still standing is not reissued. Asking twice is
        # usually a pilot who did not hear it, so the runway is repeated, but
        # a second "cleared for takeoff" for a clearance they already hold
        # reads as a new one and is exactly how a runway gets two aircraft.
        if session.cleared_takeoff:
            return Reply(
                p.already_cleared_for_takeoff(session.aircraft, runway), station
            )

        # A runway crossed on the way is still a clearance of its own. At
        # its bars the aeroplane is in the same HOLDING_SHORT phase it will
        # later have at the departure runway, but the tower cannot clear it
        # for takeoff from there: FAA AIM 4-3-18 makes every runway crossing
        # explicit, and the taxi clearance to a departure runway does not
        # authorize entering any runway on the way. Answer the crossing
        # instead; once that runway is behind, the ready call belongs at
        # the departure strip.
        pending = getattr(session, "pending_crossing", None)
        crossing = pending() if callable(pending) else ""
        granted = getattr(session, "crossing_granted", "")
        if crossing or granted:
            reply = self.crossing_clearance(
                session, station, p, state, asked=True)
            if reply is not None:
                return reply
            runway_held = crossing or granted
            text = p.hold_short_instruction(session.aircraft, runway_held)
            instruction = session.remember(
                Instruction("hold_short", station_key(station), text,
                            {"runway": runway_held}))
            return Reply(text, station, instruction=instruction)

        # A takeoff clearance is issued to an aeroplane at the runway, not
        # to one still taxiing to it -- "cleared for takeoff" heard on the
        # apron is rolled onto wherever it happened to be pointing. At it
        # reaches past the pavement runway_at reads: the bars a departure
        # holds at are outside that rectangle, as are a CAT III point and
        # the connector beside it, so the ask is whether the aeroplane is
        # beside this runway, at its end of it -- not on it. Where position
        # is not reported at all this cannot be told, so the ask is trusted
        # the way it always was. `lined_up` and the engine's own holding
        # point skip the check: the aeroplane's place is already known.
        from ..aircraft_class import HELICOPTER, POWERED_LIFT, classify

        # Powered lift shares the helicopter's surface privilege in
        # JO 7110.65 3-11: a VTOL aircraft lifting vertically from its
        # present position does not taxi to the runway first.
        rotorcraft = classify(getattr(session.aircraft, "type_code", "")).name in (
            HELICOPTER, POWERED_LIFT)
        at_hold = session.phase is Phase.HOLDING_SHORT
        if (state is not None and getattr(state, "has_position", False)
                and airport is not None and not session.lined_up
                and not rotorcraft
                # A declared holding-short is trusted -- up to a point. A
                # truncated taxi plan can end the route well short of the
                # strip (LEMD's once ended at the 14R bars, 1.5 km from
                # 36L) and the phase still reads HOLDING_SHORT; past
                # fifteen hundred feet of slack the position says
                # otherwise, and a takeoff clearance there is an
                # aeroplane rolled onto the approach path.
                and (not at_hold or not self.navdb.at_the_runway(
                    airport.ident, runway,
                    state.latitude, state.longitude,
                    margin_ft=1500.0, past_end_ft=1500.0))):
            standing = self.navdb.runway_at(
                airport.ident, state.latitude, state.longitude,
                heading=getattr(state, "heading_true", None))
            if (normalize_runway(standing or "") != normalize_runway(runway)
                    and not self.navdb.at_the_runway(
                        airport.ident, runway,
                        state.latitude, state.longitude)):
                text = p.taxi_to_runway(
                    session.aircraft, self._station_name(station, p),
                    runway, (), abbreviated=True)
                instruction = session.remember(
                    Instruction("taxi", station_key(station), text,
                                {"runway": runway}))
                return Reply(text, station, instruction=instruction)

        # Below VFR minima nothing VFR takes off without Special VFR, and
        # circuits are not flown in it at all.
        refused = self._below_vmc(session, station, weather, p, airport,
                                  asked="takeoff",
                                  offer=not session.pattern_work)
        if refused is not None:
            return refused

        # The runway is one aeroplane wide. If somebody else is rolling on it,
        # or is about to land on it, the user is lined up and held rather than
        # cleared -- which is the whole of what a tower does with a departure
        # queue, and it is why a takeoff clearance sometimes takes a minute.
        landing = self.landing_on_top(airport, runway)
        wake_wait = self._wake_delay_s(
            airport, runway,
            intersection=bool(session.pattern_work
                              or session.departure_intersection),
            behind_type=session.aircraft.type_code)
        occupants = self.runway_occupants(airport, runway)
        if occupants and not session.lined_up and not session.held_for_landing:
            # Somebody is physically on the strip (an arrival still rolling
            # out counts): lining up would put this departure on an occupied
            # runway and open the incursion guard for it.
            session.held_for_departure_release = True
            session.tell_to_wait(hold=True)
            decision("takeoff", airport=getattr(airport, "ident", ""),
                     runway=runway, said="hold_runway_occupied",
                     occupant=occupants[0].written or None,
                     occupant_type=getattr(occupants[0].contact,
                                           "type_code", None) or None)
            return Reply(p.hold_position(session.aircraft), station)
        blocked = (self._runway_blocked(airport, runway)
                   or bool(self.departure_conflicts(
                       airport, runway, session.aircraft.type_code))
                   or wake_wait > 0.0)
        if blocked or landing is not None:
            if session.lined_up or session.held_for_landing:
                # Already on the runway and still waiting. Asking again does
                # not make the aeroplane in front of you land any sooner.
                session.tell_to_wait(hold=True)
                return Reply(p.hold_position(session.aircraft), station)
            if not blocked and self.realism.conditional_clearances:
                return self._held_for_landing(session, station, p, runway,
                                              landing)
            wake_only = (wake_wait > 0.0
                         and not self._runway_blocked(airport, runway)
                         and not self.departure_conflicts(
                             airport, runway, session.aircraft.type_code)
                         and landing is None)
            from ..occupancy import _srs_category
            small = _srs_category(session.aircraft.type_code) in (1, 2)
            if wake_only and small and not session.lined_up:
                # JO 7110.65 3-9-6: a small aircraft is not even lined up on
                # the same runway behind a departing super or heavy -- the
                # interval is taken at the holding point, and the crew is
                # told why it is held. Mark held_for_departure_release so
                # DepartureWatch releases it as soon as the interval expires.
                session.held_for_departure_release = True
                session.tell_to_wait(hold=True)
                text = p.hold_position(session.aircraft)
                decision("takeoff", airport=getattr(airport, "ident", ""),
                         runway=runway, said="hold_wake",
                         wait_s=round(wake_wait))
                hold = text.rstrip(".")
                return Reply(hold + " for wake turbulence.", station)
            if session.departure_intersection and not session.pattern_work:
                # JO 7110.65 3-9-4: an intersection line-up-and-wait after
                # dark wants a facility waiver and a departure-only strip.
                # Meridian has neither in its hands, so at night the
                # intersection departure waits at the point instead.
                try:
                    from ..svfr import is_night
                    night = airport is not None and is_night(
                        float(getattr(airport, "lat",
                                      getattr(airport, "latitude", 0.0))
                              or 0.0),
                        float(getattr(airport, "lon",
                                      getattr(airport, "longitude", 0.0))
                              or 0.0),
                        getattr(p, "region", "icao"))
                except Exception:
                    night = False
                if night:
                    session.held_for_departure_release = True
                    session.tell_to_wait(hold=True)
                    text = p.hold_position(session.aircraft)
                    decision("takeoff",
                             airport=getattr(airport, "ident", ""),
                             runway=runway, said="hold_night_intersection")
                    return Reply(text, station)
            reason = ""
            if landing is not None:
                from ..traffic import landing_traffic

                reason = landing_traffic(landing.describe(language_of(p)),
                                         language_of(p))
            # JO 7110.65 3-9-4: lining up on one of a pair of intersecting
            # runways while traffic is on the other, the two are told about
            # each other -- the exchange is what makes two simultaneous
            # line-ups legal at all.
            if airport is not None:
                crossing_said = []
                for hit, cross_occupants, cross_finals in \
                        self._intersecting_operations(airport, runway):
                    other = (cross_occupants[0] if cross_occupants
                             else cross_finals[0] if cross_finals else None)
                    if other is None:
                        continue
                    contact = other.contact
                    try:
                        who = (contact.indefinite(language_of(p))
                               or contact.describe(language_of(p)))
                    except (AttributeError, TypeError):
                        who = str(getattr(contact, "written", "") or "")
                    if who:
                        crossing_said.append(
                            f"traffic, {who} runway {p.rwy(hit.runway)}")
                if crossing_said:
                    reason = ", ".join(part for part in
                                       [reason, crossing_said[0]] if part)
            if not reason and wake_wait > 0.0 and not self._runway_blocked(airport, runway):
                # Already lined up when the heavy went: the strip itself is
                # free and only the interval holds the roll, so the wait is
                # on the runway but it is still explained.
                reason = "wake turbulence"
            # Lining up off an intersection, the taxiway is named too --
            # 7110.65 3-7-1 wants it in both the line-up and the takeoff
            # clearance, because a pilot who rolls from the wrong entry
            # is the incident the rule is written against.
            intersection = (say_words(
                station.ident, [session.departure_intersection])[0]
                if session.departure_intersection else "")
            text = p.line_up_and_wait(
                session.aircraft, runway, reason=reason,
                station=self._station_name(station, p)
                if not session.established_with(station) else "",
                abbreviated=session.established_with(station),
                intersection=intersection,
            )
            session.lined_up = True
            session.lined_up_at = time.monotonic()
            session.allow_runway(runway)
            instruction = session.remember(
                Instruction("line_up_and_wait", station_key(station), text,
                            {"runway": runway,
                             "intersection": intersection})
            )
            return Reply(text, station, instruction=instruction)

        station_name = (
            self._station_name(station, p)
            if not session.established_with(station) else ""
        )
        clearance_runway = runway
        if session.pattern_work:
            # Staying in the circuit, and coming back to the runway it left
            # from. The circuit's landings were taken from the wind, so
            # circuits asked for on two eight were flown back to three five.
            session.arrival_runway = runway
            # Staying in the circuit, so the clearance says which way round it
            # goes instead of sending the aircraft off on runway heading.
            text = p.closed_traffic_approved(
                session.aircraft, runway,
                self._pattern_direction(session, parsed, p, airport, runway),
                weather, station=station_name,
                abbreviated=session.established_with(station),
            )
        else:
            # An arrival on the final with room for one departure in front of
            # it, and no more: the departure goes now (ICAO Doc 4444 chapter
            # 12, "cleared for immediate take-off"), told why.
            soon = (self.arrivals_on_final(airport, runway, self.IMMEDIATE_NM)
                    if self.realism.conditional_clearances else [])
            traffic = ""
            if soon:
                described = (soon[0].indefinite(language_of(p))
                             or soon[0].describe(language_of(p)))
                traffic = p.traffic_on_final(described, soon[0].distance_nm)
                decision("takeoff", airport=getattr(airport, "ident", ""),
                         runway=runway, said="immediate",
                         arrival=soon[0].written or None,
                         arrival_nm=round(soon[0].distance_nm, 1),
                         observed=soon[0].contact.observed)
            if not traffic:
                traffic = self.acknowledged_lahso_traffic(
                    airport, runway, p)
            if not traffic and self.realism.conditional_clearances:
                traffic = self._intersecting_departure_traffic(
                    airport, runway, p)
            intersection = (say_words(
                station.ident, [session.departure_intersection])[0]
                if session.departure_intersection else "")
            if rotorcraft and not session.lined_up                     and not session.departure_intersection:
                # A helicopter lifting from its pad or present position is
                # not departing "runway 15" merely because that is the
                # field's runway in use. The runway still drives separation
                # and traffic flow internally, but it is not named as the
                # rotorcraft's takeoff surface.
                clearance_runway = ""
            text = p.cleared_for_takeoff(
                session.aircraft, clearance_runway, weather,
                caution=self._caution(session, weather, p,
                                      self._departing_airliner(airport),
                                      "departing"),
                station=station_name,
                after_departure=self._after_takeoff(session, airport, runway, p),
                abbreviated=session.established_with(station),
                traffic=traffic, immediate=bool(soon),
                intersection=intersection,
                remaining_m=session.departure_remaining_m,
            )
        session.held_for_landing = ""
        session.held_for_departure_release = False
        session.conditional_lineup_behind = ""
        # A fresh clearance after a cancel settles the flag it left, the
        # same as the proactive release does: without this the crew of a
        # departure cancelled for traffic and then re-cleared on its own
        # ready call sat on the numbers obeying a spent cancel forever.
        session.takeoff_cancelled = False
        session.rejected_takeoff = False
        session.cleared_takeoff = True
        session.cleared_takeoff_at = time.monotonic()
        session.phase = Phase.TAKEOFF
        session.allow_runway(runway)
        session.note_clearance_wind(weather)
        # An empty runway value is still a value if it is left in the
        # instruction: the readback checker then owes a runway that the
        # spoken clearance deliberately never assigned (the helicopter
        # lifting from its pad). Omit the key instead.
        values = {"intersection": (say_words(
            station.ident, [session.departure_intersection])[0]
            if session.departure_intersection else "")}
        if clearance_runway:
            values["runway"] = clearance_runway
        instruction = session.remember(
            Instruction("takeoff_clearance", station_key(station), text,
                        values)
        )
        return Reply(text, station, instruction=instruction)

    def _after_takeoff(self, session, airport, runway: str, p) -> str:
        """What the takeoff clearance says the flight does next.

        A SID cleared is the route, and an ICAO tower says nothing more. A
        US one names an RNAV SID's first fix ("RNAV to MERIT", 7110.65
        4-3-2) when it is a path from the runway, within 15 nm. No SID is
        runway heading, which departure turns on course with a direct.
        """
        if not session.ifr:
            # A VFR pilot who asked for the downwind or crosswind side gets
            # it with the clearance ("right downwind departure approved",
            # the US form); nothing is said about the way out otherwise.
            if session.vfr_turnout:
                return f"{session.vfr_turnout} departure approved"
            return ""
        if not self.realism.ifr_departure:
            return p.RUNWAY_HEADING
        session.runway_heading = False
        if session.sid:
            first = None
            if airport is not None:
                first = sid_first_fix(self.route, airport.lat, airport.lon)
            said = p.rnav_to(first.ident) if first is not None else ""
            decision("takeoff", airport=getattr(airport, "ident", ""),
                     runway=runway, said="rnav_to" if said else "sid",
                     sid=session.sid,
                     first_fix=first.ident if first is not None else None)
            return said
        session.runway_heading = True
        decision("takeoff", airport=getattr(airport, "ident", ""),
                 runway=runway, said="runway_heading",
                 why="no SID cleared")
        return p.RUNWAY_HEADING

    def _held_for_landing(self, session, station, p, runway, landing) -> Reply:
        """A departure with an arrival too close in front of it.

        Outside the US, lined up behind it: "behind the landing Cessna, line
        up runway two four, behind" (ICAO Doc 4444 chapter 12, conditional
        clearances) -- not "line up and wait" in front of it, which put the
        departure on the runway with an aeroplane landing on it. In the US,
        which gives no conditional clearances, held short. Either way the
        takeoff clearance is the tower's to give once it has landed
        (departure.DepartureWatch).
        """
        language = language_of(p)
        aircraft = session.aircraft
        abbreviated = session.established_with(station)
        name = self._station_name(station, p) if not abbreviated else ""
        traffic = landing.describe(language)
        miles = float(getattr(landing, "distance_nm", 0.0) or 0.0)
        session.held_for_landing = getattr(landing, "written", "") or "traffic"
        if getattr(p, "region", "") == "faa":
            from ..traffic import landing_traffic

            held = p.hold_short_instruction(aircraft, runway)
            text = f"{held.rstrip('.')}, {landing_traffic(traffic, language)}."
            kind, values = "hold_short", {"hold_short": runway}
            said = "hold_short"
        else:
            text = p.line_up_behind(aircraft, runway,
                                    p.landing_traffic_named(traffic),
                                    station=name, abbreviated=abbreviated)
            session.lined_up = True
            session.lined_up_at = time.monotonic()
            # Keep incursion guard active while the landing aircraft is still
            # ahead/on the runway; SurfaceWatch releases once the trigger passes.
            session.conditional_lineup_behind = session.held_for_landing
            kind, values = "line_up_and_wait", {"runway": runway}
            said = "line_up_behind"
        decision("takeoff", airport=station.ident, runway=runway, said=said,
                 arrival=session.held_for_landing, arrival_nm=round(miles, 1))
        instruction = session.remember(
            Instruction(kind, station_key(station), text, values))
        return Reply(text, station, instruction=instruction)

