from __future__ import annotations

from ._shared import (
    Instruction,
    Phase,
    Reply,
    decision,
    final_for,
    language_of,
    logging,
    runway_length_nm,
    station_key,
    time,
)

log = logging.getLogger(__name__)



class SeparationMixin:
    # ------------------------------------------------------------------
    # working the user into the traffic
    # ------------------------------------------------------------------

    # Set by the engine when something is reporting the ground handling. A
    # controller that can see the tug does not clear the aeroplane to taxi
    # while it is still attached to it.
    ground = None

    def _stuck_on_the_stand(self) -> str:
        """Why the aeroplane cannot move, or an empty string if it can."""
        if self.ground is None:
            return ""
        try:
            state = self.ground.state
            return "" if state.can_taxi else state.why_not()
        except Exception:
            log.warning("could not read the ground state; treating the "
                        "stand as clear", exc_info=True)
            return ""

    # Set by the engine when the traffic injector is running. Without it every
    # method below falls back to the way it worked when the frequency was
    # empty, which is what the tests and a traffic-free session get.
    traffic = None

    def _traffic_ahead(self, arriving: bool):
        """The AI flights in front of the user, nearest first."""
        if self.traffic is None:
            return []
        try:
            return self.traffic.traffic_ahead(arriving)
        except Exception:
            log.warning("could not read the traffic picture; treating "
                        "the approach lane as empty", exc_info=True)
            return []

    # How close an arrival has to be before nobody else may be cleared to
    # go. Four miles is about ninety seconds, which is not enough to line up,
    # roll and be airborne with anything to spare.
    RUNWAY_CONFLICT_NM = 4.0

    # A departure with an arrival between RUNWAY_CONFLICT_NM and this on the
    # final goes now or not at all: "cleared for immediate takeoff".
    IMMEDIATE_NM = 6.0
    # An arrival still told to continue, or cleared behind a departure that
    # has not gone, is sent round inside this of the threshold.
    GO_AROUND_NM = 0.6

    def landing_on_top(self, airport=None, runway: str = ""):
        """The arrival too close for anybody else to be sent down the runway:
        the invented traffic's, or -- given the field and the runway --
        anything in the picture on that final (atc.occupancy)."""
        mine = next((f for f in self._traffic_ahead(True)
                     if f.phase == "final"
                     and f.distance_nm <= self.RUNWAY_CONFLICT_NM), None)
        if mine is not None or airport is None or not runway \
                or not self.realism.conditional_clearances:
            return mine
        seen = self.arrivals_on_final(airport, runway, self.RUNWAY_CONFLICT_NM)
        return seen[0] if seen else None

    def runway_available(self, airport=None, runway: str = "",
                         behind_type: str = "",
                         intersection: bool = False) -> bool:
        """Whether the runway is free enough to clear somebody for takeoff.

        Public because the tower has to answer this question twice: once when
        the pilot asks, and again on its own, for an aeroplane it has already
        put on the runway and told to wait. See
        :class:`~meridianatc.atc.departure.DepartureWatch`.

        ``behind_type`` is the waiting aircraft's type, for the JO 7110.65
        3-9-6 same-runway categories; nothing known is the conservative
        category III.
        """
        self._scan_departure_wake(airport, runway)
        blocked = self._runway_blocked(airport, runway)
        on_top = self.landing_on_top(airport, runway)
        conflicts = self.departure_conflicts(airport, runway, behind_type)
        wake = self._wake_delay_s(airport, runway,
                                  intersection=intersection,
                                  behind_type=behind_type)
        available = not blocked and on_top is None and not conflicts             and wake <= 0.0
        if not available:
            # The live-ELLX question: a departure in position at a busy
            # field can wait for ever, and the picture alone does not say
            # which leg of the gate is the one that never opens. Say it,
            # throttled -- the answer decides whether the wait is real
            # traffic or a phantom.
            now = time.monotonic()
            key = (getattr(airport, "ident", ""), runway)
            last = getattr(self, "_unavailable_logged", {})
            if now - float(last.get(key, 0.0) or 0.0) > 60.0:
                last[key] = now
                self._unavailable_logged = last
                occupants = self.runway_occupants(airport, runway)
                log.info(
                    "runway %s %s unavailable: blocked %s occupants %s "
                    "on_top %s conflicts %s wake %.0fs",
                    getattr(airport, "ident", "?"), runway, blocked,
                    [(getattr(o.contact, "written", "?"),
                      round(o.along_nm, 2), o.moving)
                     for o in occupants[:4]],
                    (getattr(on_top, "written", "?"),
                     round(getattr(on_top, "distance_nm", -1.0), 1))
                    if on_top is not None else None,
                    [(getattr(c, "written", "?"),) for c in conflicts[:3]],
                    wake)
        return available

    def departure_conflicts(self, airport, runway: str,
                            behind_type: str = "") -> list:
        """The airborne departures ahead a takeoff roll must still wait for
        (atc.occupancy.departure_conflicts): airborne over the strip but
        neither past the end nor turned away, and inside the category
        distance."""
        if airport is None or not runway or not self.realism.conditional_clearances:
            return []
        from ..occupancy import departure_conflicts

        return departure_conflicts(self.navdb, airport, runway,
                                   self.contacts(), behind_type)

    # FAA JO 7110.65 treats B757 as heavy-wake leader for following traffic.
    _WAKE_HEAVY_LEADERS = frozenset({"B752", "B753"})

    def _scan_departure_wake(self, airport, runway: str) -> None:
        """Remember when each heavy, B757, or super first leaves the runway."""
        if airport is None or not runway:
            return
        from ..circuit import runway_frame, runway_length_nm
        from ..final import final_for
        from ..phraseology import wake_suffix

        final = final_for(self.navdb, getattr(airport, "ident", ""), runway)
        if final is None:
            return
        now = time.monotonic()
        airport_ident = getattr(airport, "ident", "")
        strip = self.navdb.runway_strip(airport_ident, runway) or runway
        rolls = getattr(self, "_wake_rolls", None)
        if rolls is None:
            rolls = self._wake_rolls = {}
        length = runway_length_nm(self.navdb, airport_ident, runway)
        elev = float(getattr(airport, "elev_ft", 0.0) or 0.0)
        for contact in self.contacts():
            code = (getattr(contact, "type_code", "") or "").strip().upper()
            wake = wake_suffix(code)
            if not wake and code in self._WAKE_HEAVY_LEADERS:
                wake = "heavy"
            if wake not in ("heavy", "super") or contact.on_ground:
                continue
            if contact.altitude_ft - elev > 1500.0:
                continue
            along, across = runway_frame(contact.latitude, contact.longitude,
                                         final.lat, final.lon, final.course)
            if not -0.1 <= along <= length + 0.7 or abs(across) > 0.2:
                continue
            ident = (airport_ident, strip, contact.written)
            rolls.setdefault(ident, (now, wake))
        cutoff = now - 240.0
        for ident, (rolled_at, _wake) in list(rolls.items()):
            if rolled_at < cutoff:
                rolls.pop(ident, None)

    def _wake_delay_s(self, airport, runway: str,
                      intersection: bool = False,
                      behind_type: str = "") -> float:
        """Seconds still owed before the next same/intersecting-runway departure."""
        if airport is None or not runway:
            return 0.0
        from ..phraseology import wake_suffix

        now = time.monotonic()
        airport_ident = getattr(airport, "ident", "")
        raw_strip = self.navdb.runway_strip(airport_ident, runway)
        target_strip = raw_strip if isinstance(raw_strip, str) and raw_strip else runway
        matching_strips = {target_strip}
        try:
            from ..lahso import crossings
            for hit in crossings(self.navdb, airport_ident, runway):
                hit_strip = self.navdb.runway_strip(airport_ident, hit.runway)
                matching_strips.add(
                    hit_strip if isinstance(hit_strip, str) and hit_strip else hit.runway)
        except Exception:
            pass
        follower_wake = wake_suffix(behind_type)
        wait = 0.0
        for (ident, strip, _written), (rolled_at, wake) in \
                getattr(self, "_wake_rolls", {}).items():
            if ident != airport_ident or strip not in matching_strips:
                continue
            if wake == "super":
                need = 180.0
            elif follower_wake in ("heavy", "super"):
                need = 90.0
            else:
                need = 120.0
            if intersection:
                need += 60.0
            wait = max(wait, rolled_at + need - now)
        return max(0.0, wait)

    def _runway_blocked(self, airport=None, runway: str = "") -> bool:
        """Whether somebody else is on the runway right now: the invented
        traffic's reservation, or anything in the picture on the strip."""
        if self.traffic is not None:
            try:
                if self.traffic.runway_is_busy(time.monotonic(), runway):
                    return True
            except Exception:
                log.warning("could not read the runway reservation; "
                            "falling back to the occupancy picture",
                            exc_info=True)
        return (bool(self.runway_occupants(airport, runway))
                or self.intersecting_runway_blocked(airport, runway) is not None)

    def arrivals_ahead(self, airport, runway: str, state) -> list:
        """Arrivals on the same final nearer its threshold than this
        flight: the landing clearance waits for them (Phase 5 (e))."""
        if not self.realism.tower_continue or state is None \
                or not getattr(state, "has_position", False):
            return []
        final = final_for(self.navdb, getattr(airport, "ident", ""), runway)
        if final is None:
            return []
        mine = final.distance(state)
        return [one for one in self.arrivals_on_final(
                    airport, runway, self.LANDING_CLEARANCE_NM + 5.0)
                if one.distance_nm < mine - 0.3]

    def runway_occupants(self, airport, runway: str) -> list:
        """Everybody on ``runway``'s strip (atc.occupancy.on_the_runway)."""
        if airport is None or not runway or not self.realism.conditional_clearances:
            return []
        from ..occupancy import on_the_runway

        return on_the_runway(self.navdb, airport, runway, self.contacts())

    def arrivals_on_final(self, airport, runway: str, within_nm: float) -> list:
        """The arrivals on ``runway``'s final inside ``within_nm``."""
        if airport is None or not runway:
            return []
        from ..occupancy import on_final

        return on_final(self.navdb, airport, runway, self.contacts(), within_nm)

    def _intersecting_operations(self, airport, runway: str):
        """Crossing-runway operations bearing on ``runway``.

        Each row is ``(crossing, occupants_before, finals)``: the aircraft
        on the crossing strip short of the shared pavement, and the aircraft
        still inbound to it. Aircraft already past the intersection are no
        longer a conflict for the other runway (JO 7110.65 3-9-8/3-10-4).
        """
        if airport is None or not runway:
            return []
        from ..lahso import converging_crossings, crossings
        from ..occupancy import on_the_runway

        rows = []
        hits = crossings(self.navdb, airport.ident, runway)
        # Converging extended centrelines within a mile of a departure end
        # are separated exactly like a physical crossing (JO 7110.65 3-9-9).
        hits = hits + converging_crossings(self.navdb, airport.ident, runway)
        for hit in hits:
            length = runway_length_nm(self.navdb, airport.ident, hit.runway)
            final = final_for(self.navdb, airport.ident, hit.runway)
            course = final.course if final is not None else None
            occupants = [
                one for one in on_the_runway(
                    self.navdb, airport, hit.runway, self.contacts())
                if self._before_intersection(one, hit, length, course)
            ]
            finals = self.arrivals_on_final(airport, hit.runway, 8.0)
            reciprocal = self._reciprocal_runway(hit.runway)
            if reciprocal:
                finals += self.arrivals_on_final(airport, reciprocal, 8.0)
            finals = [one for one in finals
                      if not self._lahso_acknowledged(one, runway)]
            rows.append((hit, occupants, finals))
        return rows

    @staticmethod
    def _lahso_acknowledged(arrival, runway: str) -> bool:
        """Whether this crossing arrival has acknowledged holding short of
        ``runway``. Reciprocal ends are the same physical strip."""
        accepted = str(getattr(getattr(arrival, "contact", arrival),
                               "lahso_runway", "") or "")
        if not accepted or not runway:
            return False
        from meridianatc.navdata.db import normalize_runway
        def strip(name):
            name = normalize_runway(name)
            digits = "".join(ch for ch in name if ch.isdigit())
            suffix = "".join(ch for ch in name if ch.isalpha())
            try:
                reciprocal = f"{(int(digits) + 18) % 36 or 36:02d}"
            except ValueError:
                reciprocal = digits
            return {digits + suffix, reciprocal + suffix}
        return normalize_runway(runway) in strip(accepted)


    def _intersecting_departure_traffic(self, airport, runway, p):
        """Traffic information for a takeoff clearance with an aircraft
        holding in position on a crossing runway.

        JO 7110.65 3-9-8/3-10-3: simultaneous use of intersecting runways
        is the exception that proves the rule -- when somebody is holding
        in position on the crossing strip, the takeoff clearance carries
        the traffic ("traffic holding in position runway three-one"), so
        the rolling crew knows exactly who they are passing ahead of.
        """
        language = getattr(p, "language", "en")
        for hit, occupants, _finals in self._intersecting_operations(
                airport, runway):
            for one in occupants:
                contact = getattr(one, "contact", one)
                speed = float(getattr(contact, "ground_speed_kt",
                                      getattr(contact, "speed_kt", 0.0))
                              or 0.0)
                if speed > 15.0:
                    # Rolling or crossing at speed is a conflict the
                    # clearance itself is withheld for, not a traffic
                    # advisory inside one.
                    continue
                try:
                    who = (contact.indefinite(language)
                           or contact.describe(language))
                except (AttributeError, TypeError):
                    who = getattr(contact, "written", "traffic")
                decision("takeoff", airport=getattr(airport, "ident", ""),
                         runway=runway, said="traffic_holding",
                         crossing=hit.runway,
                         traffic=getattr(contact, "written", None))
                # FAA "traffic holding in position"; the rest of the
                # world's line-up-and-wait words for the same picture.
                if getattr(p, "dialect", "") == "faa":
                    doing = "holding in position runway"
                else:
                    doing = "lining up runway"
                return (f"traffic, {who} {doing} "
                        f"{p.rwy(hit.runway)}")
        return ""

    def acknowledged_lahso_traffic(self, airport, runway: str, p) -> str:
        """Traffic information for a crossing arrival whose LAHSO readback
        protects ``runway``.

        The crossing aircraft is no longer a separation conflict once it has
        acknowledged the hold-short, but FAA LAHSO procedure still requires
        traffic information to both aircraft.
        """
        if airport is None or not runway:
            return ""
        from ..lahso import crossings
        try:
            hits = crossings(self.navdb, airport.ident, runway)
        except Exception:
            return ""
        language = language_of(p)
        for hit in hits:
            directions = [hit.runway]
            reciprocal = self._reciprocal_runway(hit.runway)
            if reciprocal:
                directions.append(reciprocal)
            for direction in directions:
                for one in self.arrivals_on_final(airport, direction, 8.0):
                    if not self._lahso_acknowledged(one, runway):
                        continue
                    contact = getattr(one, "contact", one)
                    who = (contact.indefinite(language)
                           if hasattr(contact, "indefinite") else "")                         or contact.describe(language)
                    landing_runway = str(getattr(contact, "runway", "") or direction)
                    return (f"traffic, {who} landing runway {p.rwy(landing_runway)}, "
                            f"holding short of runway {p.rwy(runway)}")
        return ""

    @staticmethod
    def _reciprocal_runway(runway: str) -> str:
        digits = "".join(ch for ch in (runway or "") if ch.isdigit())
        suffix = "".join(ch for ch in (runway or "") if ch.isalpha())
        if not digits:
            return ""
        return f"{(int(digits) + 18) % 36 or 36:02d}{suffix}"

    @staticmethod
    def _before_intersection(one, hit, length_nm: float, course: float | None) -> bool:
        """Whether an occupant of the crossing strip is still short of the
        shared pavement in the direction it is using the runway.

        ``along_nm`` is measured from the named end. A reciprocal-direction
        departure therefore approaches the intersection as that coordinate
        decreases, not as it increases.
        """
        margin = 0.03
        if course is None or not length_nm:
            return one.along_nm <= hit.other_along_nm + margin
        def turn(a, b):
            return abs(((a - b) + 540.0) % 360.0 - 180.0)
        heading = float(getattr(one.contact, "heading", 0.0) or 0.0)
        forward = turn(heading, course)
        backward = turn(heading, (course + 180.0) % 360.0)
        if forward <= 60.0 and forward <= backward:
            return one.along_nm <= hit.other_along_nm + margin
        if backward <= 60.0:
            return one.along_nm >= hit.other_along_nm - margin
        # A vehicle or aircraft crossing the strip rather than using it is a
        # conflict only while it is at the shared pavement.
        return abs(one.along_nm - hit.other_along_nm) <= margin

    def intersecting_runway_blocked(self, airport, runway: str):
        """The first intersecting-runway conflict, or None.

        Without an acknowledged LAHSO clearance, a departure may not begin
        its roll and an arrival may not cross the other runway's threshold
        while another aircraft is short of the intersection or inbound to
        the crossing strip. This is deliberately conservative: Meridian has
        no approved airport LAHSO table, so ambiguity is separation, not a
        conditional operation.
        """
        for hit, occupants, finals in self._intersecting_operations(
                airport, runway):
            if occupants:
                return hit, occupants[0], "occupied"
            if finals:
                return hit, finals[0], "arrival"
        return None

    def _lahso_landing(self, session, station, weather, p, airport, runway,
                       *, station_name: str, sequence: str, caution: str,
                       state) -> Reply | None:
        """A FAA LAHSO landing clearance, or the withheld clearance when the
        crossing operation cannot legally be simultaneous.

        Returns None only when there is no intersecting-runway conflict at
        all; the ordinary same-runway logic then decides the clearance.
        """
        crossing = self._taxiway_crossing_traffic(airport, runway)
        final = final_for(self.navdb, getattr(airport, "ident", ""), runway)
        course = final.course if final is not None else 0.0

        def crossing_not_using(contact) -> bool:
            # Only a contact actually crossing the strip is LAHSO traffic.
            # One aligned with the runway is using it -- backtracking,
            # departing, rolling out -- and stays an occupant wherever it
            # happens to be relative to a taxiway crossing.
            heading = float(getattr(contact, "heading", 0.0) or 0.0)
            aligned = min(
                abs(((heading - course) + 540.0) % 360.0 - 180.0),
                abs(((heading - course + 180.0) + 540.0) % 360.0 - 180.0))
            return aligned > 45.0

        crossing_contacts = {id(contact) for _hit, contact, _m in crossing
                             if crossing_not_using(contact)}
        occupants = [one for one in self.runway_occupants(airport, runway)
                     if id(one.contact) not in crossing_contacts]
        if occupants:
            # The landing runway's own occupancy is decided by the ordinary
            # logic below; LAHSO is never a way around an occupied strip.
            # The one exception is the traffic LAHSO itself protects: an
            # aeroplane crossing the strip at a published taxiway hold point
            # is the operation the hold-short is issued against, not an
            # occupant in the landing roll's way.
            return None
        rows = self._intersecting_operations(airport, runway)
        conflicts = [(hit, occupants, finals) for hit, occupants, finals in rows
                     if occupants or finals]
        if not conflicts:
            return self._taxiway_lahso(
                session, station, weather, p, airport, runway,
                station_name=station_name, sequence=sequence,
                caution=caution, state=state, crossing=crossing)
        hit, occupants, finals = conflicts[0]
        other = occupants[0] if occupants else finals[0]
        contact = other.contact
        language = language_of(p)
        region = getattr(p, "region", "icao")
        elevation = float(getattr(airport, "elev_ft", 0.0) or 0.0)
        agl = (float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
               if state is not None else 9999.0)
        if state is not None and not agl:
            agl = float(getattr(state, "altitude_ft", 0.0) or 0.0) - elevation
        from ..lahso import (
            FT_PER_NM,
            acceptable,
            published_ald_ft,
            runway_vgsi,
            visual_reference_acceptable,
            weather_acceptable,
        )

        # Meridian can control the half of the operation it owns: the
        # landing aircraft holds short, and the crossing aircraft is still
        # stopped (normally line-up-and-wait or at the holding point). A
        # crossing aircraft already rolling, or another arrival whose crew
        # has no LAHSO model here, is separated the ordinary way instead of
        # pretending both acknowledgments exist.
        stopped_departure = bool(occupants) and not finals and float(
            getattr(contact, "ground_speed_kt", 0.0) or 0.0) <= 2.0
        final = final_for(self.navdb, airport.ident, runway)
        carrier = bool(session.profile.airliner)
        visual_ok = visual_reference_acceptable(
            self.navdb, airport, runway, air_carrier=carrier,
            approaches=getattr(self, "approach_data", {}).get(airport.ident))
        vgsi = runway_vgsi(self.navdb, airport.ident, runway)
        weather_ok = (final is not None and weather_acceptable(
            weather, final.course, air_carrier=carrier, vgsi=vgsi))
        published = published_ald_ft(airport.ident, runway, hit)
        can = (region == "faa" and language == "en" and not session.pattern_work
               and stopped_departure and weather_ok and visual_ok and published
               and acceptable(hit, session.aircraft.type_code,
                              light=not session.profile.airliner,
                              agl_ft=agl, ald_ft=published,
                              elevation_ft=elevation))
        if can:
            who = contact.indefinite(language) or contact.describe(language)
            arriving = bool(getattr(contact, "arriving", False)
                            or getattr(contact, "phase", "") == "final"
                            or finals)
            doing = "landing" if arriving else "departing"
            traffic = (f"traffic, {who} {doing} runway "
                       f"{p.rwy(hit.runway)}")
            text = p.cleared_to_land(
                session.aircraft, runway, weather,
                station=station_name, sequence=sequence,
                abbreviated=bool(session.established_with(station)),
                caution=caution, hold_short=hit.runway, traffic=traffic)
            values = {"runway": runway, "lahso_runway": hit.runway,
                      "hold_short": hit.runway,
                      "lahso_lat": hit.lat, "lahso_lon": hit.lon,
                      "lahso_distance_nm": published / FT_PER_NM}
            session.cleared_landing = True
            session.landing_withheld = False
            session.phase = Phase.LANDING
            session.allow_runway(runway)
            session.note_clearance_wind(weather)
            decision("landing_clearance", said="lahso", airport=airport.ident,
                     runway=runway, hold_short=hit.runway,
                     ald_ft=round(hit.ald_ft), traffic=contact.written or None,
                     traffic_type=contact.type_code or None)
            instruction = session.remember(
                Instruction("landing_clearance", station_key(station), text,
                            values))
            return Reply(text, station, instruction=instruction)

        # Standard intersecting-runway separation: the landing clearance
        # waits. ArrivalWatch reconsiders it as the crossing operation
        # resolves, and sends the arrival around if nothing resolves in time.
        session.landing_withheld = True
        session.phase = Phase.LANDING
        from ..traffic import runway_traffic
        text = p.continue_approach(session.aircraft,
                                   runway_traffic(language))
        decision("landing_clearance", said="continue_intersecting",
                 airport=airport.ident, runway=runway,
                 crossing=hit.runway, traffic=contact.written or None)
        instruction = session.remember(
            Instruction("continue_approach", station_key(station), text, {},
                        readback_required=False))
        return Reply(text, station, instruction=instruction)

    def _taxiway_crossing_traffic(self, airport, runway: str) -> list:
        """The aircraft at published taxiway LAHSO crossing points of
        ``runway``, as ``(crossing, contact, metres)``, nearest first --
        or an empty list where the field, data or traffic is not there."""
        try:
            from ..lahso import published_taxiway_ald
            rows = published_taxiway_ald(getattr(airport, "ident", ""), runway)
        except Exception:
            return []
        if not rows:
            return []
        layout = self._layout_for(getattr(airport, "ident", ""))
        if layout is None:
            return []
        try:
            from ..taxi import crossing_traffic, runway_lines, taxiway_crossings
            runways = self.navdb.runways(airport.ident)
        except Exception:
            return []
        lines = runway_lines(layout, runways)
        hits = [hit for hit in taxiway_crossings(layout, lines)
                if any(hit.taxiway == name
                       and runway in hit.ends for name, _ald in rows)]
        if not hits:
            return []
        return crossing_traffic(layout, hits, self.contacts())

    def _taxiway_lahso(self, session, station, weather, p, airport, runway,
                       *, station_name: str, sequence: str, caution: str,
                       state, crossing=None) -> Reply | None:
        """A FAA LAHSO landing clearance holding short of a taxiway where
        traffic is crossing the landing runway, or None.

        JO 7110.65 3-10-5 treats a taxiway hold point exactly like a
        crossing runway -- the published chart supplement has its own
        rows for them -- but the traffic is the aeroplane crossing the
        strip on the taxiway rather than an operation on another runway.
        Returns None when there is no crossing traffic to separate from.
        """
        language = language_of(p)
        if getattr(p, "region", "icao") != "faa" or language != "en":
            return None
        if session.pattern_work:
            return None
        from ..lahso import (
            FT_PER_NM,
            acceptable,
            published_taxiway_ald,
            runway_vgsi,
            visual_reference_acceptable,
            weather_acceptable,
        )
        rows = published_taxiway_ald(airport.ident, runway)
        if not rows:
            return None
        near = crossing if crossing is not None else             self._taxiway_crossing_traffic(airport, runway)
        if not near:
            return None
        hit, contact, metres = near[0]
        layout = self._layout_for(getattr(airport, "ident", ""))
        if layout is None:
            return None
        # Standing still well short of the strip is not an operation the
        # landing has to be protected from.
        if (float(getattr(contact, "ground_speed_kt", 0.0) or 0.0) <= 0.5
                and metres > 60.0):
            return None
        final = final_for(self.navdb, airport.ident, runway)
        if final is None:
            return None
        elevation = float(getattr(airport, "elev_ft", 0.0) or 0.0)
        agl = (float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
               if state is not None else 9999.0)
        if state is not None and not agl:
            agl = float(getattr(state, "altitude_ft", 0.0) or 0.0) - elevation
        carrier = bool(session.profile.airliner)
        visual_ok = visual_reference_acceptable(
            self.navdb, airport, runway, air_carrier=carrier,
            approaches=getattr(self, "approach_data", {}).get(airport.ident))
        vgsi = runway_vgsi(self.navdb, airport.ident, runway)
        weather_ok = weather_acceptable(
            weather, final.course, air_carrier=carrier, vgsi=vgsi)
        ald = next((float(a) for name, a in rows if name == hit.taxiway), 0.0)
        if not ald:
            return None
        from ..lahso import Crossing
        lat, lon = layout.to_latlon(hit.x, hit.z)
        point = Crossing(hit.taxiway, ald / FT_PER_NM, 0.0, lat, lon)
        can = (weather_ok and visual_ok
               and acceptable(point, session.aircraft.type_code,
                              light=not session.profile.airliner,
                              agl_ft=agl, ald_ft=ald,
                              elevation_ft=elevation))
        if not can:
            return None
        try:
            who = contact.indefinite(language)
        except (AttributeError, TypeError):
            who = str(getattr(contact, "written", "") or "traffic")
        traffic = (f"traffic, {who} crossing runway "
                   f"{p.rwy(runway)} at taxiway {hit.taxiway}")
        text = p.cleared_to_land(
            session.aircraft, runway, weather,
            station=station_name, sequence=sequence,
            abbreviated=bool(session.established_with(station)),
            caution=caution, hold_short=f"taxiway {hit.taxiway}",
            traffic=traffic)
        values = {"runway": runway, "lahso_runway": "taxiway " + hit.taxiway,
                  "hold_short": hit.taxiway,
                  "lahso_lat": lat, "lahso_lon": lon,
                  "lahso_distance_nm": ald / FT_PER_NM}
        session.cleared_landing = True
        session.landing_withheld = False
        session.phase = Phase.LANDING
        session.allow_runway(runway)
        session.note_clearance_wind(weather)
        decision("landing_clearance", said="lahso_taxiway",
                 airport=airport.ident, runway=runway,
                 hold_short=hit.taxiway, ald_ft=round(ald),
                 traffic=contact.written or None)
        instruction = session.remember(
            Instruction("landing_clearance", station_key(station), text,
                        values))
        return Reply(text, station, instruction=instruction)

