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


class _Working_the_user:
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
        return (not self._runway_blocked(airport, runway)
                and self.landing_on_top(airport, runway) is None
                and not self.departure_conflicts(airport, runway, behind_type)
                and self._wake_delay_s(airport, runway,
                                       intersection=intersection) <= 0.0)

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

    def _scan_departure_wake(self, airport, runway: str) -> None:
        """Remember when each heavy or super first leaves the runway.

        The wake interval begins at the preceding departure's roll. The
        controller cannot see the exact throttle-up moment through the
        traffic picture, so first airborne is the conservative observable
        proxy: it never releases early, and can only hold a few seconds
        long.
        """
        if airport is None or not runway:
            return
        from ..circuit import runway_frame, runway_length_nm
        from ..final import final_for
        from ..phraseology import wake_suffix

        final = final_for(self.navdb, getattr(airport, "ident", ""), runway)
        if final is None:
            return
        now = time.monotonic()
        key = (getattr(airport, "ident", ""), runway)
        rolls = getattr(self, "_wake_rolls", None)
        if rolls is None:
            rolls = self._wake_rolls = {}
        length = runway_length_nm(self.navdb, airport.ident, runway)
        elev = float(getattr(airport, "elev_ft", 0.0) or 0.0)
        for contact in self.contacts():
            wake = wake_suffix(contact.type_code)
            if wake not in ("heavy", "super") or contact.on_ground:
                continue
            if contact.altitude_ft - elev > 1500.0:
                continue
            along, across = runway_frame(contact.latitude, contact.longitude,
                                         final.lat, final.lon, final.course)
            if not -0.1 <= along <= length + 0.7 or abs(across) > 0.2:
                continue
            ident = (key[0], key[1], contact.written)
            rolls.setdefault(ident, (now, wake))
        cutoff = now - 240.0
        for ident, (rolled_at, _wake) in list(rolls.items()):
            if rolled_at < cutoff:
                rolls.pop(ident, None)

    def _wake_delay_s(self, airport, runway: str,
                      intersection: bool = False) -> float:
        """Seconds still owed before the next same-runway departure.

        Full-length, the same-runway intervals of JO 7110.65 3-9-6 are two
        minutes behind a heavy and three behind a super. From an
        intersection -- and a touch-and-go or stop-and-go is one, the roll
        beginning where the aeroplane came back to the ground -- 3-9-7 adds
        a minute to each, because the following aircraft spends longer in
        the wake's part of the sky.
        """
        if airport is None or not runway:
            return 0.0
        now = time.monotonic()
        prefix = (getattr(airport, "ident", ""), runway)
        wait = 0.0
        for (ident, strip, _written), (rolled_at, wake) in                 getattr(self, "_wake_rolls", {}).items():
            if (ident, strip) != prefix:
                continue
            need = 180.0 if wake == "super" else 120.0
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
            return None
        first = occupants[0]
        language = language_of(p)
        aircraft = session.aircraft
        abbreviated = bool(session.established_with(station))
        region = getattr(p, "region", "icao")
        final = final_for(self.navdb, airport.ident, runway)
        departing = bool(final is not None and first.moving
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
                         and (first.contact.phase in ("final", "landed")
                              or first.contact.arriving))
        if (region == "uk" and landing_ahead and long_enough
                and not runway_wet(weather) and not session.pattern_work
                and not is_night(airport.lat, airport.lon, region)):
            text = p.land_after(aircraft, runway, weather,
                                traffic=first.describe(language),
                                station=station_name, abbreviated=abbreviated,
                                caution=caution)
            decision("landing_clearance", said="land_after", **log_fields)
            return self._landing_given(session, station, runway, text,
                                       weather)
        # JO 7110.65 3-10-6: anticipating separation must not be applied
        # when conducting line-up-and-wait operations. A stationary aircraft
        # aligned with the runway is exactly that -- holding in position --
        # so the anticipated clearance is only for one already rolling.
        if region == "faa" and departing and not session.pattern_work:
            text = p.cleared_to_land(
                aircraft, runway, weather, station=station_name,
                sequence=sequence, abbreviated=abbreviated,
                caution=", ".join(c for c in (caution, p.departing_prior()) if c))
            session.landing_anticipated = first.written
            decision("landing_clearance", said="anticipated", **log_fields)
            return self._landing_given(session, station, runway, text,
                                       weather)
        session.landing_withheld = True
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
        session.clear_lahso()
        then = self.go_around(session, station, weather, p, airport, told=True)
        order = p.go_around(session.aircraft,
                            reason=runway_traffic(language_of(p)))
        then.text = f"{order} {then.text}"
        return then

    def _issue_takeoff(self, session, station, weather, p, parsed,
                       state=None) -> Reply:
        airport = self.navdb.airport(station.ident)
        asked = parsed.get("runway")
        if asked and airport is not None:
            ends = {name for name, _hdg, _rw
                    in self.navdb.runway_ends(airport.ident)}
            # A runway the field does not have is not granted: the ask is
            # ignored and the wind's runway is used instead -- clearing
            # somebody for takeoff on pavement that does not exist is how
            # the request for a 36 at a field with one strip reads as
            # approved.
            if ends and str(asked).upper() not in ends:
                asked = None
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
        if (state is not None and getattr(state, "has_position", False)
                and airport is not None and not session.lined_up
                and session.phase is not Phase.HOLDING_SHORT):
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
                              or session.departure_intersection))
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
                # told why it is held.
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
                        "faa")
                except Exception:
                    night = False
                if night:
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
                for hit, cross_occupants, cross_finals in                         self._intersecting_operations(airport, runway):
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
            elif wake_wait > 0.0 and not self._runway_blocked(airport, runway):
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
            text = p.cleared_for_takeoff(
                session.aircraft, runway, weather,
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
        session.cleared_takeoff = True
        session.cleared_takeoff_at = time.monotonic()
        session.phase = Phase.TAKEOFF
        session.allow_runway(runway)
        session.note_clearance_wind(weather)
        instruction = session.remember(
            Instruction("takeoff_clearance", station_key(station), text,
                        {"runway": runway,
                         "intersection": (say_words(
                             station.ident,
                             [session.departure_intersection])[0]
                             if session.departure_intersection else "")})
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
            text = f"{held[:-1]}, {landing_traffic(traffic, language)}."
            kind, values = "hold_short", {"hold_short": runway}
            said = "hold_short"
        else:
            text = p.line_up_behind(aircraft, runway,
                                    p.landing_traffic_named(traffic),
                                    station=name, abbreviated=abbreviated)
            session.lined_up = True
            session.lined_up_at = time.monotonic()
            session.allow_runway(runway)
            kind, values = "line_up_and_wait", {"runway": runway}
            said = "line_up_behind"
        decision("takeoff", airport=station.ident, runway=runway, said=said,
                 arrival=session.held_for_landing, arrival_nm=round(miles, 1))
        instruction = session.remember(
            Instruction(kind, station_key(station), text, values))
        return Reply(text, station, instruction=instruction)

