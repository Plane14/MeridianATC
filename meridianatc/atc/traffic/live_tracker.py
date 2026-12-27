from __future__ import annotations

from .. import fleet as fleets
from ._shared import (
    FT_PER_HPA,
    GLIDE_FT_PER_NM,
    LIFTOFF_AFTER_S,
    LINED_UP_DEG,
    LIVE_AHEAD_DEG,
    LIVE_ALIGNED_DEG,
    LIVE_CENTRELINE_M,
    LIVE_FINAL_M,
    LIVE_PARKED_S,
    LIVE_ROLL_MS,
    LIVE_RUNWAY_M,
    LIVE_STAND_M,
    LIVE_TAXI_IN_KT,
    LIVE_TAXIWAY_M,
    M_PER_DEG,
    OBSERVED_CEILING_FT,
    PARKED_RANGE_NM,
    PUSHBACK_DEG,
    PUSHBACK_KT,
    ROLLING_KT,
    RUNWAY_LENGTH_NM,
    SNAP_GROUND_NM,
    STAND_TURN_DEG_S,
    TAXIING_KT,
    Aircraft,
    Flight,
    ParkedObserved,
    UserAircraft,
    _final_offset_nm,
    _on_pavement,
    _squawk,
    by_icao,
    decision,
    every_language,
    haversine_nm,
    livemod,
    math,
    offset_from_track,
    perftable,
    reply_language,
    wake_suffix,
)


class LiveTrackerMixin:
    # -- the live ones on the scenery (atc/live.py) ------------------------

    def _live_pose(self, one, now: float):
        """A live position, put where the simulator's scenery has it.

        The reports are a receiver's, metres off: a departure on its roll
        drawn beside the centreline, a taxiing one on the grass, a parked one
        across two stands, and every one of them at the height of a pressure
        altitude rather than of the simulator's ground. So:

        - on the runway or its final, aligned with it and within 40 m of the
          centreline, it is put on the centreline (the pilot's figure,
          30 Oct 2026);
        - taxiing, on the nearest taxiway, within 40 m;
        - parked, on the stand it is on;
        - on the ground, at the ground's height; in the air, its pressure
          altitude corrected to the field's QNH, never below the field.

        And an arrival taxiing in near a free stand is rolled onto it
        (:meth:`_roll_in`), where it then stays.
        """
        from dataclasses import replace

        if self.ground is not None:
            rolled = self._roll_in(one, now)
            if rolled is not None:
                return rolled
        lat, lon, heading = one.latitude, one.longitude, one.heading
        track = getattr(one, "track", heading)
        speed = one.ground_speed_kt
        snapped = ""
        runway = self._on_a_centreline(lat, lon, heading)
        if runway is None and self.navdb is not None:
            # Not this field's strip: a takeoff or a roll-out at the airport
            # it is actually at is the same straight line, and unsnapped it
            # slides sideways across the grass on every chord between the
            # feed's reports (measured live, 1 Dec 2026: rollout at 100 kt
            # crabbing 30+ degrees off the nose at the next airport over).
            neighbour = self._neighbour_runways(lat, lon)
            if neighbour is not None:
                runway = self._on_a_centreline(
                    lat, lon, heading,
                    thresholds=neighbour[0], surfaces=neighbour[1])
        if runway is not None:
            _, lat, lon, course = runway
            if one.on_ground:
                heading = course
            track = course
            snapped = "runway"
        elif one.on_ground and self.ground is not None and (
                haversine_nm(self.field.latitude, self.field.longitude,
                             lat, lon) <= SNAP_GROUND_NM):
            if one.ground_speed_kt < livemod.MOVING_KT:
                x, z = self.ground.to_xy(lat, lon)
                stand = self.ground.stand_at(x, z)
                if stand is not None:
                    lat, lon = self.ground.to_latlon(stand.x, stand.z)
                    # The nose is swung round to the stand's line no faster
                    # than an aeroplane can pivot: snapped on in one tick it
                    # was a stopped aeroplane rotating ninety degrees in a
                    # frame (measured live, 1 Dec 2026).
                    key = (
                        getattr(one, "hex", "")
                        or str(getattr(one, "object_id", "") or "")
                        or (one.callsign or "").upper()
                    )
                    turned, at = self._stand_turning.get(key, (heading, now))
                    # Clamped as well as positive: parked, gone, and parked
                    # again elsewhere is a fresh swing, not a long pivot.
                    span = min(2.0, max(0.0, now - at))
                    swing = livemod._wrap(stand.heading - turned)
                    step = min(abs(swing), STAND_TURN_DEG_S * span)
                    heading = (turned + math.copysign(step, swing)) % 360.0
                    self._stand_turning[key] = (heading, now)
                    speed = 0.0
                    snapped = "stand"
            else:
                nose = self._pushback_nose_reference(one)
                if nose is not None:
                    heading = nose
                    snapped = "pushback"
                taxiway = self._on_a_taxiway(lat, lon)
                if taxiway is not None:
                    lat, lon = taxiway
                    snapped = snapped or "taxiway"
        elevation = self.field.elevation_ft
        if one.on_ground:
            altitude = elevation
        else:
            altitude = max(elevation, self._qnh_altitude(one.altitude_ft))
        if not one.on_ground and one.hex:
            self._live_flew.add(one.hex)
        self.live_snapped[(one.callsign or "").upper()] = snapped
        return replace(one, latitude=lat, longitude=lon, heading=heading,
                       track=track, ground_speed_kt=speed,
                       altitude_ft=altitude)

    def _pushback_nose_reference(self, one) -> float | None:
        """The stand heading for a slow reverse out of it, else None.

        Surface ADS-B carries a course, not a nose. Directly backwards out
        of a stand at walking speed is a pushback, and the parked line is
        the nose reference the feed does not have.
        """
        ground = getattr(self, "ground", None)
        if ground is None or not getattr(one, "on_ground", False):
            return None
        speed = getattr(one, "ground_speed_kt", 0.0)
        if not TAXIING_KT <= speed < PUSHBACK_KT:
            return None
        if haversine_nm(self.field.latitude, self.field.longitude,
                        one.latitude, one.longitude) > SNAP_GROUND_NM:
            return None
        track = getattr(one, "track", None)
        if track is None:
            return None
        x, z = ground.to_xy(one.latitude, one.longitude)
        stand = ground.stand_at(x, z)
        if stand is None:
            return None
        reverse = (stand.heading + 180.0) % 360.0
        if abs(livemod._wrap(track - reverse)) >= 180.0 - PUSHBACK_DEG:
            return None
        return stand.heading

    def _qnh_altitude(self, pressure_ft: float) -> float:
        """A pressure altitude (1013.25) as the altitude above the sea the
        simulator draws at: about 27 ft a hectopascal near the ground (ISA).
        Above the transition the difference is nobody's business, and it is
        not applied above FL180."""
        weather = self.field.weather
        qnh = getattr(weather, "qnh_hpa", None) if weather is not None else None
        from ...navdata.db import transition_altitude
        ta = float(transition_altitude(self.field.ident) or 18000.0)
        if not qnh or pressure_ft > ta:
            return pressure_ft
        return pressure_ft + (float(qnh) - 1013.25) * FT_PER_HPA

    def _neighbour_runways(self, lat: float, lon: float):
        """(thresholds, surfaces) of the airport nearest this position, in
        the shape the user field keeps them, or None where there is no
        airport with usable runways. Cached on a rough grid: airports do not
        move, and most of a hundred miles is no airport at all -- the lookup
        is asked once a cell, not once an aeroplane a tick."""
        cell = (round(lat, 1), round(lon, 1))
        if cell in self._neighbour_cache:
            return self._neighbour_cache[cell]
        found = None
        airport = self.navdb.nearest_airport(lat, lon, max_nm=4.0)             if hasattr(self.navdb, "nearest_airport") else None
        if airport is not None and airport.ident != self.field.ident:
            thresholds, surfaces = {}, {}
            for rw in self.navdb.runways(airport.ident):
                if rw.closed:
                    continue
                length_nm = (rw.length_ft or 0.0) / 6076.12
                for end, heading, elat, elon in rw.ends():
                    if heading is None or elat is None or elon is None:
                        continue
                    thresholds[end] = (elat, elon, heading)
                    surfaces[end] = (0.0, 0.0, length_nm)
            if thresholds:
                found = (thresholds, surfaces)
        if len(self._neighbour_cache) > 4000:
            self._neighbour_cache.clear()
        self._neighbour_cache[cell] = found
        return found

    def _on_a_centreline(self, lat: float, lon: float, heading: float,
                         thresholds=None, surfaces=None):
        """(runway, lat, lon, course) on the centreline of the runway it is
        lined up with -- on it, or on its final -- when it is within
        LIVE_CENTRELINE_M of it; else None."""
        if thresholds is None:
            thresholds = getattr(self.field, "thresholds", None) or {}
        if surfaces is None:
            surfaces = getattr(self.field, "surfaces", None) or {}
        for runway, (lat0, lon0, course) in thresholds.items():
            if abs(livemod._wrap(heading - course)) > LIVE_ALIGNED_DEG:
                continue
            north = (lat - lat0) * M_PER_DEG
            east = (lon - lon0) * M_PER_DEG * math.cos(math.radians(lat0))
            rad = math.radians(course)
            along = north * math.cos(rad) + east * math.sin(rad)
            across = -north * math.sin(rad) + east * math.cos(rad)
            surface = surfaces.get(runway)
            length_m = (surface[2] * 1852.0 if surface else LIVE_RUNWAY_M)
            if not (-LIVE_FINAL_M <= along <= length_m + 300.0):
                continue
            if abs(across) > LIVE_CENTRELINE_M:
                continue
            north_c, east_c = along * math.cos(rad), along * math.sin(rad)
            return (runway,
                    lat0 + north_c / M_PER_DEG,
                    lon0 + east_c / (M_PER_DEG * math.cos(math.radians(lat0))),
                    course)
        return None

    def _on_a_taxiway(self, lat: float, lon: float):
        """The nearest point of the nearest taxiway, within
        LIVE_TAXIWAY_M; None away from all of them."""
        from ..surface import nearest_taxiway_edge

        layout = self.ground
        x, z = layout.to_xy(lat, lon)
        found = nearest_taxiway_edge(layout, x, z, LIVE_TAXIWAY_M,
                                     skip_zero_length=False)
        if found is None:
            return None
        return layout.to_latlon(found[5], found[6])

    def _roll_in(self, one, now: float):
        """An arrival taxiing in at taxi speed within 150 m of a free stand
        ahead of it is rolled onto the stand at a walking pace and stays
        there (after LocalTC): the real one goes to a gate the scenery may
        not have where it is, and drawn on the grass beside the stand it
        would not be parked anywhere. Let go once the feed has heard it stop
        and then move again -- its next flight -- or after 45 minutes."""
        from dataclasses import replace

        held = self._live_stands.get(one.object_id)
        if held is None:
            if not (one.on_ground and one.hex in self._live_flew
                    and livemod.MOVING_KT <= one.ground_speed_kt
                    <= LIVE_TAXI_IN_KT):
                return None
            stand = self._stand_ahead(one)
            if stand is None:
                return None
            self.live_snapped[(one.callsign or "").upper()] = "rolled in"
            held = self._live_stands[one.object_id] = {
                "stand": stand, "since": now, "at": (one.latitude,
                                                     one.longitude),
                "heading": one.heading, "stopped": False}
            self._live_moving.discard(one.object_id)
            decision("live_traffic", event="rolled onto a stand",
                     callsign=one.callsign, stand=stand.index)
        stand = held["stand"]
        # Heard stopping, then moving again: its next flight. And a real
        # aeroplane that leaves the stand's reach without stopping was
        # never parking here -- it taxied past, or turned away: the drawn
        # copy is let go where it is rather than walked to a stand the
        # real one is not at, which for 45 minutes was the oddity.
        if one.ground_speed_kt < livemod.MOVING_KT:
            held["stopped"] = True
        elif (held["stopped"] or now - held["since"] > LIVE_PARKED_S
                or self._stand_left(held["stand"], one)):
            del self._live_stands[one.object_id]
            self._live_moving.add(one.object_id)
            return None
        layout = self.ground
        target = layout.to_latlon(stand.x, stand.z)
        lat, lon = held["at"]
        x, z = layout.to_xy(lat, lon)
        tx, tz = stand.x, stand.z
        left = math.hypot(tx - x, tz - z)
        step = LIVE_ROLL_MS * max(0.0, now - held.get("moved", now))
        held["moved"] = now
        if left <= step or left < 0.5:
            held["at"] = target
            return replace(one, latitude=target[0], longitude=target[1],
                           heading=stand.heading, track=stand.heading,
                           ground_speed_kt=0.0,
                           altitude_ft=self.field.elevation_ft)
        x += (tx - x) / left * step
        z += (tz - z) / left * step
        held["at"] = layout.to_latlon(x, z)
        heading = math.degrees(math.atan2(tx - x, tz - z)) % 360.0
        return replace(one, latitude=held["at"][0], longitude=held["at"][1],
                       heading=heading, track=heading,
                       ground_speed_kt=LIVE_ROLL_MS / 0.514444,
                       altitude_ft=self.field.elevation_ft)

    def _stand_left(self, stand, one) -> bool:
        """The real aeroplane is outside the stand's capture reach -- gone
        somewhere else rather than parking on it."""
        x, z = self.ground.to_xy(one.latitude, one.longitude)
        return math.hypot(stand.x - x, stand.z - z) > LIVE_STAND_M

    def _stand_ahead(self, one):
        """A free stand within LIVE_STAND_M, ahead of the aeroplane."""
        layout = self.ground
        x, z = layout.to_xy(one.latitude, one.longitude)
        airliner = livemod.category_of(one.callsign or "",
                                       one.type_code or "") != livemod.GA
        taken = {held["stand"].index for held in self._live_stands.values()}
        taken |= {f.stand for f in self.statics if f.stand is not None}
        occupied = [layout.to_xy(lat, lon) for lat, lon in self._parked_seen]
        best, found = LIVE_STAND_M, None
        for stand in layout.stands_for(airliner=airliner):
            if stand.index in taken:
                continue
            distance = math.hypot(stand.x - x, stand.z - z)
            if distance > best:
                continue
            bearing = math.degrees(math.atan2(stand.x - x, stand.z - z))
            if abs(livemod._wrap(bearing - one.heading)) > LIVE_AHEAD_DEG:
                continue
            if any(math.hypot(stand.x - ox, stand.z - oz) < stand.radius
                   for ox, oz in occupied):
                continue
            best, found = distance, stand
        return found

    # How close an observed aeroplane has to be to the pilot's own position
    # to be the pilot. Twenty-five metres: the next stand is forty away.
    USER_IS_HERE_M = 25.0

    def _is_user(self, one) -> bool:
        """Whether an observed aeroplane is the pilot's own.

        The simulator reports the user alongside the AI, and the name it
        reports them under is not always the one the session knows: the
        reader rebuilds a callsign from the airline and flight number, and
        a user aircraft with neither answers with its registration. So the
        pilot is also recognised by where they are, which no name can get
        wrong -- a parked aeroplane twenty-five metres from the pilot's
        reference point, on the ground as they are, is the pilot.
        """
        user = self.user
        if user is None or not user.has_position:
            return False
        if bool(one.on_ground) != bool(user.on_ground):
            return False
        apart_m = haversine_nm(user.latitude, user.longitude,
                               one.latitude, one.longitude) * 1852.0
        return apart_m <= self.USER_IS_HERE_M

    def _note_parked(self, standing, known: dict, now: float) -> None:
        """Keep the parked observed aeroplanes, and when each one stopped.

        One that had a strip a moment ago -- it taxied in and has just
        stopped -- is an arrival and its turnaround starts now; one found
        standing there has been there for some unknown while. An aeroplane
        on a runway is not parked whatever its speed.
        """
        here: dict[int, ParkedObserved] = {}
        for one in standing:
            if self._on_runway(one):
                continue
            kept = self._parked_observed.get(one.object_id)
            if kept is None:
                flight = known.get(one.object_id)
                if flight is not None:
                    # It had a strip. Stopped on a stand it has parked and
                    # the strip is finished; stopped anywhere else it is
                    # holding short, which is the aeroplane the tower is
                    # about to talk to, and it keeps its strip.
                    if not self._parked_for_good(flight, one):
                        continue
                    flight.done = True
                kept = ParkedObserved(
                    object_id=one.object_id,
                    callsign=(one.callsign or "").strip().upper().strip("@")
                             .strip(),
                    registration=getattr(one, "registration", "") or "",
                    type_code=livemod.observed_type(one.type_code),
                    title=getattr(one, "title", "") or "",
                    since=now if flight is not None else 0.0,
                    live=getattr(one, "source", "") == "live",
                    operator=(one.callsign[:3].upper() if livemod.category_of(
                        one.callsign or "", one.type_code or "") in (
                            livemod.AIRLINE, livemod.CARGO) else ""),
                    parked_at=now,
                    category=(getattr(one, "category", "") or
                              livemod.category_of(one.callsign or "",
                                                  one.type_code or "")))
            kept.latitude = one.latitude
            kept.longitude = one.longitude
            kept.heading = one.heading
            kept.altitude_ft = one.altitude_ft
            here[one.object_id] = kept
        # A live one the feed no longer hears is still at its gate: a parked
        # aeroplane's transponder goes off. It stays its 45 minutes, unless
        # the feed hears it moving again (_live_pose lets it go).
        heard = getattr(self, "_live_heard", set())
        for object_id, kept in self._parked_observed.items():
            if (kept.live and object_id not in here
                    and object_id not in heard
                    and object_id not in self._live_moving
                    and now - kept.parked_at < LIVE_PARKED_S):
                here[object_id] = kept
        self._parked_observed = here

    def _parked_for_good(self, flight: Flight, one) -> bool:
        """Whether a worked aeroplane that has stopped has parked.

        With the airport's stands to hand, standing on one is the answer.
        Without them, an arrival that has taxied in and stopped has parked
        and a departure that has stopped is holding somewhere.
        """
        if self.ground is not None:
            x, z = self.ground.to_xy(one.latitude, one.longitude)
            return self.ground.stand_at(x, z) is not None
        return flight.phase in ("taxi_in", "landed")

    @property
    def parked_observed(self) -> list[ParkedObserved]:
        """Somebody else's aeroplanes standing on this airport."""
        return list(self._parked_observed.values())

    def _works_here(self, one, known: bool = False) -> bool:
        """Whether an observed aeroplane is this airport's business.

        Three ways of not being. A busy region has hundreds of aircraft in it
        and almost all of them are somewhere else. The few that are overhead
        are at thirty thousand feet on their way past. And a big field under
        FSLTL has a hundred aeroplanes parked on it, which are not on anybody's
        frequency -- putting those on strips would sequence the user behind
        sixty aircraft that are not going anywhere.

        ``known`` is whether it already has a strip. One that has been worked
        keeps its strip when it stops, because an aeroplane holding short with
        the brakes on is exactly the aeroplane the tower is about to talk to.
        """
        if not getattr(one, "positioned", False):
            return False
        if getattr(one, "source", "") == "live":
            emitter = str(getattr(one, "adsb_category", "") or "").upper()
            type_code = str(getattr(one, "type_code", "") or "").upper()
            if emitter.startswith("C") or type_code == "GND":
                # ADS-B surface emitters are airport vehicles and fixed
                # ground equipment, not aircraft: Salzburg's service
                # trucks squawk type GND with registration GND and were
                # being given strips, spoken to, and treated as taxiing
                # aeroplanes in the user's way. They may matter as ground
                # clutter one day, but they are never flights.
                return False
        if not self.field.latitude and not self.field.longitude:
            return False
        distance = haversine_nm(self.field.latitude, self.field.longitude,
                                one.latitude, one.longitude)
        if distance > self.observed_nm:
            return False
        if not one.on_ground:
            height = one.altitude_ft - self.field.elevation_ft
            if getattr(one, "source", "") == "live"                     and distance > 20.0 and height < 1500.0                     and str(getattr(one, "destination", "") or "").upper()                     != self.field.ident:
                # The feed hears the neighbouring fields as well as this
                # one. Low and far away is traffic at its own airport unless
                # the route says it is really coming here.
                return False
            return height <= OBSERVED_CEILING_FT
        if ((not known and distance > PARKED_RANGE_NM)
                or (known and getattr(one, "source", "") == "live"
                    and distance > PARKED_RANGE_NM
                    and not self._on_runway(one))):
            # Moving on the ground this far out is taxiing at the next
            # airport, not on this one's taxiways -- even if the flight
            # earned a strip while airborne nearby.
            return False
        return (known or one.ground_speed_kt >= TAXIING_KT
                or self._on_runway(one))

    def _observed_flight(self, one) -> Flight | None:
        """A strip for an aeroplane that has just come into view.

        The callsign is whatever the simulator calls it, which for FSLTL is
        the real flight's: that is the whole point, and it is why the operator
        and the language fall out of the same tables the invented traffic uses.
        An aeroplane with no callsign at all is skipped rather than given an
        invented one -- there is nothing to call it, and "unknown traffic" on
        a strip is worse than an aeroplane that is only on the map.
        """
        written = (one.callsign or "").strip().upper()
        if not written:
            return None
        type_code = livemod.observed_type(one.type_code)
        adsb_category = str(getattr(one, "adsb_category", "") or "")
        title = str(getattr(one, "title", "") or "")
        airframe_kind = livemod.type_kind(type_code, adsb_category, title)
        operator = by_icao(written[:3]) if (
            len(written) > 3 and written[:3].isalpha()
            and written[3].isdigit()) else None
        language = (operator.speaks_at(self.field.ident) if operator
                    else reply_language(self.field.ident, "en"))
        dialect = self.profile.dialect_for(self.field.ident)
        forms = every_language(written, type_code, dialect=dialect)
        aircraft = Aircraft(forms["en"], type_code, wake_suffix(type_code),
                            callsigns=forms,
                            wake_every=(dialect == "faa"))
        # Reserved, so the invented traffic never hands the same number to a
        # second aeroplane while this one is on the field.
        self._used_callsigns.add(written)
        source = getattr(one, "source", "") or "simulator"
        category = (getattr(one, "category", "")
                    or livemod.category_of(
                        written, type_code, adsb_category=adsb_category,
                        operator=operator))
        ifr = self._observed_ifr(one, written, type_code, operator, category,
                                 airframe_kind)
        final = self._final_for(one)
        runway = (final[1] if final else self._pick_runway(
            arriving=not one.on_ground, type_code=type_code))
        flight = Flight(
            written=written, type_code=type_code, aircraft=aircraft,
            language=language, operator=operator, arriving=not one.on_ground,
            ifr=ifr, observed=True, observed_id=one.object_id,
            runway=runway,
            phase="taxi" if one.on_ground else "inbound", step=0,
            source=source, category=category,
            origin=getattr(one, "origin", "") or "",
            destination=getattr(one, "destination", "") or "",
            hex=getattr(one, "hex", "") or "",
            registration=getattr(one, "registration", "") or "",
            squawk=_squawk(getattr(one, "squawk", "")),
        )
        flight.airframe_kind = airframe_kind
        # VFR needs no IFR clearance; the observed-traffic radio script uses
        # this latch to skip a Delivery clearance exchange.
        flight.cleared = not ifr
        return flight

    def _observed_ifr(self, one, written: str, type_code: str,
                      operator, category: str, airframe_kind: str) -> bool:
        """Whether an observed aeroplane is flying under IFR.

        A Cessna or a Robinson is not filed IFR because the receiver heard
        it: airline and cargo flights are IFR, as are jets and business
        aircraft; light singles/twins, rotorcraft, gliders and balloons are
        VFR unless an operator or route says otherwise. Getting this wrong
        put GA aeroplanes on airliner stands and through IFR clearances and
        missed approaches.
        """
        if airframe_kind in ("rotorcraft", "glider", "balloon", "airship"):
            return False
        if category in (livemod.AIRLINE, livemod.CARGO):
            return True
        if operator is not None:
            return True
        if (type_code or "").upper() in fleets.BUSINESS:
            return True
        origin = str(getattr(one, "origin", "") or "").strip().upper()
        destination = str(getattr(one, "destination", "") or "").strip().upper()
        light = set(fleets.SINGLES + fleets.EUROPE_SINGLES + fleets.TWINS
                    + fleets.ROTORCRAFT)
        if type_code in light:
            return False
        try:
            from .. import aircraft_class
            description = aircraft_class.DOC_8643.get(type_code, "")
        except Exception:
            description = ""
        if description:
            # Piston singles/twins and unpowered types are the GA default;
            # transport jets and turboprops are IFR unless a light type is
            # already excluded above.
            return description[-1:] not in ("P", "-")
        if not type_code:
            return bool(origin and destination
                        and origin != destination)
        return True

    def _read_observed(self, flight: Flight, one, now: float) -> None:
        """Put what the simulator says onto the strip, and work out the phase."""
        flight.latitude = one.latitude
        flight.longitude = one.longitude
        flight.altitude_ft = one.altitude_ft
        # MSFS PLANE HEADING DEGREES TRUE, ADS-B track, and X-Plane TCAS psi
        # are already true headings. Only convert explicitly magnetic inputs.
        try:
            heading = float(one.heading or 0.0)
            if getattr(one, "heading_is_true", True) is False:
                from ...navdata.magvar import to_true, variation
                heading = to_true(heading, variation(one.latitude, one.longitude))
            flight.heading = heading
        except (TypeError, ValueError):
            flight.heading = one.heading
        flight.ground_speed_kt = one.ground_speed_kt
        flight.vertical_rate_fpm = one.vertical_speed_fpm
        flight.track = getattr(one, "track", flight.heading)
        flight.on_ground = one.on_ground
        origin = str(getattr(one, "origin", "") or "").strip().upper()
        destination = str(getattr(one, "destination", "") or "").strip().upper()
        if origin:
            flight.origin = origin
        if destination:
            flight.destination = destination
        self._blend_readback(flight, now)

        to_run = self._final_distance(one)
        flight.distance_nm = to_run if to_run is not None else haversine_nm(
            self.field.latitude, self.field.longitude,
            one.latitude, one.longitude)

        # A live one is drawn 30 s behind the feed; what it is doing is read
        # off where the real one is now (its lead), so each thing it does is
        # said before it is seen to do it -- a takeoff clearance half a
        # minute before the roll. Held by our tower, it is doing nothing.
        lead = getattr(one, "lead", None) or one
        flight.lead_at = (lead.latitude, lead.longitude)
        flight.lead_pose = lead if lead is not one else None
        lead_to_run = to_run if lead is one else self._final_distance(lead)
        flight.lead_distance_nm = (lead_to_run if lead_to_run is not None
                                   else flight.distance_nm)
        was = flight.phase
        if flight.live_held:
            return
        flight.phase = self._observed_phase(flight, lead, lead_to_run, now)
        flight.arriving = flight.phase in ("inbound", "final")
        if flight.phase != was:
            ground_dwell = (
                was in ("taxi", "holding")
                and flight.phase in ("taxi", "holding")
                and (flight.step > 0
                     or (now - getattr(flight, "taxi_spoken_at", 0.0)) < 90.0)
            )
            if not ground_dwell:
                # A phase change is the only thing worth saying anything about, and
                # it is checked on the next pass rather than here so that the words
                # are composed on the situation loop like everybody else's.
                flight.step = 0
                flight.next_at = now
        if one.on_ground and (under := self._runway_under(one)) and (
                flight.phase in ("takeoff", "final", "landed")
                or self._lined_up(one)):
            # The strip the aeroplane is actually on, not the one its strip
            # happened to be filed under: on a mixed-ops field the two are
            # not the same, and a booking on the wrong runway protects
            # nobody on the right one.
            self._hold_runway(under, now, 8.0)

    def _observed_phase(self, flight: Flight, one, to_run,
                        now: float | None = None) -> str:
        """What an observed aeroplane is doing, from what it is doing.

        There is no plan to read and no instruction it was given, so this is
        entirely geometry and speed. It is deliberately coarse: the phase is
        used for the strip, for the frequency an aeroplane is worked on, and
        for the landing sequence, and none of those needs to know the
        difference between a base leg and a long final.

        A grounded aeroplane is read from the pavement and its motion, not
        from the phase it happened to arrive in: an arrival can roll out,
        taxi in, line up again, and take off, and a touch-and-go is all of
        those within a few seconds.
        """
        prior = flight.phase
        gs = float(getattr(one, "ground_speed_kt", 0.0) or 0.0)
        previous_gs = getattr(flight, "_obs_prev_gs", None)
        previous_at = getattr(flight, "_obs_prev_t", None)
        accel = 0.0
        if (now is not None and previous_gs is not None
                and previous_at is not None and now > previous_at):
            accel = (gs - previous_gs) / max(now - previous_at, 1e-6)
        rising = (previous_gs is not None and gs > previous_gs + 0.5)
        falling = (previous_gs is not None and gs < previous_gs - 0.5)
        accelerating = accel >= 0.6 or (now is None and rising)
        decelerating = accel <= -0.5 or (now is None and falling)
        if now is not None:
            flight._obs_prev_gs = gs
            flight._obs_prev_t = now
        else:
            flight._obs_prev_gs = gs

        ident = (getattr(self.field, "ident", "") or "").upper()
        destination = (getattr(flight, "destination", "") or "").upper()
        origin = (getattr(flight, "origin", "") or "").upper()
        foreign_transit = (destination not in ("", ident)
                           and origin != ident)
        if foreign_transit:
            # A Porto arrival low over Vigo is descending -- or even
            # climbing through or flagged on_ground -- but it is not
            # inbound to or taxiing at Vigo. The feed's filed route
            # outranks both the shape of the pass and a ground flag
            # from another airport or a low pass.
            flight._obs_inbound_roll = False
            return "overflight"

        if one.on_ground:
            on_runway = self._on_runway(one)
            lined_up = self._lined_up(one)
            arrival_roll = (
                prior in ("inbound", "joining", "final",
                          "landed", "taxi_in")
                or (prior == "holding"
                    and bool(getattr(flight, "_obs_inbound_roll", False)))
            )
            if on_runway:
                if gs >= ROLLING_KT:
                    if prior == "final":
                        flight._obs_inbound_roll = True
                        return "landed"
                    if arrival_roll:
                        # Still the landing roll unless it is accelerating
                        # back up -- a touch-and-go or a re-departure.
                        if accelerating:
                            flight._obs_inbound_roll = False
                            return "takeoff"
                        flight._obs_inbound_roll = True
                        return "landed"
                    flight._obs_inbound_roll = False
                    return "takeoff"
                # Slow on the runway: lined up for departure, or still
                # rolling out / taxiing in.
                if lined_up and prior in ("taxi", "holding", "lineup",
                                          "pushback", "ready"):
                    flight._obs_inbound_roll = False
                    return "lineup"
                if (lined_up and prior == "taxi_in"
                        and not decelerating):
                    flight._obs_inbound_roll = False
                    return "lineup"
                if (lined_up and prior == "landed" and accelerating):
                    flight._obs_inbound_roll = False
                    return "lineup"
                if arrival_roll:
                    flight._obs_inbound_roll = True
                    return "taxi_in"
                nose = self._pushback_nose_reference(one)
                if nose is not None:
                    track = getattr(one, "track", None)
                    if (track is not None
                            and prior in ("holding", "pushback", "taxi")
                            and TAXIING_KT <= gs < PUSHBACK_KT
                            and abs((track - nose + 540.0) % 360.0 - 180.0)
                            > PUSHBACK_DEG):
                        flight._obs_inbound_roll = False
                        return "pushback"
                if gs >= TAXIING_KT:
                    return "taxi"
                return "holding"
            # Off the runway.
            if lined_up and prior in ("taxi", "holding", "lineup",
                                      "pushback", "ready"):
                flight._obs_inbound_roll = False
                return "lineup"
            if lined_up and arrival_roll and accelerating:
                flight._obs_inbound_roll = False
                return "lineup"
            track = getattr(one, "track", None)
            nose = self._pushback_nose_reference(one)
            if nose is None:
                nose = one.heading
            if (track is not None
                    and prior in ("holding", "pushback", "taxi")
                    and TAXIING_KT <= gs < PUSHBACK_KT
                    and abs((track - nose + 540.0) % 360.0 - 180.0)
                    > PUSHBACK_DEG):
                # Moving tail first off a stand: being pushed back.
                flight._obs_inbound_roll = False
                return "pushback"
            if gs >= TAXIING_KT:
                if arrival_roll and prior != "final":
                    flight._obs_inbound_roll = True
                    return "taxi_in"
                return "taxi"
            return "holding"
        if to_run is not None and to_run <= 12.0:
            return "final"
        climbing = one.vertical_speed_fpm > 300.0
        if climbing and prior in ("takeoff", "departed", "taxi", "holding",
                                  "lineup", "landed", "taxi_in", "pushback"):
            # A liftoff or touch-and-go clears the arrival status: it is
            # climbing away, not still coming in.
            flight._obs_inbound_roll = False
            return "departed"
        if prior in ("takeoff", "departed", "landed", "taxi_in") \
                and one.vertical_speed_fpm > -300.0 and to_run is None:
            # Hysteresis for departing traffic levelling briefly during
            # step-climb, and an aircraft just off the ground after a
            # touch-and-go before it has built its climb rate.
            flight._obs_inbound_roll = False
            return "departed"
        if not climbing and to_run is None \
                and prior not in ("inbound", "final") \
                and flight.distance_nm > 15.0 \
                and destination != ident:
            return "overflight"
        return "inbound"

    def _final_for(self, one):
        """``(distance to run, runway)`` on the final it is on, or None.

        A big field lands two strips at once, so the check runs over every
        arrival end in use and the answer is the one the aeroplane is most
        squarely behind -- the parallel three hundred metres off is a
        different approach, not this one's.
        """
        if one.on_ground:
            return None
        names = getattr(self.field, "arrival_runways", None) \
            or [self.field.arrival_runway or self.field.departure_runway]
        best = None
        for name in names:
            end = self._threshold(name)
            if end is None:
                continue
            found = _final_offset_nm(
                one.latitude, one.longitude, one.heading, end,
                limit_nm=14.0, half_width_nm=1.2)
            if found is None:
                continue
            to_run, across = found
            # Lateral alignment alone is not a final. ADS-B transits cross
            # extended centrelines all the time, and at Bitburg several low
            # en-route aeroplanes were otherwise indistinguishable from a
            # runway-23 arrival. The descent profile is the other half of
            # the shape: generous enough for a non-precision or visual
            # join, strict enough that a thousands-of-feet-high transit is
            # not sequenced as landing traffic.
            expected_ft = (float(getattr(self.field, "elevation_ft", 0.0)
                                 or 0.0)
                           + 50.0 + to_run * GLIDE_FT_PER_NM)
            tolerance_ft = max(600.0, to_run * 150.0)
            if abs(float(getattr(one, "altitude_ft", 0.0) or 0.0)
                   - expected_ft) > tolerance_ft:
                continue
            if best is None or abs(across) < best[0]:
                best = (abs(across), to_run, name)
        return None if best is None else (best[1], best[2])

    def _final_distance(self, one) -> float | None:
        """How far an observed aeroplane has to run, if it is on final.

        The same test the user gets: lined up with a landing runway to
        within thirty degrees, inside the centreline, and closing. Anything
        else is an aeroplane near the airport rather than one landing at it.
        """
        found = self._final_for(one)
        return found[0] if found is not None else None

    def _lined_up(self, one) -> bool:
        """Whether an observed aeroplane is sitting on the runway, ready to go.

        The occupancy test used to read the phase, and the phase of a stopped
        aeroplane is "holding" whether it is holding at the point or holding
        on the pavement. So an airliner lined up and waiting was not counted,
        and the user was cleared for takeoff onto a runway with somebody
        already on it -- which is what "it ignores the traffic" looks like
        from the flight deck.

        Alignment is the discriminator, the same one the surface watch uses on
        the user: an aeroplane holding short is pointing across the runway and
        one lined up is pointing along it.
        """
        if not getattr(one, "on_ground", False):
            return False
        heading = getattr(one, "heading", None)
        if heading is None:
            return False
        for name in getattr(self.field, "thresholds", None) or {}:
            end = self._threshold(name)
            if end is None:
                continue
            if not _on_pavement(one.latitude, one.longitude, end):
                continue
            apart = abs(((float(heading) - end[2]) + 180.0) % 360.0 - 180.0)
            if apart <= LINED_UP_DEG:
                return True
        return False

    def _runway_under(self, one) -> str:
        """The runway an observed aeroplane is on, or "".

        Every published end is tried, not just the ones in use: what the
        feed actually put there is the truth to book occupancy against,
        and an aeroplane on a strip our configuration did not pick is
        still an aeroplane on a strip.
        """
        for name in getattr(self.field, "thresholds", None) or {}:
            end = self._threshold(name)
            if end is None:
                continue
            if _on_pavement(one.latitude, one.longitude, end):
                return name
        return ""

    def _on_runway(self, one) -> bool:
        """Whether an observed aeroplane is on any runway."""
        return bool(self._runway_under(one))

    def _on_the_strip(self, one):
        """(runway, lat, lon, along_nm, length_nm) when it is on a
        runway's centreline and on the pavement; else None.

        Where :meth:`_on_runway` is deliberately generous -- an aeroplane
        on a strip our configuration did not pick is still an aeroplane on
        a strip -- adopting is the narrower question: ours is drawn on the
        centreline and rolled down it, so a read off the edge is not an
        aeroplane to adopt on it.
        """
        if not one.on_ground or one.heading is None:
            return None
        centreline = self._on_a_centreline(
            one.latitude, one.longitude, one.heading)
        if centreline is None:
            return None
        name, lat, lon, _course = centreline
        end = self._threshold(name)
        if end is None:
            return None
        along, _across = offset_from_track(
            lat, lon, end[0], end[1], end[2])
        surface = (getattr(self.field, "surfaces", None) or {}).get(name)
        length_nm = surface[2] if surface else RUNWAY_LENGTH_NM
        if not (0.0 <= along <= length_nm):
            return None
        return name, lat, lon, along, length_nm

    def _room_to_roll(self, one, flight: Flight, ahead_nm: float) -> bool:
        """Whether the runway left ahead of it can still take the roll.

        From its own speed to rotation at the type's takeoff push, plus
        the beat the wheels stay on the ground after the nose comes up --
        the same figures the model rolls with, so a strip too short for
        the one is too short for the other.
        """
        performance = perftable.traffic_performance(
            flight.type_code,
            light=livemod.flight_category(flight) == livemod.GA)
        rotate = performance.rotate_kt or 120.0
        accel = performance.takeoff_kt_s or 3.0
        gs = min(max(0.0, one.ground_speed_kt or 0.0), rotate)
        t_s = (rotate - gs) / accel
        roll_nm = (gs * t_s + 0.5 * accel * t_s * t_s
                   + rotate * LIFTOFF_AFTER_S) / 3600.0
        return roll_nm <= ahead_nm


    def _live_arriving(self, flight: Flight, one) -> bool | None:
        """Whether a live aeroplane is this field's arrival or its
        departure: the route the feed looked up first, what it is doing
        second. None airborne and just passing -- an overflight is not
        adopted, however near it comes."""
        ident = self.field.ident
        distance_nm = haversine_nm(self.field.latitude, self.field.longitude,
                                   one.latitude, one.longitude)
        past_keeping = (one.altitude_ft
                        > self.field.elevation_ft + self.OUT_OF_SIGHT_FT
                        or distance_nm > self.radius_nm)
        if (flight.origin or "").upper() == ident:
            # A filed departure is ours only while there is still something
            # to work. Already above or beyond the hand-back boundary it is
            # the feed's: adopting it there produced a strip for a few
            # seconds and then handed it straight back.
            return None if past_keeping else False
        if (flight.destination or "").upper() == ident:
            return True
        if flight.destination:
            # Bound for somewhere the feed knows: a transit whose
            # descent happens to read like this final is still the
            # other field's arrival -- the route outranks the
            # coincidence of shape, or every Porto approach over Vigo
            # would be worked to a ramp it never filed for. The wheels'
            # word is no stronger: the feed calls a low pass on_ground
            # often enough that the same transit, hex already seen
            # flying, was taxied to a ramp at a field it overflew.
            return None
        if one.on_ground:
            # On the ground past the field's own ground, it is at another
            # airport whatever it flew here for: a strip adopted there is
            # taxied to a ramp it is nowhere near, along taxiways of a
            # field it cannot see (measured live, 1 Dec 2026: an arrival
            # touching down at Teterboro was adopted as this field's and
            # driven towards Kennedy's stands, 18 nm off).
            if distance_nm > PARKED_RANGE_NM:
                return None
            # Taxiing in or taxiing out: the one it flew here for first.
            return one.hex in self._live_flew
        if self._final_distance(one) is not None:
            return True                     # lined up and closing
        if past_keeping:
            # Already past where a worked departure is kept: adopted
            # anyway, it would be handed straight back at its next
            # word -- nobody's to fly it.
            return None
        if (one.vertical_speed_fpm > 300.0
                and flight.phase in ("taxi", "holding", "lineup",
                                     "takeoff", "departed")):
            return False                    # climbing out of the field
        return None

    def _adopt_live(self, flight: Flight, one, now: float) -> bool:
        """Take a live aeroplane off the feed and fly it like an invented
        one (traffic.live.managed).

        The callsign, type, route and where it is are the real flight's;
        what it does from here is the tower's to say. The feed's copy of it
        is suppressed the way a sent-around one's is (``_taken_over``), and
        handed back when ours is parked and the real one is heard again
        (:meth:`_rejoin_the_feed`).

        False for the ones that are nobody's to fly from here: a parked
        aeroplane (adopted when the real one starts moving), an overflight
        just passing, anything on the ground at a field whose taxiways
        the simulator has not given -- with no layout a mid-taxi adoption
        would have nowhere to drive it -- and one already flown once.
        """
        if one.object_id in self._adopted_live:
            # Adopted once is the feed's for the rest of the session.
            # Handed back, its strip is read off the feed like any
            # observed one's; adopted again it would be worked and
            # handed off a second time, and a third, for as long as the
            # real aeroplane stays in reach.
            return False
        airframe_kind = getattr(flight, "airframe_kind", "") or \
            livemod.type_kind(
                flight.type_code, str(getattr(one, "adsb_category", "") or ""),
                str(getattr(one, "title", "") or ""))
        if airframe_kind in ("rotorcraft", "glider", "balloon", "airship"):
            # The managed traffic model is a fixed-wing one (runway roll,
            # three-degree approach, circuit). Rotorcraft, gliders and
            # balloons stay read from the feed rather than flown through it.
            return False
        arriving = self._live_arriving(flight, one)
        if arriving is None:
            return False
        strip = self._on_the_strip(one)
        layout = self.ground
        stand = None
        taxi = None
        if one.on_ground and strip is None:
            if self._on_runway(one):
                # On the runway's wide box but not on a centreline:
                # crossing the strip, or far enough to its side that
                # what it is really on -- a parallel taxiway -- this
                # read cannot tell apart. Nobody's to fly it from here;
                # the feed's own drawing stays, where an adopted one
                # rolled the runway's heading off whatever it was on.
                return False
            if layout is None:
                return False
            x, z = layout.to_xy(one.latitude, one.longitude)
            stand = layout.stand_at(x, z)
            if one.ground_speed_kt < TAXIING_KT:
                # Standing still is nobody's to fly: parked on a stand or
                # stopped in a queue, it is adopted when the real one
                # moves. Adopted while parked, an arrival that had
                # already reached its stand was taxied on to a different
                # one, and a dormant aeroplane departed and re-adopted
                # every time ours finished -- the same real callsign
                # forever leaving.
                return False
            if arriving:
                stand = self._free_stand(
                    airliner=flight.operator is not None or flight.ifr,
                    gate=self._wants_gate(flight), flight=flight)
                taxi = stand is not None and layout.to_stand(
                    x, z, stand,
                    closed=self._closed_runway_edges(
                        flight.runway or self.field.arrival_runway))
                if not taxi:
                    return False            # nowhere to send it
        if (strip is not None and not arriving
                and not self._room_to_roll(one, flight,
                                           strip[4] - strip[3])):
            # This far down the strip the real one was taxiing it or
            # already most of the way down its roll: adopted anyway,
            # ours runs the whole roll off what is left and out over
            # the far end, where the feed's picture of it stays right.
            return False
        # Committed. Ours now, the feed's copy suppressed.
        self._taken_over.add(flight.observed_id)
        self._adopted_live.add(flight.observed_id)
        self._flown_for[flight.observed_id] = flight
        self._live_stands.pop(flight.observed_id, None)
        self._release_held(flight)
        flight.observed = False
        flight.step = 0
        flight.next_at = now + 1.0
        flight.commands.clear()
        flight.doing = None
        flight.lead_at = None
        flight.lead_distance_nm = 0.0
        flight.lead_pose = None
        flight.live_held = ""
        # A VFR flight has no IFR clearance to collect on Delivery; mark
        # that leg of the radio done so the observed-traffic script never
        # asks a Cessna for an airways clearance.
        flight.cleared = not flight.ifr
        flight.performance = perftable.traffic_performance(
            flight.type_code,
            light=livemod.flight_category(flight) == livemod.GA)
        flight.latitude = one.latitude
        flight.longitude = one.longitude
        flight.heading = one.heading
        observed_track = getattr(one, "track", None)
        if observed_track is None:
            observed_track = one.heading
        flight.track = observed_track
        flight.altitude_ft = one.altitude_ft
        flight.ground_speed_kt = one.ground_speed_kt
        weather = getattr(self.field, "weather", None)
        wind_deg = float(getattr(weather, "wind_dir", 0.0) or 0.0)
        wind_kt = float(getattr(weather, "wind_kt", 0.0) or 0.0)
        flight.wind_deg = wind_deg
        flight.wind_kt = wind_kt
        if not one.on_ground:
            from ..flying import heading_and_airspeed_from_ground
            flight.heading, flight.air_speed_kt = \
                heading_and_airspeed_from_ground(
                    one.ground_speed_kt, float(observed_track or 0.0),
                    wind_deg, wind_kt)
        else:
            flight.air_speed_kt = one.ground_speed_kt
        flight.vertical_rate_fpm = one.vertical_speed_fpm
        flight.arriving = arriving
        final = self._final_for(one) if arriving and not one.on_ground \
            else None
        flight.runway = (final[1] if final
                         else self._pick_runway(arriving, flight.type_code))
        if not one.on_ground:
            flight.airborne_model = True
            flight.on_ground = False
            if arriving:
                to_run = self._final_distance(one)
                end = self._threshold(flight.runway)
                flight.distance_nm = (
                    to_run if to_run is not None
                    else haversine_nm(flight.latitude, flight.longitude,
                                      end[0], end[1]) if end else 0.0)
                flight.phase = "final" if to_run is not None else "inbound"
            else:
                flight.phase = "departed"
                flight.live_airborne = True
                flight.distance_nm = haversine_nm(
                    self.field.latitude, self.field.longitude,
                    flight.latitude, flight.longitude)
        elif strip is not None:
            runway, lat, lon, _along, _length = strip
            # The strip it is actually on, not the one the
            # configuration picked -- and on its centreline, the way
            # _live_pose draws it, rather than at the receiver's
            # hundred-foot read off to the side.
            flight.runway = runway
            flight.latitude, flight.longitude = lat, lon
            flight.airborne_model = True
            flight.on_ground = True
            if arriving:
                flight.phase = "landed"
            else:
                flight.phase = ("takeoff" if one.ground_speed_kt
                                >= ROLLING_KT else "lineup")
        else:
            flight.on_layout = True
            if arriving:
                flight.stand = stand.index if stand is not None else None
                flight.planned_stand = None
                flight.taxi = taxi
                flight.phase = "taxi_in"
            else:
                flight.stand = stand.index if stand is not None else None
                flight.phase = "taxi"
        if not arriving and not flight.destination:
            if flight.ifr:
                flight.destination, flight.destination_icao = self._route_end(
                    flight.operator, flight.type_code,
                    getattr(flight.performance, "range_nm", 0.0) or 0.0)
            else:
                flight.destination = (self._nearby_field()
                                      or self._elsewhere())
        decision("live_traffic", event="adopted", callsign=flight.written,
                 phase=flight.phase,
                 arriving=flight.arriving,
                 why="traffic.live.managed")
        return True

    # Seconds taken to ease a managed aeroplane back onto the feed's
    # position: long enough not to teleport, short enough not to fly a
    # stale compromise around the circuit.
    FEED_BLEND_S = 5.0

    def _blend_readback(self, flight: Flight, now: float) -> None:
        """Ease the pose just read onto the one the model last flew."""
        start = getattr(flight, "_feed_blend_at", 0.0)
        end = getattr(flight, "_feed_blend_until", 0.0)
        origin = getattr(flight, "_feed_blend_from", None)
        if origin is None:
            return
        if now >= end or end <= start:
            flight._feed_blend_from = None
            return
        share = max(0.0, min(1.0, (now - start) / (end - start)))
        share = share * share * (3.0 - 2.0 * share)
        lat0, lon0, alt0, hdg0, gs0, vs0, track0 = origin
        keep = 1.0 - share
        flight.latitude = lat0 * keep + flight.latitude * share
        flight.longitude = lon0 * keep + flight.longitude * share
        flight.altitude_ft = alt0 * keep + flight.altitude_ft * share
        turn = (flight.heading - hdg0 + 540.0) % 360.0 - 180.0
        flight.heading = (hdg0 + turn * share) % 360.0
        swing = (flight.track - track0 + 540.0) % 360.0 - 180.0
        flight.track = (track0 + swing * share) % 360.0
        flight.ground_speed_kt = (gs0 * keep
                                  + flight.ground_speed_kt * share)
        flight.vertical_rate_fpm = (vs0 * keep
                                    + flight.vertical_rate_fpm * share)

    def _unadopt(self, flight: Flight, now: float,
                 why: str = "traffic.live.managed off") -> None:
        """Hand an adopted live aeroplane back to the feed: the managed
        switch gone off, or ours flown out of sight, it is read rather
        than flown again, and drawn wherever the real one now is -- the
        same snap a fed one takes when it first appears."""
        object_id = flight.observed_id
        self._taken_over.discard(object_id)
        self._flown_for.pop(object_id, None)
        self._parked_since.pop(object_id, None)
        self._live_stands.pop(object_id, None)
        self._release_all(flight)
        flight.observed = True
        flight._feed_blend_at = now
        flight._feed_blend_until = now + self.FEED_BLEND_S
        flight._feed_blend_from = (
            flight.latitude, flight.longitude, flight.altitude_ft,
            flight.heading, flight.ground_speed_kt,
            flight.vertical_rate_fpm,
            getattr(flight, "track", flight.heading))
        flight.airborne_model = False
        flight.on_layout = False
        flight.taxi = None
        flight.line_up = None
        flight.planned = None
        flight.stand = None
        flight.commands.clear()
        flight.doing = None
        flight.assigned_heading = None
        flight.assigned_altitude_ft = None
        flight.assigned_speed_kt = None
        flight.target.clear()
        flight.extending = False
        flight.live_airborne = False
        flight.held_since = 0.0
        flight.step = 0
        flight.next_at = 0.0
        # Nothing we said to it is still its to answer: the exchanges half
        # queued go with the strip, not onto the frequency.
        self.pending = [c for c in self.pending if c.flight is not flight]
        if flight.static:
            # A parked one becomes somebody else's parked one again: the
            # feed's copy of the real aeroplane stands there instead.
            flight.static = False
            flight.done = True
            if flight in self.statics:
                self.statics.remove(flight)
        decision("live_traffic", event="back to the feed",
                 callsign=flight.written, why=why)

    def set_user(self, user: UserAircraft | None) -> None:
        """Tell the traffic where the person flying actually is.

        Without this the AI works a field with one aeroplane missing from it:
        the one that matters. With it, the runway the user is sitting on is an
        occupied runway, and an aeroplane on short final behind them is sent
        around by a controller that can see both.
        """
        self.user = user

