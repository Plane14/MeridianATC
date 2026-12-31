from __future__ import annotations

from ..atc.session import SETTLING_TOUCH_S, clear_going_around, mark_going_around
from ..sim.state import combustion
from ._shared import (
    AircraftState,
    FlightSession,
    Phase,
    UserAircraft,
    as_written,
    capabilities,
    decision,
    haversine_nm,
    log,
    normalize_runway,
    replace,
    threading,
    time,
)


class GroundServiceMixin:
    def ground_layout(self, ident: str):
        """This airport's stands and taxiways, if the simulator has given
        them; asked for in the background if it has not yet."""
        ident = (ident or "").upper()
        layout = self._ground_ready.get(ident)
        if layout is None:
            self._ask_for_ground(ident)
        return layout

    # A real layout read takes seconds. Past this, the worker is wedged
    # (classically a no-simulator harness waiting on a facility API that
    # will never answer), and the taxi logic must treat the layout as
    # unavailable rather than hold the aeroplane on the stand for ever.
    GROUND_READ_TIMEOUT_S = 120.0

    def ground_pending(self, ident: str) -> bool:
        """Whether this airport's taxiways are still being read -- an
        answer that is coming, told apart from one that never did: the
        airport was asked recently, is not yet read, and its read did not fail."""
        ident = (ident or "").upper()
        asked_at = getattr(self, "_ground_asked_at", {}).get(ident)
        recent = asked_at is None \
            or time.monotonic() - asked_at < self.GROUND_READ_TIMEOUT_S
        return (ident in self._ground_asked
                and ident not in self._ground_ready
                and ident not in self._ground_dead
                and recent)

    # How close to the destination a layout is asked for whatever the phase
    # says. The read takes seconds on a worker; at 250 knots sixty miles is a
    # quarter of an hour, and a pilot who never called for descent is still
    # descending.
    LAYOUT_AHEAD_NM = 60.0

    def follow_ground_layouts(self, state: AircraftState,
                              session: FlightSession) -> None:
        """Ask for the taxiways the pilot is going to be taxied on.

        The traffic asks only for the field it is working, and only when it
        is switched on, which left the pilot's own departure field unread
        with the traffic off. So: the field the aeroplane is on the ground
        at, as soon as it is there, and the destination during the descent,
        well before the taxi in is asked for -- the read is asynchronous and
        the controller never waits for it.
        """
        if not state.has_position:
            return
        if state.on_ground:
            here = self.navdb.home_airport(state.latitude, state.longitude)
            if here is not None:
                self._ask_for_ground(here.ident)
            return
        destination = session.destination
        if destination is None:
            return
        descending = session.phase in (Phase.DESCENT, Phase.APPROACH,
                                       Phase.LANDING)
        if descending or self.brain._distance_to(state, destination) \
                <= self.LAYOUT_AHEAD_NM:
            self._ask_for_ground(destination.ident)

    def _runways_for_field(self, session: FlightSession,
                           ident: str) -> tuple[str, str]:
        """The departure and arrival runways the field is worked on.

        The session's where the user has been given one; before that the
        brain's runway-in-use answer, so the traffic works the configuration
        the user will be given rather than deriving its own from the same
        wind. Empty where even the brain cannot say yet (no weather read at
        all), which is the traffic's cue to fall back as it always has.
        """
        dep_rwy = session.departure_runway or ""
        arr_rwy = session.arrival_runway or dep_rwy
        if dep_rwy:
            return dep_rwy, arr_rwy
        weather = self.cached_weather(ident)
        airport = self.navdb.airport(ident)
        if airport is None or weather is None:
            return "", ""
        try:
            dep_rwy = self.brain.departure_runway(airport, weather)
            arr_rwy = self.brain.arrival_runway(airport, weather)
        except Exception:
            return "", ""
        return dep_rwy or "", arr_rwy or dep_rwy or ""

    def _work_the_field_here(self, state: AircraftState,
                             session: FlightSession) -> None:
        """Point the traffic at the airport the aeroplane is at, with nobody
        tuned to say so, and read the simulator's own traffic there.

        Only when the field can be told: an aeroplane on the ground, or
        within a few miles of one. Airborne and far from anywhere, whatever
        field was being worked stays.
        """
        if not state.has_position:
            return
        airport = self.navdb.home_airport(state.latitude, state.longitude)
        if airport is None:
            return
        dep_rwy, arr_rwy = self._runways_for_field(session, airport.ident)
        self.traffic.set_field(
            airport.ident,
            departure_runway=dep_rwy,
            arrival_runway=arr_rwy,
            weather=self.cached_weather(airport.ident),
        )
        self._follow_ground(airport.ident)
        self.traffic.set_user(UserAircraft(
            callsign=session.aircraft.callsign.written,
            type_code=session.aircraft.type_code,
            latitude=state.latitude,
            longitude=state.longitude,
            altitude_ft=state.altitude_ft,
            heading=state.heading_true,
            ground_speed_kt=state.ground_speed_kt,
            on_ground=state.on_ground,
            arrival_runway=getattr(session, "arrival_runway", ""),
            lahso_runway=getattr(session, "lahso_runway", ""),
        ))
        self._take_observed(session)

    def _follow_ground(self, ident: str) -> None:
        """Give the traffic this airport's taxiways, once the simulator has
        said what they are."""
        ident = (ident or "").upper()
        if not ident or self.traffic.field.ident != ident:
            return
        layout = self._ground_ready.get(ident)
        if layout is not None:
            if self.traffic.ground is None:
                self.traffic.set_ground(layout)
            return
        self._ask_for_ground(ident)

    def _ask_for_ground(self, ident: str) -> None:
        ident = (ident or "").upper()
        if not ident or ident in self._ground_asked:
            return
        state_snap = self.state
        if not state_snap.connected:
            return
        # Whichever simulator is asked, it is asked its own way: the
        # facility API on SimConnect, the apt.dat scenery is loaded from
        # on X-Plane.
        cap = capabilities(state_snap.source)
        sysroot = ""
        if cap.facilities:
            reader = self.simground
        elif state_snap.source == "xplane":
            if self.xpground is None:
                return
            sysroot = getattr(getattr(self, "simtraffic", None), "sysroot", "") or ""
            if sysroot:
                self.xpground.set_root(sysroot)
            reader = self.xpground
        else:
            return
        self._ground_asked.add(ident)
        if not isinstance(getattr(self, "_ground_asked_at", None), dict):
            self._ground_asked_at = {}
        self._ground_asked_at[ident] = time.monotonic()
        gen = getattr(self, "_source_gen", 0)

        def read() -> None:
            try:
                found = reader.layout(ident)
            except Exception:
                log.debug("could not read %s's taxiways", ident, exc_info=True)
                found = None
            if found is None and reader is not self.xpground \
                    and self.xpground is not None:
                # The simulator's own answer came back empty -- or, in a
                # no-sim harness, never comes at all. The apt.dat reader
                # fills the gap from the install it has or the Scenery
                # Gateway it downloads, so the taxi is still the airport's
                # own rather than the invented straight line.
                try:
                    found = self.xpground.layout(ident)
                except Exception:
                    log.debug("the apt.dat fallback for %s raised", ident,
                              exc_info=True)
                    found = None
            if gen != getattr(self, "_source_gen", 0):
                return
            if found is not None:
                log.info("%s: %d stands and %d taxi nodes from %s",
                         ident, len(found.stands), len(found.xy),
                         "the simulator" if reader is self.simground
                         else "apt.dat")
                self._ground_ready[ident] = found
            else:
                self._ground_dead.add(ident)

        if hasattr(self, "_submit_io"):
            self._submit_io(read, name=f"MeridianATC-taxi-{ident}")
        else:
            threading.Thread(target=read, name=f"MeridianATC-taxi-{ident}",
                             daemon=True).start()

    runway_cache = None

    def _use_runway_cache(self) -> None:
        from ..navdata.runway_cache import RunwayCache
        from ..paths import data_root

        self.runway_cache = RunwayCache(data_root() / "airports")
        self.navdb.use_runway_cache(self.runway_cache)

    def say_runway_source(self, ident: str) -> None:
        """A row for ``logs radio`` and ``logs arrival``: where the field's
        runways come from (sim, cache or db), and, when the simulator's,
        what they disagree with the database on -- the reason the pilot
        heard "26" where the chart says "25". Once per field and source."""
        if not ident:
            return
        source = self.navdb.runway_source(ident)
        if self._runways_said.get(ident) == source:
            return
        self._runways_said[ident] = source
        ends = sorted({end for rw in self.navdb.runways(ident)
                       for end, *_ in rw.ends()})
        decision("airport", airport=ident, runways_from=source, ends=ends,
                 **self.navdb.runway_differences(ident))

    def _sim_navaid(self, ident: str, airport: str = "", runway: str = "",
                    near=None):
        """The active simulator's navaid row for an approach resolver.

        The runway names the localizer by ident, not frequency. MSFS can
        answer that ident through the facility API; X-Plane's earth_nav
        rows carry ident, airport and runway together. A failed lookup is
        simply None -- the recipe then keeps computed guidance rather than
        inventing a frequency.
        """
        try:
            if capabilities(self.state.source).facilities:
                return self.simnavaids.navaid(ident)
            if self.state.source == "xplane":
                xpnavaids = self._xp_navaids()
                if xpnavaids is not None:
                    return xpnavaids.navaid(ident, airport=airport,
                                            runway=runway, near=near)
        except Exception:
            log.debug("could not look up navaid %s", ident, exc_info=True)
        return None

    def _xp_navaids(self):
        """X-Plane's earth_nav.dat reader, bound to the live install.

        The plugin reports the install root only after it connects; a
        reader built at engine start from Laminar's install list can be
        empty on a portable/unregistered install, or point at another
        install than the one flying. Rebind once the live root is known.
        """
        sysroot = getattr(getattr(self, "simtraffic", None), "sysroot", "")
        current = getattr(self, "xpnavaids", None)
        if sysroot and getattr(self, "_xpnavaids_root", "") != sysroot:
            from ..integrations.xpnavaids import XPlaneNavaids
            try:
                current = self.xpnavaids = XPlaneNavaids(sysroot)
                self._xpnavaids_root = sysroot
            except Exception:
                log.debug("could not bind X-Plane navdata root %s",
                          sysroot, exc_info=True)
        if current is None or not getattr(current, "_roots", []):
            return None
        return current

    def sim_navaid_source(self):
        """The navaid source NavDB asks before its own table, or None.

        X-Plane's earth_nav.dat is the simulator's own navaid list (its
        AIRAC, its VORs and NDBs, its localizers). It is read on a
        background thread the first time it is wanted, and the database
        answers until it is ready, so no controller turn waits on the disk.
        MSFS answers one ident at a time over a SimConnect round trip of
        seconds, which is the resolvers' to make (``_sim_navaid``,
        ``route.resolver``), not every navdb lookup's.
        """
        if getattr(self.state, "source", "") != "xplane":
            return None
        xpnavaids = self._xp_navaids()
        if xpnavaids is None:
            return None
        if not getattr(xpnavaids, "ready", True):
            xpnavaids.warm()
            return None
        return xpnavaids

    def _procedure_sources(self):
        """The procedure and approach readers for the active simulator.

        MSFS answers over SimConnect; X-Plane's equivalent is the CIFP
        navdata on its own disk, decoded into the same model. ``(None,
        None)`` when the source has neither, which is what a session
        without either gets.
        """
        if capabilities(self.state.source).facilities:
            return self.simprocedures, self.simapproaches
        if self.state.source == "xplane":
            source = self._cifp_source()
            if source is not None:
                return source, source
        return None, None

    def _cifp_source(self):
        """The CIFP provider for the X-Plane install, built once its
        root is known: the plugin reports its own system path in its
        status, and Laminar's install list is the fallback."""
        sysroot = getattr(getattr(self, "simtraffic", None), "sysroot", "")
        # Built before the plugin reported its root, the provider read
        # Laminar's install list -- possibly another install than the one
        # flying. Rebuild once, when the live root arrives.
        if self._cifp is not None and (
                not sysroot or getattr(self, "_cifp_root", "") == sysroot):
            return self._cifp
        from pathlib import Path
        roots = []
        candidates = []
        if sysroot:
            candidates.append(Path(sysroot))
        try:
            from ..xplane_plugin import install_roots
            candidates.extend(install_roots())
        except Exception:
            log.debug("could not list X-Plane installs", exc_info=True)
        for root in candidates:
            for sub in (root / "Custom Data",
                        root / "Resources" / "default data"):
                if sub.is_dir() and sub not in roots:
                    roots.append(sub)
        if not roots:
            return None
        from ..integrations.cifp import CifpSource
        self._cifp = CifpSource(roots)
        self._cifp_root = sysroot
        log.info("X-Plane procedures from CIFP: %s",
                 ", ".join(str(r) for r in roots))
        return self._cifp

    def _infer_sim_route_procedures(self, ident: str, procedures) -> None:
        """Recover SID/STAR names from a simulator FMS leg readback.

        X-Plane's FMS entries carry fixes but not procedure metadata. Once
        the airport's decoded procedures arrive, ordered legs can be matched
        back to the published transition the pilot loaded. This fills only
        fields the route did not already know; it never replaces a procedure
        named by a flight-plan file or by the pilot.
        """
        route = getattr(self, "route", None)
        if (route is None or getattr(route, "source", "") != "sim"
                or procedures is None):
            return
        from ..atc.procedure_infer import infer_sid, infer_star

        ident = (ident or "").upper()
        idents = [f.ident for f in getattr(route, "fixes", ()) or ()]
        updates = {}
        if (ident == (getattr(route, "origin", "") or "").upper()
                and not getattr(route, "sid", "")):
            proc, trans = infer_sid(
                procedures, idents[:14], getattr(route, "sid_runway", ""))
            if proc is not None and trans is not None:
                updates["sid"] = proc.name
                updates["sid_transition"] = trans.name or getattr(
                    route, "sid_transition", "")
                updates["sid_runway"] = trans.runway or getattr(
                    route, "sid_runway", "")
        if (ident == (getattr(route, "destination", "") or "").upper()
                and not getattr(route, "star", "")):
            proc, trans = infer_star(
                procedures, idents[-14:], getattr(route, "star_runway", ""))
            if proc is not None and trans is not None:
                updates["star"] = proc.name
                updates["star_transition"] = trans.name or getattr(
                    route, "star_transition", "")
                updates["star_runway"] = trans.runway or getattr(
                    route, "star_runway", "")
        if not updates:
            return
        current = getattr(self, "route", None)
        if current is not route:
            return
        self.route = replace(route, **updates)
        self.brain.route = self.route
        decision("route", event="FMS procedure inferred", airport=ident,
                 sid=updates.get("sid", ""), star=updates.get("star", ""),
                 why="the FMS legs walk the published transition")

    def _ask_for_terminal_procedures(self, ident: str) -> None:
        """The SIDs and STARs an airport publishes, once per field.

        Asked on its own thread like the approaches: the facility data is
        a paged walk of airport, procedures, transitions and legs, and
        none of it should stall the controller's loop. The answer lands
        in ``brain.terminal_procedures`` for the First Officer.
        """
        ident = (ident or "").upper()
        if not ident or ident in self._procedures_asked:
            return
        state_snap = self.state
        procedures_reader, _ = self._procedure_sources()
        if procedures_reader is None or not state_snap.connected:
            return
        self._procedures_asked.add(ident)
        src_name = state_snap.source
        gen = getattr(self, "_source_gen", 0)

        def read() -> None:
            try:
                found = procedures_reader.procedures(ident)
            except Exception:
                log.debug("could not read %s's procedures", ident,
                          exc_info=True)
                return
            if gen != getattr(self, "_source_gen", 0):
                return
            if found is not None:
                self.brain.terminal_procedures[ident] = found
                self._infer_sim_route_procedures(ident, found)
                log.info("%s: terminal procedures from %s: "
                         "%d departures, %d arrivals",
                         ident, src_name,
                         len(found.departures), len(found.arrivals))

        if hasattr(self, "_submit_io"):
            self._submit_io(read, name=f"MeridianATC-procedures-{ident}")
        else:
            threading.Thread(target=read, name=f"MeridianATC-procedures-{ident}",
                             daemon=True).start()

    def _ask_for_approaches(self, ident: str) -> None:
        ident = (ident or "").upper()
        # Said whether or not the simulator can be asked: without it, the
        # row says the cache or the database is what is being used.
        self.say_runway_source(ident)
        self._ask_for_terminal_procedures(ident)
        if not ident or ident in self._approaches_asked:
            return
        state_snap = self.state
        _, approaches_reader = self._procedure_sources()
        if approaches_reader is None or not state_snap.connected:
            return
        self._approaches_asked.add(ident)
        use_facilities = capabilities(state_snap.source).facilities
        runways_reader = self.simrunways if use_facilities else self.xpground
        sysroot = getattr(getattr(self, "simtraffic", None), "sysroot", "") or ""
        gen = getattr(self, "_source_gen", 0)

        def read() -> None:
            found = None
            try:
                found = approaches_reader.approaches(ident)
            except Exception:
                log.debug("could not read %s's approaches", ident, exc_info=True)
            if gen != getattr(self, "_source_gen", 0):
                return
            if found is not None:
                log.info("%s: approaches from the simulator: %s", ident,
                         {rw: sorted(kinds) for rw, kinds in found.by_runway.items()})
                self.brain.approach_data[ident] = found
                with self._atis_lock:
                    self._atis_stale.add(ident)
            if runways_reader is None:
                return
            if runways_reader is self.xpground and sysroot:
                self.xpground.set_root(sysroot)
            try:
                runways = runways_reader.for_airport(ident)
                patterns = runways_reader.patterns(ident)
            except Exception:
                log.debug("could not read %s's runways", ident, exc_info=True)
                return
            if gen != getattr(self, "_source_gen", 0):
                return
            if runways:
                from ..integrations.runways import LOCALIZER_KINDS, with_ils_kinds

                if use_facilities:
                    runways = with_ils_kinds(runways, found)
                else:
                    from dataclasses import replace
                    kinds = getattr(found, "by_runway", {}) or {}
                    def _kind(end_name: str) -> str:
                        end_kinds = kinds.get(normalize_runway(end_name), set())
                        if "ILS" in end_kinds:
                            return "ILS"
                        if end_kinds & LOCALIZER_KINDS:
                            return "LOC"
                        return ""
                    runways = tuple(
                        replace(rw,
                                le_ils_kind=_kind(rw.le_ident),
                                he_ils_kind=_kind(rw.he_ident))
                        for rw in runways)
                self.navdb.set_sim_runways(ident, runways)
                cache = getattr(self, "runway_cache", None)
                if cache is not None:
                    cache.save(ident, runways)
                self.say_runway_source(ident)
            if patterns:
                self.brain.sim_patterns[ident] = patterns
                traffic = getattr(self, "traffic", None)
                if traffic is not None:
                    traffic.sim_patterns[ident] = patterns

        if hasattr(self, "_submit_io"):
            self._submit_io(read, name=f"MeridianATC-approaches-{ident}")
        else:
            threading.Thread(target=read, name=f"MeridianATC-approaches-{ident}",
                             daemon=True).start()
    #: How close to the departure runway counts as being at the holding
    #: point. A holding point sits a few hundred feet back from the threshold,
    #: which is inside a third of a mile; a taxiway running the length of the
    #: runway is never that close to the *end* it is measured from.
    HOLDING_POINT_NM = 0.35

    #: The phases an aeroplane can still be taxiing out in. Anything later is
    #: already at the runway or past it.
    _TAXIING_OUT = frozenset({Phase.PREFLIGHT, Phase.CLEARED, Phase.PUSHBACK,
                              Phase.TAXI_OUT})

    #: And the ones that mean it has not started rolling yet, so that starting
    #: to roll is a transition out of any of them rather than only out of the
    #: first.
    _NOT_MOVING_YET = frozenset({Phase.PREFLIGHT, Phase.CLEARED,
                                 Phase.PUSHBACK})

    #: How near the route's own holding point -- the first point of the
    #: line-up leg -- counts as the bars. A crew stops short of them, and
    #: the tower's handoff does not turn on the last few metres either way.
    AT_THE_BARS_NM = 0.06

    #: Faster than this inside the bars' neighbourhood the aeroplane is
    #: taxiing past, not arriving: the final creep to the paint is made
    #: at two and a half to four knots, so five still admits every
    #: genuine arrival and none of the taxi-speed pass-bys.
    AT_THE_BARS_KT = 5.0

    @staticmethod
    def _runway_crossing_ahead(session: FlightSession) -> bool:
        """Whether a runway crossed on the taxi route is still ahead or
        being crossed, rather than behind the aeroplane."""
        ahead = getattr(session, "runway_crossing_ahead", None)
        if callable(ahead):
            try:
                return bool(ahead())
            except Exception:
                log.debug("could not ask whether a crossing is ahead",
                          exc_info=True)
        pending = getattr(session, "pending_crossing", None)
        try:
            crossing = pending() if callable(pending) else ""
        except Exception:
            crossing = ""
        return bool(crossing or getattr(session, "crossing_granted", "")
                    or getattr(session, "hold_short_of", ""))

    def _reached_the_holding_point(self, state: AircraftState,
                                   session: FlightSession) -> bool:
        """Whether the aeroplane has taxied up to the runway it is leaving from.

        Where the taxi was given as a route, the holding point is where the
        route says it is -- the first point of the line-up leg -- measured
        to rather than to the runway's end. A stand or an apron bend can
        sit nearer the threshold than the bars do (Vigo's south apron is
        three hundred metres from the 01 threshold, inside the radius
        below): the map test alone marked an aeroplane still on its stand
        as at the hold once its clearance named the runway, and marked a
        taxiing one while it was still on the apron. Without a route, the
        end it is departing from is the only marker -- the taxiway
        running the length of a runway is a few hundred feet from it for
        its whole length, and an aeroplane halfway down that taxiway has
        not reached anything.
        """
        if not (state.on_ground and state.has_position):
            return False
        if self._runway_crossing_ahead(session):
            # Bars on a runway crossed en route are a hold within the taxi
            # clearance. They are never the departure runway's holding point,
            # however close the published end happens to read.
            return False
        lineup = getattr(session, "lineup_path", None) or ()
        if lineup:
            lat, lon = lineup[0]
            if float(getattr(state, "ground_speed_kt", 0.0) or 0.0) \
                    > self.AT_THE_BARS_KT:
                # Taxi speed past the bars' neighbourhood is a taxiway
                # being flown, not a hold being reached: the radius is
                # generous on purpose, and an aeroplane still doing it
                # at eleven knots has simply not arrived. The promotion
                # is one-way -- nothing demotes a HOLDING_SHORT back to
                # taxiing -- so the session that latched there at speed
                # stopped the aeroplane a hundred metres short of the
                # connector it was then owed, which is how the live
                # Baron at KMVY entered the runway without ever having
                # been at the bars.
                return False
            return haversine_nm(state.latitude, state.longitude,
                                lat, lon) <= self.AT_THE_BARS_NM
        runway = normalize_runway(session.departure_runway or "")
        airport = session.departure
        if not runway or airport is None:
            return False
        for name, _heading, published in self.navdb.runway_ends(airport.ident):
            if name != runway:
                continue
            if name == published.le_ident:
                lat, lon = published.le_lat, published.le_lon
            else:
                lat, lon = published.he_lat, published.he_lon
            if not (lat or lon):
                return False
            return haversine_nm(state.latitude, state.longitude,
                                lat, lon) <= self.HOLDING_POINT_NM
        return False

    # The on-ground flag has to say the same thing this many looks running
    # before it is believed. Two looks is half a second at the usual poll.
    GROUND_SAMPLES = 2

    def _debounced_ground(self, previous: AircraftState,
                          state: AircraftState) -> tuple[AircraftState, AircraftState]:
        """The two readings with the on-ground flag debounced.

        A change is believed once the raw flag has said it GROUND_SAMPLES
        looks running; until then the watchers see the old value.
        """
        if self._ground_seen is None:
            self._ground_seen = bool(previous.on_ground)
        before = self._ground_seen
        if bool(state.on_ground) != self._ground_seen:
            self._ground_disagrees += 1
            if self._ground_disagrees >= self.GROUND_SAMPLES:
                self._ground_seen = bool(state.on_ground)
                self._ground_disagrees = 0
        else:
            self._ground_disagrees = 0
        return (replace(previous, on_ground=before),
                replace(state, on_ground=self._ground_seen))

    # A liftoff this soon after a touchdown, still fast and on the same
    # runway, is off the rollout and not a takeoff. Back on the ground within
    # BOUNCE_S it was a bounce; past it, or past BOUNCE_AGL_FT, it is a
    # touch-and-go or a go-around.
    ROLLOUT_WINDOW_S = 60.0
    ROLLOUT_MIN_KT = 40.0
    BOUNCE_S = 5.0
    BOUNCE_AGL_FT = 200.0

    def _note_rollout_liftoff(self, previous: AircraftState, state: AircraftState,
                              session: FlightSession) -> None:
        """Whether this liftoff is off a landing rollout, decided before the
        surface watch reads it as a takeoff."""
        if not (previous.on_ground and not state.on_ground):
            return
        # Outbound has no rollout to lift off: while the session is the
        # takeoff -- the roll, the climb away, a settling touch between
        # them -- the airborne read is the departure's own, never the
        # end of a landing. A stale touchdown from the last circuit
        # must not say otherwise either.
        if session.phase.outbound:
            return
        if not session.touchdown_at:
            return
        elapsed = time.monotonic() - session.touchdown_at
        runway = ""
        if self.station is not None:
            runway = self.navdb.runway_at(self.station.ident, previous.latitude,
                                          previous.longitude, previous.heading_true)
        same_runway = (not runway or not session.touchdown_runway
                       or normalize_runway(runway) == normalize_runway(
                           session.touchdown_runway))
        if (elapsed <= self.ROLLOUT_WINDOW_S and same_runway
                and session.rollout_min_kt >= self.ROLLOUT_MIN_KT):
            session.rollout_liftoff_at = time.monotonic()
            # The landing clearance covered this landing and is wanted again
            # if it was only a bounce.
            session.cleared_landing = session.touchdown_cleared
            decision("liftoff_after_touchdown", verdict="pending",
                     runway=session.touchdown_runway,
                     since_touchdown_s=round(elapsed, 1),
                     slowest_kt=round(session.rollout_min_kt),
                     speed_kt=round(float(previous.ground_speed_kt or 0.0)))

    def _after_rollout_liftoff(self, previous: AircraftState, state: AircraftState,
                               session: FlightSession) -> None:
        """A bounce, a touch-and-go, or a go-around: what a liftoff off the
        rollout turned out to be."""
        if not session.rollout_liftoff_at:
            return
        airborne_s = time.monotonic() - session.rollout_liftoff_at
        if state.on_ground:
            # Down again: it was a bounce. The touchdown has just been
            # recorded again by _update_phase, with the landing clearance it
            # was restored for, so nothing is said.
            session.rollout_liftoff_at = 0.0
            decision("bounce", runway=session.touchdown_runway,
                     airborne_s=round(airborne_s, 1),
                     speed_kt=round(float(state.ground_speed_kt or 0.0)))
            return
        field = self.navdb.airport(self.station.ident) if self.station else None
        elevation = float(getattr(field, "elev_ft", 0.0) or 0.0)
        above = state.altitude_agl_ft or max(0.0, state.altitude_ft - elevation)
        if airborne_s < self.BOUNCE_S and above < self.BOUNCE_AGL_FT:
            return
        session.rollout_liftoff_at = 0.0
        # Where nobody clears anything -- an AFIS, an unattended field -- a
        # VFR aeroplane off the rollout is flying the circuit it was flying:
        # there was no touch-and-go to clear, so none was recorded, and every
        # one at Kortrijk was taken for a go-around and told to join.
        nobody_clears = not session.ifr and not self.brain.issues_clearances(
            self.station)
        if session.cleared_option or session.pattern_work or nobody_clears:
            # Round the circuit: the touch-and-go it was cleared for.
            session.cleared_option = False
            session.cleared_landing = False
            session.phase = Phase.DEPARTURE
            decision("liftoff_after_touchdown", verdict="touch-and-go",
                     airborne_s=round(airborne_s, 1), agl_ft=round(above))
            return
        # Round again: a go-around after touchdown, worked like any other.
        decision("liftoff_after_touchdown", verdict="go-around",
                 airborne_s=round(airborne_s, 1), agl_ft=round(above))
        station = self.station
        if station is None or field is None or not self.brain.staffed(station):
            session.cleared_landing = False
            mark_going_around(session)
            session.phase = Phase.APPROACH
            return
        spoken = self._language_for(station.ident, self.last_language)
        p = self.brain.for_station(station, spoken)
        session.aircraft.language = getattr(p, "language", "en")
        reply = self.brain.go_around(session, station,
                                     self.weather_for(field.ident), p, field,
                                     told=True)
        self.brain.note_circuit(session, station, state, "go_around")
        self.emit("atc", reply.text, station.callsign)
        session.note("atc", as_written(reply.text))
        self.speak(reply.text, station, language=spoken)
        self._radio_unprompted(reply.text, station, "go_around_after_touchdown",
                               spoken, reply.instruction)

    # Still on the ground this long after a touchdown, the circuits are over.
    # A touch-and-go is airborne again in well under that; a stop-and-go
    # (which needs a clearance of its own) does not slow below the rollout
    # speed the bounce detection above already uses.
    FULL_STOP_AFTER_S = 20.0

    def _full_stop_after_touchdown(self, state: AircraftState,
                                   session: FlightSession) -> None:
        """End the circuits of an aeroplane that landed and stayed down.

        Asking for circuits set a flag that only a pilot's words could clear,
        and a pilot who simply landed and taxied in kept it -- so the next
        arrival of the session, hours later, was cleared for the option.
        """
        if not session.touchdown_at:
            return
        if session.full_stop_judged_at == session.touchdown_at:
            return
        if not state.on_ground or session.rollout_liftoff_at:
            return
        if time.monotonic() - session.touchdown_at < self.FULL_STOP_AFTER_S:
            return
        session.full_stop_judged_at = session.touchdown_at
        if session.pattern_work:
            session.pattern_work = False
            decision("circuits_ended", why="landed and stayed down",
                     runway=session.touchdown_runway)
        # The option is spent by the full stop it also authorises. Left
        # set, the next unannounced landing inherited a runway clearance
        # issued for a circuit that had already ended.
        session.cleared_option = False

    def _update_phase(self, previous: AircraftState, state: AircraftState,
                      session: FlightSession) -> None:
        # Rolled on the way out: the only witness that separates a holding
        # point reached by taxiing from a stand that happens to sit near
        # the runway end -- the distance to the threshold cannot tell the
        # two apart, so the mark below is made only on its strength.
        # Leaving the taxiing phases ends the journey it counted for.
        if session.phase in self._TAXIING_OUT:
            if state.on_ground and state.ground_speed_kt > 5:
                session.left_the_stand = True
        else:
            session.left_the_stand = False
        if state.on_ground and session.phase is Phase.HOLDING_SHORT \
                and self._runway_crossing_ahead(session):
            # A hold already marked at a crossing runway was never the
            # departure hold. Put the flight back on its taxi clearance;
            # the crossing clearance and readback are what release it.
            session.phase = Phase.TAXI_OUT
        # The gear's word on a roll is not a landing's: at takeoff speed the
        # struts unload and touch again, a skipped sim frame reads the same,
        # and taken at face value the pair spends the takeoff clearance on a
        # bounce and writes a touchdown on a roll -- which is how a departure
        # that never left its strip got sent around. Outbound, flight is only
        # the airborne read that is still airborne on the next poll; a single
        # read is the gear answering, and a re-touch inside the roll is the
        # other half of the same bounce, not a landing nobody flew.
        rolling_out = session.phase in (Phase.LINED_UP, Phase.TAKEOFF)
        session.roll_air_ticks = 0 if (
            state.on_ground or not rolling_out
        ) else session.roll_air_ticks + 1
        if previous.on_ground and not state.on_ground:
            # The departure time is the first liftoff's. A strut bounce can
            # re-touch and lift again inside the settling window; refreshing
            # the stamp on that second liftoff makes the same departure look
            # like a new, clearance-less one after the first has correctly
            # spent the takeoff clearance.
            now = time.monotonic()
            if not (session.phase is Phase.DEPARTURE
                    and session.departed_at
                    and now - session.departed_at < SETTLING_TOUCH_S):
                session.departed_at = now
        if previous.on_ground and not state.on_ground and session.rollout_liftoff_at:
            # Off the rollout, not a takeoff: back to the approach, and the
            # "landed without a clearance" advisory stays spent so a bounce
            # is not told off twice.
            session.phase = Phase.APPROACH
            session.occupying_runway = ""
            return
        if (previous.on_ground and not state.on_ground and not rolling_out) \
                or (rolling_out and session.roll_air_ticks >= 2):
            if session.phase.outbound or session.phase in (Phase.PARKED, Phase.LANDED):
                session.phase = Phase.DEPARTURE
            # The clearance was for this departure and is now spent. Leaving
            # it set meant a circuit could be flown all day on one clearance.
            session.cleared_takeoff = False
            session.takeoff_clearance_spent_at = session.departed_at
            # A new flight from the ground, so the last circuit's legs are
            # history: the tower waits for this one to report its own.
            session.pattern_leg = ""
            session.vrp_reported = ""
            session.expected_vrp = ""
            session.cleared_runway = ""
            session.occupying_runway = ""
            # A new landing is a new event, so its advisory is armed again,
            # and the last one is no longer the one being taxied in from.
            session.advisories.discard("landed_without_clearance")
            session.landed_cleared = False
        elif not previous.on_ground and state.on_ground \
                and not getattr(state, "crashed", False) \
                and not session.re_touch_is_the_takeoffs():
            session.phase = Phase.LANDED
            clear_going_around(session)
            # Remembered, so a liftoff straight off this rollout can be told
            # from a takeoff.
            session.touchdown_at = time.monotonic()
            session.touchdown_cleared = bool(session.cleared_landing
                                             or session.cleared_option)
            session.rollout_min_kt = float(state.ground_speed_kt or 0.0)
            session.touchdown_runway = (session.arrival_runway
                                        or session.occupying_runway)
            # Kept before it is spent: the welcome on the way to the gate is
            # for an aeroplane that was cleared to be here.
            session.landed_cleared = session.cleared_landing
            session.cleared_landing = False
            session.cleared_takeoff = False
            session.landing_withheld = False
            session.landing_anticipated = ""
            if session.flight_plan_open:
                # Nobody closes it on landing: that is the pilot's call to
                # flight service, or a controller asked to pass it on (FAA
                # AIM 5-1-14). Logged, so a flight plan left open is seen.
                decision("flight_plan", said="still_open_after_landing",
                         airport=getattr(session.destination, "ident", "") or None)
            # The landing clearance covers the rollout, so the runway stays
            # allowed until the aircraft is off it. That holds even for a
            # landing nobody cleared: it has already been called, and calling
            # the rollout again as an incursion would be telling the pilot off
            # twice for one thing.
            session.cleared_runway = (
                session.arrival_runway or session.occupying_runway
                or session.cleared_runway
            )
            session.advisories.discard("departed_without_clearance")
        elif state.on_ground and session.touchdown_at and \
                session.phase is Phase.LANDED and \
                float(state.ground_speed_kt or 0.0) < session.rollout_min_kt:
            # The slowest the rollout got: below forty knots it is taxiing,
            # and a liftoff after that is a takeoff.
            session.rollout_min_kt = float(state.ground_speed_kt or 0.0)
        elif (state.on_ground and state.ground_speed_kt > 5
                and session.phase in self._NOT_MOVING_YET):
            # From any of the phases that mean "at the stand", not only from
            # preflight. An aeroplane that has read back its IFR clearance is
            # in CLEARED, and CLEARED had no way out of it except a taxi
            # clearance -- so a pilot who took their clearance and then simply
            # taxied stayed "at the stand" at twenty knots all the way to the
            # runway. Everything hung on the phase went with it: the holding
            # point was never reached, the tower was never called, and the
            # cabin never did the taxi checklist or the safety demonstration,
            # because those ask whether the aeroplane is taxiing and it said
            # no.
            session.phase = Phase.TAXI_OUT
        elif (state.on_ground and session.phase in self._TAXIING_OUT
                and session.left_the_stand
                and self._reached_the_holding_point(state, session)):
            # Nothing ever set this phase, which is why nobody was sent to the
            # tower and why the cabin was never told to sit down: a flight went
            # from taxiing to airborne with the holding point in between and no
            # name for the part in the middle. The hold still has to be
            # reached by taxiing, though -- a stand near the departure end is
            # inside the same radius, and an aeroplane that has not rolled yet
            # is parked, whatever the map says.
            session.phase = Phase.HOLDING_SHORT
        elif not state.on_ground:
            if session.phase is Phase.DEPARTURE and self._enroute_now(state,
                                                                     session):
                session.phase = Phase.ENROUTE
            elif session.phase is Phase.ENROUTE and state.altitude_ft < 25000:
                if getattr(state, "paused", False):
                    # A paused clock is not descent time: without the reset,
                    # the pause itself counts toward the persistence window.
                    session.descending_since = 0.0
                elif state.descending:
                    now = time.monotonic()
                    session.descending_since = (
                        session.descending_since or now)
                    if now - session.descending_since >= 20.0:
                        session.phase = Phase.DESCENT
                else:
                    session.descending_since = 0.0

        if state.on_ground and session.phase in (Phase.LANDED,
                                                 Phase.TAXI_IN) \
                and state.parking_brake \
                and float(state.ground_speed_kt or 0.0) < 1.0 \
                and not any(bool(f) for f in combustion(state)):
            # Parked is a state, not an instruction: wheels stopped, brake
            # set, engines out -- reached whether or not a taxi clearance
            # ever named the stand. The shutdown checklist keys off it.
            session.phase = Phase.PARKED

    #: Above this, a departure is en route whatever else it is doing. Below
    #: it, the aeroplane has to have stopped climbing and left the circuit.
    ENROUTE_FT = 10000.0

    #: How far from the departure field a levelled-off aeroplane has to be
    #: before it counts as having gone somewhere. A circuit is flown inside
    #: three miles of the runway; this is well outside any of them.
    LEFT_THE_CIRCUIT_NM = 12.0

    def _enroute_now(self, state: AircraftState,
                     session: FlightSession) -> bool:
        """Whether a departure has become a flight going somewhere.

        Ten thousand feet used to be the whole of the test, and it silently
        ended the flight for anybody who never went that high. The phase stays
        DEPARTURE, DEPARTURE is an outbound phase, and every outbound phase is
        excluded from the arrival watch -- so a short hop at eight thousand
        feet flew its whole approach, lined up on final, and was never cleared
        to land, because as far as the controller was concerned it was still
        departing. Nothing in the log said so: the tower simply never spoke.

        So height is one way of qualifying and no longer the only one. An
        aeroplane that has stopped climbing and is a dozen miles from where it
        took off has gone somewhere, whatever its altitude. Circuits are
        excluded by both halves of that -- a circuit is flown within three
        miles of the runway, and by ``pattern_work`` where the pilot has said
        outright that is what they are doing.
        """
        if state.altitude_ft > self.ENROUTE_FT:
            return True
        if session.pattern_work or state.climbing:
            return False
        field = session.departure
        if field is None or not state.has_position:
            return False
        return state.distance_to(field.lat, field.lon) > self.LEFT_THE_CIRCUIT_NM

