from __future__ import annotations

import re
from dataclasses import replace

from ._shared import (
    decision,
    log,
    os,
    time,
)


class FlightPlanMixin:
    # ------------------------------------------------------------------
    # the plan the simulator itself is flying
    # ------------------------------------------------------------------

    _SIM_PLAN_POLL_S = 10.0

    def _poll_sim_plan(self) -> None:
        """Ask the simulator which flight plan it has loaded, and take it.

        MSFS 2024 can answer through the live-EFB route module, with the
        documented ``RequestSystemState("FlightPlan")`` path as fallback;
        X-Plane answers through its plugin's FMS snapshot. Either way the
        ask and the answer are split over passes of this loop -- the loop
        never waits on the reply.
        """
        if not getattr(self.config.immersion, "autonomous_read_sim_plan",
                       True):
            return
        source = self.source
        ask = getattr(source, "request_flight_plan", None)
        take = getattr(source, "flight_plan_reply", None)
        if ask is None or take is None \
                or not getattr(source, "connected", False):
            return
        now = time.monotonic()
        if self._sim_plan_requested:
            reply = take()
            if reply is not None:
                self._sim_plan_requested = False
                self._sim_plan_seen = reply
            elif now - self._sim_plan_at > self._SIM_PLAN_POLL_S:
                self._sim_plan_requested = False    # the answer never came
            else:
                return
        if not self._sim_plan_requested \
                and now - self._sim_plan_at >= self._SIM_PLAN_POLL_S:
            self._sim_plan_at = now
            self._sim_plan_requested = bool(ask())
        # Adopted on the ground only: a plan the sim swapped to
        # mid-flight is picked up after the landing, not flown from under
        # the leg already being flown. The echo of an FMS write is the one
        # exception worth examining airborne: its fingerprint has to be
        # learned while the short write-protection window is still open,
        # or the same upload is mistaken for a new pilot plan after landing.
        write_deadline = float(getattr(source, "_fms_written_until", 0.0)
                               or 0.0)
        write_active = bool(getattr(source, "_fms_written", False)) and (
            not write_deadline or now <= write_deadline)
        if self._sim_plan_seen and (
                getattr(self.state, "on_ground", True) or write_active):
            self._use_sim_plan(self._sim_plan_seen)

    def _use_sim_plan(self, plan) -> None:
        """What the simulator is flying, as the flight's route.

        MSFS 2024 answers with its live planned-route object where the
        route module is present, or the .pln path on disk where it is not;
        X-Plane's plugin reads the FMS itself and answers with the entry
        list.
        """
        # The route this adopts is the box's own plan coming back: the
        # flag keeps use_route's upload from sending it straight back in,
        # which on MSFS would rewrite the file the read is parked on.
        self._adopting_sim_plan = True
        try:
            from ..atc.route import MsfsPlannedRoute

            if isinstance(plan, MsfsPlannedRoute):
                self._use_msfs_planned_route(plan)
                return
            if isinstance(plan, (list, tuple)):
                self._use_fms_plan(plan)
                return
            if isinstance(plan, str):
                self._use_pln_plan(plan)
        finally:
            self._adopting_sim_plan = False

    def _same_route_positions(self, route) -> bool:
        """Whether this readback is positionally the route already being flown."""
        current = self.route
        return current is not None and [
            (f.ident, round(f.lat, 5), round(f.lon, 5))
            for f in route.fixes] == [
            (f.ident, round(f.lat, 5), round(f.lon, 5))
            for f in current.fixes]

    def _refine_current_cruise(self, route) -> None:
        """Take a readback's exact cruise field onto the same route."""
        current = self.route
        if not route.cruise_ft or not route.cruise_exact:
            return
        self.config.flight.cruise_altitude_ft = route.cruise_ft
        if self.session is not None:
            self.session.cruise_altitude_ft = route.cruise_ft
        if current is not None and hasattr(current, "cruise_ft"):
            self.route = replace(current, cruise_ft=route.cruise_ft,
                                 cruise_exact=True)

    def _adopt_sim_route(self, route) -> None:
        """Take a simulator-read route as the flight's, session included."""
        flight = self.config.flight
        text_lock = getattr(self, "_text_lock", None)
        def _apply():
            if route.origin:
                flight.departure = route.origin
            if route.destination:
                flight.destination = route.destination
            if route.cruise_ft and route.cruise_ft > 0 \
                    and (route.cruise_exact
                         or route.source != "sim"
                         or not flight.cruise_altitude_ft):
                flight.cruise_altitude_ft = route.cruise_ft
            if getattr(route, "ifr", None) is not None:
                flight.ifr = route.ifr
            if hasattr(self, "brain") and hasattr(self.brain, "plan_runways"):
                self.brain.plan_runways = {}
                if route.origin:
                    self.brain.plan_runways[route.origin] = {
                        "departing": route.sid_runway, "sid": route.sid}
                if route.destination:
                    self.brain.plan_runways.setdefault(route.destination, {})
                    self.brain.plan_runways[route.destination]["landing"] = \
                        route.star_runway
            self.use_route(route)
            if self.session is not None:
                self.begin_session()
        if text_lock is not None:
            with text_lock:
                _apply()
        else:
            _apply()
        self.emit("info", f"Flight plan from the simulator: {route.described()}",
                  key="log.simplan")

    def _use_msfs_planned_route(self, plan) -> None:
        """MSFS 2024's live EFB route as the flight's route.

        Unlike the legacy ``FlightPlan`` system state this is not tied to a
        saved file: a route built in the world map or EFB is seen directly,
        with its procedures and exact cruise field. The modern API returns
        airway legs unexpanded by design, so the conversion keeps the same
        high-level entry/exit shape a typed route or ``.pln`` already uses.
        """
        if not getattr(plan, "available", False):
            return
        from ..atc.route import from_msfs_planned
        from ..sim.msfs_planned_route import plan_key

        fingerprint = plan_key(plan)
        if getattr(self.source, "_fms_written", False):
            deadline = float(getattr(self.source, "_fms_written_until", 0.0)
                             or 0.0)
            if not deadline or time.monotonic() <= deadline:
                self._sim_plan_fp = fingerprint
                if not deadline:
                    self.source._fms_written = False
                return
            self.source._fms_written = False
        if fingerprint == getattr(self, "_sim_plan_fp", None):
            return
        route = from_msfs_planned(plan, self._route_resolver())
        if not route.fixes:
            return
        self._sim_plan_fp = fingerprint
        if self._same_route_positions(route):
            self._refine_current_cruise(route)
            return
        self._adopt_sim_route(route)

    # The nav types an FMS entry can be and still be a route point --
    # approach elements (ILS, localizer, glideslope, markers) are skipped.
    _FMS_ROUTE_TYPES = {1: "apt", 2: "ndb", 4: "vor", 512: "wpt",
                        1024: "wpt", 2048: "wpt", 4096: "vor"}
    # A runway leg read back as a waypoint -- its altitude is the
    # threshold's elevation, never a level to fly to.
    _RUNWAY_IDENT = re.compile(r"^(?:RW|RWY)\d")

    def _use_fms_plan(self, entries) -> None:
        """The plugin's FMS entry list as the flight's route.

        Every entry carries its own position, so nothing needs resolving;
        the fingerprint keeps the same plan from being rebuilt every
        pass of the poll.
        """
        fingerprint = tuple(
            (str(e.get("id", "")), round(float(e.get("lat", 0) or 0), 5),
             round(float(e.get("lon", 0) or 0), 5), int(e.get("alt", 0) or 0))
            for e in entries if isinstance(e, dict))
        if getattr(self.source, "_fms_written", False):
            deadline = float(getattr(self.source, "_fms_written_until", 0.0)
                             or 0.0)
            if not deadline or time.monotonic() <= deadline:
                # The read-back of a plan this engine just wrote to the
                # box. It is not necessarily the first read-back: the FMS
                # can answer once more with the plan it still held while
                # the upload is being parsed. The short window keeps both
                # the stale answer and the real echo from resetting the
                # session; once it expires a later manual plan is a plan
                # again. Older one-shot writers only clear the flag here.
                self._sim_plan_fp = fingerprint
                if not deadline:
                    self.source._fms_written = False
                return
            self.source._fms_written = False
        old = getattr(self, "_sim_plan_fp", None)
        if fingerprint == old:
            return
        if old is not None and fingerprint and len(fingerprint) < len(old) \
                and old[len(old) - len(fingerprint):] == fingerprint:
            # The FMS sequenced past its head entries -- the same plan
            # with legs already passed consumed. That is this plan being
            # flown, not a new one: take the shorter fingerprint so the
            # next sequence is seen too, but keep the route and the
            # session the flight was built around.
            self._sim_plan_fp = fingerprint
            return
        route = self._route_from_fms(entries)
        if route is None:
            return
        self._sim_plan_fp = fingerprint
        if self._same_route_positions(route):
            # The plan the box shows is already the flight's -- this is
            # an upload of ours landing, or the box re-reading itself.
            # Re-adopting it as a new flight would restart a session in
            # the middle of the taxi it is already on. A late exact CRZ
            # ALT probe can still refine the level of that same route.
            self._refine_current_cruise(route)
            return
        self._adopt_sim_route(route)

    def _route_from_fms(self, entries):
        """FMS entry dicts (id/t/alt/lat/lon/active) as a Route."""
        from ..atc.route import Route, RouteFix

        fixes = []
        for e in entries[:512]:
            if not isinstance(e, dict):
                continue
            try:
                kind = self._FMS_ROUTE_TYPES.get(int(e.get("t", 0) or 0))
                lat, lon = float(e.get("lat", 0) or 0), \
                    float(e.get("lon", 0) or 0)
                alt = int(e.get("alt", 0) or 0)
            except (TypeError, ValueError):
                continue
            if kind is None \
                    or not (-90 <= lat <= 90 and -180 <= lon <= 180) \
                    or (lat == 0.0 and lon == 0.0):
                continue
            ident = str(e.get("id") or "").strip().upper() \
                or f"{lat:+.4f}{lon:+.4f}"
            fixes.append(RouteFix(ident=ident, lat=lat, lon=lon,
                                  alt_ft=alt,
                                  kind=kind))
        if len(fixes) < 2:
            return None
        airports = [f.ident for f in fixes if f.kind == "apt"]
        # The readback does not always type the ends as airports -- some
        # boxes hand the origin and destination back as waypoints. An
        # ident the navdata knows as a field is one, whatever the box
        # called it; unchecked, the route's destination stays the last
        # flight's and a leg to LEVX is announced as a leg to LECO.
        navdb = getattr(self, "navdb", None)
        for index in (0, len(fixes) - 1):
            f = fixes[index]
            if f.ident not in airports and navdb is not None \
                    and navdb.airport(f.ident) is not None:
                airports.append(f.ident)
            if f.ident in airports and f.kind != "apt":
                # The box typed an endpoint as a waypoint; the navdata's
                # ICAO ident is stronger evidence. Kept as a waypoint it
                # is neither skipped as a leg target nor excluded from
                # cruise inference, and its threshold elevation can be
                # read as the flight level.
                fixes[index] = replace(f, kind="apt")
        # The FMS carries no filed cruise field -- only each leg's
        # altitude. The highest en-route one is the flight's level,
        # which is how the cruise reaches the session instead of the
        # default table. Departure legs are left out of the count: a
        # runway entry carries the field's elevation and a SID fix a
        # crossing constraint -- LECO's RW21 read back at 327 feet and
        # the level became the runway's own height. The bar is the
        # departure field's elevation, so a plan whose legs all sit at
        # or under it simply files nothing.
        origin_ft = 0.0
        if airports:
            airport = navdb.airport(airports[0]) if navdb is not None \
                else None
            origin_ft = float(getattr(airport, "elev_ft", 0.0) or 0.0) \
                if airport is not None else 0.0
            if not origin_ft:
                origin_ft = next((f.alt_ft for f in fixes
                                  if f.kind == "apt"
                                  and f.ident == airports[0]), 0.0)
        exact = 0
        for e in entries[:8]:
            if not isinstance(e, dict):
                continue
            try:
                candidate = int(e.get("cruise_ft", 0) or 0)
            except (TypeError, ValueError):
                continue
            if 1000 <= candidate <= 59000:
                exact = candidate
                break
        inferred = max((f.alt_ft for f in fixes
                        if f.kind != "apt"
                        and not self._RUNWAY_IDENT.match(f.ident)
                        and f.alt_ft > origin_ft),
                       default=0)
        return Route(fixes=tuple(fixes),
                     origin=airports[0] if airports else "",
                     destination=airports[-1] if airports else "",
                     cruise_ft=exact or inferred,
                     cruise_exact=bool(exact),
                     source="sim")

    def _use_pln_plan(self, path: str) -> None:
        """The simulator's active .pln as the flight's route.

        Loaded once per file: the same path at the same modified time is
        the same plan, and never reparsed. A route the pilot loaded by
        hand is only replaced when the simulator's plan itself changes --
        which is exactly the moment the sim's plan is the newer one.
        """
        now = time.monotonic()
        if path == getattr(self, "_sim_plan_path", "") and now - getattr(self, "_sim_plan_stat_at", 0.0) < 2.0:
            return
        self._sim_plan_stat_at = now
        try:
            mtime = os.path.getmtime(path)
        except OSError:
            return
        uploaded = getattr(self.source, "_pln_uploaded", "")
        if uploaded and os.path.normcase(os.path.abspath(path)) == os.path.normcase(os.path.abspath(uploaded)):
            # The active .pln is the one this engine wrote for
            # ``FlightPlanLoad`` -- the echo of the upload, not a plan
            # the pilot loaded. Adopting it would reset a live session
            # over its own upload.
            self._sim_plan_path = path
            self._sim_plan_mtime = mtime
            return
        if path == self._sim_plan_path and mtime == self._sim_plan_mtime:
            return
        try:
            with open(path, encoding="utf-8", errors="replace") as f:
                text = f.read(65536)
        except OSError:
            text = ""
        if "Route loaded by MeridianATC" in text:
            # The same echo as the ``_pln_uploaded`` path check, but
            # carried inside the file: the simulator still names the
            # upload the active plan when a new session starts, and
            # ``_pln_uploaded`` died with the session that wrote it.
            # Without this, the engine's own route lands back here as
            # if the pilot had filed it -- a flight filed LEVX-LECO was
            # cleared to LPPT this way.
            self._sim_plan_path = path
            self._sim_plan_mtime = mtime
            return
        try:
            described = self.load_route_file(path)
        except Exception as exc:
            log.info("simulator flight plan %s could not be loaded: %s",
                     path, exc)
            return
        self._sim_plan_path = path
        self._sim_plan_mtime = mtime
        self.emit("info", f"Flight plan from the simulator: {described}",
                  key="log.simplan")

    def _upload_fms_plan(self, route) -> None:
        """The same plan into the simulator's own box, so the FMS flies
        what the engine thinks was filed -- the chained legs included.

        Every route adoption lands here through ``use_route``: the OFP,
        a .pln loaded by hand, a typed string, the next leg's DCT, the
        en-route re-plan. Two of them are skipped: a route the simulator
        itself reported (``source="sim"``, or anything adopted under the
        flag -- on MSFS it would otherwise rewrite the very file the
        readback is parked on), and a link that cannot take a plan, whose
        sources simply lack ``load_fms_plan``.
        """
        if route is None or route.source == "sim" or not route.fixes:
            return
        if getattr(self, "_adopting_sim_plan", False):
            return
        loader = getattr(self.source, "load_fms_plan", None)
        if not callable(loader):
            return
        try:
            loaded = loader(route)
        except Exception:
            log.debug("the simulator's FMS load raised", exc_info=True)
            return
        if loaded:
            # X-Plane answers through the plugin's rolling FMS snapshot,
            # so the write has no request/response pairing. For the next
            # few polls the box may still show either the old plan or the
            # echo of this one; neither is a new pilot-filed flight.
            self.source._fms_written = True
            self.source._fms_written_until = time.monotonic() + 30.0
        decision("route", event="fms_loaded" if loaded else "fms_refused",
                 source=route.source, route=route.described())

