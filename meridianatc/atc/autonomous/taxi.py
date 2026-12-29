from __future__ import annotations

import math

from ._shared import (
    AutonomousPhase,
    Phase,
    auto_nav,
    haversine_nm,
    log,
    time,
)
from .ground_math import (
    _bounded_intercept,
    _pursuit_leg,
    crossing_hold_geometry,
)
from .shared_helpers import castor_rate_cap, surface_friction_for


class TaxiMixin:
    # -- taxi -----------------------------------------------------------------

    # Far enough off the cleared route that aiming for it is a diagonal
    # across the apron -- through whatever scenery the taxiway graph does
    # not know is there. Closer than this the aeroplane rejoins; past it
    # it stops, because a stopped aeroplane hits nothing.
    OFF_PATH_STOP_M = 50.0
    REJOIN_M = 15.0

    # The corridor the cleared route is given the benefit of: narrower than
    # a parallel taxiway's spacing, wide enough that an aeroplane ahead on
    # the same line is seen, and the look ahead is far enough to stop for
    # whatever is coming the other way rather than meet it.
    CONFLICT_CORRIDOR_M = 30.0
    CONFLICT_LOOK_M = 90.0
    # The hold is the route's last point -- the holding point the planner
    # picked: stop with the nose just short of the bars, not a taxiway
    # length back from them. The sim reports the aeroplane's datum, not
    # its nose, so the datum's distance is the class's own nose radius
    # plus the margin the paint deserves.
    HOLD_BARS_MARGIN_M = 4.0
    # Held off the cleared line this long, the route is asked for again:
    # planned from where the aeroplane actually is, it is a route it can
    # rejoin rather than one it holds short of for ever. There is no
    # count after which the crew gives up on the taxi; each spaced call
    # is a fresh attempt on the frequency.
    REASK_AFTER_S = 60.0

    # The pedal check every taxi begins with: once the aeroplane is
    # rolling, the brakes are squeezed once -- a pedal that answers
    # nothing is found on the ramp, not at the holding bars.
    BRAKE_CHECK_KT = 3.0
    BRAKE_CHECK_S = 1.5
    BRAKE_CHECK_PRESS = 0.4

    # A corner this sharp is not shown to the pursuit until nearly under
    # the nose -- a target seen around the bend early is the cut that
    # leaves the pavement inside the turn -- and it is arrived at no
    # faster than its entry in CORNER_SLOW: both sims shed nosewheel
    # authority with the knots, so the turn radius is the speed's, not
    # the tiller's. The hysteresis is what a later leg of the same route
    # must clear to take the pick -- the teleport between an apron's
    # parallel lanes that put the swing on in the first place.
    CORNER_LOOK_M = 100.0
    CORNER_CUT_DEG = 45.0
    CORNER_LEAD_SCALE = 1.0
    CORNER_MIN_LA_M = 18.0
    CORNER_OVER_DEG = 25.0
    CORNER_AIM_M = 20.0
    NEAREST_SKIP_M = 6.0
    # A stand is a point, not a fifty-metre neighbourhood: the generic
    # pursuit's "reached" answer is for route legs. Inbound the aeroplane
    # creeps until the datum is on the parking position, then stops.
    STAND_REACHED_M = 6.0
    # A small overshoot is stopped, not orbited: once the parking
    # position is astern, steering back at it is a U-turn across the
    # apron. The first fifteen metres are still the stand's own
    # manoeuvring area; past them the route-refresh logic owns the
    # recovery.
    STAND_OVERSHOOT_M = 15.0
    # (degrees, knots): a vertex is arrived at this fast -- a hairpin at
    # walking pace, a mild bend barely under taxi speed -- plus the run
    # in metres at CORNER_BRAKE_KT_M sheds beforehand: shallow enough
    # that the demand drops under the brakes' threshold well before the
    # vertex, the way a crew is slowed before the turn, not in it. The
    # last CORNER_FULL_M is owed the corner's figure itself, so the
    # arrival is on the number, not still a knot or two over.
    CORNER_SLOW = ((110.0, 2.5), (70.0, 4.0), (40.0, 6.0), (20.0, 8.0))
    CORNER_BRAKE_KT_M = 0.1
    CORNER_FULL_M = 8.0

    def _s_turn_state(self):
        """The per-aeroplane see-over-the-nose S-turn phase/amplitude."""
        tracker = getattr(self, "_s_turn", None)
        if tracker is None:
            from .. import tailwheel as _tw
            tracker = self._s_turn = _tw.STurnState()
        return tracker

    def _crossing_hold_geometry(self, state, half_width_m: float,
                                gs_kt: float | None = None):
        """Shared crossing stop/request thresholds for this aeroplane."""
        bars = self._bars_stop_m() if hasattr(self, "_bars_stop_m") else 0.0
        gs = (float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
              if gs_kt is None else float(gs_kt))
        grip = surface_friction_for(self, state)
        return crossing_hold_geometry(half_width_m, bars, gs, grip)

    def _reset_route_steering(self) -> None:
        """Clear stale taxi steering memory when the route is replaced."""
        reset = getattr(self, "_reset_steer_memory", None)
        if callable(reset):
            reset()

    def _runway_crossing_ahead(self) -> bool:
        """Whether a runway crossing still stands between the aeroplane
        and the end of its outbound taxi.

        The distinction matters because both holds are physically a stop
        at runway bars: one is the departure runway's holding point, the
        other is still the taxi clearance. Only the first belongs to the
        tower's ready-for-departure exchange.
        """
        session = getattr(self, "session", None)
        if session is None:
            return False
        ahead = getattr(session, "runway_crossing_ahead", None)
        if callable(ahead):
            try:
                return bool(ahead())
            except Exception:
                log.debug("could not ask whether a crossing is ahead",
                          exc_info=True)
        pending_crossing = getattr(session, "pending_crossing", None)
        try:
            pending = pending_crossing() if callable(pending_crossing) else ""
        except Exception:
            log.debug("could not ask which runway crossing is pending",
                      exc_info=True)
            pending = ""
        return bool(pending or getattr(session, "crossing_granted", "")
                    or getattr(session, "hold_short_of", ""))

    def _pending_crossing_distance(self, state):
        """(centreline metres, half-width metres) for the route's next
        uncrossed runway, or None when there is no hold to work.

        The taxi route's end is the departure runway's holding point; a
        runway crossed on the way is not that end, so the end-of-route
        slow-down alone is not what protects it. The ground controller
        grants the crossing once the aeroplane is near the strip -- this
        distance is what lets the FO stop at the edge and wait for that
        grant rather than discover it from the incursion call.
        """
        session = self.session
        pending_crossing = getattr(session, "pending_crossing", None)
        runway = (pending_crossing() if callable(pending_crossing)
                  else "") or getattr(session, "hold_short_of", "")
        if not runway or getattr(session, "crossing_granted", ""):
            return None
        if self._taxi_issuing_position() is None:
            # A runway crossing clearance exists only where a controlled
            # surface position exists to issue it. At an uncontrolled or
            # advisory field the crew checks and crosses on its own
            # authority; treating the published strip as an ATC hold here
            # parks the aeroplane for a grant nobody can ever give.
            return None
        airport = (getattr(session, "departure", None)
                   or self._get_current_airport())
        ask = getattr(getattr(self, "brain", None), "ground_layout", None)
        if airport is None or self.navdb is None:
            return None
        try:
            layout = ask(airport.ident) if callable(ask) else None
            if layout is None:
                # No-sim has no taxiway graph, but the crossing strip is
                # still published geometry. An empty layout is only the
                # airport-centred projection ``runway_lines`` needs.
                from ..ground import GroundLayout
                layout = GroundLayout(airport.ident, airport.lat,
                                      airport.lon, [], [], [], [])
            from ...navdata.db import normalize_runway
            from .. import taxi as taxiplan
            wanted = normalize_runway(runway)
            lines = taxiplan.runway_lines(
                layout, self.navdb.runways(airport.ident))
            line = next((one for one in lines if wanted in one.ends), None)
            if line is None:
                return None
            return (taxiplan.distance_to_line(
                layout, line, state.latitude, state.longitude),
                    line.half_width_m)
        except Exception:
            log.debug("could not measure the pending runway crossing",
                      exc_info=True)
            return None

    def _crossing_strip_position(self, state, runway: str):
        """Distance, half-width, side and lateral extent on a crossing runway."""
        session = self.session
        airport = (self._get_current_airport()
                   or getattr(session, "departure", None)
                   or getattr(session, "destination", None))
        ask = getattr(getattr(self, "brain", None), "ground_layout", None)
        if airport is None or self.navdb is None:
            return None
        try:
            layout = ask(airport.ident) if callable(ask) else None
            if layout is None:
                from ..ground import GroundLayout
                layout = GroundLayout(airport.ident, airport.lat,
                                      airport.lon, [], [], [], [])
            from ...navdata.db import normalize_runway
            from .. import taxi as taxiplan
            wanted = normalize_runway(runway)
            lines = taxiplan.runway_lines(
                layout, self.navdb.runways(airport.ident))
            line = next((one for one in lines if wanted in one.ends), None)
            if line is None:
                return None
            point = layout.to_xy(state.latitude, state.longitude)
            dx, dz = line.b[0] - line.a[0], line.b[1] - line.a[1]
            length = math.hypot(dx, dz)
            if length <= 0.0:
                return None
            along = ((point[0] - line.a[0]) * dx
                     + (point[1] - line.a[1]) * dz) / length
            signed = ((point[0] - line.a[0]) * dz
                      - (point[1] - line.a[1]) * dx) / length
            extent = -15.0 <= along <= length + 15.0
            side = 0 if abs(signed) < 1.0 else (1 if signed > 0.0 else -1)
            distance = (taxiplan.distance_to_line(
                layout, line, state.latitude, state.longitude)
                if not extent or along < 0.0 or along > length
                else abs(signed))
            return distance, line.half_width_m, side, extent
        except Exception:
            log.debug("could not measure the crossing runway", exc_info=True)
            return None

    def _report_crossing_vacated(self, state) -> None:
        """Report a granted crossing vacated only after reaching the far side.

        The controller spends a crossing when it hears the required report.
        Merely leaving the strip back on the near side is not a crossing, so
        the report is keyed to the side the grant was received on flipping.
        """
        runway = str(getattr(self.session, "crossing_granted", "") or "")
        if not runway:
            self._crossing_vacate = None
            return
        measured = self._crossing_strip_position(state, runway)
        if measured is None:
            return
        distance, half_width_m, side, extent = measured
        track = getattr(self, "_crossing_vacate", None)
        if not isinstance(track, dict) or track.get("runway") != runway:
            track = {"runway": runway, "start": 0, "inside": False,
                     "reported": False}
            self._crossing_vacate = track
        if side and not track.get("start"):
            track["start"] = side
        if extent and distance <= half_width_m + 2.0:
            track["inside"] = True
        if track.get("reported") or not track.get("inside") \
                or not track.get("start") or not extent:
            return
        if side and side != int(track["start"]) \
                and distance > half_width_m + 15.0:
            if self._fo_say("vacated"):
                track["reported"] = True

    def _taxi_along_path(self, state, outbound: bool) -> None:
        """Follow ``session.taxi_path`` at taxi speed, or hold short.

        Outbound the path ends at the holding point; inbound it ends at
        the stand. With no path (an invented route) the aeroplane steers
        for the runway's threshold outbound, and holds once there -- it
        does not invent a taxiway.
        """
        from .. import tailwheel as _tw
        if getattr(self, "_flight_control_check_active", False):
            # The free-and-correct check owns all three axes while it is
            # sweeping them. Taxi holds still and brakes; it must not
            # centre or steer through the evidence being gathered.
            self._stop(state)
            return
        path = list(getattr(self.session, "taxi_path", None) or [])
        if not getattr(state, "taxi_light", False):
            # The light a moving aeroplane shows, whatever the checklist
            # left unsaid -- "as required" answers on some types never
            # reach a switch, and a dark aeroplane on the taxiway is how
            # ground collisions start.
            self.director.taxi_light(True)
        # A runway crossed on the way, granted or simply met, is strobes
        # on until the far side is behind it.
        self._clearance_strobes(state)
        self._report_crossing_vacated(state)
        if getattr(self.session, "hold_position", False):
            # "Hold position" is a stop where you are, not a hold at the
            # route's end: the brakes go on until the next movement
            # instruction -- a new route, a crossing grant, a line-up
            # or the takeoff word -- releases it.
            self._stop(state)
            return
        if not path or len(path) < 2:
            self._taxi_without_path(state, outbound)
            return

        # A new clearance is a new walk from the start.
        if getattr(self, "_taxi_route", None) is not self.session.taxi_path:
            self._taxi_route = self.session.taxi_path
            self._taxi_progress = 0
            self._off_path_since = 0.0
            self._taxi_reask = False
            self._stand_overshot = False
            self._reset_route_steering()

        # The walk only moves forward: the nearest segment of what is
        # left, never of what is behind. A whole-path search re-picks a
        # nearer parallel leg or a segment already passed, and the
        # pursuit target teleporting between them is the weave that
        # leaves the taxiway.
        at = min(getattr(self, "_taxi_progress", 0), len(path) - 2)
        remaining_path = path[at:]
        # The pursuit's lead scales with speed -- thirty metres at a
        # standstill, about eight seconds of travel once rolling -- so a
        # slow aeroplane rejoins instead of cutting every junction the
        # way a fixed airliner lookahead does.
        gs = state.ground_speed_kt or 0.0
        castoring = _tw.is_castoring(state)
        # Thirty metres of pursuit lead is an airliner apron habit. In a
        # light aeroplane's tie-down rows the legs themselves are barely
        # that long, so the fixed floor looks through the first two
        # corners and the pursuit cuts across whatever stands between
        # them. A castering nosewheel aeroplane uses the short lead its
        # walking-speed turn can actually follow.
        lookahead_floor = 10.0 if castoring else 30.0
        lookahead = max(lookahead_floor, min(auto_nav.TAXI_LOOKAHEAD_M,
                                gs * 1.852 * 8.0 / 3.6))
        # The corners the rest of the route turns at, nearest first:
        # they set the speed the vertex is arrived at, and a sharp one
        # is not shown to the pursuit early -- a target seen around the
        # bend while still a taxiway off is the cut into whatever the
        # corner holds.
        corners = auto_nav.turns_ahead(
            state.latitude, state.longitude, remaining_path,
            self.CORNER_LOOK_M, skip_penalty_m=self.NEAREST_SKIP_M)
        corner_at = next((d for d, deg in corners
                          if abs(deg) >= self.CORNER_CUT_DEG), None)
        if corner_at is not None:
            # The pursuit may see around the corner by the radius the
            # turn will actually be made at: a target further into the
            # new leg only looks like a short cut -- taking it is what
            # started the swing -- while one held nearer the vertex is
            # answered so late the nose swings wide of the far leg.
            rate_dps = castor_rate_cap(self, state, gs)
            radius_m = ((gs * 1.852 / 3.6)
                        / max(0.05, math.radians(rate_dps))
                        if gs > 1.5 else 6.0)
            lead = max(4.0, radius_m * self.CORNER_LEAD_SCALE)
            # At the vertex itself the lead is a floor of its own: a
            # target a handful of metres on can sit behind the
            # aeroplane's own overshoot, and a pursuit point behind is
            # the demand that drags the nose the wrong way round.
            lookahead = min(lookahead, max(
                self.CORNER_MIN_LA_M, corner_at + lead))
        steer = auto_nav.path_steering(
            state.latitude, state.longitude, remaining_path,
            lookahead_m=lookahead, skip_penalty_m=self.NEAREST_SKIP_M)
        if steer is None or steer.get("heading") is None:
            self._stop(state)
            return
        self._taxi_progress = at + steer["nearest"]

        # Off the route the fixed lookahead is a diagonal across the
        # apron. Near the line, rejoin it gently; far from it the line
        # back is scenery the graph does not know, and the aeroplane
        # stops rather than find out what.
        off = abs(steer["cross_track_m"])
        if off > self.OFF_PATH_STOP_M:
            now = time.monotonic()
            since = getattr(self, "_off_path_since", 0.0)
            stranded = bool(since) and now - since > 2.0 * self.REASK_AFTER_S
            if not stranded and not getattr(self, "_taxi_rejoin_override", False):
                self._stop(state)
            if not getattr(self, "_off_path_since", 0.0):
                self._off_path_since = now
            elif now - self._off_path_since > self.REASK_AFTER_S \
                    and self._taxi_issuing_position() is not None:
                # Stopped where no rejoin is safe: asking for the route
                # again gets one planned from where the aeroplane is,
                # which is a route it can follow rather than a line to
                # hold short of for ever. The clock restarts so the
                # flag is raised once per hold, not once a tick.
                log.info("off the taxi route for %.0f s: asking for "
                         "the route again", now - self._off_path_since)
                self._taxi_reasks = getattr(self, "_taxi_reasks", 0) + 1
                self._taxi_reask = True
                self._off_path_since = now
                # The fresh route is planned from the nearest taxiway
                # node, not the tyres -- the hold that re-asked for it
                # would re-trigger on its own first leg for ever. Once
                # the chart has answered, the crew drives back to the
                # line it was given at walking pace: an apron is a
                # surface for taxiing on, and a pilot who strays off
                # the paint does not shut down where he stands.
                self._taxi_rejoin_override = True
            elif now - self._off_path_since > self.REASK_AFTER_S \
                    and outbound \
                    and self._taxi_issuing_position() is None \
                    and self._self_plan_taxi(state):
                # Nobody to ask and no rejoin: the crew's own chart
                # replaces the route that stranded it.
                log.info("off the taxi route for %.0f s with nobody to "
                         "ask: replanned on the airport diagram",
                         now - self._off_path_since)
                self._off_path_since = now
                self._taxi_rejoin_override = True
            warned_at = getattr(self, "_off_path_warned_at", 0.0)
            if now - warned_at > 15.0:
                self._off_path_warned_at = now
                log.warning(
                    "the aeroplane is %.0f m off the taxi route (heading "
                    "%.0f for %.0f, leg %d of %d); holding rather than "
                    "crossing the apron",
                    off, state.heading_true or 0.0,
                    steer["heading"] or 0.0,
                    getattr(self, "_taxi_progress", 0), len(path) - 1)
            if not stranded and not getattr(self, "_taxi_rejoin_override", False):
                # A crew unsure of its position stops while the chart or
                # the tower answers -- the pushback released the brake
                # and nothing in this early return ever re-engaged it,
                # so a held aeroplane at idle power kept creeping across
                # the apron (the live Baron drifted past 600 m off its
                # route while "holding").
                self._stop(state)
                return
            # No crew is abandoned in the runway safety area because a
            # route refresh never arrives. Creep back to the taxiway at a
            # walking pace; remaining stopped was the LOWS failure mode.
            self._stranded_rejoin = True
        else:
            self._off_path_since = 0.0
            self._taxi_rejoin_override = False
        rejoining = off > self.REJOIN_M
        if not rejoining:
            self._stranded_rejoin = False
        if rejoining:
            rejoin = auto_nav.path_steering(
                state.latitude, state.longitude, remaining_path,
                lookahead_m=min(30.0, off))
            if rejoin is not None and rejoin.get("heading") is not None:
                steer["heading"] = rejoin["heading"]

        # The pursuit's ask, bounded against the leg's own direction: a
        # point beside the line is rejoined at a steady intercept, not
        # steered at whatever bearing the lookahead happens to publish.
        leg_hdg = _pursuit_leg(steer["heading"], remaining_path,
                               steer["nearest"])
        steer["heading"] = _bounded_intercept(
            steer["heading"], leg_hdg, rejoining)

        # And in a real corner the turn onto the new leg is ordered at
        # the arc's tangent point, not waited for: a pursuit point held
        # to the vertex is answered so late the nose is still a corner
        # behind when the apex passes, and the recovery swings wide of
        # the far leg. Through the corner the ask may not run further
        # round than the exit leg plus a corner's width of over-swing --
        # the chase for a target already astern is what drags the
        # aeroplane across the new line instead of onto it.
        if corner_at is not None:
            near = min(steer["nearest"], len(remaining_path) - 2)
            leg_now = auto_nav.bearing_deg(
                remaining_path[near][0], remaining_path[near][1],
                remaining_path[near + 1][0], remaining_path[near + 1][1])
            leg_out, corner_deg, vtx_i = leg_now, 0.0, near + 1
            for _, deg in corners:
                leg_out = (leg_out + deg) % 360.0
                if abs(deg) >= self.CORNER_CUT_DEG:
                    corner_deg = deg
                    break
                vtx_i += 1
            vtx = remaining_path[min(vtx_i, len(remaining_path) - 1)]
            err = ((steer["heading"] - leg_out + 540.0) % 360.0) - 180.0
            tangent_m = radius_m * min(
                1.0, abs(math.tan(math.radians(corner_deg / 2.0))))
            if corner_at <= tangent_m * 1.15 + 3.0:
                # The vertex is inside the arc now: aim a corner's
                # length down the new leg, the heading the turn exits
                # on, and let the pursuit's own intercept pull it onto
                # the line.
                ahead = auto_nav.project(
                    vtx[0], vtx[1], leg_out, self.CORNER_AIM_M / 1852.0)
                steer["heading"] = auto_nav.bearing_deg(
                    state.latitude, state.longitude, ahead[0], ahead[1])
                err = ((steer["heading"] - leg_out + 540.0) % 360.0) \
                    - 180.0
            if auto_nav.turn_is_ambiguous(corner_deg):
                # A 180-degree reversal's side is ambiguous from its angle
                # alone: use the committed turn if there is one, else a
                # symmetric bound -- never a one-sided clamp that biases
                # one hairpin direction over the other.
                commit_side = getattr(self, "_turn_commit", 0)
                if commit_side > 0:
                    err = min(err, self.CORNER_OVER_DEG)
                elif commit_side < 0:
                    err = max(err, -self.CORNER_OVER_DEG)
                else:
                    err = max(-self.CORNER_OVER_DEG,
                              min(self.CORNER_OVER_DEG, err))
            elif corner_deg > 0.0:
                err = min(err, self.CORNER_OVER_DEG)
            else:
                err = max(err, -self.CORNER_OVER_DEG)
            steer["heading"] = (leg_out + err) % 360.0

        # The corridor the rest of the route runs through: whatever is on
        # it ahead -- head-on, crossing, or stopped -- is given way to
        # rather than met. The AI gives the pilot the same courtesy at
        # 35 m; the FO stops further out than that, so in a head-on it is
        # the one already holding when the other aeroplane arrives.
        if self._yield_to_traffic(state, remaining_path):
            self._stop(state)
            warned_at = getattr(self, "_yield_warned_at", 0.0)
            if time.monotonic() - warned_at > 30.0:
                self._yield_warned_at = time.monotonic()
                log.info("traffic on the taxi route ahead: holding")
            return

        # Slow for the end of the route, and for corners: the turn the
        # path asks for sets the speed before the steering has to make
        # it, so a sharp corner is arrived at slowly instead of scrubbed
        # through fast.
        remaining = steer["remaining_m"]
        # The route's last point, as the crow flies: the outbound hold is
        # judged by distance to the bars, not path left, so a curved last
        # leg still stops with the nose at them.
        end_m = haversine_nm(state.latitude, state.longitude,
                             path[-1][0], path[-1][1]) * 1852.0
        turn = abs((steer["heading"] - (state.heading_true or 0.0)
                    + 540.0) % 360.0 - 180.0)
        target_kt = self._expedite_kt(state, self.performance.taxi_kt)
        if getattr(self, "_stranded_rejoin", False):
            target_kt = min(target_kt, 2.5)
        if rejoining:
            # Back to the line at walking pace: crossing the apron is a
            # job for the slowest speed the aeroplane will hold.
            target_kt = min(target_kt, 5.0)
        if remaining < 60.0 or turn > 60.0:
            target_kt = min(target_kt, max(2.5, target_kt * 0.5))
        if turn > 90.0:
            # Nearly reversed: the turn itself is the job, at walking
            # pace. Driven faster the rotation outruns the stale ticks
            # and the aeroplane orbits the point instead of lining up.
            target_kt = min(target_kt, 2.5)
        if _tw.is_castoring(state):
            # A castered nosewheel has no tiller authority to trade
            # against speed: the inside brake is both steering and drag,
            # and adding taxi speed through a sharp turn is what pivots
            # the SR22 around the braked wheel. Keep genuinely sharp
            # corners at walking pace rather than merely below cruise
            # taxi speed.
            if turn > 45.0:
                target_kt = min(target_kt, 2.0)
            elif turn > 20.0:
                target_kt = min(target_kt, 3.0)
        if turn > 20.0:
            target_kt = min(target_kt, max(
                4.0, target_kt * (1.0 - (turn - 20.0) / 80.0)))
        # The corner's own ask: the knots it can be made at, paid out in
        # the metres before it -- a sharp turn arrived at with taxi
        # speed is the wide swing, not the corner. The ramp is shallow
        # enough that the ask falls under the aeroplane early enough for
        # the brakes to make it, not just to wish it.
        corner_cap = None
        nearest_corner_m = None
        for at_m, deg in corners:
            for need_deg, corner_kt in self.CORNER_SLOW:
                if abs(deg) >= need_deg:
                    nearest_corner_m = at_m if nearest_corner_m is None \
                        else min(nearest_corner_m, at_m)
                    cap = corner_kt + max(0.0, at_m - self.CORNER_FULL_M) \
                        * self.CORNER_BRAKE_KT_M
                    corner_cap = cap if corner_cap is None \
                        else min(corner_cap, cap)
                    break
        if corner_cap is not None:
            target_kt = min(target_kt, corner_cap)
        crossing = None
        crossing_hold_m = 0.0
        crossing_request_m = 0.0
        stand_reached_m = self._stand_reached_m()
        stand_overshoot_m = self._stand_overshoot_m(stand_reached_m)
        if outbound:
            crossing_ahead = self._runway_crossing_ahead()
            crossing = self._pending_crossing_distance(state)
            if crossing is not None:
                crossing_m, half_width_m = crossing
                (crossing_hold_m, crossing_stop_m,
                 crossing_request_m) = self._crossing_hold_geometry(
                    state, half_width_m)
                if crossing_m <= crossing_stop_m:
                    target_kt = 0.0
                elif crossing_m < crossing_request_m + 120.0:
                    target_kt = min(target_kt, 4.0)
            # Creep the last metres to the bars instead of stopping a
            # taxiway short of them.
            if end_m <= self._bars_stop_m() and not crossing_ahead:
                # The departure hold is only a stop once every crossing on
                # the way to it is behind. Where the crossing runway's bars
                # and the departure bars sit in the same patch of pavement,
                # stopping for the route end first strands the aeroplane
                # short of a crossing it has already been cleared across.
                target_kt = 0.0
            elif end_m < 60.0:
                target_kt = min(target_kt, 4.0)
        elif end_m <= stand_reached_m:
            target_kt = 0.0
        elif end_m < 100.0:
            # Parking speed is owed before the lead-in corner, not only
            # after the turn: a stand reached still fast is a stand
            # already behind by the time the brakes have done their work.
            target_kt = min(target_kt, max(2.5, end_m * 0.05))
        if not outbound and target_kt > 0.0 and remaining < 25.0:
            # Not the neighbourhood of the stand -- on it. Keeping this
            # standalone ensures the final 25 m along the path always caps
            # speed to 2.5 kt even when slightly off-path.
            target_kt = min(target_kt, 2.5)
        if (not outbound and end_m < 60.0 and hasattr(self, "_on_water")
                and self._on_water(state)):
            target_kt = min(target_kt, 2.5)
        past_stand = bool(getattr(self, "_stand_overshot", False))
        if (not outbound and end_m <= stand_overshoot_m
                and remaining <= 1.0):
            past_stand = self._stand_overshot = True
        if past_stand:
            target_kt = 0.0

        if target_kt <= 0.0:
            self._stop(state)
        else:
            now = time.monotonic()
            # The brake check rides the steering rather than replacing
            # it: the pedals are squeezed once as the roll begins, and
            # the aeroplane keeps tracking the line through it.
            until = getattr(self, "_brake_check_until", 0.0)
            if not getattr(self, "_brake_checked", False):
                if not until and gs >= self.BRAKE_CHECK_KT:
                    until = self._brake_check_until = now + \
                        self.BRAKE_CHECK_S
                if until and now >= until:
                    self._brake_checked = True
                    self._brake_check_until = 0.0
                    until = 0.0
            desired = steer["heading"]
            near_corner = nearest_corner_m is not None and nearest_corner_m < 40.0
            split_at = getattr(self.session, "taxi_split_at", None)
            near_split = (
                outbound and split_at is not None
                and haversine_nm(state.latitude, state.longitude,
                                 split_at[0], split_at[1]) * 1852.0 < 90.0
            )
            near_hold = (
                end_m < 60.0 or remaining < 60.0 or near_split
                or (crossing is not None
                    and crossing[0] < crossing_request_m + 60.0)
            )
            on_water_now = (self._on_water(state)
                            if hasattr(self, "_on_water")
                            else int(getattr(state, "surface_type", -1)
                                     or -1) == 2)
            if _tw.is_tailwheel(state):
                # The nose hides the taxiway ahead: a taildragger taxes
                # a slow S so the pilot sees past it. The phase advances
                # by distance, the amplitude ramps in and out rather
                # than jumping as a corner clears, and the weave is
                # suppressed near water/corners/holds. Advances even
                # when inactive so the ramp-out is continuous.
                s_active = (
                    not rejoining and not near_corner and not near_hold
                    and not until and turn < 20.0 and gs > 4.0
                    and not on_water_now
                    and not (corner_at is not None and corner_at < 40.0)
                )
                offset = self._s_turn_state().update(now, gs, s_active)
                if abs(offset) > 1e-9:
                    desired = (desired + offset) % 360.0
            # The situation's press on the steering ask: coming back to
            # the line from off it, or round a real corner, wants the
            # nose moved now; tracking the centre of a straight leg
            # wants the soft hand that does not chase the last degree.
            if rejoining or turn > 45.0:
                demand = 1.3
            elif turn < 5.0 and off < 4.0:
                demand = 0.8
            else:
                demand = 1.0
            # The inside wheel joins a real turn: at corner pace it is
            # how both sims let the nose come around, and its drag is
            # the corner's own slowing. And a slowdown that is owed is
            # braked for, not coasted toward: the ordinary deadband
            # would arrive still fast.
            cruise_taxi = self._expedite_kt(state, self.performance.taxi_kt)
            slowing = (
                (corner_cap is not None and corner_cap < cruise_taxi)
                or target_kt < cruise_taxi - 1.0
                or rejoining
            )
            cornering = rejoining or turn > 45.0 or (
                corner_at is not None and corner_at < 25.0)
            self._steer(state, desired, target_kt, demand=demand,
                        brake_turn=cornering,
                        brake_margin_kt=1.5 if slowing else 2.0)
            if until:
                self.director.throttle(0.0)
                self.director.brakes_split(self.BRAKE_CHECK_PRESS,
                                           self.BRAKE_CHECK_PRESS)

        # Outbound: stop short of a runway crossing the route was cleared
        # to hold at, and of the split point of a cut taxi.
        if outbound:
            if self.session.taxi_split_at is not None:
                lat, lon = self.session.taxi_split_at
                if haversine_nm(state.latitude, state.longitude,
                                lat, lon) * 1852.0 < 60.0:
                    # A taxiway hold, not the runway's: ground gives the
                    # rest of the route here, and HOLDING_SHORT is for
                    # the end of it.
                    self._held_at_split = True
                    self._goto_sub("hold_point")
                    return
            # At the bars the hold is a physical position, not a guess
            # after ten stationary seconds nearby: traffic or an obstruction
            # close to the bars is still taxiing, and must not be promoted
            # into ready-for-departure by a timer.
            bars_m = self._bars_stop_m()
            if end_m <= bars_m:
                self._held_at_split = False
                if self._runway_crossing_ahead():
                    # A stop at a crossing runway stays in the taxi flow:
                    # the crossing clearance and its readback release the
                    # same route, and only a stop past every crossing is
                    # the departure runway's hold.
                    return
                self._goto_sub("hold_point")
                self._transition(AutonomousPhase.HOLDING_SHORT)
                return
        else:
            # Inbound: the stand is the end of the path -- scaled to
            # stand/aircraft class rather than fixed at 6.0 m. Water ops
            # allow gentle drift (<= 1.5 kt) since there are no wheel brakes.
            dock_kt = 1.5 if (hasattr(self, "_on_water") and self._on_water(state)) else 1.0
            if (end_m <= stand_reached_m or past_stand) \
                    and (state.ground_speed_kt or 0.0) <= dock_kt:
                self._goto_sub("park")
                return

    def _lahso_stop_distance_m(self, state):
        """Metres still available before the acknowledged LAHSO point.

        The margin is the crossing strip's protection rather than the point
        itself: the aeroplane stops before the intersection, not with its
        nose in it. Once ATC releases the restriction the session fields are
        cleared and the ordinary rollout/taxi logic resumes.
        """
        session = getattr(self, "session", None)
        if session is None or not getattr(session, "lahso_runway", ""):
            return None
        lat = float(getattr(session, "lahso_lat", 0.0) or 0.0)
        lon = float(getattr(session, "lahso_lon", 0.0) or 0.0)
        if not lat or not lon or not getattr(state, "has_position", True):
            return None
        runway = getattr(session, "arrival_runway", "")
        airport = getattr(session, "destination", None)
        try:
            from ..circuit import runway_frame
            from ..final import final_for
            final = final_for(self.navdb, getattr(airport, "ident", ""), runway)
        except Exception:
            final = None
        along_nm = float(getattr(session, "lahso_distance_nm", 0.0) or 0.0)
        if final is not None and along_nm > 0.0:
            along, _across = runway_frame(
                state.latitude, state.longitude,
                final.lat, final.lon, final.course)
            remaining_nm = along_nm - along
            if remaining_nm <= 0.0:
                # Once the intersection is behind, continuing to brake for it
                # is not compliance; it is how the rollout is parked on the
                # active runway. The restriction matters only ahead of the
                # aeroplane.
                return None
            return max(0.0, remaining_nm * 1852.0 - 35.0)
        metres = haversine_nm(state.latitude, state.longitude,
                              lat, lon) * 1852.0
        return max(0.0, metres - 35.0)

    def _bars_stop_m(self) -> float:
        """Metres the datum keeps from the bars for the nose to sit just
        short of them.

        The sim reports where the datum is; the nose is the class's own
        radius ahead of it -- a piston's a couple of strides, an
        airliner's a bus length -- so the fixed metre stop that puts a
        transport at the paint parks a light aeroplane halfway down the
        link. Wake-heavy and super fly a little more nose.
        """
        from .. import aircraft_class as ac
        cls = getattr(self, "_aircraft_class", "") or ac.PISTON_SINGLE
        nose = ac.stand_radius_m(cls)
        wake = getattr(getattr(self.session, "aircraft", None), "wake", "")
        if wake == "super":
            nose += 10.0
        elif wake == "heavy":
            nose += 6.0
        return nose + self.HOLD_BARS_MARGIN_M

    def _expedite_kt(self, state, base_kt: float) -> float:
        """The taxi speed the tower's "expedite" buys, while it stands.

        The call has a shelf life (``session.expedite_until``): while it
        stands, and only on the runway it was called for, the aeroplane
        is taxied briskly -- about double the book's figure, capped
        where a laden aeroplane still holds the turnoffs. It decays back
        to the book's figure across the last seconds of the window
        rather than stepping off it, and it is nothing once the window
        or the runway has gone: the corners, the rejoin and the bars
        keep their own slowdowns on top of whatever this answers.
        """
        until = float(getattr(self.session, "expedite_until", 0.0) or 0.0)
        left = until - time.monotonic()
        if left <= 0.0 or not self._on_the_runway_now(state):
            return base_kt
        brisk = min(30.0, base_kt * 2.2)
        blend = min(1.0, left / 15.0)
        return base_kt + (brisk - base_kt) * blend

    def _on_the_runway_now(self, state) -> bool:
        """Whether the aeroplane is on a runway it was assigned.

        Where that cannot be told -- no position, no runway named --
        the expedite's own context answers for it: "expedite" is a
        runway call, so the benefit of the doubt is the runway's.
        """
        if not getattr(state, "has_position", False):
            return True
        session = self.session
        runways = ((session.departure, session.departure_runway),
                   (session.destination, session.arrival_runway))
        named = any(r for _, r in runways)
        if not named:
            return True
        from types import SimpleNamespace

        from ..occupancy import on_the_runway
        me = SimpleNamespace(
            latitude=state.latitude, longitude=state.longitude,
            altitude_ft=float(getattr(state, "altitude_ft", 0.0) or 0.0),
            on_ground=True,
            heading=float(getattr(state, "heading_true", 0.0)
                          or getattr(state, "heading_magnetic", 0.0) or 0.0),
            ground_speed_kt=0.0)
        return any(
            field is not None and runway
            and on_the_runway(self.navdb, field, runway, [me])
            for field, runway in runways)

    def _clearance_strobes(self, state) -> None:
        """Strobes for a clearance, or a runway, the aeroplane is on.

        The switch is the clearance and the pavement, not the phase: on
        the moment the line-up, takeoff or runway-crossing clearance is
        in hand -- the call a crew makes before the bars -- and on for
        any runway the aeroplane stands on, granted or simply met,
        because the strip itself is what they warn of. A light the
        crossing burned goes out once the far side is behind it; one
        the checklist or the departure burned stays for whoever owns
        it -- the rollout's own clear-of-runway rule, or the parking
        checklist.
        """
        session = self.session
        departing = getattr(session, "lined_up", False) \
            or getattr(session, "cleared_takeoff", False) \
            or getattr(session, "phase", None) in (
                Phase.LINED_UP, Phase.TAKEOFF)
        crossing = bool(getattr(session, "crossing_granted", "")) \
            or bool(getattr(session, "occupying_runway", ""))
        lit = bool(getattr(state, "strobe_light", False))
        if (departing or crossing) and not lit:
            self.director.strobes(True)
            self._strobe_for_crossing = crossing and not departing
        elif lit and not departing and not crossing:
            if getattr(self, "_strobe_for_crossing", False):
                # Vacated the strip the grant was for: the crossing's
                # own lights go out with it.
                self.director.strobes(False)
            self._strobe_for_crossing = False
        elif lit:
            # Lit some other way -- the checklist's -- but burning
            # through a crossing all the same: the crossing keeps the
            # off owed.
            self._strobe_for_crossing = crossing and not departing

    def _yield_to_traffic(self, state, path) -> object | None:
        """The first aeroplane on the corridor the route uses, if any.

        ``path`` is what is left of the route in lat/lon. On any failure
        to look, the answer is none: a picture that cannot be read is not
        a reason to park for ever.
        """
        try:
            found = auto_nav.traffic_ahead(
                state.latitude, state.longitude, list(path),
                self._surface_contacts(),
                corridor_m=self.CONFLICT_CORRIDOR_M,
                look_m=self.CONFLICT_LOOK_M)
        except Exception:
            log.debug("could not look up the taxi route's traffic",
                      exc_info=True)
            return None
        return found[0][0] if found else None


    def _offside_runway_hold_point(self, state):
        """A no-chart holding point beside the departure threshold.

        The runway threshold itself is pavement the taxi clearance does not
        authorise. With no taxiway graph the crow-line to it joins the strip
        long before the holding point -- exactly a runway incursion. Keep the
        invented taxi on the same side of the centreline as the aeroplane and
        aim for a point clear of the edge, just short of the threshold.
        """
        rwy_lat = getattr(self.state, "runway_lat", None)
        rwy_lon = getattr(self.state, "runway_lon", None)
        course = float(getattr(self.state, "runway_heading", 0.0) or 0.0)
        if rwy_lat is None or rwy_lon is None or not (rwy_lat or rwy_lon) \
                or course <= 0.0:
            return None
        try:
            from ..circuit import runway_frame
            _along, across = runway_frame(
                state.latitude, state.longitude, rwy_lat, rwy_lon, course)
        except Exception:
            across = 0.0
        side = 1.0 if across >= 0.0 else -1.0
        width_m = (float(getattr(self.state, "runway_width_ft", 0.0)
                          or 100.0) * 0.3048)
        lateral_m = max(self._clear_of_runway_m(), width_m * 0.5 + 25.0)
        back_m = max(20.0, self._bars_stop_m())
        back = auto_nav.project(rwy_lat, rwy_lon,
                                (course + 180.0) % 360.0, back_m / 1852.0)
        side_hdg = (course + (90.0 if side > 0.0 else -90.0)) % 360.0
        return auto_nav.project(back[0], back[1], side_hdg,
                                lateral_m / 1852.0)

    def _taxi_without_path(self, state, outbound: bool) -> None:
        """No simulator taxiway route: steer at the runway, hold short."""
        self._clearance_strobes(state)
        if outbound:
            self._find_runway(state)
            if self.session.cleared_takeoff or self.session.phase in (
                    Phase.HOLDING_SHORT, Phase.LINED_UP, Phase.TAKEOFF):
                self._transition(AutonomousPhase.LINE_UP)
                return
            if self.state.runway_heading <= 0:
                return
            # Where nobody issues a route -- an empty frequency, an
            # advisory service -- the taxi is the crew's own navigation,
            # and where the airport's own taxiways are known it is
            # flown on them rather than straight across the apron.
            if self._taxi_issuing_position() is None:
                if self._self_plan_taxi(state):
                    return
                # Still reading the field's taxiways is not "there are
                # none": the straight line is for the read that came
                # back empty, not the one that has not come back yet.
                if self._layout_still_coming():
                    self._stop(state)
                    return
            rwy_lat = self.state.runway_lat
            rwy_lon = self.state.runway_lon
            if rwy_lat is not None and rwy_lon is not None \
                    and (rwy_lat or rwy_lon):
                # A heading is not a route, and the threshold itself is
                # runway pavement. Invent the hold beside it instead: the
                # crow-line to the threshold otherwise taxies straight onto
                # the strip the clearance only allows the aeroplane to hold
                # short of.
                hold = self._offside_runway_hold_point(state)
                target_lat, target_lon = (hold if hold is not None
                                          else (rwy_lat, rwy_lon))
                if haversine_nm(state.latitude, state.longitude,
                                target_lat, target_lon) * 1852.0 <= 35.0:
                    self._goto_sub("hold_point")
                    return
                # No route, so the corridor is the way being steered.
                hdg = auto_nav.bearing_deg(state.latitude, state.longitude,
                                           target_lat, target_lon)
                if self._yield_to_traffic(
                        state, [(state.latitude, state.longitude),
                                (target_lat, target_lon)]):
                    self._stop(state)
                    return
                target_kt = self._expedite_kt(
                    state, self.performance.taxi_kt)
                crossing = self._pending_crossing_distance(state)
                if crossing is not None:
                    crossing_m, half_width_m = crossing
                    (_hold_m, stop_point_m,
                     request_m) = self._crossing_hold_geometry(
                        state, half_width_m)
                    if crossing_m <= stop_point_m:
                        self._stop(state)
                        return
                    if crossing_m < request_m + 120.0:
                        target_kt = min(target_kt, 4.0)
                self._steer(state, hdg, target_kt)
            else:
                self._steer(state, self.state.runway_heading,
                            self._expedite_kt(state, self.performance.taxi_kt))
        else:
            # Inbound with no route yet: the tower has not said where to
            # park, so the aeroplane finishes its rollout and waits --
            # stopping short on the runway is worse than rolling out.
            if self.session.phase == Phase.PARKED:
                self._stop(state)
                if (state.ground_speed_kt or 0.0) <= 1.0:
                    self._transition(AutonomousPhase.PARKED)
            elif (state.ground_speed_kt or 0.0) > self._expedite_kt(
                    state, self.performance.taxi_kt):
                self.director.throttle(0.0)
                self.director.throttle_idle()
                if not hasattr(self, "_spoilers_allowed") or self._spoilers_allowed(state):
                    self.director.spoilers(1.0)
            else:
                # Slow with nowhere to go: the strip is still vacated.
                # A missing or unusable stand route is sorted out once the
                # runway is behind, never by parking the aeroplane on it.
                off = self._centreline_offset_m(state)
                if (self._taxi_issuing_position() is None
                        and off is not None
                        and abs(off) <= self._clear_of_runway_m()
                        and self._self_plan_arrival(state)):
                    return
                # With no layout honest enough to plan on, an uncontrolled
                # aeroplane still may not park on the runway. A grass field
                # is exactly the case the database cannot describe: vacate
                # to the nearest side at walking pace, then sort out parking
                # once the strip is behind. At a staffed field the missing
                # route is the controller's answer to wait for, so the old
                # stop-and-wait rule remains.
                if self._taxi_issuing_position() is None and off is not None:
                    width_m = (self.state.runway_width_ft or 100.0) * 0.3048
                    clear_m = max(30.0, width_m * 0.5 + 10.0)
                    if abs(off) < clear_m:
                        side = 1.0 if off >= 0.0 else -1.0
                        vacate_hdg = (self.state.runway_heading
                                      + 90.0 * side) % 360.0
                        self._steer(state, vacate_hdg, 4.0)
                        return
                self._stop(state)

    # A failed self-plan is not retried every tick -- the answer is the
    # same until the layout arrives or the aeroplane has moved on.
    SELF_PLAN_RETRY_S = 10.0

    def _self_plan_taxi(self, state) -> bool:
        """Plan the taxi-out on the airport's own taxiways, where nobody
        will give a route.

        At a field with no staffed surface position the way to the
        runway is the crew's own navigation: a real crew follows the
        airport diagram, not the crow. Where the simulator has said
        what the taxiways are, the aeroplane is taxied on them -- and
        where it has not, this answers False and the old rule holds:
        steer for the threshold. Returns True once a path is on the
        session for ``_taxi_along_path`` to pick up.
        """
        now = time.monotonic()
        if now - getattr(self, "_self_plan_at", float("-inf")) < self.SELF_PLAN_RETRY_S:
            return False
        self._self_plan_at = now
        ask = getattr(getattr(self, "brain", None), "ground_layout", None)
        airport = getattr(self.session, "departure", None) \
            or self._get_current_airport()
        if ask is None or airport is None or self.navdb is None:
            return False
        runway = self.session.departure_runway \
            or (self.state.runway_key[1] if self.state.runway_key else "")
        if not runway:
            return False
        try:
            layout = ask(airport.ident)
        except Exception:
            log.debug("could not ask for %s's taxiways", airport.ident,
                      exc_info=True)
            return False
        if layout is None:
            return False
        from .. import taxi as taxiplan
        try:
            lines = taxiplan.runway_lines(
                layout, self.navdb.runways(airport.ident))
            busy = taxiplan.busy_runways(
                layout, self.navdb, airport.ident,
                (getattr(self.session, "departure_runway", ""),
                 getattr(self.session, "arrival_runway", ""), runway),
                weather=self._field_weather(airport))
            from .. import aircraft_class
            need_m = aircraft_class.min_runway_ft(
                getattr(state, "type_code", "") or "") * 0.3048
            occupied, _taken = self._self_ground_occupancy(layout)
            avoid = taxiplan.avoid_near(layout, occupied) if occupied else set()
            plan, _why = taxiplan.plan_departure(
                layout, state.latitude, state.longitude, runway, lines,
                avoid=avoid, busy=busy, need_m=need_m)
        except Exception:
            log.debug("self-planned taxi at %s raised", airport.ident,
                      exc_info=True)
            return False
        if plan is None or len(plan.points or ()) < 2:
            return False
        self.session.taxi_path = list(plan.points)
        self.session.lineup_path = list(getattr(plan, "lineup", ()))
        self.session.taxi_crossings = list(plan.crossings)
        self.session.crossing_index = 0
        self.session.crossing_granted = ""
        self._reset_route_steering()
        log.info("%s: taxiing on the airport's own taxiways "
                 "(no route issued)", airport.ident)
        return True

    def _self_plan_arrival(self, state) -> bool:
        """Plan the way off the runway and to a stand on the airport diagram.

        A taxi instruction whose path could not be built is not a reason to
        sit shut down on the strip. A crew still vacates at an available
        exit and sorts the stand out with ground; where the simulator's
        layout is known, the same plan the controller failed to make can be
        flown from the chart. Returns True once a path is on the session.
        """
        now = time.monotonic()
        if now - getattr(self, "_self_plan_in_at", float("-inf")) \
                < self.SELF_PLAN_RETRY_S:
            return False
        self._self_plan_in_at = now
        ask = getattr(getattr(self, "brain", None), "ground_layout", None)
        airport = getattr(self.session, "destination", None) \
            or self._get_current_airport()
        if ask is None or airport is None or self.navdb is None:
            return False
        runway = getattr(self.session, "arrival_runway", "") \
            or getattr(self.session, "touchdown_runway", "") \
            or (self.state.runway_key[1] if self.state.runway_key else "")
        if not runway:
            return False
        try:
            layout = ask(airport.ident)
            if layout is None:
                return False
            from .. import aircraft_class
            from .. import taxi as taxiplan
            lines = taxiplan.runway_lines(
                layout, self.navdb.runways(airport.ident))
            min_radius = aircraft_class.stand_radius_m(
                aircraft_class.of_state(state).name) \
                if getattr(state, "type_code", "") else 0.0
            aircraft = getattr(self.session, "aircraft", None)
            key = getattr(getattr(aircraft, "callsign", None), "written", "")
            occupied, taken = self._self_ground_occupancy(layout)
            weather = self._field_weather(airport) \
                if hasattr(self, "_field_weather") else None
            busy = taxiplan.busy_runways(
                layout, self.navdb, airport.ident,
                (getattr(self.session, "departure_runway", ""),
                 getattr(self.session, "arrival_runway", ""), runway),
                weather=weather)
            plan, _why = taxiplan.plan_arrival(
                layout, state.latitude, state.longitude, lines,
                airliner=bool(getattr(getattr(self.session, "profile", None),
                                      "airliner", False)),
                key=key or "MERIDIAN", occupied=occupied, taken=taken,
                runway=runway, busy=busy, min_radius_m=min_radius)
        except Exception:
            log.debug("self-planned taxi-in at %s raised", airport.ident,
                      exc_info=True)
            return False
        if plan is None or len(plan.points or ()) < 2:
            return False
        self.session.taxi_path = list(plan.points)
        self.session.taxi_nodes = list(plan.nodes)
        self.session.taxi_route = list(plan.names)
        self.session.taxi_crossings = list(plan.crossings)
        self.session.taxi_stand = getattr(plan.stand, "number", None)
        self.session.crossing_index = 0
        self.session.crossing_granted = ""
        self._reset_route_steering()
        log.info("%s: vacating on the airport's own taxiways "
                 "(no usable route issued)", airport.ident)
        return True

    def _stand_reached_m(self) -> float:
        """Stopping radius for the assigned stand, scaled to aircraft/stand size."""
        base = float(self.STAND_REACHED_M)
        try:
            cls = getattr(self, "_aircraft_class", "") or ""
            if cls:
                from .. import aircraft_class as ac
                base = max(base, min(15.0, ac.stand_radius_m(cls) * 0.5))
            stand_no = getattr(getattr(self, "session", None), "taxi_stand", None)
            ask = getattr(getattr(self, "brain", None), "ground_layout", None)
            airport = getattr(getattr(self, "session", None), "destination", None)
            if stand_no is not None and callable(ask) and airport is not None:
                layout = ask(airport.ident)
                for stand in getattr(layout, "stands", ()) or ():
                    if getattr(stand, "number", None) == stand_no:
                        rad = float(getattr(stand, "radius", 0.0) or 0.0)
                        if rad > 0.0:
                            base = max(base, min(15.0, rad * 0.5))
                        break
        except Exception:
            pass
        return base

    def _stand_overshoot_m(self, reached_m: float | None = None) -> float:
        """Overshoot latch radius consistent with :meth:`_stand_reached_m`."""
        rad = self._stand_reached_m() if reached_m is None else reached_m
        return max(float(self.STAND_OVERSHOOT_M), rad + 6.0)

    def _self_ground_occupancy(self, layout) -> tuple[list, set]:
        """Collect occupied circles and taken stand numbers for self-planned taxi."""
        brain = getattr(self, "brain", None)
        if brain is not None:
            fn = getattr(brain, "_ground_traffic", None)
            if callable(fn):
                try:
                    occ, taken = fn(layout)
                    return list(occ or ()), set(taken or ())
                except Exception:
                    pass
            traffic = getattr(brain, "traffic", None)
            occ_fn = getattr(traffic, "ground_occupancy", None)
            if callable(occ_fn):
                try:
                    occ, taken = occ_fn(layout)
                    return list(occ or ()), set(taken or ())
                except Exception:
                    pass
        if hasattr(self, "_surface_contacts"):
            try:
                occupied = []
                for contact in self._surface_contacts() or ():
                    if getattr(contact, "on_ground", False):
                        x, z = layout.to_xy(contact.latitude, contact.longitude)
                        occupied.append((x, z, 20.0))
                return occupied, set()
            except Exception:
                pass
        return [], set()

    def _clear_of_runway_m(self) -> float:
        """Lateral offset from centreline guaranteeing tail/wings are clear of the runway."""
        half_width_m = (float(getattr(self.state, "runway_width_ft", 0.0) or 100.0) * 0.3048) * 0.5
        return max(45.0, half_width_m + self._bars_stop_m())

    def _layout_still_coming(self) -> bool:
        """Whether this field's taxiways are still being read -- an
        answer that is coming, told apart from one that never did."""
        pending = getattr(getattr(self, "brain", None),
                          "ground_pending", None)
        if pending is None:
            return False
        airport = getattr(self.session, "departure", None) \
            or self._get_current_airport()
        if airport is None:
            return False
        try:
            return bool(pending(airport.ident))
        except Exception:
            return False

