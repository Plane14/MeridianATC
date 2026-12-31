from __future__ import annotations

import contextlib
import math
import time

from ..adaptive_axis import slew_toward
from ._shared import (
    AutonomousPhase,
    Phase,
    approach_flight,
    auto_nav,
    capabilities,
    fly,
    log,
    real_adapter,
)
from .climb_control import (
    ClimbSample,
    ClimbState,
    RateEstimator,
    climb_config_for,
    compute_climb_command,
    evaluate_handover,
)
from .ground_math import surface_kind


class PhasesAirMixin:
    # Off the pavement the runway intercept is a recovery, not a final
    # approach: pick a point close ahead and walk back at the speed a
    # stopped nosewheel can still answer. On the planner's paved
    # connector this cap does not apply -- that path is the plan, not
    # an excursion.
    RUNWAY_REJOIN_LOOKAHEAD_M = 35.0
    RUNWAY_REJOIN_KT = 4.0
    _NO_REVERSER_TYPES = frozenset({
        "F14", "F4", "F18S", "F35", "SF50", "F22", "F104", "F106",
        "F15", "F16", "A10", "L39", "SR71", "SR72", "MIRA", "MRF1",
        "MG23", "MG29", "SU30", "SU37", "EUFI", "JS35", "JS37",
        "F117", "B2", "X15", "X30", "X59", "STS", "SHU", "DKST", "AV8B", "HAR",
    })

    # Flare pitch limits by aircraft class. The roundout attitude a type can
    # carry without ballooning, and the hard cap the nose is never driven past:
    # a light piston flares to a gentle attitude, an airliner needs more
    # nose-up to arrest its sink, and a delta-wing needs most of all.
    # Types not listed fall back to the tricycle default (8 deg max, 6 deg
    # target). The delta-wing supersonics and tailwheel branches below keep
    # their own hard-coded values.
    _FLARE_MAX_PITCH_DEG = {
        "piston_single": 7.0,
        "piston_twin": 8.0,
        "turboprop_single": 8.0,
        "turboprop_twin": 8.0,
        "business_jet": 9.0,
        "airliner": 10.0,
        "powered_lift": 10.0,
    }
    _FLARE_TARGET_PITCH_DEG = {
        "piston_single": 5.0,
        "piston_twin": 6.0,
        "turboprop_single": 6.0,
        "turboprop_twin": 6.0,
        "business_jet": 7.0,
        "airliner": 8.0,
        "powered_lift": 8.0,
    }
    _FLARE_MAX_PITCH_DEG_DEFAULT = 8.0
    _FLARE_TARGET_PITCH_DEG_DEFAULT = 6.0

    # Elevator slew rate for the takeoff roll hold-pitch loop, per second:
    # the proportional-only demand can jump between ticks, so the commanded
    # elevator arrives at the slew rate instead of slamming the pitch axis.
    _ELEV_SLEW_PER_S = 0.30

    def _can_reverse_thrust(self, state) -> bool:
        """Whether the type has thrust reversers and the model can use them."""
        caps = capabilities(getattr(state, "source", ""))
        if not caps.flight_axes:
            return False
        eng_type = int(getattr(state, "engine_type", -1)
                       if getattr(state, "engine_type", None) is not None
                       else -1)
        tcode = str(getattr(state, "type_code", "") or "").upper()
        if tcode in self._NO_REVERSER_TYPES:
            return False
        env = None
        if hasattr(self, "_airframe_envelope"):
            with contextlib.suppress(Exception):
                env = self._airframe_envelope(state)
        env_rev = (
            getattr(env, "has_reversers", None)
            if (env is not None and (tcode or eng_type >= 0)) else None
        )
        return (env_rev is not False
                and (env_rev is True
                     or eng_type in (1, 5)
                     or (eng_type not in (0, 2, 3, 4)
                         and float(getattr(self.performance, "cruise_kt", 0.0)
                                   or 0.0) >= 250.0)))

    def _manage_reverse_thrust(self, state, gs: float, caps, *,
                               allow_adapter: bool = False) -> None:
        """Deploy, hold and stow reverse thrust through the rollout stop.

        The event is a toggle: the flag only moves when the send is
        accepted, or a refused one leaves the flag and the buckets a
        stroke apart for the rest of the roll.
        """
        if not self._can_reverse_thrust(state):
            return
        d = self.director
        if allow_adapter:
            adapter = real_adapter(d)
            adapter_handled = False
            if adapter is not None:
                try:
                    if gs > 60.0 and not self.state.reversers_out:
                        res = adapter.on_rollout(state, reverse_on=True)
                        if res is not None:
                            self.state.reversers_out = bool(res)
                            adapter_handled = True
                    elif gs <= 60.0 and self.state.reversers_out:
                        res = adapter.on_rollout(state, reverse_on=False)
                        if res is not None:
                            self.state.reversers_out = not bool(res)
                            adapter_handled = True
                except Exception:
                    adapter_handled = False
            if adapter_handled:
                return
        if gs > 60.0 and not self.state.reversers_out:
            self.state.reversers_out = bool(
                d.send(b"THROTTLE_REVERSE_THRUST_TOGGLE", 0))
        elif gs <= 60.0 and self.state.reversers_out:
            self.state.reversers_out = not bool(
                d.send(b"THROTTLE_REVERSE_THRUST_TOGGLE", 0))
        # MSFS reverse toggle arms the buckets; throttle still needs reverse power.
        if self.state.reversers_out and caps.reverse_needs_throttle:
            d.throttle(0.75 if gs > 70.0 else 0.45)
        elif not self.state.reversers_out and caps.reverse_needs_throttle:
            d.throttle(0.0)
            d.throttle_idle()

    def _lineup_alignment(self, state, course: float,
                          lookahead_m: float) -> tuple[dict, bool]:
        """Centreline geometry for a line-up manoeuvre.

        Outside the strip the ordinary speed-scaled lookahead is too far
        ahead: twenty metres of offset becomes a few degrees of rejoin,
        which is how an aeroplane parallels the runway in the grass for
        hundreds of metres. Recompute the same geometry against a short
        paved-width recovery point whenever the tyres are outside the
        edge. The offset/along figures themselves do not depend on the
        lookahead, so the rest of the phase keeps one geometry truth.
        """
        err = auto_nav.align(state.latitude, state.longitude,
                             self.state.runway_lat, self.state.runway_lon,
                             course, lookahead_m=lookahead_m)
        off_pavement = abs(err["offset_m"]) > self._runway_half_m()
        if off_pavement:
            err = auto_nav.align(
                state.latitude, state.longitude,
                self.state.runway_lat, self.state.runway_lon, course,
                lookahead_m=self.RUNWAY_REJOIN_LOOKAHEAD_M)
        return err, off_pavement

    def _phase_line_up(self, state, now: float) -> None:
        """Line up on runway and prepare for takeoff."""
        d = self.director
        sub = self.state.sub or "align"
        if not self.state.sub:
            self._sync_blank_sub_reset("align")

        if getattr(state, "parking_brake", False):
            # However the aeroplane arrived at the hold -- a chain that
            # began at an intersection with no taxi behind it, a release
            # some model never took -- the strip is not entered with
            # the brake set. The no-sim C750 rolled for the line-up with
            # the parking brake still holding it in place, because the
            # release lived at taxi start and there had been no taxi.
            d.parking_brake(False)

        if not getattr(state, "taxi_light", False):
            d.taxi_light(True)
        self._clearance_strobes(state)
        if not state.on_ground:
            self._transition(AutonomousPhase.TAKEOFF)
            return

        if sub == "align":
            self._find_runway(state)
            if self.state.runway_heading <= 0:
                # No runway geometry: hold where we are and wait for the
                # clearance rather than steering blind.
                self._stop(state)
                if self.session.cleared_takeoff:
                    self._transition(AutonomousPhase.TAKEOFF)
                return
            wrong = self._wrong_pavement(state)
            if wrong:
                # The bars being crossed are another strip's: the runway
                # the aeroplane is driving onto is not the one the
                # clearance is for, and a line-up finished here is the
                # incursion the tower then cannot undo. Stop short of
                # the paint and say so -- the hold is the end of the
                # line until the pilot or the tower sorts it out.
                self._stop(state)
                if not getattr(self.state, "wrong_pavement_said", False):
                    self.state.wrong_pavement_said = True
                    self._emit("error",
                               f"Not lining up: the aeroplane is entering "
                               f"runway {wrong}, cleared for "
                               f"{self.session.departure_runway or '?'}",
                               "autonomous.wrong_pavement")
                return
            self.state.wrong_pavement_said = False
            # The occupancy holds belong to an aeroplane still short of
            # the bars. Once the tyres are on the pavement the situation
            # is reversed: a crew caught mid-turn on the active runway
            # expedites the line-up and gets rolling, because standing
            # still on the strip IS the incursion. The live Baron at
            # ELLX froze at 74 degrees off the runway heading for a
            # quarter of an hour exactly here -- every busy-traffic tick
            # the blocked check stopped it (parking brake set), every
            # gap the capture released it and powered up, and the
            # alternating fight parked the airframe on the runway for
            # ever.
            pre_err, _pre_off = self._lineup_alignment(
                state, self.state.runway_heading, 30.0)
            runway_m = float(self.state.runway_length_ft or 0.0) * 0.3048
            on_the_pavement = (
                abs(pre_err["offset_m"]) <= self._runway_half_m() + 2.0
                and pre_err["along_m"] > -60.0
                and (runway_m <= 0.0 or pre_err["along_m"] < runway_m + 60.0)
            )
            # Somebody on the strip the aeroplane is cleared onto: wait
            # where the hold is rather than drive on behind them. A
            # departure rolling frees the strip in seconds; an arrival
            # rolling out is gone by the time the lineup is steered.
            if not on_the_pavement and self._runway_blocked():
                self._stop(state)
                return
            # "Line up and wait" is not the takeoff word: the arrival it
            # names is still in the air when the call comes -- invisible
            # to the occupancy check above. The bars are held until its
            # final is no longer landing inside the window; once it is
            # on the pavement the blocked check owns it again.
            if not on_the_pavement and not self.session.cleared_takeoff                     and self._runway_inbound():
                self._stop(state)
                return
            # Taxi onto the centreline and align with the runway heading.
            # ``align`` says how far off the extended centreline the
            # aeroplane is and the heading that puts it back on; steering
            # at that heading is the FO's interception, then the runway
            # heading itself once the wings are level on the numbers.
            # Centreline interception obeys the same speed-scaled
            # lookahead as the connector pursuit. At a castering
            # aeroplane's two knots a 120 m lookahead is a minute away:
            # even fifteen metres off the paint it answers with less
            # than two degrees, so the SR22 weaves down the runway
            # without ever buying the offset back. Thirty metres at
            # walking pace is still a smooth intercept; the full figure
            # returns as taxi speed builds.
            lineup_look_m = max(30.0, min(
                120.0, float(getattr(state, "ground_speed_kt", 0.0)
                             or 0.0) * 12.0))
            err, off_pavement = self._lineup_alignment(
                state, self.state.runway_heading, lineup_look_m)
            hdg_err = abs((self.state.runway_heading
                            - (state.heading_true or 0.0) + 540.0)
                           % 360.0 - 180.0)
            # On the pavement the strobes go on -- the call a crew makes
            # crossing the bars, not only once lined up on the numbers.
            if abs(err["offset_m"]) <= self._runway_half_m() + 2.0 \
                    and not getattr(state, "strobe_light", False):
                d.strobes(True)
            # The correction is applied at every offset: it self-nulls
            # on the line, and a "near enough" band wider than the
            # aligned gate would hold a parallel offset for ever
            # instead of reaching the centreline.
            steer_hdg = (self.state.runway_heading
                         + err["correction_deg"]) % 360.0
            lineup_kt = self._expedite_kt(
                state, self.performance.taxi_kt)
            # Where the taxi plan walked to the bars over a connector,
            # the same plan knows the paved way in: the holding point's
            # own taxiway onto the runway, not the straight intercept to
            # the extended centreline, which cuts the connector's inside
            # corner across the infield -- how the Baron left A3 on the
            # grass. Until that path's end is reached (it finishes on
            # the centreline just past the entry) the aeroplane is still
            # on the connector, and neither the intercept below nor a
            # backtrack's reciprocal heading is the way there.
            lineup = list(getattr(self.session, "lineup_path", None) or [])
            lineup_is_synth = False
            taxi_route = list(getattr(self.session, "taxi_path", None) or [])
            # The paint is lazy in exactly the way the taxi continuation
            # is live: while the route to the bars is still being flown
            # there is nothing to lead in from -- the lead-in starts
            # where the taxiway ends. A hold short fifty metres off the
            # paint with the route already complete has no route left
            # to prefer, whatever the distance: the paint is for him.
            route_live = False
            if len(taxi_route) >= 2 \
                    and abs(auto_nav.align(
                        *taxi_route[-1], self.state.runway_lat,
                        self.state.runway_lon,
                        self.state.runway_heading)["offset_m"]) > 15.0:
                at = min(getattr(self, "_taxi_progress", 0),
                         len(taxi_route) - 2)
                probe = auto_nav.path_steering(
                    state.latitude, state.longitude, taxi_route[at:],
                    lookahead_m=30.0)
                route_live = bool(probe
                                  and probe.get("heading") is not None
                                  and not probe.get("done"))
            far_with_a_route = route_live \
                and abs(err["offset_m"]) > 40.0
            if not lineup and far_with_a_route                     and getattr(self, "_lineup_synth", None) is None                     and not getattr(self, "_paint_wait_logged", False):
                self._paint_wait_logged = True
                log.info("lineup paint waiting: off %.0f route_live %s",
                         err["offset_m"], route_live)
            if not lineup and not far_with_a_route:
                # No paved connector in the plan -- an intersection
                # joining the runway straight off the taxiway. Painted
                # only once the taxi route is behind: cleared while
                # still on the parallel, the way to the bars is the
                # taxiway -- the lead-in starts where it is used. The free
                # capture that then steered this phase hunted the moving
                # intercept geometry in circles (the live Baron at
                # India, four minutes cancelled off the runway twice),
                # because a capture whose references recompute from the
                # aircraft's own swinging position is not a capture at
                # all. A real crew neither computes nor needs one: they
                # follow the painted lead-in onto the centreline. Paint
                # it once, at entry, from fixed geometry: a run-in from
                # where the aeroplane sits to the centreline far enough
                # ahead for a deliberate intercept, then a straight
                # final segment to square away on. The taxi pursuit
                # already flies paths well; the line-up is a path.
                synth = getattr(self, "_lineup_synth", None)
                if synth is None:
                    intercept_m = max(40.0, abs(err["offset_m"]) * 1.5)
                    rwy_hdg = float(self.state.runway_heading or 0.0)
                    base = max(0.0, err["along_m"])
                    join = auto_nav.project(
                        self.state.runway_lat, self.state.runway_lon,
                        rwy_hdg, (base + intercept_m) / 1852.0)
                    down = auto_nav.project(
                        self.state.runway_lat, self.state.runway_lon,
                        rwy_hdg, (base + intercept_m + 60.0) / 1852.0)
                    synth = [(state.latitude, state.longitude),
                             join, down]
                    self._lineup_synth = synth
                    log.info("lineup paint: off %.0f along %.0f intercept %.0f",
                             err["offset_m"], err["along_m"], intercept_m)
                lineup = list(synth)
                lineup_is_synth = True
            on_path = False
            if len(lineup) >= 2:
                # The walk only moves forward, the way the taxi pursuit
                # does: a whole-path pick re-seats the nearest segment
                # on whatever leg passes closest, and the pursuit
                # teleporting between them is the swing through the
                # numbers the lineup weaves on. A new plan re-seeds it.
                if getattr(self, "_lineup_on", None) != lineup:
                    self._lineup_progress = 0
                    self._lineup_on = lineup
                    self._lineup_done = False
                # The path ends on the centreline. Once the aeroplane is
                # already beyond that end down the runway, rejoining the
                # path behind is backwards even when it is wide of the
                # paint: the centreline intercept ahead is the way back.
                # The live SR22 missed the join, drifted ninety metres
                # right and a hundred and sixty past the end; pure
                # pursuit then kept demanding the reciprocal connector.
                end_along = auto_nav.align(
                    lineup[-1][0], lineup[-1][1],
                    self.state.runway_lat, self.state.runway_lon,
                    self.state.runway_heading)["along_m"]
                near_start = auto_nav.haversine_nm(
                    state.latitude, state.longitude,
                    lineup[0][0], lineup[0][1]) * 1852.0 < 100.0
                if err["along_m"] > end_along + 20.0 and not near_start:
                    # ...but never an aeroplane still at the path's own
                    # start. The hold short stands where the connector
                    # begins, and a taxiway joining at an angle projects
                    # its waiting point past the connector's end on the
                    # centreline however little runway it has ever
                    # touched -- the live Baron at India projected
                    # ninety metres past from the bars, latched this
                    # done the moment the line-up opened, and the paved
                    # way in was never walked at all.
                    self._lineup_done = True
                at = min(getattr(self, "_lineup_progress", 0),
                         len(lineup) - 2)
                paved = None
                # ``done`` is a latch, not a waypoint state: drifting a
                # reach past the last point re-seats the pursuit on the
                # leg behind, and the nose is swung back across the
                # junction it just made -- the wild heading demands a
                # finished path still answered with.
                if not getattr(self, "_lineup_done", False):
                    # Pure pursuit's lookahead is a time horizon, but not
                    # a six-metre one: the connector's points are a hundred
                    # metres apart, and at walking pace a target only two
                    # aeroplane lengths ahead spins around the nearly
                    # stationary SR22, which is the line-up churn seen live.
                    # Twenty metres still turns the corner while keeping the
                    # target on the paved connector rather than behind it.
                    gs_now = float(getattr(state, "ground_speed_kt", 0.0)
                                     or 0.0)
                    lookahead = max(20.0, min(30.0, gs_now * 3.0))
                    paved = auto_nav.path_steering(
                        state.latitude, state.longitude, lineup[at:],
                        lookahead_m=lookahead)
                walk_key = (round(lineup[0][0], 5), round(lineup[0][1], 5),
                            len(lineup), lineup_is_synth)
                if getattr(self, "_walk_logged_on", None) != walk_key:
                    self._walk_logged_on = walk_key
                    log.info(
                        "lineup walk: n %d synth %s hdg %s xt %s done %s "
                        "along %.0f endalong %.0f ld %s",
                        len(lineup), lineup_is_synth,
                        paved.get("heading") if paved else None,
                        round(paved.get("cross_track_m") or 0.0, 1)
                        if paved else None,
                        paved.get("done") if paved else None,
                        err["along_m"], end_along,
                        getattr(self, "_lineup_done", False))
                handoff_ready = False
                if paved is not None and paved.get("done"):
                    runway_heading = float(
                        getattr(self.state, "runway_heading", 0.0) or 0.0)
                    heading_gap = abs((runway_heading - float(
                        getattr(state, "heading_true", 0.0) or 0.0)
                        + 540.0) % 360.0 - 180.0)
                    handoff_ready = heading_gap <= 45.0
                if paved is not None \
                        and paved.get("heading") is not None \
                        and not handoff_ready \
                        and abs(paved.get("cross_track_m") or 0.0) <= 60.0:
                    # A pivot is not progress along the path. While the
                    # nose is still far from the leg, nearest-point picking
                    # may advance simply because the aircraft is rotating
                    # beside the curve; committing that as progress makes
                    # the demanded heading rotate around the stationary
                    # airframe. It only advances once rolling, or once the
                    # leg is already nearly pointed at.
                    path_hdg = float(paved["heading"])
                    leg_err = abs((path_hdg - float(
                        getattr(state, "heading_true", 0.0) or 0.0)
                        + 540.0) % 360.0 - 180.0)
                    xt = paved.get("cross_track_m")
                    if xt is not None and abs(xt) <= 15.0 \
                            and (gs_now >= 1.0 or leg_err <= 30.0):
                        self._lineup_progress = max(
                            getattr(self, "_lineup_progress", 0),
                            at + paved["nearest"])
                    # The heading itself is line tracking, not the pure
                    # pursuit point. On a sparse connector a twenty-metre
                    # target can sit beside or behind an aeroplane that
                    # is wide of the line: the live SR22's demanded
                    # heading then rotated around the first taxiway
                    # point and it orbited instead of joining. Tracking
                    # the current leg with a bounded intercept keeps the
                    # recovery pointed up the connector; the pursuit
                    # answer above still owns progress and remaining
                    # distance.
                    # ``nearest`` is relative to the sliced path. Using the
                    # slice base for the tracked leg left the aeroplane on
                    # the perpendicular connector heading after the pursuit
                    # had reached the down-runway leg; with the connector's
                    # end only forty metres past the pavement, the endpoint's
                    # fifty-metre "done" radius then abandoned the path in
                    # the middle of the turn. Track the leg the pursuit is
                    # actually on, and keep that guidance through the radius.
                    leg_index = min(at + int(paved.get("nearest") or 0),
                                    len(lineup) - 2)
                    leg_hdg = auto_nav.bearing_deg(
                        lineup[leg_index][0], lineup[leg_index][1],
                        lineup[leg_index + 1][0], lineup[leg_index + 1][1])
                    line = auto_nav.align(
                        state.latitude, state.longitude,
                        lineup[leg_index][0], lineup[leg_index][1], leg_hdg,
                        lookahead_m=60.0)
                    steer_hdg = (leg_hdg
                                 + line["correction_deg"]) % 360.0
                    joining = next(((at_m, deg) for at_m, deg in
                                    auto_nav.turns_ahead(
                                        state.latitude, state.longitude,
                                        lineup[at:], self.CORNER_LOOK_M,
                                        skip_penalty_m=self.NEAREST_SKIP_M)
                                    if abs(deg) >= self.CORNER_CUT_DEG),
                                   None)
                    if joining is not None and joining[0] <= max(
                            25.0, lookahead * 1.5):
                        # Line tracking must not hold the old leg through
                        # the join: nearest-leg ownership changes only at
                        # the vertex itself, which orders the ninety-degree
                        # turn after the centreline has already been
                        # crossed. Inside the pursuit's own anticipation
                        # reach, its lookahead target is already around
                        # the corner on the down-runway leg; that is the
                        # heading a pilot turning onto the strip uses.
                        steer_hdg = path_hdg
                    on_path = True
                    # The path ends on the numbers: roll up to that end
                    # at the pace a stop wants, not still at taxi
                    # speed -- the sail past the centreline that leaves
                    # the roll half the pavement it was counted on.
                    lineup_kt = min(lineup_kt, max(
                        3.0, (paved.get("remaining_m") or 0.0) * 0.10))
                elif paved is not None and paved.get("done") \
                        and abs(err["offset_m"]) \
                        <= self._runway_half_m() + 5.0:
                    self._lineup_done = True
            # Cleared onto the runway while still on the taxi route to
            # the bars: the paved way there is the taxi path, not the
            # diagonal over the infield to the connector -- steering at
            # a lineup leg a field away is how the grass gets crossed.
            close_to_the_join = bool(lineup) and auto_nav.haversine_nm(
                state.latitude, state.longitude,
                lineup[-1][0], lineup[-1][1]) * 1852.0 < 100.0
            if (not on_path or lineup_is_synth) \
                    and abs(err["offset_m"]) > 40.0 \
                    and not close_to_the_join:
                taxi = list(getattr(self.session, "taxi_path", None) or [])
                if len(taxi) >= 2:
                    # A route to the bars ends beside the runway, never
                    # on it: a path whose last point lies on the
                    # centreline is no taxi route to keep following.
                    ends_at_the_bars = abs(auto_nav.align(
                        *taxi[-1], self.state.runway_lat,
                        self.state.runway_lon,
                        self.state.runway_heading)["offset_m"]) > 15.0
                    # Same forward-only walk the taxi phase took here:
                    # the pursuit cannot jump back onto a leg already
                    # passed and start an orbit at the bars.
                    at = min(getattr(self, "_taxi_progress", 0),
                             len(taxi) - 2)
                    on_taxi = ends_at_the_bars and auto_nav.path_steering(
                        state.latitude, state.longitude, taxi[at:],
                        lookahead_m=30.0)
                    if on_taxi \
                            and on_taxi.get("heading") is not None \
                            and not on_taxi.get("done"):
                        self._taxi_progress = at + on_taxi["nearest"]
                        d.parking_brake(False)
                        ask = abs((on_taxi["heading"]
                                   - (state.heading_true or 0.0)
                                   + 540.0) % 360.0 - 180.0)
                        # Still being on the taxi route is not a licence
                        # to enter its final connector at taxi speed.
                        # The ordinary taxi pursuit prices corners and
                        # the hold-short stop; this continuation must do
                        # the same, or a cleared aeroplane accelerates
                        # through the ninety-degree join while its
                        # nosewheel is still catching up and leaves the
                        # pavement on the inside of the turn -- the LOWI
                        # Alpha-to-08 excursion.
                        taxi_kt = lineup_kt
                        if ask > 45.0:
                            taxi_kt = min(taxi_kt, 2.5)
                        elif ask > 20.0:
                            taxi_kt = min(taxi_kt, 4.0)
                        remaining = float(on_taxi.get("remaining_m") or 0.0)
                        if remaining < 25.0:
                            taxi_kt = min(taxi_kt, 2.5)
                        elif remaining < 60.0:
                            taxi_kt = min(taxi_kt, 4.0)
                        self._steer(state, on_taxi["heading"], taxi_kt,
                                    brake_turn=ask > 45.0)
                        return
            if (not on_path or lineup_is_synth)                     and err["along_m"] > self.BACKTRACK_MIN_M \
                    and abs(err["offset_m"]) <= 60.0 \
                    and not getattr(self, "_backtrack_turned", False) \
                    and not getattr(self.session,
                                    "departure_remaining_m", 0.0):
                # Joined the runway far from the departure end: the way
                # to the threshold is along the pavement itself. Enter
                # facing the way back, drive it, turn round at the end.
                # Except where the taxi plan put it there on purpose --
                # an intersection departure lines up where it joined,
                # on the centreline past the entry, and the pavement
                # ahead of that point is what the clearance counted
                # down to. ``departure_remaining_m`` is that fact; it
                # holds on an unnamed intersection too. And except where
                # the pavement physically left ahead is still ample for
                # this aeroplane: a Cirrus that reaches the centreline a
                # few hundred metres into a three-kilometre runway does
                # not turn round and drive back to the numbers for a
                # roll its book says fits many times over. The estimate
                # is deliberately a crew's conservative one -- distance
                # to rotate at the type's takeoff acceleration, then a
                # quarter again for rotation, obstacle clearance and the
                # uncertainties of a wet or high strip -- rather than
                # the optimistic book roll itself.
                runway_m = (self.state.runway_length_ft or 0.0) * 0.3048
                rotate_kt = max(30.0, self.performance.rotate_kt or 60.0)
                accel_kt_s = max(0.5, self.performance.takeoff_kt_s or 2.0)
                roll_m = ((rotate_kt * 0.514444) / 2.0) \
                    * (rotate_kt / accel_kt_s)
                needed_m = roll_m * 1.25 + 500.0
                remaining_m = runway_m - max(0.0, err["along_m"])
                if runway_m <= 0.0 or remaining_m < needed_m:
                    self._lineup_synth = None
                    self._goto_sub("backtrack")
                    return
            if not on_path and hdg_err < 30.0 \
                    and (getattr(self, "_lineup_done", False)
                         or abs(err["offset_m"])
                         <= self._runway_half_m()):
                # On the pavement pointed down it: the numbers are
                # rolled up to at walking pace, so the aligned gate a
                # few metres and a few degrees away is caught on the
                # spot it was made for -- not five hundred metres
                # further on at taxi speed, where the roll then starts
                # with the pavement the departure was promised gone.
                lineup_kt = min(lineup_kt, 4.0)
            # Off the pavement the recovery is walked back to the strip.
            # A paved connector is exempt because it is the cleared way
            # onto the runway, not grass being crossed at taxi speed.
            if off_pavement and (not on_path or lineup_is_synth):
                lineup_kt = min(lineup_kt, self.RUNWAY_REJOIN_KT)
            # The corner's price is the turn the steering asks for and
            # the sharp vertex the path still turns at -- the swing
            # onto the runway heading is made at the join, where the
            # pursuit's ask swings, not crawled toward the whole way in
            # at a hairpin's pace because the heading owed to the
            # runway is large while the connector's is two degrees.
            ask = abs((steer_hdg - (state.heading_true or 0.0)
                       + 540.0) % 360.0 - 180.0)
            # The centreline intercept can already be shallow while the
            # airframe is still far off the runway heading. Where the
            # paved connector is being followed its vertices own the
            # slowdown, so the runway error does not leave the castering
            # SR22 creeping at breakaway power for the whole connector;
            # without such a path the intercept itself is the corner and
            # the whole swing prices it.
            turn_need = (max(ask, hdg_err)
                         if abs(err["offset_m"]) <= self._runway_half_m() + 10.0
                         or not on_path
                         else ask)
            for need_deg, corner_kt in self.CORNER_SLOW:
                if turn_need >= need_deg:
                    lineup_kt = min(lineup_kt, corner_kt)
                    break
            if on_path:
                vertex = next(((at_m, deg) for at_m, deg in
                               auto_nav.turns_ahead(
                                   state.latitude, state.longitude,
                                   lineup[at:], self.CORNER_LOOK_M,
                                   skip_penalty_m=self.NEAREST_SKIP_M)
                               if abs(deg) >= self.CORNER_CUT_DEG),
                              None)
                if vertex is not None:
                    at_m, deg = vertex
                    for need_deg, corner_kt in self.CORNER_SLOW:
                        if abs(deg) >= need_deg:
                            lineup_kt = min(lineup_kt, corner_kt + max(
                                0.0, at_m - self.CORNER_FULL_M)
                                            * self.CORNER_BRAKE_KT_M)
                            break
            d.parking_brake(False)
            from .. import tailwheel as _tw
            offset_tol = min(4.0, self._runway_half_m() * 0.25)
            if not _tw.is_castoring(state) and not on_path:
                # Free capture belongs to the dedicated controller at any
                # offset: two fixed references -- the runway heading and
                # the centreline -- rather than the pursuit point the
                # general servo orbits. The live Baron proved the orbit
                # is not a near-pavement edge case: cleared at the India
                # intersection forty metres off the paint, it circled the
                # pursuit point at a constant fifteen degrees of error
                # for two minutes without moving. The capture's
                # correction saturates at a thirty-five degree intercept,
                # which is the deliberate rejoin the excursion doctrine
                # asks for, and its pace is the same walking speed. A
                # paved connector under the tyres is different business:
                # the pursuit follows the planned route's own corners,
                # priced like taxi. Castering gear keeps the servo its
                # brake-and-override technique was written for.
                # The correction the alignment geometry computes is the
                # angle to a point ahead on the line -- a moving
                # reference, and the chase the live Baron flew at India:
                # the swing translated it sideways faster than the angle
                # closed, the intercept flipped size and side, and the
                # capture hunted a full circle. A line capture has no
                # business referencing anything but the line: offset
                # times a gain, saturated, the localizer law.
                self._lineup_steer(
                    state, max(-60.0, min(60.0, -err["offset_m"] * 1.5)),
                    geom_ready=abs(err["offset_m"]) < offset_tol
                               and err["along_m"] > -40.0
                               and hdg_err < 4.0,
                    offset_m=err["offset_m"],
                    offset_tol_m=offset_tol)
            else:
                self._steer(state, steer_hdg, lineup_kt,
                            brake_turn=turn_need > 45.0)
            # "Lined up" means on the paint, not merely on the pavement:
            # within a few metres of the centreline and a few degrees of
            # the heading. The old gate -- inside the strip's own
            # half-width -- declared the Baron aligned at the edge of a
            # 45 m runway, which is exactly where the roll then started.
            # ``along_m`` keeps it honest the other way: on the extended
            # centreline but still short of the numbers is the taxiway,
            # not a lineup.
            # Centreline tracking is the roll's job too: a light
            # aeroplane need not spend hundreds of metres of active
            # runway creeping after the last metre of paint while
            # already pointed down it. Use a pavement-proportional
            # lineup tolerance -- tight on a narrow strip, but not the
            # unattainable sub-metre chase that carried the live SR22
            # a kilometre down LOWS while oscillating either side of
            # the line.
            last_hdg = float(getattr(self, "_lineup_last_hdg",
                                      state.heading_true or 0.0))
            last_hdg_at = float(getattr(self, "_lineup_last_hdg_at", now - 1.0))
            swing = abs((float(state.heading_true or 0.0) - last_hdg
                         + 540.0) % 360.0 - 180.0) \
                / max(0.5, now - last_hdg_at)
            self._lineup_last_hdg = float(state.heading_true or 0.0)
            self._lineup_last_hdg_at = now
            # Alignment the roll can use is rotational as well as
            # positional: the nose still swinging through the gate is
            # the carry-over the first seconds of the roll then have to
            # catch -- the live Baron's +9 degrees in the first second.
            # Centred means centred: the roll inherits whatever offset
            # the completion accepts, and the fast half of the roll's
            # disturbances feed on it -- the live traces show the drift
            # always growing toward whichever side the roll started
            # from, crown or crosswind, a positive feedback the eight
            # metres the old gate allowed were more than enough seed
            # for. A pilot lines up on the paint, not inside it.
            within = abs(err["offset_m"]) < offset_tol \
                    and err["along_m"] > -40.0 and hdg_err < 4.0 \
                    and swing < 2.0
            if within:
                # Momentary agreement is not alignment: the swing into
                # the paint passes every gate at once for a second while
                # the nose is still travelling, and a latch taken there
                # is the 16-metre offset the roll then starts with (the
                # live Baron at ELLX). Alignment is the condition held,
                # not the condition met.
                held = getattr(self.state, "_lineup_within_since", 0.0)
                if not held:
                    self.state._lineup_within_since = now
                elif now - held >= 3.0:
                    self.state.aligned = True
                    self.state._lineup_within_since = 0.0
                    if self.state.rejected:
                        # A fresh line-up is a fresh attempt: the latch
                        # that keeps a rejected roll from re-rolling is
                        # the aeroplane's unknown state after the abort,
                        # and an aeroplane that has just driven itself
                        # back onto the numbers and aligned is not in an
                        # unknown state. Without the reset a routine
                        # traffic cancellation -- the commonest rejection
                        # there is -- grounds the airframe for the rest
                        # of the session, which is how the live Baron
                        # sat aligned and silent on ELLX 06 forever.
                        self.state.rejected = False
                    self._goto_sub("set")
                    self._emit("info", "Lined up on runway",
                               "autonomous.lined_up")
            else:
                self.state._lineup_within_since = 0.0
                # The gate is silent about which leg fails, and the
                # live chain has now sat stopped on the numbers twice
                # with the nose inside a degree of the strip heading
                # and nothing to show for it. Say which leg is
                # unmet, throttled -- the answer is the whole
                # diagnosis.
                last_diag = float(getattr(self, "_lineup_diag_at", 0.0))
                if now - last_diag > 15.0:
                    self._lineup_diag_at = now
                    log.info(
                        "lineup gate unmet: off %.1f need<%.1f along %.1f "
                        "need>-40 hdg_err %.1f need<4 swing %.1f need<2 gs %.1f",
                        abs(err["offset_m"]),
                        min(4.0, self._runway_half_m() * 0.25),
                        err["along_m"], hdg_err, swing,
                        float(state.ground_speed_kt or 0.0))

        elif sub == "backtrack":
            # Somebody turning onto the strip while the aeroplane is
            # driving it is met head-on at taxi speed, not at takeoff
            # speed -- which does not make it survivable, only slower.
            # The backtrack holds where it is and the tower hears why.
            blocked = self._runway_blocked()
            if blocked != getattr(self, "_backtrack_blocked", False):
                self._backtrack_blocked = blocked
                if blocked:
                    self._emit("info",
                               "Runway occupied: holding on the strip",
                               "autonomous.backtrack.blocked")
            if blocked:
                self._stop(state)
                return
            # Down the runway toward the departure end, pointed at it:
            # the centreline at the reciprocal heading, until the
            # threshold end is near enough to turn round on.
            back_hdg = (self.state.runway_heading + 180.0) % 360.0
            err = auto_nav.align(state.latitude, state.longitude,
                                 self.state.runway_lat, self.state.runway_lon,
                                 self.state.runway_heading)
            # The centreline is the runway's own line read in the
            # direction being driven: the correction is applied at
            # every offset -- it self-nulls on the paint -- so the
            # backtrack is down the centreline, not a parallel track.
            steer_err, back_off_pavement = self._lineup_alignment(
                state, back_hdg, 120.0)
            steer_hdg = (back_hdg + steer_err["correction_deg"]) % 360.0
            # The end of the drive is a 180 on the pavement that is
            # left: slow toward it the way a crew does, and slower
            # still while a big offset is being corrected.
            to_turn_m = max(0.0, err["along_m"] - self.BACKTRACK_TURN_M)
            target_kt = min(self.performance.taxi_kt,
                            max(4.0, 3.0 + to_turn_m * 0.05))
            if abs(steer_err["offset_m"]) > 20.0:
                target_kt = min(target_kt, 6.0)
            if back_off_pavement:
                target_kt = min(target_kt, self.RUNWAY_REJOIN_KT)
            d.parking_brake(False)
            self._steer(state, steer_hdg, target_kt)
            if err["along_m"] <= self.BACKTRACK_TURN_M:
                self._backtrack_turned = True
                self._goto_sub("turn_out")
                self._emit("info", "At the departure end: turning round",
                           "autonomous.backtrack.turn")

        elif sub == "turn_out":
            # The 180 at the end of the backtrack: walking pace, and the
            # committed-reversal law in ``_steer`` picks the side and
            # sees it through. Once the nose is coming round onto the
            # runway heading the turn is no longer the question -- the
            # centreline is: a 180 that swings wide lands beside the
            # strip, so the last of the swing is steered at the line
            # itself and the roll-out finishes on it.
            d.parking_brake(False)
            hdg_err = abs((self.state.runway_heading
                            - (state.heading_true or 0.0) + 540.0)
                          % 360.0 - 180.0)
            steer_hdg = self.state.runway_heading
            if hdg_err < 60.0:
                err, _off_pavement = self._lineup_alignment(
                    state, self.state.runway_heading, 60.0)
                steer_hdg = (steer_hdg + err["correction_deg"]) % 360.0
            self._steer(state, steer_hdg, 3.0)
            if hdg_err < 15.0:
                self._goto_sub("align")

        elif sub == "set":
            # Aligned: brakes on, checks complete, wait for the roll.
            # "Lined up and wait" can be a long wait at a busy field --
            # the clearance is the tower's to give in its time, and an
            # aeroplane parked on the numbers with its engines running
            # is exactly what was asked for, not a failure.
            # Still where the roll wants it? A blown turn or a nudge is
            # a re-align, not a takeoff begun beside the centreline.
            if self.state.runway_heading > 0:
                err = auto_nav.align(state.latitude, state.longitude,
                                     self.state.runway_lat,
                                     self.state.runway_lon,
                                     self.state.runway_heading)
                hdg_err = abs((self.state.runway_heading
                               - (state.heading_true or 0.0) + 540.0)
                              % 360.0 - 180.0)
                # Beside the paint is a re-align, and the retention gate
                # is the roll gate itself: a hold looser than the roll's
                # own check ping-pongs the phase machine, every
                # transition another brake writer fighting the last.
                if abs(err["offset_m"]) > min(8.0, self._runway_half_m() * 0.5) \
                        or hdg_err > 6.0:
                    self.state.aligned = False
                    self._goto_sub("align")
                    return
            self._ground_brake(state, True)
            self._stop(state)
            self._configure_for_takeoff(state)
            if (self.session.cleared_takeoff
                    or self.session.phase == Phase.TAKEOFF) \
                    and not getattr(self.session, "takeoff_cancelled", False) \
                    and not self._runway_blocked():
                self._transition(AutonomousPhase.TAKEOFF)

    def _takeoff_ground_direction(self, state, ias: float) -> None:
        """Keep the centreline while any wheel is still on the runway.

        Rotation is not the end of directional control: the pitch-up can
        take several seconds, and simply stopping the rudder/tiller writes
        leaves the last ground command latched in the simulator. That frozen
        input is what carried the live King Air off the paved runway after
        the soft-field rotation began.
        """
        if not getattr(state, "on_ground", False):
            return
        d = self.director
        gs = max(float(getattr(state, "ground_speed_kt", 0.0) or 0.0),
                 float(ias or 0.0))
        keep_hdg = float(getattr(self.state, "runway_heading", 0.0) or 0.0)
        if keep_hdg <= 0.0:
            keep_hdg = float(getattr(state, "heading_true", 0.0) or 0.0)
        elif getattr(self.state, "runway_lat", 0.0):
            cl = auto_nav.align(
                state.latitude, state.longitude,
                self.state.runway_lat, self.state.runway_lon,
                self.state.runway_heading, lookahead_m=200.0)
            roll_now = time.monotonic()
            prev_off = getattr(self, "_roll_prev_off", None)
            prev_at = getattr(self, "_roll_prev_off_at", 0.0)
            off_now = cl["offset_m"]
            latrate = 0.0
            if prev_off is not None and roll_now - prev_at > 0.05:
                latrate = (off_now - prev_off) / max(0.05, roll_now - prev_at)
                latrate = max(-10.0, min(10.0, latrate))
            self._roll_prev_off = off_now
            self._roll_prev_off_at = roll_now
            rejoin = -off_now * 0.30 - latrate * 1.8
            rejoin = max(-5.0, min(5.0, rejoin))
            keep_hdg = (self.state.runway_heading + rejoin) % 360.0
        keep = self._takeoff_directional(state, keep_hdg, gs)
        self._roll_demand = keep
        d.rudder(keep)
        pre_demand = keep * self._pedal_dir()
        steer_cmd, _add_left, _add_right = self._directional_actuation(
            state, pre_demand, gs, steer_demand=keep)
        if steer_cmd is not None:
            d.steering(steer_cmd)

    def _phase_takeoff(self, state, now: float) -> None:
        """Takeoff roll, rotation, initial climb."""
        d = self.director
        sub = self.state.sub or "wait_clearance"
        if not self.state.sub:
            self._sync_blank_sub_reset("wait_clearance")
        if sub != "initial_climb":
            self._climb_ctrl_state = None
            self._climb_trim = None
            self._climb_handover_log_at = float("-inf")
        self._compute_speeds(state)

        if sub == "wait_clearance":
            if self._airborne_confirmed(state, now):
                self.state.airborne_at = self.state.airborne_at or now
                self._goto_sub("initial_climb")
                return
            self._ground_brake(state, True)
            self._stop(state)
            # Held for the clearance: as long as the aeroplane is on the
            # numbers with its engines running it is doing exactly what
            # "cleared for takeoff" is waited for. A rejected takeoff
            # latches -- nothing re-rolls after one. The tower's own
            # phase counts too: the lineup's "set" gate already reads a
            # TAKEOFF session phase as the clearance it is, and a flag
            # rescinded without that phase changing (an abort the tower
            # vacated) must not park the aeroplane here for ever.
            if (self.session.cleared_takeoff
                    or self.session.phase == Phase.TAKEOFF) \
                    and not getattr(self.session, "takeoff_cancelled", False) \
                    and not self.state.rejected:
                if self._runway_blocked():
                    # The strip was clear when the clearance came; it is
                    # not now -- wait for it again rather than roll over
                    # whoever arrived in between.
                    return
                pending = getattr(self.session, "pending", None)
                if pending is not None and pending.readback_required \
                        and not pending.read_back:
                    # The clearance is answered before the power comes
                    # up: the readback is the proof the words were
                    # heard to the end, and a crew does not roll
                    # mid-sentence on a clearance it has not
                    # acknowledged.
                    return
                if self.state.runway_heading > 0:
                    # The latch is not the check: a line-up can be
                    # disturbed after it completes -- and a rejected
                    # roll's own veer is exactly that -- so the roll
                    # asks the compass. Twenty degrees off the strip's
                    # heading is where every lost roll of the
                    # validation campaign began.
                    err = abs((float(getattr(state, "heading_true", 0.0) or 0.0)
                               - self.state.runway_heading + 180.0) % 360.0 - 180.0)
                    offset = 0.0
                    if self.state.runway_lat:
                        cl = auto_nav.align(
                            getattr(state, "latitude", 0.0) or 0.0,
                            getattr(state, "longitude", 0.0) or 0.0,
                            self.state.runway_lat, self.state.runway_lon,
                            self.state.runway_heading, lookahead_m=200.0)
                        offset = abs(cl["offset_m"])
                    if not self.state.aligned or err > 6.0                             or offset > min(8.0, self._runway_half_m() * 0.5):
                        # Cleared but never made the lineup: the roll
                        # starts on the centreline pointing down it, so
                        # the lineup is made first.
                        self.state.aligned = False
                        self._transition(AutonomousPhase.LINE_UP)
                        return
                # The power events are one-shot: a new roll is a new
                # press of TO/GA and THROTTLE_FULL, and its reject speed
                # starts clean rather than inherited from an earlier stop.
                self.director.forget("takeoff_power", "toga")
                self.state.abort_max_speed_kt = 0.0
                self._goto_sub("roll")
            return

        if sub == "roll":
            # The takeoff card belongs to the roll itself: power set,
            # engine instruments live, airspeed alive. It must not be a
            # pre-roll gate, because its items only become true once the
            # aeroplane is moving.
            self._run_checklist_for_phase("takeoff")
            if self._airborne_confirmed(state, now):
                self.state.airborne_at = now
                # The roll's into-wind aileron is a ground answer -- in
                # the air a crossed yoke only banks it.
                d.aileron(0.0)
                self._goto_sub("rotate")
                return
            # Brakes off -- all of them: the parking lever and the toe
            # pedals, whose override latches a hold the parking release
            # alone does not undo -- then takeoff power, rudder for
            # direction. The hold's release is asked for every tick
            # because a write the sim never takes is a roll that never
            # starts.
            d.parking_brake(False)
            d.brakes(0.0)
            if getattr(state, "parking_brake", False) \
                    and self._sub_age() > 1.5:
                if not getattr(self, "_brake_stuck_warned", False):
                    self._brake_stuck_warned = True
                    self._emit("info",
                               "Parking brake not releasing on the roll",
                               "autonomous.brake.stuck")
            else:
                self._brake_stuck_warned = False
            # Rejected takeoff: the roll is not accelerating. Not half of
            # rotation speed by the whole expected roll is an abort, not a
            # rotate -- anything nearer the profile is a slow spool-up,
            # which the clock was mistaking for a failure because it also
            # counts the dead seconds of the brake release and spool.
            vr = self.state.vr_kt or self.performance.rotate_kt
            elapsed = now - self.state.sub_entered_at
            expected = max(10.0, vr / max(self.performance.takeoff_kt_s, 0.5))
            # Whichever speed says it is moving: a model that lags the
            # indicated reading spools it up seconds behind the ground
            # truth, and a roll rejected on that lag is an aeroplane
            # stopped on the runway for no fault but a pitot delay. A
            # roll that is not accelerating shows it on both.
            ias = max(float(state.indicated_airspeed_kt or 0.0),
                      float(state.ground_speed_kt or 0.0))
            if ias < vr * 0.5 and elapsed > expected:
                self.state.rejected = True
                why = ("brakes still applied"
                       if getattr(state, "parking_brake", False)
                       else "insufficient acceleration")
                self.state.abort_reason = why
                self._emit("error", f"Rejected takeoff: {why}",
                           "autonomous.rejected_takeoff")
                self._goto_sub("abort")
                return
            self._set_takeoff_power(state)
            # The TO/GA press above engages the autopilot on the models
            # that arm one, and an engaged AP is a second hand on the
            # pedals: its nosewheel servo steers for whatever heading
            # bug the airframe was left with -- a stale bug's pull is
            # the left yaw every rejected roll converged on, right down
            # to the parked aeroplane still walking its nose to ~335
            # with the wheels stopped. The FO's foot owns the roll; the
            # release is asked for every tick the way the brakes' is,
            # because a write the sim never takes is the swerve back.
            if state.on_ground:
                d.autopilot(False)
            # Directional control: the nosewheel does the early work, the
            # rudder takes over as the airflow comes alive -- faded
            # across the handover the way the gear's own schedule is,
            # not cut at a number. Both get a demand from the same rate
            # servo the taxi law runs, tightened to a few degrees a
            # second and divided by the authority this model has shown
            # at this speed: a hard pedal at eighty knots is the swerve
            # a takeoff roll is lost to, not saved by, and a model that
            # answers its rudder differently was weaving under a fixed
            # gain.
            gs = state.ground_speed_kt or ias
            keep_hdg = self.state.runway_heading
            if keep_hdg <= 0:
                # No runway figure to keep: the heading the lineup left
                # is the one the roll holds -- a steer for zero degrees
                # drives off the pavement side on any other runway.
                keep_hdg = float(getattr(state, "heading_true", 0.0)
                                 or 0.0)
            if not getattr(self, "_roll_bug_sent", False):
                # And the bug is told the strip's own number: nothing
                # the roll fights is allowed to aim somewhere else.
                self._roll_bug_sent = True
                d.heading(self._magnetic(keep_hdg, state))
            # The V-speeds first: the pavement checks below measure the
            # distance left against the speed still owed.
            rotate_at = (self.state.vr_kt
                         or getattr(state, "min_rotation_kt", 0.0) or 0.0
                         or self.performance.rotate_kt)
            self.state.rotate_speed_kt = rotate_at
            v1 = self.state.v1_kt or (rotate_at - 10.0)
            if int(getattr(state, "engine_count", 0) or 0) == 1:
                v1 = 9999.0
            if self.state.runway_heading > 0 and self.state.runway_lat:
                # Track the paint, not just the heading: a lineup can
                # finish a few metres off the line and runway heading
                # alone would hold that offset for the whole roll.
                # The correction is the centreline's own, capped
                # gentle -- a swerve at speed is the accident a
                # takeoff roll is lost to, not a slow rejoin.
                cl = auto_nav.align(
                    state.latitude, state.longitude,
                    self.state.runway_lat, self.state.runway_lon,
                    self.state.runway_heading, lookahead_m=200.0)
                # The rejoin the live-sim series proved: proportional
                # to the offset for the intercept, damped by the lateral
                # rate so a closing line is not chased past the paint --
                # the undamped version weaves across the centreline for
                # the whole roll, and the weave is the drag that keeps
                # the acceleration down. Five degrees is the whole
                # envelope: a wider ask at roll speed is the swerve
                # itself.
                import time as _t
                roll_now = _t.monotonic()
                prev_off = getattr(self, "_roll_prev_off", None)
                prev_at = getattr(self, "_roll_prev_off_at", 0.0)
                off_now = cl["offset_m"]
                latrate = 0.0
                if prev_off is not None and roll_now - prev_at > 0.05:
                    latrate = (off_now - prev_off) / max(0.05, roll_now - prev_at)
                    latrate = max(-10.0, min(10.0, latrate))
                self._roll_prev_off = off_now
                self._roll_prev_off_at = roll_now
                rejoin = -off_now * 0.30 - latrate * 1.8
                rejoin = max(-5.0, min(5.0, rejoin))
                keep_hdg = (self.state.runway_heading + rejoin) % 360.0
                # The roll the books abandon: a heading forty-odd
                # degrees off the strip's own is the swing a takeoff
                # is lost to -- the wheel and rudder demand never asks
                # for it, so its answer is the plant's, and a plant
                # that answers with a swing is not one the aeroplane
                # is flown off behind. The wheels past the pavement's
                # edge is the same verdict measured the other way. A
                # reject is for while the wheels still touch: past
                # liftoff the aeroplane is flown, not stopped.
                if state.on_ground:
                    hdg_off = abs(((state.heading_true or 0.0)
                                   - self.state.runway_heading + 540.0)
                                  % 360.0 - 180.0)
                    off_side = (abs(cl["offset_m"])
                                > self._runway_half_m() + 10.0)
                    if hdg_off > 45.0 or off_side:
                        self.state.rejected = True
                        self.state.abort_reason = (
                            "off the side of the runway"
                            if off_side else "directional loss on runway")
                        self._emit("error",
                                   "Rejected takeoff: "
                                   + ("off the side of the runway"
                                      if off_side else
                                      "could not keep runway heading"),
                                   "autonomous.rejected_direction")
                        self._goto_sub("abort")
                        return
                # The runway's own yardstick, from the point the roll
                # began: past the far threshold on the wheels is an
                # overrun whatever the clock said, and more than half
                # the available pavement gone without seventy per cent
                # of the rotate speed is the takeoff the books stop,
                # not continue -- the 70/50 rule a crew keeps for a
                # day the numbers do not feel right. Both stops are
                # V1's: past the decision speed the takeoff is continued
                # even off the end -- the books' answer to a reject that
                # can no longer fit in the pavement.
                length_m = (self.state.runway_length_ft or 0.0) * 0.3048
                cleared_m = float(getattr(
                    getattr(self, "session", None),
                    "departure_remaining_m", 0.0) or 0.0)
                if (length_m > 0.0 or cleared_m > 0.0) and state.on_ground:
                    along = cl["along_m"]
                    if getattr(self, "_roll_stamp", None) \
                            != self.state.sub_entered_at:
                        self._roll_stamp = self.state.sub_entered_at
                        self._roll_along0 = along
                        # The strip this roll may use is the shorter of
                        # the pavement ahead and the distance the
                        # clearance was read back for -- an intersection
                        # departure joins short of the chart's full
                        # length, and its own figure is the one the
                        # tower's "eight hundred metres remaining"
                        # promised.
                        run = (length_m - along
                               if length_m > 0.0 else float("inf"))
                        self._roll_run0 = (min(run, cleared_m)
                                           if cleared_m > 0.0 else run)
                    run0 = self._roll_run0 or 0.0
                    # ``end`` is infinite only where neither the chart
                    # nor the clearance named a distance -- a stamp
                    # taken already past the pavement makes it lie
                    # behind the aeroplane, and the check still answers.
                    end = self._roll_along0 + run0
                    self._roll_along = along - self._roll_along0
                    self._roll_left = end - along
                    if along >= end:
                        if ias >= v1:
                            # Past V1 the stop no longer fits: the
                            # takeoff is continued and the aeroplane
                            # flown off the pavement that is left, the
                            # way the books have it.
                            self._goto_sub("rotate")
                            self.state.rotate_at = now
                            return
                        self.state.rejected = True
                        self.state.abort_reason = "past the end of the runway"
                        self._emit("error",
                                   "Rejected takeoff: past the end of "
                                   "the runway",
                                   "autonomous.rejected_distance")
                        self._goto_sub("abort")
                        return
                    if 0.0 < run0 < float("inf") \
                            and self._roll_along > 0.5 * run0 \
                            and ias < v1 and ias < 0.7 * rotate_at:
                        self.state.rejected = True
                        self.state.abort_reason = "insufficient acceleration at midpoint"
                        self._emit("error",
                                   "Rejected takeoff: under rotation "
                                   "speed at the midpoint of the "
                                   "available runway",
                                   "autonomous.rejected_distance")
                        self._goto_sub("abort")
                        return
            from .. import tailwheel
            tail = tailwheel.is_tailwheel(state)
            castor = tailwheel.is_castoring(state)
            keep = self._takeoff_directional(state, keep_hdg, gs)
            self._roll_demand = keep
            d.rudder(keep)
            pre_demand = keep * self._pedal_dir()
            steer_cmd, add_left, add_right = self._directional_actuation(
                state, pre_demand, gs, steer_demand=keep)
            if state.on_ground and steer_cmd is not None:
                d.steering(steer_cmd)
            last_trace = getattr(self, "_roll_trace_at", 0.0)
            if now - last_trace >= 1.0:
                self._roll_trace_at = now
                cl_off = 0.0
                if self.state.runway_lat:
                    cl_off = auto_nav.align(
                        state.latitude, state.longitude,
                        self.state.runway_lat, self.state.runway_lon,
                        self.state.runway_heading,
                        lookahead_m=200.0)["offset_m"]
                log.info(
                    "roll trace: gs %.0f hdg %.1f want %.1f off %.1f "
                    "pedal %.2f err %.1f rate %.1f",
                    gs, float(getattr(state, "heading_true", 0.0) or 0.0),
                    keep_hdg, cl_off, keep,
                    getattr(self, "_roll_err", 0.0) or 0.0,
                    getattr(self, "_roll_rate", 0.0) or 0.0)
            # The pedal runs out before the torque does: a piston single
            # at full power on a wet runway wants more yaw than a third
            # of the rudder and three degrees of nosewheel can buy below
            # forty knots -- the LOWI C172's nine rejected takeoffs all
            # died exactly there, pedal saturated and the nose still
            # walking left. What a light aircraft has left is the inside
            # toe brake, the most powerful yaw it owns at that speed:
            # fed in only past the pedal's useful travel, tapered out as
            # the rudder comes alive, and never both sides at once.
            # Keyed on the error the pedals have failed to erase, not on
            # the pedal's own travel: the feedforward already carries the
            # steady load, so a demand is not a failure -- an error is.
            # Past three degrees the inside toe brake joins the arrest in
            # proportion, tapered out as the rudder comes alive, and never
            # both sides at once. Which side is the correction's sign:
            # the nose swinging left wants the right wheel held.
            # The inside brake's authority grows with speed faster than
            # the rudder's does, and a grab at twenty-six knots is not a
            # nudge but a yaw input strong enough to ground-loop the
            # airframe outright -- the live snap to +35 degrees a second
            # was the brake and the rudder agreeing too hard. Its window
            # is the slow third of the roll where the aerodynamics have
            # nothing: deadband wide, cap low, and done by thirty knots.
            roll_water = (self._on_water(state) if hasattr(self, "_on_water")
                          else int(getattr(state, "surface_type", -1) or -1) == 2)
            soft_strip = surface_kind(self, state) in {
                "grass", "dirt", "snow", "ice"}
            if roll_water and hasattr(d, "water_rudder"):
                d.water_rudder(False, current_down=getattr(state, "water_rudder_down", None))
            brake = 0.0
            brake_err = getattr(self, "_roll_err", 0.0) or 0.0
            if not roll_water and not tail and not castor and 0.0 < gs < 30.0:
                beyond = max(0.0, abs(brake_err) - 5.0) * 0.025
                brake = min(0.20, beyond)
                brake *= max(0.0, 1.0 - gs / 30.0)
                brake *= self._brake_grip_scale(state)
            brake_live = brake > 0.01
            if not roll_water and (tail or castor):
                add_left, add_right = tailwheel.split_brakes(
                    0.0, add_left, add_right)
                brake_live = max(add_left, add_right) > 0.01
                if brake_live or getattr(self, "_roll_brake_live", False):
                    d.brakes_split(add_left, add_right)
            elif not roll_water and brake > 0.01:
                if brake_err > 0.0:
                    d.brakes_split(0.0, brake)
                else:
                    d.brakes_split(brake, 0.0)
            elif not roll_water and getattr(self, "_roll_brake_live", False):
                d.brakes_split(0.0, 0.0)
            self._roll_brake_live = (not roll_water) and brake_live
            # Wind correction + tailwheel stick-back / seaplane step-takeoff pitch.
            ail = self._roll_aileron(state, gs, takeoff=True)
            if roll_water:
                d.aileron(ail)
                pitch_now = float(getattr(state, "pitch_deg", 0.0) or 0.0)
                if rotate_at > 0.0 and ias < 0.4 * rotate_at:
                    d.elevator(0.65)
                else:
                    step_elev = 0.0
                    if pitch_now < 4.0:
                        step_elev = min(0.25, 0.05 * (4.0 - pitch_now))
                    elif pitch_now > 7.0:
                        step_elev = max(-0.15, -0.04 * (pitch_now - 7.0))
                    d.elevator(step_elev)
            elif tail:
                # Same shared ground-control law as the rollout: back-stick
                # and into-wind aileron, with the roll-aileron crosswind
                # fallback where the ambient wind fields are absent/zero so
                # a pure crosswind departure does not lose its yoke.
                tw_elev, tw_ail = self._tailwheel_takeoff_controls(state, gs)
                d.elevator(tw_elev)
                d.aileron(tw_ail)
            else:
                d.aileron(ail)
                pitch_now = float(getattr(state, "pitch_deg", 0.0) or 0.0)
                # On grass or dirt the soft-field technique unloads the
                # nosewheel early; on pavement a normal takeoff keeps the
                # nosewheel firmly steered until the book rotation speed.
                hold_pitch = 0.0
                if (rotate_at > 0.0 and soft_strip
                        and ias >= 0.7 * rotate_at):
                    if pitch_now < 4.0:
                        hold_pitch = min(0.18, 0.05 * (4.0 - pitch_now))
                    elif pitch_now > 6.0:
                        hold_pitch = max(-0.08, -0.03 * (pitch_now - 6.0))
                elif pitch_now > 3.0:
                    hold_pitch = max(-0.15, -0.03 * (pitch_now - 3.0))
                elev_now = time.monotonic()
                if self.state.elev_bug_at:
                    dt = max(0.0, elev_now - self.state.elev_bug_at)
                    hold_pitch = slew_toward(
                        float(self.state.elev_bug_cmd), hold_pitch, dt,
                        self._ELEV_SLEW_PER_S, self._ELEV_SLEW_PER_S,
                        lo=-1.0, hi=1.0)
                self.state.elev_bug_cmd = float(hold_pitch)
                self.state.elev_bug_at = elev_now
                d.elevator(hold_pitch)
            self._roll_note(state, ias, rotate_at, "roll")
            if ias < v1 and self._runway_blocked():
                # Somebody on the strip below V1 is a stop, not a
                # continued takeoff -- the same rule the engine gets.
                self.state.rejected = True
                self.state.abort_reason = "traffic on the runway"
                self._emit("error",
                           "Rejected takeoff: traffic on the runway",
                           "autonomous.rejected_runway")
                self._goto_sub("abort")
                return
            if ias < v1 and getattr(
                        self.session, "takeoff_cancelled", False):
                # The tower's own reject: "cancel takeoff clearance" is
                # obeyed the way a crew's is -- a stop while there is
                # still speed to spare. Past V1 the aeroplane flies and
                # the cancel lands the way a real one does, too late.
                self.state.rejected = True
                self.state.abort_reason = "clearance cancelled"
                self._emit("error",
                           "Rejected takeoff: clearance cancelled",
                           "autonomous.rejected_cancelled")
                self._goto_sub("abort")
                return
            engines_out, _ = self._engines_out(state)
            if engines_out and ias < v1:
                # An engine that quits below V1 is a stop, not a
                # continued takeoff; past it the aeroplane flies.
                self.state.rejected = True
                self.state.abort_reason = "engine failure below V1"
                self._emit("error",
                           "Rejected takeoff: engine failure below V1",
                           "autonomous.rejected_engine")
                self._goto_sub("abort")
                return
            # The rotate is an airspeed's, not the optimistic figure the
            # aborts are measured with: lift is made of air, and a
            # groundspeed that leads the pitot through the spool --
            # tailwind, a lagging system -- pulls the aeroplane into
            # the air a dozen knots under the speed its wing flies at,
            # which is a balloon and a settle, not a liftoff. A pitot
            # that reads nothing at all is the exception: ground speed
            # is the only speed there is, so it is the one used.
            indicated = float(state.indicated_airspeed_kt or 0.0)
            flying_speed = (indicated if indicated >= 8.0
                            else float(state.ground_speed_kt or 0.0))
            # Early soft-field rotation belongs to grass, dirt, snow or ice.
            # A paved runway uses the book rotation speed: rotating a King
            # Air near fifty knots is not the C90B procedure, and lifting
            # the nosewheel there removes directional control exactly while
            # the roll is fastest. The ground-speed lead remains for the
            # soft strips where the technique is actually flown.
            soft_rotate = 0.68 * rotate_at if rotate_at > 0.0 else 0.0
            gs_now = float(state.ground_speed_kt or 0.0)
            soft_gs = 0.58 * rotate_at if rotate_at > 0.0 else 0.0
            if flying_speed >= rotate_at or (
                    soft_strip
                    and rotate_at > 0.0
                    and rotate_at <= 100.0
                    and soft_rotate > 50.0
                    and flying_speed >= soft_rotate) or (
                    soft_strip
                    and rotate_at > 0.0
                    and rotate_at <= 100.0
                    and soft_gs > 45.0
                    and gs_now >= soft_gs
                    and indicated >= gs_now - 12.0):
                self._goto_sub("rotate")
                self.state.rotate_at = now
            else:
                # A roll that will not accelerate is said about once and
                # rolled on -- the aborts above, not a clock, are what
                # end it.
                self._phase_overdue(
                    "roll", self._sub_age(), self.TAKEOFF_TIMEOUT,
                    "The takeoff roll is slow to accelerate; rolling on")
            return

        if sub == "rotate":
            tail_att = self._is_tailwheel_aircraft(state)
            if self._airborne_confirmed(state, now):
                # The attitude that actually flew the wheels off is
                # this model's liftoff attitude -- written down, so the
                # next rotation asks for it rather than only for the
                # class's figure. A tail-scraper and a floater file
                # different numbers.
                adapt = getattr(self, "_adapt", None)
                pitch = float(getattr(state, "pitch_deg", 0.0) or 0.0)
                target_pitch = self._pitch_target_deg(state)
                ias_now = float(getattr(state, "indicated_airspeed_kt", 0.0)
                                or 0.0)
                vs_now = float(getattr(state, "vertical_speed_fpm", 0.0)
                               or 0.0)
                rotate_now = float(getattr(self.state, "rotate_speed_kt", 0.0)
                                   or 0.0)
                if adapt is not None and pitch > 0.0                         and ias_now >= max(0.0, rotate_now - 5.0)                         and 0.0 < vs_now < 800.0                         and target_pitch - 2.0 <= pitch <= target_pitch + 2.0:
                    adapt.learn("rotate.pitch", pitch, blend=0.3)
                # The liftoff clock the initial climb is timed from:
                # the roll's own path already stamps it where it fired.
                self.state.airborne_at = self.state.airborne_at or now
                # The roll's into-wind aileron is a ground answer --
                # in the air a crossed yoke only banks it.
                d.aileron(0.0)
                self._goto_sub("initial_climb")
                return
            # Rotation takes seconds, and the wheels are still the
            # aeroplane's only contact with the runway throughout them.
            # Keep the roll's centreline servo alive here; stopping these
            # writes freezes the last rudder/tiller command in X-Plane.
            self._takeoff_ground_direction(
                state,
                float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0))
            # Still on the wheels the pavement budget still applies,
            # V1 still the line: below it an aeroplane reaching the end
            # lowers the nose and stops; past it the takeoff is
            # continued -- the pull into the fence a reject there would
            # buy is the accident the rule exists for.
            if state.on_ground and self.state.runway_heading > 0 \
                    and self.state.runway_lat:
                cl = auto_nav.align(
                    state.latitude, state.longitude,
                    self.state.runway_lat, self.state.runway_lon,
                    self.state.runway_heading, lookahead_m=200.0)
                run0 = getattr(self, "_roll_run0", 0.0) or 0.0
                end = (getattr(self, "_roll_along0", 0.0) + run0
                       if 0.0 < run0 < float("inf") else 0.0)
                self._roll_along = cl["along_m"] \
                    - getattr(self, "_roll_along0", 0.0)
                self._roll_left = end - cl["along_m"] if end else 0.0
                ias_now = state.indicated_airspeed_kt or 0.0
                v1_now = (self.state.v1_kt
                          or (max(0.0, (self.state.rotate_speed_kt or 0.0) - 10.0)
                              if self.state.rotate_speed_kt else 9999.0))
                if end > 0.0 and cl["along_m"] >= end and ias_now < v1_now:
                    d.elevator(0.0)
                    self.state.rejected = True
                    self.state.abort_reason = "past the end of the runway"
                    self._emit("error",
                               "Rejected takeoff: past the end of the "
                               "runway", "autonomous.rejected_distance")
                    self._goto_sub("abort")
                    return
                if ias_now < v1_now:
                    hdg_off = abs(((state.heading_true or 0.0)
                                   - self.state.runway_heading + 540.0)
                                  % 360.0 - 180.0)
                    off_side = (abs(cl["offset_m"])
                                > self._runway_half_m() + 10.0)
                    if hdg_off > 45.0 or off_side:
                        d.elevator(0.0)
                        self.state.rejected = True
                        self.state.abort_reason = (
                            "off the side of the runway"
                            if off_side else "directional loss on runway")
                        self._emit("error",
                                   "Rejected takeoff: "
                                   + ("off the side of the runway"
                                      if off_side else
                                      "could not keep runway heading"),
                                   "autonomous.rejected_direction")
                        self._goto_sub("abort")
                        return
            # Pull to the rotation attitude and hold it until the wheels
            # are up. ELEVATOR_SET is proportional, so the FO can fly the
            # rotation the way a pilot does: a firm pull, then hands off.
            elapsed = now - self.state.rotate_at
            vs_now = float(state.vertical_speed_fpm or 0.0)
            pitch = float(getattr(state, "pitch_deg", 0.0) or 0.0)
            # Rotation is an attitude manoeuvre while the wheels are still
            # on the pavement: there is no vertical speed for a rate loop
            # to close on yet, and chasing three hundred feet a minute
            # through an integrator wound the live SR22 into a zoom it
            # never recovered. The yoke instead answers the attitude gap
            # directly -- a firm initial pull that tapers to nearly nothing
            # as the nose reaches the mark, and a small forward correction
            # if inertia carries it past.
            pull_scale = (1.0
                          if self.performance.turn_rate < fly.RATE_LIGHT
                          else 0.8)
            target_pitch = self._pitch_target_deg(state)
            ias_early = state.indicated_airspeed_kt or 0.0
            rotate_book = self.state.rotate_speed_kt or 0.0
            if rotate_book > 0.0 and ias_early < rotate_book:
                # Rotated early, soft-field style: the wings are not
                # ready for the climb attitude, so the nose comes up
                # only enough to lift the wheels free and the aeroplane
                # accelerates in ground effect -- the rough-strip
                # technique exactly. The full attitude is owed only
                # once the book rotation speed arrives.
                # The shallow ceiling is speed-banded: slow, the nose is
                # only light -- five degrees unloads the wheel and no
                # more, because deeper is the wheelie that has ended two
                # rolls; once the wings are nearly ready the attitude
                # that actually flies the aeroplane off is closer to
                # ten. Six everywhere was measured too shallow: the
                # Baron accelerated the whole strip away at two degrees
                # of pitch and was still rolling when the pavement ran
                # out.
                gs_att = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
                if tail_att:
                    # A taildragger already sits tail-down at 10-13
                    # degrees: hold that three-point attitude rather than
                    # asking for the tricycle's five-degree wheelie,
                    # which would be a nose-down command from the ground.
                    target_pitch = max(self._tailwheel_static_deg(state),
                                       min(target_pitch,
                                           self._tailwheel_static_deg(state) + 0.5))
                else:
                    target_pitch = min(target_pitch,
                                       5.0 if gs_att < 55.0 else 10.0)
            err_deg = target_pitch - pitch
            if tail_att and err_deg < 0.0 and pitch <= target_pitch + 4.0:
                # Never push the nose down below the ground attitude
                # during a normal tailwheel rotation; hold the back-stick
                # until the tail is flying unless clearly over-pitched.
                err_deg = 0.0
            # Rotation is a rate-damped attitude manoeuvre: the live
            # Baron trace of the first instrumented rotation showed a
            # textbook pilot-induced oscillation -- the nose rising to
            # four degrees, the proportional-only pull tapering as the
            # error shrank, the nose-heavy airframe dropping it back,
            # the pull firming again -- never once reaching the mark,
            # all the way down the runway at 113 knots. A pilot does
            # not fly it that way: they pull firmly until the nose is
            # moving, then trade pull against pitch rate so the nose
            # arrives at the attitude and stays. The damping term is
            # that anticipation: a nose rising fast needs little more
            # pull, a nose that has stalled needs it all.
            # The rate is differentiated from the attitude itself: the
            # telemetry pitch-rate dataref's sign convention is not the
            # same everywhere, and anti-damping is worse than no
            # damping at all.
            last_at = getattr(self.state, "_rot_last_at", None)
            rot_est = getattr(self, "_rot_pitch_rate_est", None)
            if rot_est is None or elapsed < 0.05 or (last_at is not None and now < last_at):
                rot_est = RateEstimator(min_dt_s=0.15, eps=1e-3, max_abs_rate=60.0)
                self._rot_pitch_rate_est = rot_est
                self._last_rotate_elev = 0.0
            rot_dt = max(0.0, min(0.5, now - last_at)) if last_at and now > last_at else 0.0
            pitch_rate = rot_est.update(pitch, now)
            self.state._rot_last_pitch = pitch
            self.state._rot_last_at = now
            if err_deg >= 0.0:
                pull = (0.045 * err_deg - 0.060 * max(0.0, pitch_rate)) \
                    * pull_scale
                # Taper the tricycle positive floor smoothly to zero as err_deg
                # closes so crossing err_deg == 0 never jumps from +0.10 to 0.0;
                # tailwheel keeps gentle back-stick at the three-point mark.
                floor_min = (0.08 if tail_att else min(0.08, 0.04 * err_deg)) * pull_scale
                pull = max(floor_min, min(0.45, pull))
            else:
                # The pitch pop at liftoff is the kill: the wheels leave,
                # the ground drag vanishes, the nose jumps six degrees in
                # a second, and a recovery that only answers the error
                # arrives after the stall. While the nose is high AND
                # still rising the rate itself is the emergency -- damp
                # the rise, not only the fall.
                pull = (0.040 * err_deg - 0.060 * min(0.0, pitch_rate)
                        - 0.050 * max(0.0, pitch_rate)) \
                    * pull_scale
                pull = max(-0.22 if (state.indicated_airspeed_kt or 0.0)
                          < (self.state.rotate_speed_kt or 999.0)
                          else -0.14, min(0.0, pull))
            # The load watch's ceiling: a rotation that would pull past
            # the limit pulls to it instead.
            ias = state.indicated_airspeed_kt or 0.0
            v1 = self.state.v1_kt or (self.state.rotate_speed_kt - 10.0)
            if int(getattr(state, "engine_count", 0) or 0) == 1:
                v1 = 9999.0
            if elapsed < 3.0 and err_deg > 2.0:
                # Smoothly fade the initial nose-up breakaway pressure as the
                # attitude error closes or pitch rate builds, avoiding a sharp
                # drop-out step at elapsed == 3.0 or pitch_rate == 4.0.
                err_fade = min(1.0, (err_deg - 2.0) / 3.0)
                rate_fade = max(0.0, min(1.0, (3.5 - pitch_rate) / 2.0))
                floor = 0.14 * err_fade * rate_fade
                pull = max(pull, floor)
            # A pilot stops pulling as the aeroplane comes unstuck --
            # but the vertical speed reads alive in ground effect long
            # before the wheels leave the pavement (the trace showed
            # +250 fpm with the mains still rolling), so the cue has to
            # be the aeroplane actually flying, not the needle stirring.
            # The release comes after the firm floor: ordered before it
            # the floor simply raised the pull again, and the hand never
            # came off -- the aeroplane dragging full rotation pressure
            # into the climb.
            agl_now = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
            if agl_now > 2.0 and vs_now > 300.0 and err_deg > 0.0:
                pull = min(pull, 0.08 * pull_scale)
            # Eight seconds is a slow rotation only once the aeroplane has
            # reached the speed whose rotation it is. The soft-field entry
            # deliberately leads the book figure by a third; timing the
            # clock from that nosewheel-unload point makes the healthy
            # acceleration look "late" exactly when the book speed arrives,
            # and the firm-pull escalation then zoomed the live King Air
            # through twenty degrees. The clock therefore starts when the
            # needle reaches the book figure, not when the soft-field nose
            # first came light.
            book_at = float(getattr(self, "_rotate_book_at", 0.0) or 0.0)
            if rotate_book > 0.0 and ias >= rotate_book:
                if book_at <= 0.0:
                    book_at = now
                    self._rotate_book_at = now
                book_elapsed = now - book_at
            else:
                book_elapsed = 0.0
            late = book_elapsed > 8.0
            if late and ias >= v1:
                # Past V1 and slow to unstick: the stop is no longer on
                # the runway that is left, so the takeoff is continued --
                # a firmer pull as the speed builds, the way a heavy or
                # nose-heavy aeroplane is flown off, not a high-speed
                # abort into the overrun.
                pull = max(pull, min(0.65, 0.35 + 0.03 * (book_elapsed - 8.0)))
            self._roll_note(state, ias,
                            self.state.rotate_speed_kt or 0.0, "rotate")
            prev_rot_elev = float(getattr(self, "_last_rotate_elev", 0.0) or 0.0)
            if rot_dt > 0.0:
                max_step = 0.65 * rot_dt
                pull = prev_rot_elev + max(-max_step, min(max_step, pull - prev_rot_elev))
            pull = self._g_pull_cap(state, pull)
            self._last_rotate_elev = pull
            d.elevator(pull, immediate=True)
            d.takeoff_power()
            if late and ias < v1:
                # Rotated and still on the ground below V1 with the
                # speed gone (or nothing answering at all): the model
                # is not flying itself off; lower the nose and reject
                # rather than porpoise down the runway. Past V1 the
                # stop is no longer the answer -- the takeoff is
                # continued, which is what V1 means.
                d.elevator(0.0)
                self.state.rejected = True
                self.state.abort_reason = "rotation failure"
                self._goto_sub("abort")
            return

        if sub == "abort":
            # Rejected takeoff, stopped the way the QRH has it and not
            # the way a taxiing stop is made: levers closed and the
            # autothrottle out, the boards up, maximum wheel braking
            # with reverse while it still helps, and the centreline
            # held the whole way down -- a drift off the strip during
            # the stop is the overrun the reject was called to prevent.
            d.throttle_cut()
            d.throttle_idle()
            d.autopilot(False)
            gs = state.ground_speed_kt or 0.0
            self.state.abort_max_speed_kt = max(
                float(getattr(self.state, "abort_max_speed_kt", 0.0) or 0.0),
                float(gs or 0.0))
            if gs > 1.0:
                # The tower is told while the aeroplane is still
                # slowing: a crew reports the reject as soon as it is
                # under control, not when the paperwork is done.
                if not self.state.stopping_call:
                    self.state.stopping_call = self._fo_say("stopping")
                rto_water = (self._on_water(state) if hasattr(self, "_on_water")
                             else int(getattr(state, "surface_type", -1) or -1) == 2)
                if not rto_water:
                    d.parking_brake(False)
                if not rto_water and (not hasattr(self, "_spoilers_allowed") or self._spoilers_allowed(state)):
                    d.spoilers(1.0)
                from .. import tailwheel
                tail = tailwheel.is_tailwheel(state)
                castor = tailwheel.is_castoring(state)
                rudder_pre = 0.0
                steer_cmd = None
                add_left = add_right = 0.0
                if self.state.runway_heading > 0:
                    rudder = self._ground_directional(
                        state, self._centreline_heading(state, 6.0), gs,
                        rate_cap=4.0)
                    rudder_pre = rudder * self._pedal_dir()
                    d.rudder(rudder)
                    steer_cmd, add_left, add_right = self._directional_actuation(
                        state, rudder_pre, gs, steer_demand=rudder)
                    if steer_cmd is not None:
                        d.steering(steer_cmd)
                caps = capabilities(getattr(state, "source", ""))
                if self._can_reverse_thrust(state):
                    self._manage_reverse_thrust(state, gs, caps)
                # Maximum braking until the aeroplane is stopped on the
                # runway; above sixty the reverse does the work, so the
                # wheels are eased while it is in. "Maximum" is what the
                # tyres can still steer with, not the whole pedal: a
                # light twin has no anti-skid, and a stomp at speed
                # locks the mains -- the skid then owns the directional
                # control the rudder was holding, which is how the live
                # Baron's reject at fifty knots ground-looped two
                # hundred degrees across ELLX 06 and folded the gear.
                # The books' order is directional control first,
                # braking second: any swing building is answered by
                # easing the pedals, exactly the pilot's instinctive
                # release, and the full bite only arrives as the
                # aeroplane slows into the part of the stop where the
                # brakes are most of what is left.
                if not rto_water:
                    yaw_rate = abs(self._turn_rate(state.heading_true or 0.0))
                    grip = self._brake_grip_scale(state)
                    # Speed-schedule the pedal before the swing ever has
                    # to be answered. The QRH's "maximum braking" is the
                    # most braking the tyres can use while still steering;
                    # on a light twin without anti-skid the whole pedal at
                    # forty to sixty knots is a locked wheel, and the skid
                    # then owns the aeroplane. The full bite belongs to the
                    # slow end of the stop.
                    if gs > 60.0:
                        brake = 0.7
                    elif gs > 35.0:
                        brake = 0.55
                    elif gs > 20.0:
                        brake = 0.75
                    else:
                        brake = 1.0
                    # Direction first, braking second: once the nose is
                    # swinging the pedals come off far enough for the tyres
                    # to bite sideways again. At a runaway swing that means
                    # off entirely for this tick -- a pilot does not keep
                    # standing on locked wheels through a ground loop.
                    if yaw_rate > 1.5:
                        brake = min(brake, max(0.0, 0.45 - yaw_rate * 0.06))
                    brake = min(1.0, brake * grip)
                    if not tail and not castor:
                        d.brakes(brake)
                    elif tail or add_left > 0.0 or add_right > 0.0:
                        # The ground loop's invitation is a stomp on a
                        # taildragger: capped the way the rollout caps it.
                        if tail:
                            brake = min(brake, 0.45 * grip)
                        left_brake, right_brake = tailwheel.split_brakes(
                            brake, add_left, add_right)
                        d.brakes_split(left_brake, right_brake)
                    else:
                        # Castor gear steered directly by its tiller
                        # override (X-Plane) needs no brake differential.
                        d.brakes(brake)
                elif hasattr(d, "water_rudder"):
                    d.water_rudder(True, current_down=getattr(state, "water_rudder_down", None))
                return
            # Stopped: the boards and the reverse go away before the
            # hold -- a crew does not sit on the strip with the
            # speedbrakes out.
            d.spoilers(0.0)
            d.spoilers_arm(False)
            if self.state.reversers_out:
                self.state.reversers_out = not bool(
                    d.send(b"THROTTLE_REVERSE_THRUST_TOGGLE", 0))
            self._stop(state)
            if not self.state.abort_announced:
                self.state.abort_announced = True
                self._emit("info",
                           "Rejected takeoff: holding on the runway",
                           "autonomous.rejected_done")
            self._goto_sub("await")
            return

        if sub == "await":
            # Powered hold where the roll stopped: brakes on, levers
            # idle, waiting on the tower or the pilot to take it. A taxi
            # instruction is the way off -- the runway is vacated along
            # whatever route it clears. The "stopping" call is still
            # owed if the frequency never let it out on the way down.
            self._stop(state)
            if not self.state.stopping_call:
                self.state.stopping_call = self._fo_say("stopping")
            if getattr(self.session, "taxi_path", None):
                if self.session.phase == Phase.TAXI_IN:
                    self._transition(AutonomousPhase.TAXI_IN)
                    return
                if self.session.phase == Phase.TAXI_OUT:
                    self._transition(AutonomousPhase.TAXI_OUT)
                    return
                # A route still on the session from the taxi out is not
                # the way off -- the tower's phase never left the roll's
                # for it, so the hold falls through to the reject reset
                # below rather than wait on a route nobody gave.
            # Nobody's route came. The only reject that resets itself is
            # the harmless one: cancelled before the roll had meaningfully
            # begun, still straight on the pavement, with healthy engines.
            # A faster reject is a brake/tyre inspection and usually a
            # taxi-back, not an immediate second roll; an excursion or a
            # large heading swing is an incident recovery, never a silent
            # line-up from wherever the aeroplane came to rest.
            reason = str(getattr(self.state, "abort_reason", "") or "").lower()
            fatal_abort = any(tok in reason for tok in (
                "engine", "fire", "distance", "runway", "accel", "failure",
                "brake"))
            slow_enough = float(getattr(
                self.state, "abort_max_speed_kt",
                state.ground_speed_kt or 0.0) or 0.0) < 20.0
            straight_on_pavement = True
            if getattr(self.state, "runway_heading", 0.0) > 0 \
                    and getattr(self.state, "runway_lat", 0.0):
                cl = auto_nav.align(
                    state.latitude, state.longitude,
                    self.state.runway_lat, self.state.runway_lon,
                    self.state.runway_heading, lookahead_m=200.0)
                length_m = (getattr(self.state, "runway_length_ft", 0.0) or 0.0) * 0.3048
                hdg_err = abs((float(getattr(state, "heading_true", 0.0) or 0.0)
                               - self.state.runway_heading + 540.0)
                              % 360.0 - 180.0)
                half_width_m = (self._runway_half_m()
                                if hasattr(self, "_runway_half_m") else 15.0)
                straight_on_pavement = (
                    abs(cl["offset_m"]) <= half_width_m + 5.0
                    and cl["along_m"] >= -20.0
                    and (length_m <= 0.0 or cl["along_m"] <= length_m + 20.0)
                    and hdg_err <= 30.0)
            if (not fatal_abort and slow_enough and straight_on_pavement
                    and not getattr(state, "parking_brake", False)
                    and (state.ground_speed_kt or 0.0) <= 1.0
                    and self._sub_age() > 10.0):
                self.state.rejected = False
                self.state.abort_reason = ""
                self.state.abort_announced = False
                self.state.stopping_call = False
                self.state.abort_max_speed_kt = 0.0
                self.state.aligned = False
                self.session.cleared_takeoff = False
                self.session.takeoff_cancelled = False
                # The roll's clearance was spent on the roll that was
                # refused: the session's TAKEOFF would be read back as
                # the clearance it came with, and the next lineup would
                # roll on a word nobody re-gave. The tower's book says
                # what is true -- an aeroplane that stopped on the strip
                # -- until a fresh clearance or a vacate route moves it.
                self.session.phase = Phase.LINED_UP
                self._transition(AutonomousPhase.LINE_UP)
                self._goto_sub("align")
            return

        if sub == "initial_climb":
            # Positive rate: flaps and gear come up on schedule, the climb
            # speed is reached, then the AP takes the leg. Until it does
            # the leg is hand-flown by the rate-damped, energy-governed
            # climb controller with trim offload and a continuous-hold
            # stability gate before autopilot handover.
            # A sim AP still engaged here is a second pilot on the
            # elevator the controller is flying -- the TO/GA press arms
            # one on the models that have it, and the roll's release is
            # a write the sim may never have taken. Asked for every pass
            # for the same reason the roll's is: its autotrim winding the
            # stabiliser against the pull is the "pitch trim winding"
            # the watch keeps finding.
            if getattr(state, "autopilot", False) or self.state.ap_master:
                d.autopilot(False)
            self.state.ap_master = bool(getattr(state, "autopilot", False))
            if state.on_ground:
                # This substate is entered only after liftoff was confirmed.
                # Weight back on the wheels is therefore a takeoff that
                # settled again, not a normal continuation: keeping full
                # power commanded while the harness rolls off the runway
                # forever is the campaign's manufactured infinite flight.
                self._set_error("Takeoff settled back onto the ground")
                return
            agl = float(state.altitude_agl_ft or 0.0)
            ias = float(state.indicated_airspeed_kt or 0.0)
            vs_now = float(state.vertical_speed_fpm or 0.0)
            pitch = float(getattr(state, "pitch_deg", 0.0) or 0.0)
            bank = float(getattr(state, "bank_deg", 0.0) or 0.0)
            hdg_true = float(getattr(state, "heading_true", 0.0) or 0.0)
            runway_hdg = float(getattr(self.state, "runway_heading", 0.0)
                               or 0.0)
            # The roll's steering demands are the runway's, not the
            # sky's: a pedal or a tiller still commanded past liftoff is
            # a skid at a hundred feet.
            d.rudder(0.0)
            d.steering(0.0)
            # Flaps stay out through a windshear escape, where the book's
            # rule is to hold the configuration until clear of the shear.
            windshear_since = getattr(self.state, "windshear_since", 0.0)
            shear = bool(windshear_since and now - windshear_since < 15.0)
            flaps_idx = int(getattr(state, "flaps_index", 0) or 0)
            flaps_det = int(getattr(state, "flaps_detents", 0) or 0)
            if flaps_idx > 0 and flaps_det > 1:
                flap_ratio = min(1.0, flaps_idx / float(flaps_det - 1))
            elif flaps_idx > 0:
                flap_ratio = min(
                    1.0, float(getattr(self, "_flaps_asked", 0.0) or 0.25))
            else:
                flap_ratio = 0.0
            ctrl_state = getattr(self, "_climb_ctrl_state", None)
            if ctrl_state is None:
                ctrl_state = self._climb_ctrl_state = ClimbState()
            raw_eng_t = getattr(state, "engine_type", -1)
            eng_t = -1 if raw_eng_t is None else int(raw_eng_t)
            perf = getattr(self, "performance", None)
            flap_up_kt = float(self._flap_up_kt() or 0.0)
            cfg = climb_config_for(
                aircraft_class=str(getattr(self, "_aircraft_class", "") or ""),
                engine_type=eng_t,
                cruise_kt=float(getattr(perf, "cruise_kt", 0.0) or 0.0),
                climb_kt=float(getattr(perf, "climb_kt", 0.0) or 0.0),
                climb_fpm=float(getattr(perf, "climb_fpm", 0.0) or 0.0),
                vr_kt=float(getattr(self.state, "vr_kt", 0.0) or 0.0),
                v2_kt=float(getattr(self.state, "v2_kt", 0.0) or 0.0),
                flap_up_kt=flap_up_kt,
                base_pitch_deg=float(self._pitch_target_deg(state) or 0.0),
            )
            unavail = set(getattr(state, "unavailable", ()) or ())
            raw_q = (None if "pitch_rate_degs" in unavail
                     else getattr(state, "pitch_rate_degs", None))
            raw_p = (None if "roll_rate_degs" in unavail
                     else getattr(state, "roll_rate_degs", None))
            sample = ClimbSample(
                now=now,
                agl_ft=agl,
                ias_kt=ias,
                pitch_deg=pitch,
                bank_deg=bank,
                vs_fpm=vs_now,
                heading_deg=hdg_true,
                runway_heading_deg=runway_hdg,
                pitch_rate_degs=raw_q,
                roll_rate_degs=raw_p,
                windshear=shear,
                flap_ratio=flap_ratio,
            )
            cmd = compute_climb_command(
                cfg,
                sample,
                ctrl_state,
                seed_elev=float(getattr(self, "_last_rotate_elev", 0.0) or 0.0),
            )
            if cmd.throttle >= 0.99:
                self._set_takeoff_power(state)
            else:
                cap = self._engine_limit_cap(state, takeoff=True)
                thr_want = max(0.0, min(cmd.throttle, cap))
                if hasattr(self, "_slew_lever"):
                    if (not getattr(self, "_lever_at", 0.0)
                            and not getattr(self, "_last_lever", 0.0)):
                        seed = (max(thr_want, self._lever_position(state))
                                if hasattr(self, "_lever_position")
                                else thr_want)
                        self._last_lever = seed
                    thr_cmd = self._slew_lever(
                        thr_want, up_per_s=0.25, down_per_s=0.25)
                else:
                    thr_cmd = thr_want
                d.throttle(thr_cmd)
            d.aileron(cmd.aileron)
            # Single slew limiter: compute_climb_command already slews
            # elevator, so bypass FlightDirector's stacked _AXIS_SLEW_PER_S
            # to avoid adding inner-loop phase lag at 4 Hz.
            d.elevator(self._g_pull_cap(state, cmd.elevator), immediate=True)
            if abs(cmd.trim_delta) > 1e-4 and hasattr(d, "trim_elevator"):
                cur_trim = getattr(self, "_climb_trim", None)
                if cur_trim is None:
                    raw_trim_pct = getattr(state, "elevator_trim_pct", 0.0)
                    try:
                        cur_trim = float(raw_trim_pct or 0.0) / 100.0
                    except (TypeError, ValueError):
                        cur_trim = 0.0
                cur_trim = max(-0.5, min(0.5, cur_trim + cmd.trim_delta))
                self._climb_trim = cur_trim
                d.trim_elevator(cur_trim)
            # Flaps come up no lower than the 400 ft AGL the books give
            # for the first configuration change -- speed alone is not
            # the gate, a low fast aeroplane is not ready either.
            if self._flaps_out(state) and ias > flap_up_kt \
                    and not shear and agl > 400.0:
                self._set_flaps(state, 0.0)
            # Gear up after a positive rate, where the model has retractable gear.
            # AGL alone is not the rate: an aeroplane settling back is
            # kept on its wheels until the VSI agrees it is climbing.
            explicit_retract = getattr(state, "retractable_gear", None)
            if explicit_retract is False:
                has_retract = False
            elif explicit_retract is True:
                has_retract = True
            else:
                from ..aircraft_catalog import profile_for
                type_code = str(getattr(state, "type_code", "") or "")
                has_retract = (
                    profile_for(icao=type_code, title=str(getattr(state, "title", "") or ""), state=state).retractable_gear
                    if type_code else True
                )
            if has_retract and state.gear_down and agl > 200.0 and not shear \
                    and vs_now > 0.0:
                d.gear(False)
            # Checklist and AP engagement once stable for the continuous
            # hold window. The yoke goes neutral first: an AP handed a
            # stick still pulled from the rotation fights the climb it
            # is being asked to fly.
            handover = evaluate_handover(cfg, sample, ctrl_state)
            if not handover.ready:
                last_log = float(
                    getattr(self, "_climb_handover_log_at", float("-inf"))
                )
                if agl > 1000.0 and now - last_log >= 5.0:
                    self._climb_handover_log_at = now
                    log.info(
                        "initial_climb handover held: reasons=%s held=%.2fs "
                        "agl=%.0f ias=%.1f vs=%+.0f pitch=%+.1f bank=%+.1f "
                        "q=%+.1f p=%+.1f",
                        ",".join(handover.reasons), handover.held_s,
                        agl, ias, vs_now, pitch, bank,
                        cmd.pitch_rate_degs, cmd.roll_rate_degs,
                    )
            else:
                # The whole stick is handed over, not only its pitch
                # channel: otherwise a wing-level aileron input remains
                # frozen behind X-Plane's joystick override and the AP
                # fights that hand through the first vector.
                d.center_controls()
                perf_fpm = float(getattr(perf, "climb_fpm", 0.0) or 1500.0)
                self.state.vs_bug_cmd = max(200.0, min(perf_fpm, vs_now))
                self.state.vs_bug_at = now
                self.state.hdg_bug_cmd = self._magnetic(hdg_true, state)
                self.state.hdg_bug_at = now
                if hasattr(self, "release_limit_cap_on_climb_reduction"):
                    self.release_limit_cap_on_climb_reduction()
                self._climb_ctrl_state = None
                self._climb_trim = None
                self._last_rotate_elev = 0.0
                self._rot_pitch_rate_est = None
                self._run_checklist_for_phase("after_takeoff")
                self._engage_climb(state)
                self._transition(AutonomousPhase.CLIMB)
            return

    def _phase_climb(self, state, now: float) -> None:
        """Climb to the assigned or planned level."""
        self._refresh_speeds(state)
        target = self._altitude_target(state)
        alt = self._flown_altitude_ft(state)
        # The initial-climb window is the flaps' scheduled moment, not
        # their only one: a climb phase that got there dirty -- too slow
        # for the retract before the AP took over -- still comes clean,
        # on the same speed test the window used.
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        shear = (self.state.windshear_since
                 and now - self.state.windshear_since < 15.0)
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        if self._flaps_out(state) and ias > self._flap_up_kt() and not shear \
                and agl > 400.0:
            self._set_flaps(state, 0.0)
        adapter = real_adapter(self.director)
        if adapter is not None:
            with contextlib.suppress(Exception):
                adapter.on_phase("CLIMB", state=state)
        if not target:
            # Engaged in the air with no level anywhere: a crew levels
            # where it is, it does not climb at a zero bug for an hour.
            target = alt
        # The filed profile's next crossing level caps the climb the
        # way the paperwork means it: a plan that files a fix below the
        # cruise is crossed there, not stepped over. It holds while the
        # fix is still ahead -- the small slack is the level-off at it,
        # which is the plan flown rather than the constraint released --
        # and an assigned level beats the paperwork altogether.
        filed, stage = self._route_level(state)
        if (filed and stage != "DSC"
                and not self.session.assigned_altitude_ft
                and alt <= filed + 300.0 and filed < target):
            target = filed
        # A clearance below is answered by coming down, not by climbing
        # away until the clock runs out.
        vs = self.performance.climb_fpm
        if target and alt > target + 200.0:
            vs = -self.performance.descend_fpm
        assigned_hdg = self.session.assigned_heading
        sid = self._sid_nav(state)
        if self.state.emergency_descent:
            # An emergency declared on the way up is a descent, not a
            # climb against a lowered target.
            self._transition(AutonomousPhase.DESCENT)
            return
        # The climb's energy budget is the light aeroplane's life or
        # death, and a silence here cost a whole flight to read once
        # already: the level the bug is set to, the power the lever is
        # at, and the speed the law is chasing -- spoken every few
        # seconds, not once at the handover.
        if now - getattr(self, "_climb_trace_at", 0.0) >= 5.0:
            self._climb_trace_at = now
            sim = getattr(getattr(self, "director", None), "sim", None)
            read = getattr(sim, "value", None)
            def control(key):
                return read(key) if callable(read) else None
            unavail = set(getattr(state, "unavailable", ()) or ())
            def _opt(val, fmt):
                if (isinstance(val, (int, float))
                        and not isinstance(val, bool)
                        and math.isfinite(val)):
                    return fmt % val
                return val
            p_val = (None if "roll_rate_degs" in unavail
                     else getattr(state, "roll_rate_degs", None))
            q_val = (None if "pitch_rate_degs" in unavail
                     else getattr(state, "pitch_rate_degs", None))
            aoa_val = (None if "aoa_deg" in unavail
                       else getattr(state, "aoa_deg", None))
            g_val = (None if "g_force" in unavail
                     else getattr(state, "g_force", None))
            log.info(
                "climb trace: alt %.0f tgt %.0f ias %.1f spd %.1f "
                "vs %+.0f vsc %+.0f pitch %+.1f lever %.2f ap %s athr %s "
                "av %s hst %s vst %s ast %s alm %s vsm %s flc %s "
                "bank %+.1f p %s q %s aoa %s g %s limcap %s "
                "fd_mode %s ap_on %s c90_fd %s upset %s apfb %s",
                self._flown_altitude_ft(state),
                float(target or 0.0),
                float(getattr(state, "indicated_airspeed_kt", 0.0)
                      or 0.0),
                float(self._speed_target(state) or 0.0),
                float(getattr(state, "vertical_speed_fpm", 0.0)
                      or 0.0),
                float(getattr(self.state, "vs_bug_cmd", 0.0) or 0.0),
                float(getattr(state, "pitch_deg", 0.0) or 0.0),
                self._lever_position(state),
                bool(getattr(state, "autopilot", False)),
                bool(getattr(state, "autothrottle", False)),
                bool(getattr(state, "avionics_master", False)),
                control("control:heading_status"),
                control("control:vvi_status"),
                control("control:altitude_hold_status"),
                bool(getattr(self.state, "ap_alt_mode", False)),
                bool(getattr(self.state, "ap_vs_mode", False)),
                control("control:speed_status"),
                float(getattr(state, "bank_deg", 0.0) or 0.0),
                _opt(p_val, "%+.1f"),
                _opt(q_val, "%+.1f"),
                _opt(aoa_val, "%.1f"),
                _opt(g_val, "%.2f"),
                _opt(getattr(self, "_limit_cap", None), "%.2f"),
                control("fd_mode"),
                control("control:ap_on"),
                control("alias:c90_fd_switch"),
                bool(getattr(self.state, "upset_active", False)),
                bool(getattr(self.state, "ap_fallback_active", False)))
        if sid is not None:
            # A filed/cleared SID owns the lateral path until its last
            # leg; the assigned heading still wins where ATC gave one.
            self._fly_procedure(state, sid)
        elif assigned_hdg is not None:
            self._apply_flight_director(state, altitude=target,
                                        vs_fpm=vs,
                                        heading=assigned_hdg,
                                        speed_kt=self._speed_target(state))
        else:
            # No SID to walk and no heading assigned is not "wings
            # free": the filed route is the lateral plan until ATC says
            # otherwise -- the sim's NAV where it can be trusted with
            # the plan, the bearing to the active fix on the bug where
            # it cannot. Low down, though, the departure is flown
            # straight first: a 130-degree enroute turn at five hundred
            # feet is how the live SR22 entered the banked spiral dive.
            # Traffic-pattern crosswinds are made around a thousand, and
            # by then the climb itself is established enough to carry
            # the turn.
            lateral = self._route_lateral(state, now)
            runway_hdg = float(getattr(self.state, "runway_heading", 0.0)
                               or 0.0)
            if runway_hdg > 0.0 and (agl < 1000.0
                                     or getattr(self.session,
                                                "runway_heading", False)):
                # "Fly runway heading" is itself the lateral clearance.
                # It is not merely a low-altitude energy hint: until
                # departure clears the flight direct or onto a vector,
                # turning toward the destination on the FO's own reading
                # of the route is an uncleared turn.
                lateral = self._magnetic(runway_hdg, state)
            self._apply_flight_director(
                state, altitude=target, vs_fpm=vs,
                heading=lateral,
                speed_kt=self._speed_target(state))

        # A descent or approach clearance outranks the machine's own top
        # of climb: it is taken first, not after a tick spent thinking
        # the cruise had begun.
        if self.session.phase == Phase.DESCENT:
            self._transition(AutonomousPhase.DESCENT)
            return
        if self.session.phase == Phase.APPROACH:
            self._transition(AutonomousPhase.APPROACH)
            return

        # Level off at the top of the climb.
        if target and self._level_capture_done(state, target):
            self.state.top_of_climb = True
            # The capture moment is where a short level-off is read back:
            # the level it grabbed against the clearance's own, and the
            # vertical mode states the grab was made with.
            sim = getattr(getattr(self, "director", None), "sim", None)
            read = getattr(sim, "value", None)
            log.info(
                "top-of-climb capture: alt %.0f tgt %.0f short %.0f "
                "vs %+.0f ias %.1f ast %s alm %s vsm %s",
                float(alt), float(target), float(target - alt),
                float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0),
                float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0),
                read("control:altitude_hold_status") if read else None,
                bool(getattr(self.state, "ap_alt_mode", False)),
                bool(getattr(self.state, "ap_vs_mode", False)))
            self._level_off_at_cruise(state)
            self._transition(AutonomousPhase.CRUISE)
            return

        self._phase_overdue(
            "climb", now - self.state.phase_entered_at, self.CLIMB_TIMEOUT,
            "The climb is taking a while; still climbing")

    def _phase_cruise(self, state, now: float) -> None:
        """Cruise: NAV on the route, fuel watched, clearances followed."""
        self._refresh_speeds(state)
        self._run_checklist_for_phase("cruise")
        # A flap out at cruise is a climb leftover, not a cruise
        # configuration: the same test the climb ran, applied here so a
        # climb under the gate does not fly the leg dirty.
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        shear = (self.state.windshear_since
                 and now - self.state.windshear_since < 15.0)
        if self._flaps_out(state) and ias > self._flap_up_kt() \
                and not shear:
            self._set_flaps(state, 0.0)
        sid = self._sid_nav(state)
        if self.state.emergency_descent:
            # An emergency descent does not wait for the plan's top of
            # descent: the boards out, the rate doubled, straight down
            # toward the divert's height. NAV flies the replanned route --
            # the leg now goes where the emergency is being taken.
            if not hasattr(self, "_spoilers_allowed") or self._spoilers_allowed(state):
                self.director.spoilers(0.5)
            self._apply_flight_director(
                state, altitude=self._altitude_target(state),
                vs_fpm=-min(self.performance.descend_fpm * 2.0, 5000.0),
                heading=(self.session.assigned_heading
                         if self.session.assigned_heading is not None
                         else self._route_lateral(state, now)),
                speed_kt=self._speed_target(state))
        elif sid is not None:
            self._fly_procedure(state, sid)
        else:
            vector = self.session.assigned_heading
            route_hdg = None
            if vector is None:
                self._fms_departure_direct(state)
                route_hdg = self._route_lateral(state, now)
            self.director.airspeed_hold(True) if (
                not getattr(self, "_at_distrusted", False)
                and (int(getattr(state, "engine_type", -1) if getattr(state, "engine_type", None) is not None else -1) == 1
                     or getattr(state, "autothrottle", False)
                     or (int(getattr(state, "engine_type", -1) if getattr(state, "engine_type", None) is not None else -1) not in (0, 2, 3, 4, 5)
                         and float(getattr(self.performance, "cruise_kt", 0.0) or 0.0) >= 280.0))
            ) else None
            target = self._altitude_target(state)
            alt = self._flown_altitude_ft(state)
            # The filed profile's next crossing level, while the fix
            # is still ahead and ATC has assigned nothing: a filed
            # crossing below the target is held until the fix passes;
            # a filed step above it is written back as the session's
            # level -- it outlives the fix the way a clearance would
            # (RouteWatch._plan_step latches the same field). A
            # descent-stage fix is the descent phase's number.
            filed, stage = self._route_level(state)
            if (filed and stage != "DSC"
                    and not self.session.assigned_altitude_ft):
                if filed < target and alt <= filed + 300.0:
                    target = filed
                elif filed > target + 500.0:
                    self.session.cruise_altitude_ft = int(filed)
                    target = self._under_vfr_ceiling(filed, state)
            if target and not self._level_capture_done(state, target):
                # A step clearance answered level is not answered at
                # all: the bug moves and the aeroplane climbs or
                # descends to it, FLCH where the model has one. The band
                # is the deviation watch's own two hundred feet: a drift
                # the controller would call "verify altitude" on is one
                # the aeroplane corrects first.
                vs = (self.performance.climb_fpm if alt < target
                      else -self.performance.descend_fpm)
                self._apply_flight_director(
                    state, altitude=target, vs_fpm=vs,
                    heading=(self.session.assigned_heading
                             if self.session.assigned_heading is not None
                             else route_hdg),
                    speed_kt=self._speed_target(state))
            else:
                # No assigned or planned level is not an instruction to
                # find the sea: a zero on the bug is a descent to it.
                if target:
                    self.director.altitude(target)
                # Capture clears every vertical mode that was flying the
                # change: VS hold and managed level-change are mutually
                # exclusive with altitude hold, and leaving either armed
                # keeps fighting the captured level.
                self.director.level_change(False)
                self.director.vs_hold(False)
                self.director.alt_hold(True)
                self.state.ap_alt_mode = True
                self.state.ap_vs_mode = False
                self._flc_asked_at = 0.0
                if vector is not None:
                    # A vector given in level cruise is flown like one
                    # given in the climb: NAV kept on the route with a
                    # heading read back is the readback not flown.
                    self.director.heading(vector)
                    self.state.ap_hdg_mode = True
                elif route_hdg is not None and route_hdg >= 0.0:
                    # Level on the plan is where a dead course is most
                    # quietly wrong: the route's own heading -- the
                    # watchdog's fallback where NAV steers, the bearing
                    # to the active fix where it does not -- keeps the
                    # aeroplane pointed at the leg until the track
                    # comes round.
                    self.director.heading(route_hdg)
                    self.state.ap_hdg_mode = True
                safe_kt = self._safe_speed(state, self._speed_target(state))
                self._manage_throttle(state, safe_kt)
                self.director.speed(safe_kt)

        if self.state.emergency_descent or self.session.phase == Phase.DESCENT:
            self._transition(AutonomousPhase.DESCENT)
            return
        if self.session.phase == Phase.APPROACH:
            self._transition(AutonomousPhase.APPROACH)
        else:
            # Nobody is coming to say "descend" on a quiet frequency, so
            # the aeroplane starts down at its own top of descent: the
            # three-degree path the descent plans from, computed here
            # the same way. An assigned level still stands -- the
            # descent's target is that level, so a controller keeping
            # the flight high only moves where it levels, not whether
            # the phase runs.
            self._ensure_tod(state)
            distance = self._distance_to_destination_nm(state)
            if distance is not None and self.state.tod_nm > 0.0 \
                    and distance <= self.state.tod_nm:
                self._transition(AutonomousPhase.DESCENT)
                return

    def _phase_descent(self, state, now: float) -> None:
        """Descend: TOD planning, configuration, approach capture."""
        self._refresh_speeds(state)
        self._run_checklist_for_phase("descent")
        target = self.session.assigned_altitude_ft or self._descent_floor(state)
        hold = getattr(self.session, "hold", None)
        if hold is not None and not self.session.assigned_altitude_ft \
                and hold.altitude_ft:
            # "Hold over the fix, maintain": the level the hold was
            # given at is the level it is flown at, not the floor of a
            # descent the hold exists to delay.
            target = float(hold.altitude_ft)
        # The filed profile's next crossing level is a floor too: a
        # plan that files a fix at twelve thousand is not descended
        # through it, whatever pattern height says the floor is. It
        # holds while the fix is still ahead -- leveling at it does not
        # release it -- and an assigned level beats the paperwork.
        if not self.session.assigned_altitude_ft:
            filed, _stage = self._route_level(state)
            if filed and target < filed <= (state.altitude_ft or 0.0) + 300.0:
                target = filed

        # Top of descent: planned once from the distance to the field,
        # ~318 ft per NM on a three-degree path plus the height to lose.
        if not self.state.tod_nm:
            self._plan_tod(state)

        distance = self._distance_to_destination_nm(state)
        agl = (state.altitude_ft or 0.0) - self._field_elevation(state)

        # Configuration schedule, by the approach being made and the
        # speed under each notch's limit -- the book's numbers, not a
        # descent altitude. A Cessna's first notch is a pattern-height,
        # under-110 affair and its 20 and 30 are under-85; a jet's
        # slats meet it inside the terminal area, every stage on speed.
        # Early extension is drag the descent never asked for; fast
        # extension bends the tracks -- the white arc is the gate, not
        # the calendar.
        on_final = distance is not None and distance < 5.0                 and self.state.sub in ("final", "flare")
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        lim = self._limits(state)
        first_agl = (10_000.0 if self.performance.cruise_kt >= 230.0
                     else 5_000.0 if self.performance.cruise_kt >= 140.0
                     else 2_500.0)
        vfe_late = min(lim["flap_max_kt"],
                       (self.performance.approach_kt or 90.0) + 15.0)
        # A flap the climb's own test never took in is a leftover, not
        # the schedule's first stage: it comes up on the same test until
        # the extension gates below own the lever.
        shear = (self.state.windshear_since
                 and now - self.state.windshear_since < 15.0)
        if self.state.configured == "" \
                and self._flaps_out(state) \
                and ias > self._flap_up_kt() and not shear \
                and not (agl < first_agl
                         or (distance is not None and distance < 12.0)):
            self._set_flaps(state, 0.0)
        if self.state.configured == "" and ias <= lim["flap_max_kt"] \
                and (agl < first_agl
                     or (distance is not None and distance < 12.0)):
            self._set_flaps(state, 0.25)
            self.state.configured = "flaps_1"
        if (agl < 2200 or (distance is not None and distance < 6.0)) \
                and self.state.configured in ("", "flaps_1") \
                and ias <= vfe_late:
            self._set_flaps(state, 0.5)
            self.state.configured = "flaps_approach"
            if self._gear_allowed(state):
                self.director.gear(True)
            if not hasattr(self, "_spoilers_allowed") or self._spoilers_allowed(state):
                self.director.spoilers_arm(True)
        if (agl < 1500 or on_final) \
                and self.state.configured != "flaps_final" \
                and ias <= vfe_late:
            self._set_flaps(state, self.performance.landing_flaps or 1.0)
            self.state.configured = "flaps_final"
            self._run_checklist_for_phase("approach")
            self._run_checklist_for_phase("before_landing")
            if state.gear_down is not True and self._gear_allowed(state):
                self.director.gear(True)
            if not hasattr(self, "_spoilers_allowed") or self._spoilers_allowed(state):
                self.director.spoilers_arm(True)

        # Speed: assigned, else a sensible step-down -- the type's
        # descent figure above three thousand (the approach speed held
        # for the whole descent was the same Vy-for-a-leg bug as the
        # cruise: a Baron coming down at 95 kt), approach speed inside
        # it, Vapp on the final. Below ten thousand nothing fast enough
        # to matter goes over two-fifty.
        descent = max(self.performance.approach_kt,
                      0.85 * self._cruise_speed_kt(state))
        if self.performance.cruise_kt >= 200.0 \
                and 0.0 < float(getattr(state, "altitude_ft", 0.0)
                                or 0.0) < 10_000.0:
            descent = min(descent, 250.0)
        speed = self.session.assigned_speed_kt or (
            self._vapp(state) if on_final
            else (self._vapp(state)) + 20.0
            if agl < 3000 else descent)
        # The descent rate is the model's own where it declares one --
        # a clean turbofan comes down at three thousand, a piston at eight
        # hundred -- and the class figure where it does not. The sign is
        # taken as a magnitude: a negative or absurd report is a model
        # quirk, not a clearance to climb.
        descent_fpm = abs(float(getattr(state, "typical_descent_fpm", 0.0)
                                or 0.0))
        if not 100.0 <= descent_fpm <= 6000.0:
            descent_fpm = self.performance.descend_fpm
        if self.state.emergency_descent:
            descent_fpm = min(descent_fpm * 2.0, 5000.0)
            if not hasattr(self, "_spoilers_allowed") or self._spoilers_allowed(state):
                self.director.spoilers(0.5)
            if agl < 2500.0:
                # Low enough to land: the boards are stowed and the
                # approach machinery takes the rest of the way down.
                self.state.emergency_descent = False
                if not hasattr(self, "_spoilers_allowed") or self._spoilers_allowed(state):
                    self.director.spoilers(0.0)
        # A filed/cleared STAR owns the lateral path until its last leg;
        # an assigned heading still wins where ATC gave one.
        star = self._star_nav(state)
        if star is not None:
            self._fly_procedure(state, star)
        else:
            assigned_hdg = self.session.assigned_heading
            # A re-clearance to a higher level while descending is a
            # climb, whatever the phase is named: an aeroplane does not
            # descend through an assigned level that sits above it. A
            # hard level-off band is what it is not: stopping two
            # hundred and fifty feet early leaves the aeroplane parked
            # above the bug, right where the deviation watch lives, and
            # the verify-altitude calls start again. Inside the band the
            # rate is proportional to the error, so the level is
            # captured on the bug rather than at its edge -- and a
            # porpoise has nothing to swing about.
            # The continuous descent, the way the arrival is actually
            # flown: not the book rate down to the floor and a level
            # wait for the field -- a dive and a drive -- but the
            # three-degree path to the threshold, started where the
            # plan's own top of descent put it. Steep to recapture the
            # path from above, the level it has sunk to held while the
            # path drops back to it, and the plan's next crossing
            # composed into the path as "at or above" rather than
            # levelled at miles early. The cases it is not for: an
            # assigned level to capture, a hold being held, an
            # emergency descent, and no position to draw the path on.
            alt = self._flown_altitude_ft(state)
            required = target
            # The continuous-descent path is the descent's own geometry:
            # it exists from the top of descent in. Outside the segment
            # the same arithmetic is a ceiling the aeroplane can never
            # reach -- at thirty miles the three-degree line to the
            # threshold sits near ten thousand feet, and a 3,500-foot
            # cruise read against it is "below the path" for ever: the
            # descent levels or climbs into the overflight band instead
            # of coming down -- the live EDME leg, orbiting inside the
            # Salzburg departure corridor in the traffic it was meant to
            # pass beneath.
            cda = distance is not None and hold is None \
                and not self.session.assigned_altitude_ft \
                and not self.state.emergency_descent \
                and (self.state.tod_nm or 0.0) > 0.0 \
                and distance <= self.state.tod_nm + 1.5
            if not cda and not self.session.assigned_altitude_ft \
                    and not self.state.emergency_descent \
                    and distance is not None \
                    and (self.state.tod_nm or 0.0) > 0.0 \
                    and distance > self.state.tod_nm + 1.5:
                # Before the top of descent there is nothing to come
                # down for yet: the cruise level is the correct one --
                # the descent's own floor here is a thousand feet and
                # more above the cruise a short low leg actually flies,
                # and required taken from it either way is a chase: down
                # at the floor miles early, or up at it in a climb that
                # is the descent in name only -- the live Salzburg
                # corridor spiral, wound upward through the traffic it
                # was meant to pass beneath.
                cruise = float(getattr(self.session, "cruise_altitude_ft",
                                       0.0) or 0.0)
                if cruise > 0.0:
                    # Not the max: the floor is a level the descent may
                    # not go below, never the level to hold -- held as
                    # the target it is the climb-in-descent all over
                    # again whenever the floor sits above the cruise.
                    required = cruise
            if cda:
                required = max(
                    required,
                    self._field_elevation(state) + approach_flight.TCH_FT
                    + distance * approach_flight.FT_PER_NM)
                filed_level, filed_nm, _stage = self._route_level_ahead(
                    state)
                if filed_level and filed_level <= alt + 300.0:
                    required = max(
                        required,
                        filed_level + filed_nm * approach_flight.FT_PER_NM)
            err = alt - required
            if err > 250.0:
                vs = -descent_fpm
            elif err < -250.0:
                # Below the level itself is the breach; below only the
                # path's line is held level while the path comes down
                # to it, exactly as the continuous descent is meant to.
                vs = (self.performance.climb_fpm
                      if alt < target - 250.0 else 0.0)
            elif cda and required > target:
                # On the path: the rate that follows it down -- the
                # groundspeed's own three-degree figure, the way the
                # VNAV number is made -- trimmed for the error the way
                # a hand on the throttle trims the descent.
                gs = float(getattr(state, "ground_speed_kt", 0.0)
                           or 0.0) or float(
                               getattr(state, "indicated_airspeed_kt",
                                       0.0) or 0.0)
                sink = min(max(gs * approach_flight.FT_PER_NM / 60.0,
                               100.0), descent_fpm)
                vs = max(-descent_fpm, min(300.0, -sink - err * 4.0))
            else:
                vs = max(-300.0, min(300.0, -err * 4.0))
            if vs < 0.0 and alt > target + 500.0 and speed and ias > 20.0:
                # A vertical-speed descent at descent power is an energy
                # exchange. If the nose has to come up to hold the rate,
                # speed is what pays -- the live King Air bled from 136
                # to 76 kt while the bug held a shallow 1,300 fpm. A
                # crew answers that by steepening the descent, not by
                # riding the speed into the stall; the level-change/VS
                # argument underneath never even gets the chance.
                slow = speed - ias
                if slow > 8.0:
                    vs = max(-descent_fpm * 2.0,
                             vs - (slow - 8.0) * 35.0)
            if assigned_hdg is None:
                # A vector that has ended is not a heading kept for
                # ever: with nothing assigned the route is the lateral
                # plan again, the same ask the climb and the cruise
                # make.
                route_hdg = self._route_lateral(state, now)
            else:
                route_hdg = assigned_hdg
            # VS owns the axis for the whole descent, not just the
            # path's steep part: managed level-change would pitch for
            # speed at the preselect below and the path is never
            # flown -- the flicker the mode asks for is dodged by
            # giving the descent to the rate hold outright.
            self._apply_flight_director(
                state, altitude=target, vs_fpm=vs,
                heading=route_hdg,
                speed_kt=speed, prefer_vs=cda)

        # The approach's own navaid, tuned early enough that the needles
        # are alive by the time the final is flown.
        self._maybe_tune_nav(state, self._approach_recipe(state), now)

        # When the approach phase owns it, or we are close enough that the
        # approach logic should be flying.
        if self.session.phase == Phase.APPROACH or (
                distance is not None and distance < 12.0 and agl < 4000):
            self._transition(AutonomousPhase.APPROACH)
            return
        self._phase_overdue(
            "descent", now - self.state.phase_entered_at, self.DESAT_TIMEOUT,
            "The descent is taking a while; still descending")

    def _clear_flare_sink(self) -> None:
        """Discard the flare's cached pre-contact sink.

        The cached sink belongs to one flare only: a go-around, an
        aborted approach or a reset must not let the next landing learn
        from the previous one's descent rate.
        """
        self._flare_sink = 0.0
        self._flare_sink_at = 0.0

    def _learn_flare_bias(self, state, now: float) -> None:
        """Learn the flare floor bias from the actual contact sink.

        Contact-state vertical speed is the primary measurement; a fresh
        filtered pre-contact reading is the fallback for a model whose
        touchdown frame zeros the channel. Learning is only meaningful
        where the PID flare reads the bias, so non-PID flights leave the
        store untouched.
        """
        vs_contact = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        contact_sink = -vs_contact if math.isfinite(vs_contact) else 0.0
        sink_td = contact_sink if contact_sink > 0.0 else 0.0
        if sink_td <= 0.0:
            cached = float(getattr(self, "_flare_sink", 0.0) or 0.0)
            cached_at = float(getattr(self, "_flare_sink_at", 0.0) or 0.0)
            if math.isfinite(cached) and cached > 0.0 and cached_at > 0.0 \
                    and math.isfinite(now) \
                    and 0.0 <= now - cached_at <= 2.5:
                sink_td = cached
        adapt = getattr(self, "_adapt", None)
        if (getattr(self, "_use_pids", False)
                and adapt is not None
                and getattr(adapt, "enabled", True)
                and sink_td > 0.0):
            needed = max(-50.0, min(150.0, 100.0 - sink_td))
            adapt.learn("flare.bias", needed, blend=0.4)
        self._clear_flare_sink()

    def _phase_approach(self, state, now: float) -> None:
        """The approach: intercept, stabilize, land or go around."""
        self._refresh_speeds(state)
        # Any cached pre-contact sink from a previous flare is stale on
        # entering the approach again.
        self._clear_flare_sink()
        if not self.state.sub:
            self._reset_terrain_tracking()
            self._goto_sub("intercept")
        sub = self.state.sub

        if sub == "go_around":
            self._fly_go_around(state, now)
            return

        self._run_checklist_for_phase("approach")

        if self._fly_orbit(state):
            # Round the orbit the tower gave: nothing of the final is
            # flown, or judged, until the aeroplane is back on it.
            self.state.stabilized = False
            return

        if not self.state.circling:
            self._configure_final(state)
        adapter = real_adapter(self.director)
        if adapter is not None:
            with contextlib.suppress(Exception):
                adapter.on_approach(state)

        # Below ten thousand the landing light is on -- the checklist
        # may have named a switch for it, and where it did not the rule
        # still stands.
        if not getattr(state, "landing_light", False):
            self.director.landing_light(True)

        # The cleared approach, as a recipe: which navaid, which course,
        # which minima. Resolved once and kept until the field or the
        # runway changes; the radio is tuned to its navaid on the way in.
        recipe = self._approach_recipe(state)
        self._maybe_tune_nav(state, recipe, now)

        # Not yet where a final can be flown from: position for it,
        # level, before anything descends toward the runway. A circling
        # procedure is the exception: once low enough at the missed-
        # approach point the visual manoeuvre is itself the way onto the
        # landing final, and holding it behind the generic rejoin circuit
        # kept the live LECO RNAV-A high at three thousand forever.
        circle_now = recipe is not None and recipe.circling             and self._circling(state, recipe)
        # A finished circle is already on its visual final: handing it
        # back to the positioning gate threw the live LECO RNAV-A onto
        # the miles-wide rejoin circuit over the Atlantic every time,
        # though the aeroplane was three miles out and roughly aligned.
        if not circle_now and not self.state.circling                 and not getattr(self.state, "circle_done", False)                 and self._join_final(state, recipe):
            self.state.stabilized = False
            self._phase_overdue(
                "approach", now - self.state.phase_entered_at,
                self.APPROACH_TIMEOUT,
                "The approach is taking a while; still positioning")
            return

        # Once positioning lets the final's own guidance run, the phase
        # must say so. Leaving the sub-step at "intercept" disarmed every
        # stabilized-approach, terrain and over-the-runway go-around gate:
        # the live LOWI loss was flown to impact with the sub-step still
        # named for the turn-on. The label is operational state, not a
        # display string.
        if self.state.sub == "intercept":
            self._reset_terrain_tracking()
            self._goto_sub("final")
        if self.state.sub == "final":
            self._run_checklist_for_phase("before_landing")

        flown = False
        if recipe is not None and recipe.family != "visual":
            flown = self._fly_recipe(state, recipe, now)
        d = self.director
        if not flown:
            # ILS capture where the needles say it is there; otherwise fly
            # the runway heading to the threshold and let the glide path
            # be flown by reference to distance.
            has_ils = getattr(state, "nav1_has_localizer", False) and \
                getattr(state, "nav1_has_glideslope", False)
            if has_ils and self.session.ifr:
                d.approach(True)
                self.state.ap_apr_mode = True
                d.vs_hold(False)
                self.state.ap_vs_mode = False
            else:
                # Non-precision or visual: track the extended centreline
                # to the threshold like a procedure leg -- an aeroplane
                # coming in at an angle intercepts, it does not fly the
                # runway's heading parallel past the field -- and fly a
                # three-degree path down, groundspeed-scaled the way the
                # VNAV number is made.
                self._fly_visual_final(state)

        # Stabilized approach: the numbers a crew actually checks.
        self._check_stabilized(state)

        # Go-around triggers: not stabilized by minimums, sink rate or
        # speed outside limits low down, or no landing clearance when the
        # field is airborne-only.
        if self._should_go_around(state):
            self._clear_flare_sink()
            self._start_go_around(state)
            return

        # Cleared and stable enough: hand over to the landing phase for
        # the flare. In the circle or still manoeuvring for the final is
        # neither: the flare is handed the aeroplane that is on it.
        agl = state.altitude_agl_ft or 0.0
        landing_authorized = self.session.cleared_landing \
            or not self._landing_clearance_needed()
        before_landing_ready = not hasattr(self, "_checklist_ready") \
            or self._checklist_ready("before_landing")
        if landing_authorized and 0.0 < agl < 500.0 \
                and not self.state.circling \
                and before_landing_ready \
                and (self.state.stabilized or agl < 60.0):
            self._transition(AutonomousPhase.LANDING)
            self._goto_sub("flare")
            return
        if landing_authorized and 0.0 < agl < 300.0 \
                and not self.state.circling \
                and not before_landing_ready \
                and not getattr(state, "on_ground", False):
            self._start_go_around(state)
            return

        if self.session.phase == Phase.LANDING or self.session.phase == Phase.LANDED:
            # The tower marks the session LANDING when the clearance is
            # issued, miles before the flare. That radio phase is not
            # itself a handoff, and five hundred feet is not a substitute
            # for the stabilized gate above: the live Grabenstätt final
            # was handed to the flare while still a wingspan off the
            # centreline, then the landing phase quite correctly refused
            # it as unstable at fifty feet. Only the ground itself is a
            # handoff here; an airborne landing is the gate above.
            if getattr(state, "on_ground", False):
                self._transition(AutonomousPhase.LANDING)
                self._goto_sub("flare")
            return

        self._phase_overdue(
            "approach", now - self.state.phase_entered_at,
            self.APPROACH_TIMEOUT,
            "The approach is taking a while; still flying it")

    def _phase_landing(self, state, now: float) -> None:
        """Flare, touchdown, rollout, vacate."""
        self._refresh_speeds(state)
        d = self.director
        sub = self.state.sub or "flare"
        if not self.state.sub:
            self._sync_blank_sub_reset("flare")

        # The flare is short final: the landing light is on -- a crew
        # does not reach the runway with it dark.
        if not getattr(state, "landing_light", False):
            d.landing_light(True)

        # A tower go-around remains mandatory at any height above the
        # runway. The full instability gates are deliberately quiet here --
        # the flare's own speed bleed would trip them -- but an airborne
        # aeroplane still answers the controller even when it is only feet
        # above the runway, and the order must beat whatever landing sub-step
        # the phase machine happened to be in.
        if not getattr(state, "on_ground", False) \
                and self._controller_go_around():
            self._clear_flare_sink()
            self._start_go_around(state)
            return

        # A landing-runway swap after the handover cannot be flown to:
        # the aeroplane is committed to the end it aligned on, and below
        # the flare gate there is no repositioning. The tower's new
        # clearance is a go-around even when it is not called one --
        # waiting to be caught aligned on the vacated strip lands on it.
        # The live LECO 03-to-21 change arrived committed to 03's flare.
        from ...navdata.db import normalize_runway
        cleared = normalize_runway(
            getattr(self.session, "arrival_runway", "") or "")
        locked = getattr(self.state, "landing_runway", "") or ""
        if not locked:
            self.state.landing_runway = cleared
        elif cleared and cleared != locked \
                and not getattr(state, "on_ground", False):
            self._clear_flare_sink()
            self._start_go_around(state)
            return

        if sub == "flare":
            self._run_checklist_for_phase("before_landing")
            self._run_checklist_for_phase("landing")
            if not getattr(state, "on_ground", False) \
                    and hasattr(self, "_checklist_ready") \
                    and not self._checklist_ready("before_landing"):
                self._clear_flare_sink()
                self._start_go_around(state)
                return
            # A tower-phase handoff can reach this phase before the
            # approach's distance gates have finished configuring the
            # aeroplane. Airborne short final is still the final: keep
            # the gear-and-flap schedule running here instead of
            # freezing whatever configuration the approach happened
            # to have reached.
            if not getattr(state, "on_ground", False):
                self._configure_final(state)
                adapter = real_adapter(self.director)
                if adapter is not None:
                    with contextlib.suppress(Exception):
                        adapter.on_approach(state)
            if state.on_ground:
                self.state.touchdown_at = now
                # Target ~100 fpm at touchdown to align with the 100 + bias
                # flare floor rather than pulling bias toward 250 fpm. The
                # contact-state sink is authoritative; a fresh filtered
                # pre-contact reading is the fallback. Only the PID flare
                # reads this bias, so only that mode may learn it.
                self._learn_flare_bias(state, now)
                self.state.flare_at = 0.0
                self._flare_lever = None
                d.throttle_idle()
                d.throttle(0.0)
                self._last_lever = 0.0
                from .. import tailwheel
                if tailwheel.is_tailwheel(state):
                    # Conventional gear touches down tail-low and stays
                    # on the stick: back-stick pins the tailwheel and the
                    # wind correction is the taildragger's reversed
                    # aileron. Centre_controls would wipe both.
                    elev_td, ail_td = self._tailwheel_rollout_controls(
                        state, state.ground_speed_kt or 0.0)
                    d.elevator(elev_td)
                    d.aileron(ail_td)
                    d.steering(0.0)
                else:
                    d.elevator(0.0)
                    d.aileron(0.0)
                    d.center_controls()
                self._goto_sub("rollout")
                self._reset_terrain_tracking()
                return
            # Height above the runway is the flare's ruler, not height
            # above the scenery: at a field whose terrain falls away
            # under the final -- LECO's coastal strip is the one that
            # cost two landings -- the terrain channel reads fifty feet
            # while the wheels are five over the asphalt, the window
            # never opens, and the aeroplane floats the length of the
            # runway at approach power with the autopilot still flying.
            terrain_agl = state.altitude_agl_ft or 0.0
            runway_elev = None
            try:
                from ..final import threshold_elevation_ft
                airport = self.session.destination or self.session.departure
                runway = self.session.arrival_runway or ""
                if airport is not None and runway:
                    raw_elev = threshold_elevation_ft(
                        self.navdb, getattr(airport, "ident", ""), runway)
                    if raw_elev is not None:
                        runway_elev = float(raw_elev)
            except Exception:
                runway_elev = None
            field = runway_elev
            if field is None:
                airport = self.session.destination or self.session.departure
                if (airport is not None
                        and getattr(airport, "elev_ft", None) is not None):
                    field = float(self._field_elevation(state))
            unavailable = getattr(state, "unavailable", ()) or ()
            alt_ft = getattr(state, "altitude_ft", None)
            if (field is not None and alt_ft is not None
                    and "altitude_ft" not in unavailable
                    and (alt_ft != 0.0 or terrain_agl <= 0.0 or field < 0.0)):
                agl = max(0.0, float(alt_ft) - field)
            else:
                agl = terrain_agl
            # Below the flare window: the autopilot's job is done -- the
            # FO flies the flare by hand, like a pilot does. A model that
            # publishes no AGL reads 0 at every height and must not be
            # flared at altitude.
            if (0.0 < agl < 60.0) or bool(self.state.flare_at):
                if not self.state.flare_at:
                    self.state.flare_at = now
                    self._flare_lever = None
                    self._clear_flare_sink()
                # Positive disengagement is verified, not fired and
                # forgotten: the POH warns that overpowering an engaged
                # autopilot's pitch axis for more than a few seconds has
                # its autotrim winding the stabiliser against the pilot,
                # and the flare is flown on the elevator. The live LECO
                # final ended there -- the aircraft's own AP still
                # engaged, trimming through sixty per cent of the
                # stabiliser range against the flare's pull. Ask again
                # every pass until the sim's own flag says the axis is
                # the pilot's, the same contract the engage side keeps.
                if getattr(state, "autopilot", False) or self.state.ap_master:
                    d.approach(False)
                    d.autopilot(False)
                    if not getattr(state, "autopilot", False):
                        self.state.ap_master = False
                # The flare is a decelerating manoeuvre flown at idle:
                # power held in through it is the energy the balloon
                # zoomed away with -- half a lever at fifty feet is an
                # aeroplane that does not need to descend, floating and
                # rotating instead of settling. The ramp reaches idle
                # by thirty feet whatever the type, and below that the
                # speed decay is the flare doing its work, not an
                # emergency to be answered with the lever.
                # The speed scales the whole geometry: the sink a
                # three-degree final carries is the groundspeed's own,
                # so the turboprop at a hundred knots arrives over the
                # fence with twice the piston trainer's energy to
                # arrest, and the same twenty-foot roundout the trainer
                # floats is half the distance the heavier airframe
                # needs. Everything height-shaped below -- where the
                # power reaches idle, where the sink ceiling crosses
                # the path's own figure, where the rotation begins --
                # is measured against the approach speed, not the
                # trainer's sixty-five.
                vapp = float(self._vapp(state) or 0.0)
                ias = float(getattr(state, "indicated_airspeed_kt", 0.0)
                            or 0.0)
                v_scale = max(0.9, min(1.8, (vapp or 65.0) / 65.0))
                idle_ft = max(12.0, 25.0 / v_scale)
                if agl <= idle_ft:
                    lever = 0.0
                else:
                    held = getattr(self, "_flare_lever", None)
                    if held is None:
                        held = self._flare_lever = min(
                            0.6, self._last_lever or 0.0)
                    lever = held * max(0.0, (agl - idle_ft) / 35.0)
                if (vapp and ias and ias < vapp - 7.0
                        and agl > 45.0):
                    # Power answers the deficit, but only well above the
                    # runway: below forty-five feet the deceleration is
                    # the flare itself, and power added there is the
                    # zoom's energy.
                    lever = max(lever, min(0.9,
                                           0.30 + (vapp - ias) * 0.05))
                if lever <= 0.0:
                    d.throttle_idle()
                d.throttle(lever)
                self._last_lever = lever
                vs_now = float(state.vertical_speed_fpm or 0.0)
                # Signed sink: positive when descending, negative when ballooning!
                sink = -vs_now
                if self._use_pids and math.isfinite(sink):
                    # Filter the positive sink for the immediate
                    # pre-contact fallback. A balloon (negative sink)
                    # drives it toward zero rather than leaving an older
                    # deeper reading cached.
                    raw_sink = max(0.0, sink)
                    previous_sink = float(
                        getattr(self, "_flare_sink", 0.0) or 0.0)
                    if previous_sink <= 0.0:
                        self._flare_sink = raw_sink
                    else:
                        self._flare_sink = previous_sink \
                            + 0.35 * (raw_sink - previous_sink)
                    self._flare_sink_at = now
                if self._use_pids:
                    adapt = getattr(self, "_adapt", None)
                    bias = adapt.value("flare.bias", 0.0) \
                        if adapt is not None else 0.0
                    floor = max(50.0, min(200.0, 100.0 + bias))
                    # The height-scaled sink is a CEILING, never a target.
                    # And ten seconds is no time for an integrator: the
                    # pull is proportional to the excess sink alone. The
                    # integrator this replaces kept winding nose-up after
                    # the sink was already inside the ceiling, and the
                    # balloon off forty feet that wound stalled the
                    # aeroplane onto the runway.
                    # The ceiling slope is speed-scaled with the cap:
                    # at the trainer's sixty-five knots the path's own
                    # sink crosses the ceiling near twenty feet, which
                    # is the roundout the airframe affords; at a
                    # hundred the crossing is forty -- the heavier
                    # flare begins where its inertia needs it to, and
                    # the pull arrives while there is still height to
                    # spend. The live C90 evidence of the unscaled
                    # shape: ceiling tightening through a sink the path
                    # itself was still feeding, the pull late by the
                    # whole roundout, impact at nine feet.
                    cap = 450.0 * v_scale
                    want = max(floor, min(cap, agl * 8.0 * v_scale))
                    excess = max(0.0, sink - want)
                    # The flare is an attitude, not a sink rate: the
                    # pilot flies the nose to the flare attitude and the
                    # sink is whatever energy and attitude make of it.
                    # Sink-reactive control is what it has been all
                    # series -- late by the shape of the thing, strong
                    # enough to zoom when it finally arrives, and the
                    # push-down after the zoom is the plunge that ends
                    # it. The attitude schedule is the rotation: a
                    # degree at forty-five feet rising to six over the
                    # numbers, the nose never driven past it, so there
                    # is nothing to zoom with. Excess sink still adds
                    # pull; nothing ever pushes down.
                    pitch_now = float(getattr(state, "pitch_deg", 0.0)
                                      or 0.0)
                    # The rotation starts where the roundout does:
                    # forty-five feet at the trainer's speed, scaled up
                    # with the approach's, so the heavier airframe's
                    # nose is already travelling when the sink ceiling
                    # begins to bite.
                    rotate_ft = min(60.0, 45.0 * v_scale)
                    if self._is_tailwheel_aircraft(state):
                        static_tail = self._tailwheel_static_deg(state)
                        target_pitch = static_tail + max(
                            0.0, min(2.0, (rotate_ft - agl) * 0.08))
                    else:
                        target_cap = self._FLARE_TARGET_PITCH_DEG.get(
                            getattr(self, "_aircraft_class", "") or "",
                            self._FLARE_TARGET_PITCH_DEG_DEFAULT)
                        target_pitch = max(0.5, min(target_cap,
                                                    0.5 + (rotate_ft - agl) * 0.1))
                    att = (target_pitch - pitch_now) * 0.012
                    pull = max(-0.05, min(0.40, att + excess / 1200.0))
                    if now - getattr(self, "_flare_trace_at", 0.0) >= 1.0:
                        self._flare_trace_at = now
                        log.info(
                            "flare trace: agl %.0f want %.0f sink %.0f "
                            "excess %.0f pull %+.3f lever %.2f ias %.0f "
                            "pitch %.1f tgt %.1f",
                            agl, want, sink, excess, pull, lever,
                            ias or 0.0, pitch_now, target_pitch)
                else:
                    if vs_now > 20.0:
                        pull = max(-0.15, -vs_now / 1500.0)
                    else:
                        pull = 0.05 + max(0.0, min((sink - 150.0) / 1800.0, 0.45))
                # Over-pitched is over-flared whatever the sink says:
                # delta-wing supersonics need ~11-14 deg, taildraggers their
                # three-point attitude, and every other type its own class
                # limit so the nose comes down before ballooning.
                pitch_now = float(getattr(state, "pitch_deg", 0.0) or 0.0)
                tcode = str(getattr(state, "type_code", "") or "").upper()
                if self._is_tailwheel_aircraft(state):
                    # The taildragger flares to its tail-down attitude:
                    # the tricycle 8-degree cap sits below its static
                    # three-point attitude and would command a nose-down
                    # push at touchdown.
                    max_flare_deg = max(12.0,
                                        self._tailwheel_static_deg(state) + 3.0)
                elif tcode in (
                    "CONC", "B2707", "MIRA", "MRF1", "VULC", "JS35", "JS37", "XB1", "OVRT", "DKST",
                ):
                    max_flare_deg = 12.0
                else:
                    # Type-specific hard cap: a light piston should not be
                    # driven to the airliner's attitude, and an airliner
                    # needs more nose-up than a trainer to arrest its sink
                    # without floating. Falls back to the tricycle default.
                    max_flare_deg = self._FLARE_MAX_PITCH_DEG.get(
                        getattr(self, "_aircraft_class", "") or "",
                        self._FLARE_MAX_PITCH_DEG_DEFAULT)
                if pitch_now > max_flare_deg:
                    pull = min(pull, -0.05 - (pitch_now - max_flare_deg) * 0.02)
                d.elevator(self._g_pull_cap(state, pull))
                # Still aligned with the runway: the de-crab kick of
                # rudder, and the wing held a touch into the wind so the
                # alignment does not buy a drift across the centreline.
                if self.state.runway_heading > 0:
                    # The de-crab kick runs the same rate servo the
                    # ground steering does -- a few degrees a second of
                    # yaw answered against the authority this model has
                    # shown, not a bare proportional pedal.
                    # The crab is kept until the power comes off and
                    # kicked out below it: squared up at sixty feet the
                    # aeroplane drifts downwind for the whole flare.
                    want = self._centreline_heading(state, 3.0)
                    if agl > idle_ft:
                        want = self._into_wind(state, want)
                    else:
                        # The de-crab is a blend, not a squaring: the
                        # wing-down of the real manoeuvre is what a full
                        # squaring is bought with, and where the slip
                        # cannot be flown the whole wind falls on the
                        # drift for the length of the float -- the live
                        # crosswind flare was blown twenty metres off
                        # the centreline in its last ten seconds. Four
                        # parts of the crab stay in: the side-load the
                        # gear is built for, against the runway the
                        # landing is no longer on.
                        crab_held = getattr(self, "_crab_deg", 0.0)
                        want = (want + crab_held * 0.8) % 360.0
                    d.rudder(self._ground_directional(
                        state, want,
                        state.ground_speed_kt
                        or (state.indicated_airspeed_kt or 0.0),
                        rate_cap=4.0,
                        allow_learn=False))
                # The into-wind wing from the crab the approach is
                # wearing: nose-left-of-track is the wind from the left,
                # which names the bank's side without trusting the sim's
                # body-axis sign convention. A model that gave no drift
                # to read falls back to the reported component.
                crab = getattr(self, "_crab_deg", 0.0)
                if abs(crab) > 0.5:
                    bias = crab * 0.03
                else:
                    xwind = float(getattr(state, "aircraft_wind_x_kt", 0.0)
                                  or 0.0)
                    bias = -xwind * 0.02
                d.aileron(max(-0.15, min(0.15, bias)))
                # Touchdown must come; a flare that floats is a go-around.
                if now - self.state.flare_at > 15.0 and agl > 10.0:
                    self._clear_flare_sink()
                    self._start_go_around(state)
                    return
            else:
                # On the glide: on speed, configured. The autothrottle
                # holds Vapp where the model has one; where it does not
                # the lever keeps enough power to carry the glide to the
                # flare height -- a closed throttle at four hundred feet
                # is a landing short, not a flare.
                # The guidance that brought it here keeps flying it:
                # the heading and the sink are still steered to the
                # centreline and the path, and the lever still answers
                # the speed -- bugs frozen at five hundred feet drift
                # off the runway on the first gust.
                self._fly_short_final(state, now)
                # The stabilized call is the approach phase's job, but
                # a landing handed over on the tower's own phase word
                # skipped that phase's assessment -- without it running
                # here the flag can never set and every final is a
                # forced go-around at two hundred feet.
                self._check_stabilized(state)
                if self._should_go_around(state):
                    self._clear_flare_sink()
                    self._start_go_around(state)
                    return
            return

        if sub == "rollout":
            # Down: spoilers if armed, brakes on, steer to the exit or the
            # taxi path, slow to taxi speed. The aeroplane is on the
            # ground now -- the flight is over, and an autopilot left in
            # speed hold on the ground is what runs the levers to the
            # stops while parked.
            if self.state.ap_master or self.state.ap_speed_mode \
                    or self.state.ap_apr_mode or self.state.ap_vs_mode:
                d.autopilot(False)
                d.airspeed_hold(False)
                d.approach(False)
                d.localizer(False)
                d.nav(False)
                d.vs_hold(False)
                if self._ap_mode == "managed":
                    d.level_change(False)
                self.state.ap_master = False
                self.state.ap_speed_mode = False
                self.state.ap_apr_mode = False
                self.state.ap_vs_mode = False
                self.state.ap_alt_mode = False
                self.state.ap_hdg_mode = False
                self.state.ap_nav_mode = False
            on_water = (self._on_water(state) if hasattr(self, "_on_water")
                        else int(getattr(state, "surface_type", -1) or -1) == 2)
            if not on_water and (not hasattr(self, "_spoilers_allowed") or self._spoilers_allowed(state)):
                d.spoilers(1.0)
            if on_water and getattr(state, "on_ground", False):
                d.water_rudder(True, current_down=getattr(state, "water_rudder_down", None))
            # The flaps stay where the landing put them until the
            # taxi-in: a retraction during the rollout is an after-
            # landing item, not something done at a hundred knots.
            gs = state.ground_speed_kt or 0.0
            from .. import tailwheel
            tail = tailwheel.is_tailwheel(state)
            castor = tailwheel.is_castoring(state)
            # Keep it on the centreline until slow. The rudder does the
            # holding at rollout pace while the nosewheel's share fades
            # out under it -- thrown in whole at rollout speed it is the
            # swerve a landing is lost to, not saved by. The pedal is
            # computed before the brakes are pressed: on a taildragger
            # the same demand steers the inside brake, so it has to
            # exist first.
            rudder_pre = 0.0
            add_left = add_right = 0.0
            if self.state.runway_heading > 0:
                rudder = self._ground_directional(
                    state, self._centreline_heading(state, 6.0), gs,
                    rate_cap=4.0)
                rudder_pre = rudder * self._pedal_dir()
                d.rudder(rudder)
                steer_cmd, add_left, add_right = self._directional_actuation(
                    state, rudder_pre, gs, steer_demand=rudder)
                if steer_cmd is not None:
                    d.steering(steer_cmd)
            # The yoke into the wind the other way round: a touch at
            # rollout speed growing to full as the aeroplane slows and
            # the rudder's authority fades with it -- and gusts move it
            # for real, not on a schedule. A taildragger stays tail-down
            # on the stick for the whole rollout, however fast it lands.
            if tail:
                elev_tw, ail_tw = self._tailwheel_rollout_controls(state, gs)
                d.elevator(elev_tw)
                d.aileron(ail_tw)
            else:
                d.aileron(self._roll_aileron(state, gs, takeoff=False))
                if on_water and gs < 40.0:
                    # Seaplanes keep the bow up once decelerating off
                    # the step.
                    d.elevator(0.5)
            lahso_m = self._lahso_stop_distance_m(state)
            lahso_stop = lahso_m is not None
            # v^2/(2a) at a conservative 3 m/s^2, plus the control
            # latency the rollout itself has -- stretched on wet/icy
            # pavement by the surface grip factor. The same energy answer
            # protects both a LAHSO point and the end of the pavement:
            # taxi speed is only safe while the runway left is.
            stopping_m = self._stopping_distance_m(state, gs)
            remaining_m = self._rollout_runway_remaining_m(state)
            end_stop = bool(remaining_m is not None and gs > 1.0
                            and 0.0 < remaining_m <= stopping_m)
            if lahso_stop or end_stop or gs > self._expedite_kt(
                    state, self.performance.taxi_kt) + 5.0:
                # Reverse out to sixty knots where a fast aeroplane has
                # it -- then the wheel brakes, graduated with speed the
                # way the autobrake detents a crew actually selects are.
                # An "expedite" on the rollout raises the figure it
                # brakes to, so the exit is taken briskly rather than
                # the strip walked down at the book's taxi speed.
                d.parking_brake(False)
                caps = capabilities(state.source)
                if self._can_reverse_thrust(state):
                    self._manage_reverse_thrust(
                        state, gs, caps, allow_adapter=True)
                # Reverse does the work above sixty; the wheel brakes
                # are eased while it is in and do the stopping as it
                # comes out -- graduated with speed the way the
                # autobrake detents a crew actually selects are.
                brake = 0.4 if gs > 60.0 else 0.7 if gs > 30.0 else 1.0
                if lahso_stop:
                    # Inside the hold's energy figure the hold is made with
                    # full braking; further out the normal rollout braking
                    # continues toward it.
                    if lahso_m <= stopping_m:
                        brake = 1.0
                    elif lahso_m < 140.0:
                        brake = max(brake, 0.7)
                if end_stop:
                    brake = 1.0
                grip = self._brake_grip_scale(state)
                brake = min(1.0, brake * grip)
                if not on_water:
                    if not tail and not castor:
                        d.brakes(brake)
                    elif tail or add_left > 0.0 or add_right > 0.0:
                        # Full pedal on a taildragger at thirty knots is
                        # the ground loop's invitation: the cap keeps the
                        # tail down. On either castoring gear the inside
                        # wheel takes the steering the fading rudder --
                        # and a wheel that never steered -- cannot. The
                        # split preserves the difference even when the
                        # base pedal saturates at the stop.
                        if tail:
                            brake = min(brake, 0.45 * grip)
                        left_brake, right_brake = tailwheel.split_brakes(
                            brake, add_left, add_right)
                        d.brakes_split(left_brake, right_brake)
                    else:
                        # Castor gear steered directly by its tiller
                        # override (X-Plane) needs no brake differential.
                        d.brakes(brake)
            else:
                # Slow enough: brakes off, the boards stowed and
                # disarmed -- a crew does not taxi to the stand with
                # the spoilers out -- taxi in.
                if not on_water:
                    d.brakes(0.0)
                if self.state.reversers_out:
                    adapter = real_adapter(d)
                    ok = False
                    if adapter is not None and hasattr(adapter, "on_rollout"):
                        try:
                            ok = bool(adapter.on_rollout(state, reverse_on=False))
                        except Exception:
                            ok = False
                    if not ok:
                        ok = bool(d.send(b"THROTTLE_REVERSE_THRUST_TOGGLE", 0))
                    if ok:
                        self.state.reversers_out = False
                d.spoilers(0.0)
                d.spoilers_arm(False)
                off = self._centreline_offset_m(state)
                clear_m = self._clear_of_runway_m() if hasattr(self, "_clear_of_runway_m") else 45.0
                if not self.state.vacated and (off is None or abs(off) > clear_m):
                    self.state.vacated = True
                    # Clear of the runway: strobes and the landing light
                    # come off -- the after-landing flow a crew runs on
                    # the way out. Still on the pavement at taxi speed
                    # is a backtrack, not a vacating, so none of it is
                    # done until the centreline has been left.
                    d.strobes(False)
                    d.landing_light(False)
                    self._run_checklist_for_phase("after_landing")
                self._transition(AutonomousPhase.TAXI_IN)
                self._goto_sub("taxi")
                return
            return

