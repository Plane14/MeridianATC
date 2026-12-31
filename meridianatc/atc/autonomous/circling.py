from __future__ import annotations

import math

from ._shared import (
    AutonomousPhase,
    approach_flight,
    auto_nav,
    capabilities,
    contextlib,
    log,
    time,
)


class CirclingMixin:
    # -- circling -----------------------------------------------------------

    def _circling(self, state, recipe) -> bool:
        """Whether the aeroplane is in the circle, entering it once.

        The published approach is done when the aeroplane is at or below
        its minima or has passed the threshold; from there the pattern to
        the landing runway takes over -- unless it is already lined up on
        that runway's final, which the ordinary approach sees home.
        """
        if getattr(self.state, "circle_done", False) \
                and not self.state.circling:
            # A completed visual manoeuvre is not re-entered merely because
            # the aeroplane is still low near the MAP. Doing so flipped LECO
            # RNAV-A between the circling MDA and the runway altitude every
            # few seconds, and the autopilot porpoised violently between
            # those two preselects.
            return False
        if self.state.circling:
            if self._on_landing_final(state, recipe):
                # The circle has done its job once the landing runway's
                # final is genuinely joined. Leaving ``circling`` latched
                # here made the next tick fall back onto the published
                # offset procedure it had just left; clearing it without
                # marking completion did the same. The landing final is
                # now the runway's own.
                log.info("circle exit: joining the landing final")
                self.state.circling = False
                self.state.circle_done = True
                self.state.circle_path = []
                self.state.circle_index = 0
                return False
            now = time.monotonic()
            if now - float(getattr(self, "_exit_trace_at", 0.0)
                           or 0.0) >= 5.0:
                self._exit_trace_at = now
                try:
                    raw_track = getattr(state, "track_true", None)
                    track = raw_track if raw_track is not None else (state.heading_true or 0.0)
                    err = abs((recipe.final_course - track + 540.0)
                              % 360.0 - 180.0)
                    dist = state.distance_to(recipe.threshold_lat,
                                             recipe.threshold_lon) \
                        if getattr(state, "has_position", False) else 99.0
                    where = auto_nav.align(
                        state.latitude, state.longitude,
                        recipe.threshold_lat, recipe.threshold_lon,
                        recipe.final_course)
                    off = abs(where["offset_m"])
                except Exception:
                    err = dist = off = -1.0
                log.info(
                    "circle exit trace: err %.0f dist %.2f off %.0f "
                    "bank %.0f idx %d/%d crs %.0f",
                    err, dist, off,
                    abs(float(getattr(state, "bank_deg", 0.0) or 0.0)),
                    self.state.circle_index,
                    len(self.state.circle_path), recipe.final_course)
            return True
        agl = state.altitude_agl_ft or 0.0
        distance = state.distance_to(recipe.threshold_lat,
                                     recipe.threshold_lon) \
            if getattr(state, "has_position", False) else None
        # The floor is the circling MDA: below the approach's own minima
        # is already too low to be circling at. An offset final's version
        # of "there" is the missed-approach point itself -- the charted
        # final ends off the runway's axis, which is where the visual
        # manoeuvre (the VPT where one is published) begins.
        floor = recipe.circle_minima_ft or recipe.minima_ft or 200.0
        at_map = getattr(recipe, "offset_final", False) \
            and getattr(recipe, "map_lat", 0.0) \
            and getattr(state, "has_position", False) \
            and state.distance_to(recipe.map_lat, recipe.map_lon) < 1.2
        # Low only counts close in: over the flat sea west of
        # LECO the AGL read the circling MDA four miles offshore
        # and the visual manoeuvre began over open water, miles
        # from the runway it was meant to circle.
        near = distance is not None and distance < 3.0
        entered = (agl <= floor + 100.0 and near) \
            or (distance is not None and distance < 1.5) or at_map
        if not entered or getattr(self.state, "circle_done", False):
            return False
        # A go-around past the same field is not a new approach: the
        # climb-out crosses low near the runway and the entry test
        # re-latched the circle in the middle of the missed approach,
        # fighting the published climb all the way out to sea.
        last_ga = float(getattr(self.state, "go_around_started_at", 0.0)
                        or 0.0)
        if last_ga and time.monotonic() - last_ga < 180.0:
            return False
        path = approach_flight.circle_legs(recipe, self.navdb, state)
        if not path:
            return False
        self.state.circling = True
        self.state.circle_path = path
        self.state.circle_index = 0
        # The rectangle is built in the landing runway's frame no matter
        # where the aeroplane actually reaches the manoeuvre: arriving on
        # the RNAV-A final at LECO it is already abeam the base leg, and
        # starting at vertex zero sends it five miles upwind past the
        # field and all the way back -- a fifteen-mile circle nobody
        # would fly. Pick the manoeuvre up where the aeroplane is: the
        # first target is the latest vertex still ahead of the nose,
        # never the point beyond the threshold itself.
        if getattr(state, "has_position", False) and len(path) > 2:
            raw_track = getattr(state, "track_true", None)
            track = raw_track if raw_track is not None else (getattr(state, "heading_true", 0.0) or 0.0)
            best = 0
            for i in range(1, len(path) - 1):
                bearing = auto_nav.bearing_deg(
                    state.latitude, state.longitude, *path[i])
                off = abs((bearing - track + 540.0) % 360.0 - 180.0)
                if off <= 120.0:
                    best = i
            if best > 0:
                self.state.circle_index = best - 1
                log.info("circle joined at vertex %d/%d",
                         best, len(path) - 1)
        log.info("circle path from %.5f,%.5f: %s", state.latitude,
                 state.longitude,
                 " ".join(f"{la:.4f},{lo:.4f}" for la, lo in path))
        # Below this the go-around triggers are the circling minima's.
        self.state.minima_ft = recipe.circle_minima_ft or recipe.minima_ft
        self._emit("info", "Circling to land",
                   "autonomous.circling")
        return True

    def _on_landing_final(self, state, recipe) -> bool:
        """On the landing runway's final, close enough to land.

        The recipe's own course, not ``state.runway_heading``: for a
        circle that heading can still be the approach runway's.
        """
        if recipe.final_course <= 0 \
                or not getattr(state, "has_position", False):
            return False
        raw_track = getattr(state, "track_true", None)
        track = raw_track if raw_track is not None else (state.heading_true or 0.0)
        err = abs((recipe.final_course - track + 540.0)
                  % 360.0 - 180.0)
        distance = state.distance_to(recipe.threshold_lat,
                                     recipe.threshold_lon)
        # Aligned in track is not on final: the live LECO circle exited
        # the moment it was entered because the aeroplane happened to
        # point within twenty degrees of the runway course miles off the
        # centreline, and the alignment turn then finished at two hundred
        # feet -- a genuinely unstable approach. The circle has only done
        # its job when the centreline itself is under the aeroplane.
        offset_m = 9999.0
        try:
            where = auto_nav.align(
                state.latitude, state.longitude, recipe.threshold_lat,
                recipe.threshold_lon, recipe.final_course)
            offset_m = abs(where["offset_m"])
        except Exception:
            offset_m = 9999.0
        # Only the end of the pattern counts: the base leg crosses the
        # extended centreline with the aeroplane still turning, and the
        # live LECO circle kept "finishing" there -- a bare centreline
        # crossing is not being on final. Wait for the last leg, roughly
        # wings level, before the visual final may take over.
        bank = abs(float(getattr(state, "bank_deg", 0.0) or 0.0))
        # The final-intercept vertex counts as reached when it is passed
        # abeam, so the aeroplane often never crosses the centreline at
        # the vertex itself; insisting on the last-leg index carried the
        # live LECO circle, still level at the MDA, over the threshold.
        # Whenever the centreline itself is genuinely under the aeroplane
        # the circle has done its job, whichever leg that happens on.
        legs = len(self.state.circle_path)
        on_final_leg = not legs or self.state.circle_index >= legs - 2
        # The track-error gate is wide on purpose: the visual final
        # corrects its own centreline intercept (capped at thirty
        # degrees), so the circle's job is done once the aeroplane is on
        # the final leg inside the corridor -- the descent off the MDA
        # needs every mile of that leg. The tight twenty-degree gate kept
        # the live LECO circle latched for the entire final leg:
        # intercepting thirty degrees off the course, the track never
        # came within twenty until the centreline itself was reached --
        # over the threshold, far too low and far too late to descend.
        # The offset gate is wide on purpose too: the circle's own
        # steering intercepts at thirty degrees, so the aeroplane rolls
        # out beside the centreline and converges through the whole final
        # leg -- the tight six-hundred-metre gate only passed abeam the
        # threshold, where the descent could no longer be flown. The
        # visual final intercepts onto the line by itself; what the
        # circle must guarantee is the leg, wings level, and the runway
        # ahead -- not the line itself already underneath.
        return err < 45.0 and distance < 4.0 and offset_m < 1500.0             and bank < 15.0 and on_final_leg

    def _fly_circle(self, state, recipe) -> bool:
        """The circling pattern: hold the circling MDA, fly the rectangle
        to the landing runway's final."""
        if not self.state.circle_path:
            path = approach_flight.circle_legs(recipe, self.navdb, state)
            if not path:
                self.state.circling = False
                self.state.circle_path = []
                self.state.circle_index = 0
                return False
            self.state.circle_path = path
            self.state.circle_index = 0
        d = self.director
        # Whatever was tracking the approach runway's needles is done with
        # them: the pattern is flown on the heading bug.
        d.localizer(False)
        if self.state.ap_apr_mode:
            d.approach(False)
            self.state.ap_apr_mode = False
        # Direct vertex pursuit, not lookahead-along-path: a visual
        # circuit's legs fold back across the same mile or two of sky,
        # where steering at a point further along the polyline chases
        # later legs and orbits -- the live LECO circle swung miles out
        # over the Atlantic doing exactly that. The vertex of the leg
        # being flown is the honest target; a vertex is sequenced when
        # it is reached or passed abeam, never merely because some later
        # point is geometrically closer.
        path = self.state.circle_path
        idx = min(self.state.circle_index, len(path) - 1)
        heading = None
        if idx < len(path) - 1:
            target_pt = path[idx + 1]
            dist = auto_nav.haversine_nm(
                state.latitude, state.longitude, *target_pt)                 if getattr(state, "has_position", False) else 99.0
            raw_track = getattr(state, "track_true", None)
            track = raw_track if raw_track is not None else (getattr(state, "heading_true", 0.0) or 0.0)
            now = time.monotonic()
            if idx != getattr(self, "_circle_seg", None):
                self._circle_seg = idx
                self._circle_seg_at = now
            leg_seconds = now - float(getattr(self, "_circle_seg_at", 0.0)
                                      or 0.0)
            # The pattern folds back over the field, so a position near
            # the airport is geometrically close to several vertices at
            # once: the live LECO circle cascaded 2->3->4 in three
            # seconds without flying a single leg. A vertex may only be
            # sequenced after the leg to it was actually flown.
            if leg_seconds > 15.0 and dist < 0.4:
                idx += 1
            elif leg_seconds > 15.0 and dist < 1.5:
                bearing = auto_nav.bearing_deg(
                    state.latitude, state.longitude, *target_pt)
                off = abs((bearing - track + 540.0) % 360.0 - 180.0)
                if off > 100.0:
                    idx += 1
            # A point inside the turn circle is never reached: time on
            # the vertex is the test, and a full pattern leg is under two
            # minutes at circling speed.
            if idx != getattr(self, "_circle_seg", None):
                self._circle_seg = idx
                self._circle_seg_at = now
            elif now - float(getattr(self, "_circle_seg_at", 0.0)
                             or 0.0) > 110.0:
                idx += 1
                self._circle_seg = idx
                self._circle_seg_at = now
                log.info("circle vertex orbited, sequenced to %d", idx)
            idx = min(idx, len(path) - 1)
            if idx != self.state.circle_index:
                log.info("circle vertex %d/%d", idx, len(path) - 1)
            self.state.circle_index = idx
        if idx < len(path) - 1:
            if idx >= len(path) - 2 and getattr(state, "has_position", False):
                # The last leg is the final itself: track the centreline
                # the way the visual final does, not the point beyond
                # the threshold -- pure pursuit of that point only joins
                # the line past the runway, far too low and far too late.
                try:
                    where = auto_nav.align(
                        state.latitude, state.longitude,
                        recipe.threshold_lat, recipe.threshold_lon,
                        recipe.final_course)
                    corr = math.degrees(
                        math.atan2(where["offset_m"], 750.0))
                    corr = max(-30.0, min(30.0, corr))
                    heading = (recipe.final_course - corr) % 360.0
                except Exception:
                    heading = auto_nav.bearing_deg(
                        state.latitude, state.longitude, *path[idx + 1])
            else:
                heading = auto_nav.bearing_deg(
                    state.latitude, state.longitude, *path[idx + 1])
        else:
            # Past the last vertex there is nothing left to pursue --
            # the point beyond the threshold is inside the turn circle.
            # The final course is the leg; the landing-final gate takes
            # the aeroplane out of the circle from here.
            heading = recipe.final_course
        now = time.monotonic()
        if now - float(getattr(self, "_circle_trace_at", 0.0)
                       or 0.0) >= 5.0:
            self._circle_trace_at = now
            log.info("circle trace: idx %d/%d hdg %.0f pos %.4f,%.4f",
                     idx, len(path) - 1, heading or 0.0,
                     state.latitude, state.longitude)
        minima = recipe.field_elev_ft + \
            (recipe.circle_minima_ft or recipe.minima_ft)
        target = minima
        alt = state.altitude_ft or 0.0
        # The final leg is the descent, not more minima: a crew with the
        # runway in sight leaves the MDA on the final segment, and the
        # geometry demands it -- the minima are six hundred feet over
        # the field where the three-degree path two miles out wants
        # four hundred, and holding the floor to the exit is how the
        # King Air arrived over the threshold ninety feet up with the
        # runway already behind it.
        on_final_leg = idx >= len(path) - 2
        if on_final_leg and getattr(state, "has_position", False):
            try:
                dist_nm = state.distance_to(recipe.threshold_lat,
                                            recipe.threshold_lon)
                path_alt = recipe.field_elev_ft + 50.0 \
                    + dist_nm * 6076.0 * math.tan(math.radians(3.0))
                if path_alt < target:
                    target = path_alt
            except Exception:
                pass
        # Proportional correction, not a bang-bang +/-500 step: the step
        # porpoised the live LECO circle between +300 and -600 fpm as
        # the bug flipped sides of the target every few seconds.
        # Five hundred a minute is the rate of a pattern flown right.
        # A pattern joined high is a different problem with a pilot's
        # own answer: the descent is pressed the way a high join is
        # actually flown, inside what a light aeroplane still turns
        # comfortably -- the live LECO circle joined two thousand feet
        # over the path and five hundred a minute was never going to
        # buy it back inside two miles of final.
        floor_rate = -500.0
        if target - alt < -400.0:
            floor_rate = -800.0
        vs = max(floor_rate, min(500.0, (target - alt) * 2.5))
        if abs(target - alt) <= 40.0:
            vs = 0.0
        # The minima are a hard floor, not a reference: joined descending
        # through them, the gentle correction sagged hundreds of feet
        # underneath before it ever arrested -- the fast-forward circle
        # crossed the MDA at minus five hundred and flew the manoeuvre
        # below it. At the floor the descent stops. The floor belongs to
        # the minima alone: where the final leg's path has taken over,
        # the descent through the minima is the whole point.
        if not on_final_leg and alt <= minima + 20.0:
            vs = max(vs, 0.0)
        self._configure_circle(state, recipe)
        # The envelope's planning sink is the five hundred a pattern
        # flown right is flown at; the pressed descent is the pilot's
        # answer to a join the profile already lost, and it must reach
        # the autopilot -- the director's clamp was trimming it back to
        # five hundred the pass after it fired, which is exactly the
        # pulse-then-relax the live LECO circle showed.
        self._apply_flight_director(
            state, altitude=int(target), vs_fpm=vs,
            heading=self._magnetic(heading, state),
            speed_kt=(self._vapp(state))
            + 5.0,
            max_sink_fpm=abs(floor_rate))
        return True

    def _configure_circle(self, state, recipe) -> None:
        """Configure the aeroplane for the visual manoeuvre.

        The circle is still an approach, not a clean-orbit at manoeuvring
        speed: gear and approach flap are due while it is flown, landing
        flap as the final is reached. Leaving this to the straight-in
        final kept the live King Air clean through the whole RNAV-A
        circle, raised its stall floor toward 130 kt, and forced the
        high-power/fast pattern that could never stabilize.
        """
        d = self.director
        distance = state.distance_to(recipe.threshold_lat,
                                     recipe.threshold_lon) \
            if getattr(state, "has_position", False) \
            and callable(getattr(state, "distance_to", None)) else None
        gear = getattr(d, "gear", None)
        allowed = self._gear_allowed(state)
        sent = None
        if allowed and callable(gear):
            # Command it every tick, whatever the handle telemetry says:
            # the switch is idempotent, and the live LECO circle proved
            # the conditional never once fired -- the aeroplane crossed
            # the runway with the wheels still up.
            sent = gear(True)
        now = time.monotonic()
        if now - float(getattr(self, "_gear_trace_at", 0.0)
                       or 0.0) >= 10.0:
            self._gear_trace_at = now
            log.info("circle gear trace: allowed %s sent %s handle %s "
                     "ias %.0f", allowed, sent,
                     getattr(state, "gear_down", None),
                     float(getattr(state, "indicated_airspeed_kt", 0.0)
                           or 0.0))
        try:
            landing = float(getattr(self.performance, "landing_flaps", 0.0)
                            or 0.0)
        except (AttributeError, TypeError, ValueError):
            landing = 0.0
        landing = landing or 1.0
        # A circle is manoeuvring flight: approach flap, not the full
        # landing drag, until the final is close enough to commit to it.
        final_stage = distance is not None and distance < 3.0             and int(getattr(self.state, "circle_index", 0) or 0) >= 2
        approach_flap = min(0.5, landing)
        if callable(getattr(d, "flaps", None)):
            self._set_flaps(state, landing if final_stage else approach_flap)

    def _field_elevation(self, state) -> float:
        airport = self.session.destination or self.session.departure
        if airport is not None:
            return float(getattr(airport, "elev_ft", 0.0) or 0.0)
        return 0.0

    def _distance_to_destination_nm(self, state) -> float | None:
        dest = self.session.destination
        if dest is None or not getattr(state, "has_position", False):
            return None
        return state.distance_to(dest.lat, dest.lon)

    def _plan_tod(self, state) -> None:
        """Where the descent begins: the height to lose on a three-degree
        path, plus a margin for the configuration."""
        distance = self._distance_to_destination_nm(state)
        if distance is None:
            self.state.tod_nm = -1.0
            return
        agl = (state.altitude_ft or 0.0) - self._field_elevation(state)
        # 318 ft per NM is the standard path; the TOD is where that
        # path, started now, reaches the field -- plus the room the
        # speed takes to come back to the descent figure: about a mile
        # for every ten knots a level cruise would still be carrying,
        # the "three times the thousands plus the slowdown" rule of
        # thumb a crew plans by.
        cruise = self._cruise_speed_kt(state)
        descent_kt = max(self.performance.approach_kt, 0.85 * cruise)
        slow = max(0.0, cruise - descent_kt) / 10.0
        self.state.tod_nm = max(0.0, agl / 318.0 + slow)
        self._tod_planned_alt_ft = float(state.altitude_ft or 0.0)

    def _ensure_tod(self, state) -> None:
        """Plan or refresh the top of descent when it is missing or stale.

        The path is planned from the level the aeroplane is actually at,
        so a step or a reassignment that moved the flight more than five
        hundred feet makes the old figure stale; a missing or zero TOD
        (no destination yet) is planned again on the next tick.
        """
        alt_now = float(getattr(state, "altitude_ft", 0.0) or 0.0)
        planned_alt = float(getattr(self, "_tod_planned_alt_ft", 0.0) or 0.0)
        if not self.state.tod_nm or (
                self.state.tod_nm > 0.0 and planned_alt > 0.0
                and abs(alt_now - planned_alt) > 500.0):
            self._plan_tod(state)

    def _descent_floor(self, state) -> float:
        """The lowest level the descent may level at: pattern height."""
        elev = self._field_elevation(state)
        # A safe floor for the descent itself: pattern height over the
        # field -- or the level the plan's own profile bottoms at where
        # it files one, so "descend via the STAR" that ends at seven
        # thousand is not walked below it. Anything lower than either
        # is the approach phase's job, once it has the runway in sight
        # or the needles captured.
        route = getattr(getattr(self, "brain", None), "route", None)
        filed_floor = float(getattr(route, "arrival_floor_ft", 0.0) or 0.0)
        return max(elev + 3000.0, filed_floor)

    def _distance_to_landing_threshold_nm(self, state) -> float | None:
        """Distance to the runway being landed on, not the airport centre.

        Large fields put their reference point miles from the active
        threshold. Configuration gates measured from that centre can still
        read "six miles out" while the aeroplane is on short final, which is
        how a final reached the runway clean. Where the runway is known it
        is the measure; the airport reference is only the fallback.
        """
        self._find_runway(state)
        if getattr(state, "has_position", False) \
                and (self.state.runway_lat or self.state.runway_lon):
            return state.distance_to(self.state.runway_lat,
                                     self.state.runway_lon)
        return self._distance_to_destination_nm(state)

    def _on_established_final(self, state) -> bool:
        """Whether the aeroplane is genuinely joined to the landing final.

        This is the IFR gate for landing gear and landing flap. It is
        not the same as being in the approach or inside a distance:
        the aeroplane must be on the runway's extended centreline,
        still before the threshold, and close enough that a small
        track error cannot hide the final.
        """
        if self.state.sub not in ("final", "flare"):
            return False
        if not getattr(state, "has_position", False):
            return False
        if self.state.runway_heading <= 0.0:
            return False
        if not getattr(self.state, "runway_lat", 0.0) \
                and not getattr(self.state, "runway_lon", 0.0):
            return False
        try:
            where = auto_nav.align(
                state.latitude, state.longitude,
                self.state.runway_lat, self.state.runway_lon,
                self.state.runway_heading)
        except Exception:
            return False
        along = float(where.get("along_m", 0.0) or 0.0)
        if along >= 0.0:
            # Past or at the threshold: not the final any more, and
            # the flare is committed separately by the landing phase.
            return False
        offset = abs(float(where.get("offset_m", 9999.0) or 9999.0))
        # Half a percent of the distance to the threshold, never less
        # than a runway half-width-scale margin, and never looser than
        # a kilometre on a very long final.
        line_limit = min(1000.0, max(30.0, abs(along) * 0.05))
        return offset <= line_limit

    def _configure_final(self, state) -> None:
        """The approach configuration, by distance to the threshold."""
        d = self.director
        distance = self._distance_to_landing_threshold_nm(state)
        elevation = self._field_elevation(state)
        altitude = getattr(state, "altitude_ft", None)
        if altitude is None:
            altitude = (getattr(state, "altitude_agl_ft", 0.0) or 0.0) + elevation
        agl = (altitude or 0.0) - elevation

        # Gear down on final, flaps through the stages, speedbrake armed.
        # Only a model that has said the gear is down already is not
        # asked: up or unanswered both get the command. The inverted
        # check used to ask only the aeroplane already configured.
        # On IFR the handle waits for the final to be joined, not for
        # a distance or an AGL number: an intercepting or still
        # positioning aeroplane must not take landing gear miles early.
        session = getattr(self, "session", None)
        if session is not None and getattr(session, "ifr", True):
            gear_due = self._on_established_final(state)
        else:
            gear_due = agl < 2000 or (distance is not None and distance < 10.0)
        if gear_due \
                and getattr(state, "gear_down", None) is not True \
                and self._gear_allowed(state):
            d.gear(True)
        final_committed = self.state.sub in ("final", "flare")
        landing_flaps = self.performance.landing_flaps or 1.0
        if distance is not None and distance < 3.0 and final_committed:
            self._set_flaps(state, landing_flaps)
            self.state.configured = "flaps_full"
        elif distance is not None and distance < 6.0 and agl < 2500:
            # The committed-final stage replaces the intermediate one;
            # running both independent gates ordered the lever backward
            # and forward again in the same control tick.
            self._set_flaps(state, min(0.75, landing_flaps))
            self.state.configured = "flaps_landing"
        if not hasattr(self, "_spoilers_allowed") or self._spoilers_allowed(state):
            d.spoilers_arm(True)
        # Approach speed: Vapp where known, the type's figure otherwise.
        vapp = self._vapp(state)
        self.director.speed(vapp)

    def _check_stabilized(self, state) -> None:
        """The stabilized-approach call, re-judged on every tick.

        A stable approach is one that STAYS stable: latched the first
        time the numbers line up, a flag that never comes down reads
        "stabilized" over a dive that started underneath it -- so the
        verdict is computed fresh and only the rising edge is announced.
        """
        was = self.state.stabilized
        # The runway this judges against is the arrival's, and the pick
        # made leaving home is still on the state unless refreshed:
        # without this the line-up's threshold stands in for the field
        # ahead and no final is ever aligned, let alone stable.
        self._find_runway(state)
        # The stabilization gate is height above the landing field, not
        # height above whatever ridge happens to be underneath a mountain
        # approach. Using terrain AGL here either judges the final far too
        # late in a valley or never judges it at all over high terrain.
        height_above_field = (getattr(state, "altitude_ft", 0.0) or 0.0) \
            - self._field_elevation(state)
        if height_above_field <= 0.0:
            height_above_field = state.altitude_agl_ft or 0.0
        if height_above_field > 1500.0 or height_above_field <= 0.0:
            if height_above_field > 1500.0:
                self.state.stabilized = False
                self.state.stable_since = 0.0
            return
        vs = abs(state.vertical_speed_fpm or 0.0)
        ias = state.indicated_airspeed_kt or 0.0
        target = self._vapp(state)
        bank = abs(getattr(state, "bank_deg", 0.0) or 0.0)
        aligned = True
        if self.state.runway_heading > 0 and state.on_ground is False:
            path = (state.track_true if abs(getattr(state, "track_true", 0.0)
                                            or 0.0) > 0.01 else state.heading_true) or 0.0
            err = abs((self.state.runway_heading
                       - path + 540.0)
                      % 360.0 - 180.0)
            aligned = err < 15.0
            # On the runway's line, not merely pointing its way: within
            # a twentieth of the distance still to run (about three
            # degrees of the extended centreline), never tighter than a
            # runway's half width.
            offset = self._centreline_offset_m(state)
            if offset is not None and getattr(state, "has_position", False):
                to_go_m = state.distance_to(
                    self.state.runway_lat, self.state.runway_lon) * 1852.0
                try:
                    frame = auto_nav.align(
                        state.latitude, state.longitude,
                        self.state.runway_lat, self.state.runway_lon,
                        self.state.runway_heading)
                    path_to_go_m = max(0.0, -float(
                        frame.get("along_m", 0.0) or 0.0))
                except Exception:
                    path_to_go_m = to_go_m
                line_limit = max(25.0, to_go_m * 0.05)
                on_line = abs(offset) < line_limit
                if not on_line and not getattr(self.session, "ifr", True):
                    # A visual final is judged as a manoeuvre, not as a
                    # frozen localizer sample: a modest offset that the
                    # track is actively closing is still a stable visual
                    # correction. The old instantaneous three-degree gate
                    # sent a converging C172 around inside two hundred feet
                    # even as its offset was collapsing toward the centreline.
                    signed_course_err = ((self.state.runway_heading - path
                                          + 540.0) % 360.0 - 180.0)
                    closing = offset * signed_course_err > 0.0
                    correction_limit = max(60.0, to_go_m * 0.10)
                    on_line = closing and abs(offset) < correction_limit
                aligned = aligned and on_line
                # And near the path down to it: far above a three-degree
                # slope this close in is a dive at the runway or a
                # landing halfway along it, whatever the needles of the
                # moment read.
                above = (getattr(state, "altitude_ft", 0.0) or 0.0) \
                    - self._field_elevation(state)
                if above <= 0.0:
                    above = state.altitude_agl_ft or 0.0
                recipe = getattr(self.state, "approach_recipe", None)
                glide_angle = float(getattr(recipe, "glide_angle_deg", 0.0)
                                    or 0.0) or 3.0
                on_path = approach_flight.TCH_FT \
                    + path_to_go_m / 1852.0 \
                    * approach_flight.ft_per_nm(glide_angle)
                # The high side narrows with the runway: the old constant
                # slack still called a jet "on path" three hundred feet
                # over the numbers, which is exactly the energy that
                # floats half the runway away. Forty feet at the threshold
                # widening with height is the visual/ILS deviation a crew
                # would correct, not a cleared landing gate. The low side
                # stays generous: a shallow visual final can be recovered
                # without inventing a climb back to the slope.
                high_slack = max(40.0, on_path * 0.15)
                aligned = aligned \
                    and on_path * 0.75 - 100.0 < above \
                    < on_path + high_slack
        bank_max = self.performance.max_bank_deg or 25.0
        # The low side of the speed band loosens with the flare: below a
        # hundred feet the speed is supposed to be bleeding through the
        # approach figure toward the touchdown one, and judging that
        # decay as instability sends the aeroplane around for landing
        # exactly as it should. Twenty knots under target is the flare's
        # normal end, not a deviation.
        low_slack = 5.0 if height_above_field >= 100.0 else 20.0
        met = (vs < 1000.0 and target - low_slack < ias < target + 10.0
               and bank < bank_max and aligned)
        # The band a check airman reads: Vapp +10/-5, sink under a
        # thousand, inside the bank limit, lined up and on the path.
        # A momentary passage through those numbers is not stability:
        # mountain-final porpoising crosses the band twice in every
        # oscillation. The approach is stable only after the numbers
        # have stayed inside the band for three seconds.
        now = time.monotonic()
        if met:
            since = float(getattr(self.state, "stable_since", 0.0) or 0.0)
            if since <= 0.0:
                self.state.stable_since = now
                met = False
            elif now - since < 3.0 and not was:
                met = False
        else:
            self.state.stable_since = 0.0
        self.state.stabilized = met
        if met and not was:
            self._emit("info", "Stabilized on final",
                       "autonomous.stabilized")

    def _mark_go_around(self, reason: str) -> bool:
        """Record why the approach became unstable or unsafe."""
        self.state.go_around_reason = reason
        self._ga_marked_at = time.monotonic()
        log.info("go-around trigger: %s", reason)
        return True

    def _controller_go_around(self) -> bool:
        """The controller's own go-around order, once for each fresh order.

        ``going_around`` is a latch, not an edge: it stays up for the whole
        missed approach and is also set when the pilot reports a missed
        approach they initiated themselves. That acknowledgement is not an
        ATC command. Newer sessions therefore carry a separate ordered
        revision; legacy session-shaped test doubles without one still use
        the episode revision and the boolean's rising edge as before.
        """
        flag = bool(getattr(self.session, "going_around", False))
        revision = int(getattr(self.session, "going_around_revision", 0) or 0)
        ordered_value = getattr(self.session, "going_around_ordered_revision", None)
        ordered = None if ordered_value is None else int(ordered_value or 0)
        if flag:
            seen_revision = int(getattr(self, "_ga_revision_seen", 0) or 0)
            if ordered is not None:
                fresh = bool(ordered) and ordered != seen_revision
                revision = ordered
            else:
                fresh = revision != seen_revision if revision else \
                    not self._ga_flag_seen
            if fresh:
                self._ga_revision_seen = revision
                self._ga_flag_seen = True
                return self._mark_go_around("the controller ordered it")
        else:
            self._ga_flag_seen = False
            self._ga_revision_seen = 0
        return False

    def _consume_controller_go_around(self) -> None:
        """Any order received while the missed is already being flown is
        satisfied by that same missed approach, not queued as a second one."""
        session = getattr(self, "session", None)
        if session is None:
            return
        revision = int(getattr(session, "going_around_revision", 0) or 0)
        ordered_value = getattr(session, "going_around_ordered_revision", None)
        if ordered_value is not None:
            revision = int(ordered_value or 0)
        if revision:
            self._ga_revision_seen = revision
        self._ga_flag_seen = True

    def _missed_vector_supersedes(self) -> bool:
        """Drop the published missed once ATC gives a post-missed heading.

        ``_start_go_around`` clears the pre-missed intercept heading, so an
        assigned heading seen while the missed is underway is necessarily a
        controller instruction. AIM 5-4-21 allows vectors in lieu of the
        published missed approach once it has commenced; following both --
        reading back the vector while steering the coded hold -- is the
        inconsistent state this guard removes.
        """
        if self.state.missed_nav is not None \
                and self.session.assigned_heading is not None:
            self.state.missed_nav = None
            return True
        return False

    def _missed_capture_vs(self, remaining_ft: float, climb_fpm: float) -> float:
        """The vertical rate that returns the missed approach to its level.

        A go-around begins as a climb, but full power and the pitch-up can
        carry the aeroplane through the assigned/published level. Zero is
        not the answer there: the altitude hold is for the capture, not a
        clearance to cruise a thousand feet high while ATC asks what the
        altitude is. Outside the capture gate the error is flown back in
        its own direction.
        """
        if remaining_ft > 150.0:
            return climb_fpm
        if remaining_ft < -150.0:
            descend = float(getattr(self.performance, "descend_fpm", 0.0)
                            or 1000.0)
            return -min(descend, 1000.0)
        return 0.0

    def _reset_terrain_tracking(self) -> None:
        self.state.terrain_last_ft = 0.0
        self.state.terrain_last_at = 0.0
        self.state.terrain_last_lat = 0.0
        self.state.terrain_last_lon = 0.0
        self.state.terrain_low_since = 0.0

    def _should_go_around(self, state) -> bool:
        """The criteria that send an approach around, conservatively."""
        # Wheels on the runway are the commitment: a go-around is an
        # airborne decision, and once the tyres are spinning the only
        # sane verb left is the rollout. Judged otherwise the flare's
        # own speed bleed reads as instability inside the last hundred
        # feet, the power-and-pitch answer arrives as the wheels touch,
        # and the aeroplane veers off the pavement at full throttle --
        # the live EDNK arrival, mired in the grass beside runway 04
        # with the lever firewalled for minutes.
        if getattr(state, "on_ground", False) is True:
            return False
        # The tower called it: a missed approach is the aeroplane's, not
        # the controller's, to refuse. The flag stays up until the
        # controller sees the aeroplane back on a final, so it is honoured
        # on its rising edge only -- once per call, not once per tick.
        if self._controller_go_around():
            return True
        agl = state.altitude_agl_ft or 0.0
        # The weather's gates, below a thousand feet: the wind past the
        # limits on this runway, or the field's own report below what the
        # approach can be flown to. Counted once an approach -- the flag
        # lifts when the next one is set up.
        if (self._weather_reactions and 0.0 < agl < 1000.0
                and not self.state.weather_ga_active
                and (self._landing_wind_bad(state)
                     or self._weather_below_minima(state))):
            self.state.weather_gas += 1
            self.state.weather_ga_active = True
            return self._mark_go_around("weather below the landing gates")
        # Below minimums without the runway: a go-around, not a dive.
        # The circling manoeuvre is itself the visual segment -- the
        # pattern is flown AT the circling minimums by design, and the
        # descent off them is the manoeuvre completing. Judging that
        # against the straight-in floor sent the live LECO circle around
        # on the flare of a visual final it had been cleared onto.
        visual = self.state.circling \
            or getattr(self.state, "circle_done", False)
        if (agl < (self.state.minima_ft or 200.0) and agl > 0
                and not visual
                and not self.session.cleared_landing and self.session.ifr):
            return self._mark_go_around(
                "below minimums without the runway or a clearance")
        # Intercepting is not yet an approach to stabilize: the aeroplane
        # may be level, clean, turning, or still climbing out of a missed
        # approach over the runway. The final's gates arm once the final
        # is being flown.
        if self.state.sub == "intercept":
            return False
        # Height above the airport cannot protect a mountain final from
        # terrain below the final itself. Radio height shrinking faster
        # than the aeroplane is descending is unambiguous rising terrain.
        # The visual manoeuvre is exempt for the same reason as the
        # stabilized gate: the descent off the circling minima onto the
        # landing runway is flown visually, and over rising ground the
        # radio-height trend reads as closing terrain no matter how
        # correctly the final is flown. LECO's circle to 03 descends
        # toward the field over the rising north-east side; the gate
        # fired inside a mile and a half of a final the aeroplane had
        # just joined aligned and cleared.
        visual_manoeuvre = self.state.circling \
            or getattr(self.state, "circle_done", False)
        if self.state.sub == "final" and state.on_ground is False                 and not visual_manoeuvre                 and getattr(state, "has_position", False)                 and self.state.runway_heading > 0.0:
            where = auto_nav.align(
                state.latitude, state.longitude, self.state.runway_lat,
                self.state.runway_lon, self.state.runway_heading)
            distance = max(0.0, -where["along_m"] / 1852.0)
            if distance <= 0.0 and hasattr(state, "distance_to"):
                distance = state.distance_to(self.state.runway_lat,
                                             self.state.runway_lon)
            radio = float(getattr(state, "radio_altitude_ft", 0.0) or 0.0)
            if radio > 0.0 and agl > 0.0 \
                    and abs(radio - agl) > max(50.0, 0.10 * agl):
                radio = 0.0
            terrain = radio if radio > 0.0 else agl
            field_elev = float(self._field_elevation(state) or 0.0)
            altitude_ft = float(getattr(state, "altitude_ft", 0.0) or 0.0)
            terrain_above_field = (altitude_ft - terrain - field_elev
                                   if altitude_ft > 0.0 and terrain > 0.0
                                   else None)
            terrain_can_threaten = (terrain_above_field > 50.0
                                    if terrain_above_field is not None
                                    else True)
            now = time.monotonic()
            closing = False
            closure_fpm = 0.0
            last_ft = float(getattr(self.state, "terrain_last_ft", 0.0)
                            or 0.0)
            last_at = float(getattr(self.state, "terrain_last_at", 0.0)
                            or 0.0)
            last_lat = float(getattr(self.state, "terrain_last_lat", 0.0)
                             or 0.0)
            last_lon = float(getattr(self.state, "terrain_last_lon", 0.0)
                             or 0.0)
            if terrain > 0.0 and last_ft > 0.0 and last_at > 0.0:
                dt = now - last_at
                if 0.2 < dt < 5.0 and last_lat and last_lon:
                    # Closure over the ground, not per wall-clock second:
                    # under simulator time acceleration the radio-height
                    # drop per real second is multiplied while the vertical
                    # speed still reads per simulated minute, so the old
                    # subtraction invented rising terrain on every flat final.
                    travelled_nm = auto_nav.haversine_nm(
                        last_lat, last_lon, state.latitude, state.longitude)
                    speed_kt = float(getattr(state, "ground_speed_kt", 0.0)
                                     or getattr(state, "indicated_airspeed_kt", 0.0)
                                     or 0.0)
                    if travelled_nm > 0.012 and speed_kt > 20.0:
                        minutes = travelled_nm / speed_kt * 60.0
                        drop_fpm = (last_ft - terrain) / minutes
                        descent_fpm = max(
                            0.0,
                            -float(getattr(state, "vertical_speed_fpm", 0.0)
                                   or 0.0))
                        closure_fpm = drop_fpm - descent_fpm
                        closing = closure_fpm > 300.0
            if terrain > 0.0:
                travelled_nm = 0.0
                if last_lat and last_lon:
                    travelled_nm = auto_nav.haversine_nm(
                        last_lat, last_lon, state.latitude, state.longitude)
                # Keep one reference long enough for a usable horizontal
                # gradient. Replacing it every tick measured only timer and
                # quantisation noise, especially in a slow light aeroplane.
                if not last_at or travelled_nm >= 0.08 or now - last_at >= 5.0:
                    self.state.terrain_last_ft = terrain
                    self.state.terrain_last_at = now
                    self.state.terrain_last_lat = state.latitude
                    self.state.terrain_last_lon = state.longitude
            else:
                self.state.terrain_last_ft = 0.0
                self.state.terrain_last_at = 0.0
                self.state.terrain_last_lat = 0.0
                self.state.terrain_last_lon = 0.0
            aligned = abs(where["offset_m"]) < 1000.0
            hard_low = 0.0 < terrain < 300.0 and distance > 1.0
            closure_fps = closure_fpm / 60.0 if closing else 0.0
            closure_seconds = (terrain / closure_fps
                               if closure_fps > 0.0 else float("inf"))
            closure_risk = closing and terrain_can_threaten \
                and closure_seconds < 25.0
            risk = aligned and distance > 0.75                 and (hard_low or closure_risk)
            if risk:
                since = float(getattr(self.state, "terrain_low_since", 0.0)
                              or 0.0)
                if since <= 0.0:
                    self.state.terrain_low_since = now
                elif now - since >= 1.0:
                    self.state.terrain_low_since = 0.0
                    return self._mark_go_around(
                        "terrain closing on the final")
            else:
                self.state.terrain_low_since = 0.0
        # The stabilized-approach gate is height above the landing field:
        # a thousand feet instrument, five hundred visual. Below the gate
        # and still not continuously stable is a go-around while height
        # remains in hand.
        if self.state.sub == "final" and state.on_ground is False:
            height_above_field = (getattr(state, "altitude_ft", 0.0) or 0.0)                 - self._field_elevation(state)
            if height_above_field <= 0.0:
                height_above_field = agl
            gate = 1000.0 if getattr(self.session, "ifr", True) else 500.0
            gear_up_committed = getattr(state, "gear_down", True) is False                 and self.state.gear_ga_done
            # A circle-to-land is a visual manoeuvre all the way to the
            # flare: the aeroplane joins the landing final beside the
            # centreline, still converging, and the strict instrument
            # stabilization numbers cannot be true in the first seconds
            # of that final by construction. Judging it by them sent the
            # live LECO circle around in the very tick the visual final
            # took over. The over-threshold and terrain gates still own
            # what a botched visual final becomes.
            visual_segment = self.state.circling \
                or getattr(self.state, "circle_done", False)
            if 200.0 < height_above_field < gate                     and not self.state.stabilized                     and not visual_segment                     and not gear_up_committed:
                return self._mark_go_around(
                    "approach not stabilized by the gate")
        # Over the threshold still a hundred feet up is not a landing:
        # the glideslope puts the wheels at about fifty feet there, and
        # twice that is energy the runway pays for in float. The no-sim
        # Brussels run crossed at 1,600 ft and the live LECO King Air
        # crossed at about 130; both must be go-arounds, not landings
        # waiting for the aeroplane to get low first.
        # Only a final-aligned aeroplane trips this; crossing the field
        # downwind or on a base is not a missed approach by itself.
        try:
            field_elevation = self._field_elevation(state)
        except Exception:
            field_elevation = 0.0
        height_over_field = (getattr(state, "altitude_ft", 0.0) or 0.0) \
            - field_elevation
        if field_elevation <= 0.0 or height_over_field <= 0.0:
            height_over_field = agl
        if height_over_field > 100.0 and self.state.runway_heading > 0 \
                and getattr(state, "has_position", False) \
                and state.on_ground is False:
            where = auto_nav.align(
                state.latitude, state.longitude, self.state.runway_lat,
                self.state.runway_lon, self.state.runway_heading)
            raw_track = getattr(state, "track_true", None)
            track = raw_track if raw_track is not None else (getattr(state, "heading_true", 0.0) or 0.0)
            off_course = abs((self.state.runway_heading - track + 540.0)
                             % 360.0 - 180.0)
            length_m = (self.state.runway_length_ft or 0.0) * 0.3048
            past_threshold = where["along_m"] > 0.0
            before_departure_end = not length_m or where["along_m"] < length_m
            if (past_threshold and before_departure_end
                    and abs(where["offset_m"]) < 300.0
                    and off_course <= 45.0):
                return self._mark_go_around(
                    "over the threshold still too high to land")

        # A before-landing card still being worked below a thousand feet
        # is an unstable approach in the procedural sense, even when the
        # flight path itself is inside every number. Missing cards are not
        # debts; genuinely unfinished ones are.
        if 0.0 < agl < 1000.0 \
                and self.state.configured in ("flaps_final", "flaps_landing", "flaps_full") \
                and not self._checklist_ready("before_landing"):
            return self._mark_go_around(
                "before-landing checklist incomplete below a thousand")

        # Unstable low down: sink rate, bank, or speed far off.
        if 0 < agl < 500.0:
            vs = state.vertical_speed_fpm or 0.0
            if vs < -1200.0:
                return self._mark_go_around("sink rate past twelve hundred low down")
            bank = abs(getattr(state, "bank_deg", 0.0) or 0.0)
            if bank > (self.performance.max_bank_deg or 25.0) + 10.0:
                return self._mark_go_around("bank past the limit low down")
            ias = state.indicated_airspeed_kt or 0.0
            target = self._vapp(state)
            # The flare is committed: a decaying speed inside it is the
            # landing, not an instability -- ordering power-and-pitch at
            # ten feet in a dying aeroplane is how the crash's correct
            # diagnosis became a physically impossible escape. The gate
            # judges the approach, and the approach ends where the flare
            # begins.
            flaring = bool(getattr(self.state, "flare_at", 0.0))                 or agl < 40.0
            if target and abs(ias - target) > 20.0 and not flaring:
                return self._mark_go_around(
                    f"speed {ias:.0f} against {target:.0f} low down")
        # Gear that never came down: once is a go-around to work the
        # handle and the checklist; the second time it is the belly
        # landing, announced -- a pilot does not circuit for ever on a
        # gear that will not come out.
        if 0.0 < agl < 1000.0 and not self.state.circling and getattr(state, "gear_down", None) is False \
                and not self.state.gear_ga_done:
            self.state.gear_ga_done = True
            self._emit("info",
                       "Gear not down on final: going around",
                       "autonomous.gear_up_goaround")
            return self._mark_go_around("the gear never came down")
        if 0.0 < agl < 500.0 and getattr(state, "gear_down", None) is False \
                and self.state.gear_ga_done \
                and not self.state.gear_up_said:
            self.state.gear_up_said = True
            self._emit("info", "Gear still up: landing gear-up",
                       "autonomous.gear_up_landing")
        # Somebody on the runway this close to it is a missed approach,
        # not a landing on top of them -- the tower's call or not, and
        # it applies whether or not the landing clearance ever came.
        if 0.0 < agl < 500.0 and self._runway_blocked(
                getattr(self.session, "arrival_runway", "") or "",
                airport=getattr(self.session, "destination", None)
                or getattr(self.session, "departure", None)):
            return self._mark_go_around("traffic on the runway")
        # Still in the air with the touchdown zone behind: the runway
        # left is not enough to land on. A third of it gone and the
        # wheels not yet in the flare is a go-around, not a long float
        # toward the far fence.
        if 60.0 < agl < 500.0 and not self.state.circling and self.state.runway_heading > 0                 and (self.state.runway_length_ft or 0.0) > 0.0                 and getattr(state, "has_position", False)                 and state.on_ground is False:
            where = auto_nav.align(
                state.latitude, state.longitude, self.state.runway_lat,
                self.state.runway_lon, self.state.runway_heading)
            length_m = self.state.runway_length_ft * 0.3048
            if (length_m / 3.0 < where["along_m"] < length_m
                    and abs(where["offset_m"]) < 300.0):
                return self._mark_go_around(
                    "touchdown zone behind with the wheels still up")
        # Never stabilized by the flare's gate is a go-around -- until
        # flare height itself commits the aeroplane. The hard gates above
        # still send it round; the same stability flag does not reverse
        # the landing handoff inside the flare.
        if 100.0 < agl < 200.0 and not self.state.stabilized:
            # Two hundred feet is past the assessment, not at it: the
            # stabilised-approach gate is a five-hundred-foot question,
            # and below it the landing is committed unless the aeroplane
            # is genuinely diverging. The live LECO final was flaring
            # healthy -- sink decaying, wings level, locked on the
            # centreline -- when this gate read the press's speed bleed
            # as instability and ordered a go-around at two hundred in
            # a dying aeroplane: the correct diagnosis of a physically
            # impossible escape, again. Divergence is what still sends
            # it round here: a sink the flare cannot arrest, a bank
            # still being rolled out, the centreline not yet made.
            sink = -float(getattr(state, "vertical_speed_fpm", 0.0)
                          or 0.0)
            bank = abs(float(getattr(state, "bank_deg", 0.0) or 0.0))
            off_m = 0.0
            try:
                if self.state.runway_heading > 0 and                         getattr(state, "has_position", False):
                    off_m = abs(auto_nav.align(
                        state.latitude, state.longitude,
                        self.state.runway_lat, self.state.runway_lon,
                        self.state.runway_heading)["offset_m"])
            except Exception:
                off_m = 0.0
            diverging = sink > 1200.0 or bank > 15.0 or off_m > 150.0
            if diverging:
                since = getattr(self, "_unstable_since", None)
                if since is None:
                    self._unstable_since = time.monotonic()
                elif time.monotonic() - since >= 2.0:
                    return self._mark_go_around(
                        "still not stabilized at two hundred")
            else:
                self._unstable_since = None
        clearance_needed = self._landing_clearance_needed()
        if 0.0 < agl < 30.0 and clearance_needed                 and not self.session.cleared_landing                 and state.on_ground is not True:
            return self._mark_go_around("no landing clearance at the flare")
        return False


    def _flaps_up_one_detent(self, state, director, managed=False) -> None:
        """Retract one real flap detent, using the airframe's detent count.

        Half travel is not "one notch": on a five-detent aeroplane it is
        two. ``flaps_detents`` comes from MSFS's handle-position count or
        X-Plane's ``acf_flap_detents``; four is the conservative fallback.
        """
        index = int(getattr(state, "flaps_index", 0) or 0)
        if index <= 0:
            return
        detents = max(2, int(getattr(state, "flaps_detents", 0) or 4))
        target = max(0.0, min(1.0, (index - 1) / float(detents - 1)))
        if managed:
            self._set_flaps(state, target)
        else:
            director.flaps(target)
            self._flaps_commanded = target


    def _missed_fallback_altitude(self, state) -> float:
        """The controller/FO common no-procedure missed-approach level.

        Radar uses field elevation plus about 2,500 ft rounded upward. The
        FO previously used a raw 2,000-ft pad, so before the first radio
        exchange it could level a thousand feet below the altitude the
        controller was about to assign. Prefer the controller's own helper
        where available; otherwise reproduce that conservative default.
        """
        airport = getattr(self.session, "destination", None)
        # The missed belongs to the instrument procedure, so the
        # procedure's own runway and name key it -- in a circle those
        # are not the landing runway's (see _published_missed_nav).
        recipe = getattr(self.state, "approach_recipe", None)
        runway = (getattr(recipe, "approach_runway", "")
                  or getattr(self.state, "arrival_runway", "")
                  or getattr(self.session, "arrival_runway", ""))
        name = getattr(recipe, "name", "") or ""
        helper = getattr(getattr(self, "brain", None), "go_around_altitude", None)
        if callable(helper):
            with contextlib.suppress(Exception):
                value = float(helper(airport, runway, name) or 0.0)
                if value > 0.0:
                    return value
        elevation = float(self._field_elevation(state) or 0.0)
        return float(math.ceil((elevation + 2500.0) / 1000.0) * 1000.0)

    def _published_missed_nav(self, state, circling: bool = False):
        """A navigator for the published missed approach, where decoded.

        IFR's default is the published missed approach. Only when the
        procedure source carries no missed legs does the fallback remain
        runway heading, because nothing more specific is known.

        ``circling`` is the go-around's own start inside the visual
        manoeuvre: the continue-to-the-MAP rule belongs to a missed begun
        on the instrument final before the MAP, while the circling missed
        is the turn toward the landing runway of AIM 5-4-21 -- which can
        initially point anywhere relative to the MAP, so no synthetic leg
        to it is owed.
        """
        if not getattr(self.session, "ifr", True):
            return None
        airport = getattr(self.session, "destination", None)
        known = getattr(getattr(self, "brain", None), "approach_data", {}).get(
            getattr(airport, "ident", ""))
        # The missed approach belongs to the instrument procedure, so the
        # procedure's own runway keys it. In a circle that is not the
        # landing runway: keyed on the wheels' runway instead, a circling
        # missed never found its published procedure and fell back to the
        # runway-heading circuit while a charted missed existed.
        recipe = getattr(self.state, "approach_recipe", None)
        runway = getattr(recipe, "approach_runway", "") \
            or self.state.arrival_runway \
            or getattr(self.session, "arrival_runway", "")
        if known is None or not runway:
            return None
        choice = getattr(self.session, "approach_choice", None)
        name = getattr(getattr(choice, "approach", None), "name", "")
        approach = known.missed_for(runway, name)
        if approach is None or not getattr(state, "has_position", False):
            return None
        from ..procedure_legs import (
            ProcedureLeg,
            ProcedureNavigator,
            ProcedureTransition,
            TerminalProcedure,
        )
        legs = list(approach.missed_legs)
        map_lat = float(getattr(recipe, "map_lat", 0.0) or 0.0)
        map_lon = float(getattr(recipe, "map_lon", 0.0) or 0.0)
        map_course = float(getattr(recipe, "map_course", 0.0)
                           or getattr(recipe, "final_course", 0.0) or 0.0)
        if map_lat and map_lon and map_course and not circling:
            # AIM 5-4-21: a missed started before the MAP continues the
            # instrument final to the MAP while climbing; the published
            # missed-approach turn does not begin early. A synthetic CF
            # keeps that exact course into the point, including the small
            # rejoin when the aeroplane is a wingspan off the centreline.
            where = auto_nav.align(state.latitude, state.longitude,
                                   map_lat, map_lon, map_course)
            if float(where.get("along_m", 0.0) or 0.0) < -100.0:
                legs.insert(0, ProcedureLeg(
                    -1, "CF", fix_ident="MAP", lat=map_lat, lon=map_lon,
                    fly_over=True, course=map_course, true_degree=True))
        procedure = TerminalProcedure(
            name=f"{approach.name} missed approach", kind="sid")
        transition = ProcedureTransition(
            name="missed", runway=approach.runway,
            legs=tuple(legs))
        nav = ProcedureNavigator(
            procedure, transition,
            start=(state.latitude, state.longitude),
            fallback_altitude_ft=self.state.missed_alt_ft,
            fallback_speed_kt=(self.performance.goaround_kt
                               or self.state.climb_kt or 180.0))
        return nav if nav.active else None

    def _circle_missed_runway_point(self, state) -> tuple | None:
        """The landing runway's own point for the circling missed's first
        turn: midfield where both ends are positioned, the landing
        threshold where they are not.

        AIM 5-4-21's initial climbing turn is toward the landing runway
        because the circling missed-approach obstacle protection is built
        around it -- and it is the *landing* runway's, which in a circle
        is not the instrument procedure's.
        """
        recipe = getattr(self.state, "approach_recipe", None)
        ident = getattr(recipe, "ident", "") \
            or getattr(getattr(self.session, "destination", None), "ident", "")
        runway = getattr(recipe, "landing_runway", "") \
            or getattr(self.state, "arrival_runway", "") \
            or getattr(self.session, "arrival_runway", "")
        if not ident or not runway:
            return None
        from ...navdata.db import normalize_runway
        from ..final import final_for
        wanted = normalize_runway(runway)
        try:
            rows = self.navdb.runways(ident)
        except Exception:
            rows = []
        for rw in rows or []:
            ends = {normalize_runway(end): (lat, lon)
                    for end, _hdg, lat, lon in rw.ends()
                    if lat is not None and lon is not None}
            if wanted not in ends:
                continue
            others = [pos for end, pos in ends.items() if end != wanted]
            if others:
                lat = (ends[wanted][0] + others[0][0]) / 2.0
                lon = (ends[wanted][1] + others[0][1]) / 2.0
                return (lat, lon)
            break
        with contextlib.suppress(Exception):
            final = final_for(self.navdb, ident, runway)
            if final is not None:
                return (final.lat, final.lon)
        return None

    def _circling_missed_heading(self, state) -> float | None:
        """Degrees true toward the landing runway while the circling
        missed's first turn is running; None once it is done.

        The turn ends where the AIM ends it -- back over the runway
        environment, where continuing it joins the missed approach course.
        A wide base can put the runway abeam or behind at the outset, so a
        pass behind the wing only counts once the nose has actually been
        brought onto it; otherwise the turn would end before it began.
        A post-missed heading from the controller is vectors in lieu of
        the published missed, runway turn included.
        """
        target = getattr(self.state, "missed_circle_target", None)
        if target is None:
            return None
        if getattr(self.session, "assigned_heading", None) is not None:
            self.state.missed_circle_target = None
            return None
        if not getattr(state, "has_position", False):
            return None
        from ...navdata.build import haversine_nm
        dist = haversine_nm(state.latitude, state.longitude,
                            target[0], target[1])
        bearing = auto_nav.bearing_deg(state.latitude, state.longitude,
                                       target[0], target[1])
        raw_track = getattr(state, "track_true", None)
        track = raw_track if raw_track is not None else (getattr(state, "heading_true", 0.0) or 0.0)
        err = abs((bearing - track + 540.0) % 360.0 - 180.0)
        if dist < 1.5 and err < 60.0:
            self._circle_missed_close = True
        overhead = dist < 0.45 \
            or (bool(getattr(self, "_circle_missed_close", False))
                and err > 110.0)
        if overhead:
            self.state.missed_circle_target = None
            self._circle_missed_close = False
            return None
        return bearing

    def _start_go_around(self, state) -> None:
        """The go-around: power, pitch, configuration, climb away."""
        if not capabilities(state.source).flight_axes:
            self._manual_control_required()
            return
        # This go-around is now the FO's own. The controller repeats the
        # call by latching ``session.going_around``; treating that echo as
        # a fresh external go-around sends the aeroplane around again the
        # moment the first missed approach completes.
        self._consume_controller_go_around()
        marked = getattr(self, "_ga_marked_at", 0.0) or 0.0
        if time.monotonic() - marked > 2.0:
            # Every gate is supposed to name itself through
            # _mark_go_around. A go-around with no trigger line is a
            # hole in the evidence -- the second LECO final died over
            # the threshold without one -- so the silent paths at least
            # name their caller.
            import inspect
            caller = ""
            with contextlib.suppress(Exception):
                caller = inspect.stack()[1].function
            log.info("go-around trigger: silent path via %s",
                     caller or "unknown")
        self.state.go_around_started_at = time.monotonic()
        # Three failures mean the fourth missed approach is still flown --
        # power, pitch, flap and positive-rate gear first -- and the
        # diversion is started only once the aeroplane is safely climbing
        # away at the missed-approach altitude.
        self.state.divert_after_missed = self.state.go_arounds >= 3
        self.state.go_arounds += 1
        # A missed begun inside the circle is the AIM 5-4-21 circling
        # missed: an initial climbing turn toward the landing runway, then
        # the published missed approach course. The latch is needed before
        # the circle state is dropped below.
        was_circling = bool(self.state.circling)
        self.state.circling = False
        self.state.circle_done = False
        self.state.circle_path = []
        self.state.circle_index = 0
        self.state.go_around_at = time.monotonic()
        self._reset_terrain_tracking()
        # The flare's clock belongs to the approach being left behind:
        # keeping it would send the next pass around the moment it sank
        # below sixty feet.
        self.state.flare_at = 0.0
        # So does the strip the flare was locked on: the missed re-joins
        # for whatever the tower clears next, and the swap check inside
        # the landing phase must compare against that clearance, not the
        # runway just gone around from.
        self.state.landing_runway = ""
        # So does the speed plan's anchor: the restriction it was built
        # on is gone around with the aeroplane, and the next pass starts
        # its own schedule from whatever is assigned then.
        self.state.speed_plan_anchor_kt = 0.0
        # Missed approach altitude: what was assigned, else the
        # procedure's own where the recipe knows it, else a safe pattern
        # height -- but never below the aeroplane. A stale low
        # assignment would end the missed approach on its first tick.
        recipe = self.state.approach_recipe
        climb_floor = (state.altitude_ft or 0.0) + 500.0
        if getattr(self.session, "ifr", True):
            floor = max(self._missed_fallback_altitude(state),
                        climb_floor)
        else:
            # A visual go-around joins the circuit, not the instrument
            # missed approach: its level is pattern height where the
            # aeroplane is at or below it. Above the pattern the level
            # is never below the aeroplane plus a climb margin: a missed
            # approach that commanded a descent because the aeroplane
            # started high is no missed approach at all.
            floor = max(self._field_elevation(state) + 1000.0,
                        climb_floor)
        ordered = self.state.go_around_reason == "the controller ordered it"             or int(getattr(self.session, "going_around_ordered_revision", 0)
                   or 0) > 0
        if getattr(self.session, "ifr", True):
            self.state.missed_alt_ft = max(
                floor,
                (self.session.assigned_altitude_ft or 0.0) if ordered else 0.0,
                getattr(recipe, "missed_alt_ft", 0.0) or 0.0)
        else:
            # A VFR release's "not above 4,000" is a ceiling, not an
            # instruction to climb there after a missed approach. The
            # visual missed joins the circuit at pattern height unless a
            # later tower instruction says otherwise.
            self.state.missed_alt_ft = floor
        # "Maintain until established" and the intercept vector died with
        # the approach. Kept on the session they are read back as the
        # missed approach's own clearance and steer the climb back toward
        # the final it is leaving; the tower's new instructions replace
        # them when they arrive.
        self.session.assigned_altitude_ft = None
        self.session.assigned_heading = None
        self.state.missed_nav = self._published_missed_nav(
            state, circling=was_circling)
        self.state.missed_circle_target = None
        self._circle_missed_close = False
        if was_circling and self.state.missed_nav is not None:
            point = self._circle_missed_runway_point(state)
            if point is not None:
                self.state.missed_circle_target = point
                log.info("circling missed: initial turn toward the "
                         "landing runway at %.4f,%.4f", *point)
        # From the landing flare the go-around is an approach again: the
        # phase owns the sub-step only from APPROACH down.
        if self.state.phase == AutonomousPhase.LANDING:
            self._transition(AutonomousPhase.APPROACH)
        self._goto_sub("go_around")
        self._reset_approach_checklists()
        self._flaps_owed = None
        d = self.director
        # A fresh TO/GA press: the same one-shot events the takeoff roll
        # fired have to be allowed to fire again.
        d.forget("takeoff_power", "toga")
        d.go_around()
        d.takeoff_power()
        self._prop_levers()
        d.throttle(1.0)
        self._last_lever = 1.0
        # What was tracking the approach's needles is done with them: a
        # go-around flown with APR still armed hunts the glide it just
        # left. The modes it armed go with it -- a VS descent still
        # engaged commands the elevator the go-around's own pull is
        # fighting, the fight the stall monitor drops the AP for.
        d.approach(False)
        if self.state.ap_master or self.state.ap_speed_mode \
                or self.state.ap_vs_mode or self.state.ap_hdg_mode \
                or self.state.ap_nav_mode or self.state.ap_alt_mode \
                or getattr(state, "autopilot", False):
            d.autopilot(False)
            d.airspeed_hold(False)
            d.vs_hold(False)
            d.localizer(False)
            d.nav(False)
            if getattr(self, "_ap_mode", "managed") == "managed":
                # FLC is a vertical mode of its own on the managed AP;
                # leaving it armed lets the old descent or climb rate
                # fight the hand-flown missed approach.
                d.level_change(False)
            self.state.ap_master = False
            self.state.ap_speed_mode = False
            self.state.ap_vs_mode = False
            self.state.ap_alt_mode = False
            self.state.ap_hdg_mode = False
            self.state.ap_nav_mode = False
        # The flare's surface demands are the runway's, not the
        # climb's: a de-crab pedal or an into-wind wing still commanded
        # into the missed approach is a skid and a bank at fifty feet.
        d.rudder(0.0)
        d.steering(0.0)
        d.aileron(0.0)
        d.elevator(self._g_pull_cap(state,
                                    self._go_around_pull(state, 0.3)))
        # The book's order is power, pitch, flap, THEN gear on the
        # positive rate -- the wheels stay down while the aeroplane can
        # still touch, and come up once the climb is established.
        # Flaps one stage up, not all the way: the go-around flap setting.
        self._flaps_up_one_detent(state, d)
        if (getattr(state, "gear_down", False)
                and (getattr(state, "vertical_speed_fpm", 0.0) or 0.0) > 300.0):
            d.gear(False)
        self.state.stabilized = False
        self.state.stable_since = 0.0
        self._unstable_since = None
        self.state.configured = ""
        self.state.ap_apr_mode = False
        # The tower hears it: a missed approach is called, not just flown.
        if self._manage_radio and not ordered:
            self._fo_say("going_around")
        reason = getattr(self.state, "go_around_reason", "") or "safety criteria"
        self._emit("info", f"Going around: {reason}", "autonomous.go_around")

    def _go_around_pull(self, state, want: float) -> float:
        """Bound a go-around pull by the airspeed's say in the matter.

        A crew pitches for the climb attitude and flies the speed first:
        under the go-around figure the nose does not come up more, and
        well under it comes down, because a missed approach stalled is
        a stall, not a missed approach.
        """
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        # The gate is the stall margin, not the climb figure: pitched
        # for the climb attitude at full power a light aeroplane climbs
        # away from the approach speed it already has, while "no pull
        # below the climb speed" holds the nose down through the very
        # pull-up the manoeuvre exists for -- the live EDME missed,
        # sent around at five hundred feet with ninety knots in hand,
        # never climbed. The only speed that muzzles the pull is one
        # near the stall itself, approximated by the approach figure.
        floor = self._vapp(state) \
            or float(getattr(self.performance, "goaround_kt", 0.0)
                             or 0.0) \
            or float(getattr(self.state, "climb_kt", 0.0) or 0.0)
        if not (ias and floor):
            return want
        if ias < floor - 10.0:
            # Speed badly decayed: unload the wing, do not pull it up.
            return min(want, -0.1)
        if ias < floor:
            return min(want, 0.0)
        return want

    def _fly_go_around(self, state, now: float) -> None:
        """Climb away on the missed approach, then set up again."""
        self._consume_controller_go_around()
        d = self.director
        # A go-around that cannot happen is not one: slow or stopped on
        # the ground -- a bounce that never bounced, or a touchdown the
        # decision beat to the runway -- the aeroplane is landing
        # whether the phase machine agrees or not. Holding the power in
        # there only veers it off the pavement at full throttle.
        if getattr(state, "on_ground", False) is True:
            gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
            slow_since = getattr(self, "_ga_slow_since", None)
            if gs < 35.0:
                if slow_since is None:
                    self._ga_slow_since = now
                elif now - slow_since > 4.0:
                    self._ga_slow_since = None
                    self._emit(
                        "info",
                        "Touchdown during go-around -- committed to the "
                        "landing",
                        "autonomous.go_around_committed")
                    self.state.go_arounds = max(
                        0, self.state.go_arounds - 1)
                    self._reset_terrain_tracking()
                    self._transition(AutonomousPhase.LANDING)
                    self.state.touchdown_at = now
                    self._goto_sub("rollout")
                    self.director.throttle(0.0)
                    self.director.throttle_idle()
                    d.center_controls()
                    return
            else:
                self._ga_slow_since = None
        if (getattr(state, "gear_down", False)
                and (getattr(state, "vertical_speed_fpm", 0.0) or 0.0) > 300.0):
            d.gear(False)
        elapsed = now - self.state.go_around_at
        if self.state.missed_nav is not None \
                and not getattr(state, "has_position", False) \
                and elapsed > 30.0:
            self.state.missed_nav = None
        # Initial: pitch and power; after positive rate, clean up. The
        # pull eases as the climb establishes, the way a pilot relaxes
        # the back pressure once the VSI agrees.
        vs_now = float(state.vertical_speed_fpm or 0.0)
        pitch = float(getattr(state, "pitch_deg", 0.0) or 0.0)
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        go_kt = (self.performance.goaround_kt or self.state.climb_kt
                 or 180.0)
        stable_handover = elapsed >= 5.0 and 250.0 <= vs_now <= 1200.0 \
            and pitch <= 12.0 and (not ias or ias >= go_kt - 10.0)
        if not stable_handover and elapsed < 20.0:
            # Pitch attitude first, vertical rate second. The old fixed
            # pull ballooned the SR22 through thirteen degrees; releasing
            # it to a dead stick at the eight-second mark then nose-over
            # into the runway. A pilot continuously eases the yoke toward
            # the go-around attitude, trading excess height-rate for the
            # climb speed before the autopilot is handed the aeroplane.
            target_pitch = min(10.0, self._pitch_target_deg())
            # The push cap is for the ordinary case. A nose already
            # through the go-around attitude is the power-effect zoom
            # of a slow aeroplane firewalled off the flare -- the live
            # LECO missed went to thirty-one degrees in seven seconds
            # while the loop whispered minus four hundredths -- and the
            # answer to it is the yoke actually coming forward, the way
            # the proportional law already asks and the cap forbids.
            slow = bool(ias and self._vapp(state)
                        and ias < self._vapp(state) - 5.0)
            push_floor = -0.35 if pitch > target_pitch + 5.0 or slow                 else -0.08
            pull = max(push_floor, min(0.25,
                                       (target_pitch - pitch) * 0.04))
            if vs_now < 300.0 and pitch < target_pitch and not slow:
                pull = max(pull, 0.18)
            vapp = self._vapp(state)
            if ias and vapp and ias < vapp - 5.0:
                pull = min(pull, -0.04)
            pull = self._go_around_pull(state, pull)
            d.rudder(0.0)
            d.steering(0.0)
            # Full power and pitch are only half of a low go-around. A
            # centred yoke is not wings-level flight: any bank carried
            # through the flare keeps diverging while the autopilot is
            # deliberately kept out of the pull. Fly the same wings-level
            # runway-heading loop used after liftoff until the mode
            # handoff.
            runway_hdg = float(getattr(self.state, "runway_heading", 0.0)
                               or 0.0)
            hdg_err = (((runway_hdg
                        - float(getattr(state, "heading_true", 0.0)
                                or 0.0))
                        + 180.0) % 360.0) - 180.0                 if runway_hdg > 0.0 else 0.0
            bank_want = max(-12.0, min(12.0, 0.3 * hdg_err))
            d.aileron(self._damped_wing_level_aileron(state, bank_want))
            d.elevator(self._g_pull_cap(state, pull))
            # And the trim follows the pressure, the way the pilot's
            # thumb works it: the glide trim is wound nose-down for the
            # descent, and a pull held against it only rents the
            # attitude a second at a time -- the live EDME missed held
            # level for ten seconds at full power and then lost the
            # height anyway. Trimming the pressure off is what makes
            # the climb the aeroplane's own idea, and it is what the
            # autopilot inherits at the handover.
            d.trim_elevator(max(-0.1, min(0.5, pull * 2.2)))
            self._prop_levers()
            # Full power is the book's first move, not its twenty-second
            # one: once the speed is past the climb figure the lever is
            # a firewalled accelerant -- the approach trim, wound nose-
            # down for the glide, takes the airframe past a hundred and
            # thirty knots and the nose through the horizon with it.
            lever = 1.0 if not ias or ias < go_kt else                 max(0.55, 1.0 - (ias - go_kt) * 0.02)
            d.throttle(lever)
            self._last_lever = lever
            # Hand-flown for the first seconds, the way the book flies
            # it: the autopilot stays out of it until the attitude and
            # the climb are there, or pitch mode and the elevator write
            # fight each other.
            return
        d.center_controls()
        if state.gear_down and (state.vertical_speed_fpm or 0.0) > 0.0:
            d.gear(False)
        # Flap comes up a stage at a time, behind the speed -- the
        # all-at-once pull to zero at a few hundred feet used to run
        # here. Require at least safe climb/rotation speed and a minimum
        # interval between flap retractions so the wing keeps lift.
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        min_retract_kt = max(
            float(getattr(self.state, "v2_kt", 0.0) or 0.0),
            float(getattr(self.state, "vr_kt", 0.0) or 0.0),
            float(getattr(self.performance, "approach_kt", 0.0) or 0.0) * 0.9,
        )
        last_ga_flap = getattr(self, "_last_ga_flap_at", 0.0)
        if (not min_retract_kt or ias >= min_retract_kt) and (now - last_ga_flap >= 4.0):
            self._flaps_up_one_detent(state, d, managed=True)
            self._last_ga_flap_at = now
        # Wings-level climb on the runway heading or the assigned heading.
        # The heading bug is magnetic: the runway's is degrees true off
        # the threshold's coordinates, so it is converted like every
        # other course this hands the autopilot.
        self._missed_vector_supersedes()
        guidance = None
        if self.state.missed_nav is not None and getattr(state, "has_position", False):
            try:
                guidance = self.state.missed_nav.guidance(
                    state, climb_fpm=self.performance.climb_fpm)
            except Exception:
                guidance = None
                self.state.missed_nav = None
        assigned = float(getattr(self.session, "assigned_altitude_ft", 0.0)
                         or 0.0)
        # An altitude ATC assigns after the missed approach begins is the
        # clearance, even when it is lower than the published missed-
        # approach altitude. Only absent such an instruction does the
        # procedure's own altitude own the climb.
        target = assigned or (self.state.missed_alt_ft or 0.0)
        if target <= 0.0:
            airport = getattr(self.session, "destination", None) \
                or getattr(self.session, "departure", None)
            field_elev = float(getattr(airport, "elev_ft", 0.0) or 0.0) \
                if airport is not None else 0.0
            target = max((state.altitude_ft or 0.0) + 500.0,
                         field_elev + 1000.0)
        # The circling missed's opening turn is toward the landing runway,
        # whatever the coded missed's own first leg asks: only back over
        # the runway environment does the published course take over.
        circle_bearing = self._circling_missed_heading(state)
        if guidance is not None and not guidance.done:
            if not assigned:
                # Procedure constraints own the climb only absent an ATC
                # clearance; a lower assigned level-off is a clearance to
                # stop below the published climb, never a suggestion.
                target = max(target, float(guidance.altitude_ft or 0.0))
            remaining = target - (state.altitude_ft or 0.0)
            climb = (guidance.vs_fpm if guidance.vs_fpm
                     else self.performance.climb_fpm)
            true_hdg = circle_bearing if circle_bearing is not None \
                else guidance.heading
            self._apply_flight_director(
                state,
                altitude=target,
                vs_fpm=self._missed_capture_vs(remaining, climb),
                heading=self._magnetic(true_hdg, state) if true_hdg is not None else -1.0,
                speed_kt=(guidance.speed_kt or self.performance.goaround_kt
                          or self.state.climb_kt or 180.0))
        else:
            if guidance is not None and guidance.done:
                self.state.missed_nav = None
            hdg = self.session.assigned_heading
            if hdg is None and self.state.runway_heading > 0:
                hdg = self._magnetic(self.state.runway_heading, state)
            if circle_bearing is not None:
                hdg = self._magnetic(circle_bearing, state)
            remaining = target - (state.altitude_ft or 0.0)
            self._apply_flight_director(
                state, altitude=target,
                vs_fpm=self._missed_capture_vs(
                    remaining, self.performance.climb_fpm),
                heading=hdg if hdg is not None else -1.0,
                speed_kt=(self.performance.goaround_kt
                          or self.state.climb_kt or 180.0))
        # Once level-ish at the missed altitude, reset for another pass --
        # unless the weather sent this one and the one before it, in
        # which case the destination is out and the alternate gets it.
        alt = state.altitude_ft or 0.0
        # Reaching the missed altitude is only the vertical half of the
        # published procedure. Without ATC vectors the coded lateral missed
        # still owns the aeroplane -- typically toward its hold -- so the
        # next-approach setup must not begin merely because the climb has
        # levelled. A vector-superseded or completed navigator is ``None``.
        lateral_done = self.state.missed_nav is None
        level = abs(alt - target) <= 250.0 \
            and abs(state.vertical_speed_fpm or 0.0) < 300.0
        overshot = bool(target) and 150.0 < alt - target <= 300.0
        if lateral_done and (level or overshot):
            self.state.stabilized = False
            self.state.configured = ""
            self._reset_terrain_tracking()
            # The missed is flown: the next approach's throttle is its
            # own, not held at climb power under the old missed height.
            self.state.missed_alt_ft = 0.0
            if self.state.divert_after_missed:
                self.state.divert_after_missed = False
                self._divert_after_go_arounds(state)
                return
            if self.state.weather_gas >= 2 and self._weather_reactions:
                self._divert_for_weather(state)
                return
            self.state.weather_ga_active = False
            self._goto_sub("intercept")
            self._emit("info", "Missed approach complete; setting up again",
                       "autonomous.go_around_done")
        elif elapsed > 300.0:
            # A go-around that will not climb is said about and flown
            # on -- erroring takes the FO's hands off in the air, which
            # is the worse of the two ways it can end.
            self._phase_overdue(
                "go_around", elapsed, 300.0,
                "The go-around is not climbing; still flying it")

    def _divert_after_go_arounds(self, state) -> None:
        """The fourth missed approach is not flown: the alternate is.

        Where there is a field in reach that can take the aeroplane the
        destination becomes it, re-planned the way an emergency's divert
        is; where there is none the flight is over, because the approach
        has already said everything it can.
        """
        dest = self._pick_alternate(state)
        if dest is None:
            self._set_error("Three go-arounds and no alternate in reach")
            return
        self._emit("info", f"Three go-arounds: diverting to {dest.ident}",
                   "autonomous.divert.go_arounds")
        if self.crew.transmit:
            with contextlib.suppress(Exception):
                self.crew.transmit(f"unable to land, diverting to "
                                   f"{dest.ident}")
        self.session.destination = dest
        self._route_diversion(state)

