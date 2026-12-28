from __future__ import annotations

import math
import time

from ._shared import (
    approach_flight,
    auto_nav,
    log,
    project,
    sqlite3,
)


class ApproachExecMixin:
    # -- the cleared approach, as a recipe ---------------------------------

    def _recipe_key(self, state) -> tuple:
        """What the recipe was resolved for: a new field, runway, request
        or controller-selected procedure is a new recipe.

        The first resolution often happens before the final clearance --
        in visual conditions it is then VISUAL -- while the radar controller
        later clears the ILS for the same runway. Keying only the runway
        kept that first visual recipe for the whole approach: the FO never
        tuned the ILS and flew the wrong vertical path instead.
        """
        dest = getattr(self.session, "destination", None)
        choice = getattr(self.session, "approach_choice", None)
        approach = getattr(choice, "approach", None)
        return (getattr(dest, "ident", "") or "",
                getattr(self.session, "arrival_runway", "") or "",
                getattr(self.session, "requested_approach", "") or "",
                getattr(approach, "name", "") or "",
                getattr(approach, "kind", "") or "",
                getattr(approach, "runway", "") or "",
                getattr(choice, "circle_to", "") or "",
                getattr(choice, "line", "") or "")

    def _approach_recipe(self, state):
        """The cleared approach resolved for flying, once per leg.

        approach_flight.resolve reads the controller's own choice off the
        session -- "ILS Zulu", "RNAV Yankee", "VOR-A" -- and turns it into
        a course, a final approach fix, minima and the navaid to tune.
        """
        key = self._recipe_key(state)
        if self.state.approach_recipe_tried \
                and key == self.state.approach_recipe_key:
            return self.state.approach_recipe
        self.state.approach_recipe_tried = True
        self.state.approach_recipe_key = key
        try:
            recipe = approach_flight.resolve(
                self.session, self.brain, self.navdb, state)
        except (sqlite3.Error, AttributeError, TypeError, ValueError,
                KeyError, IndexError, RuntimeError) as exc:
            log.info("approach recipe failed: %s", exc)
            recipe = None
        self.state.approach_recipe = recipe
        if recipe is not None:
            # The approach's own minima, not the ILS's 200 ft every
            # approach used to be judged against.
            self.state.minima_ft = recipe.minima_ft
            from ...logs import decision
            decision("autonomous_approach", airport=recipe.ident,
                     approach=recipe.name, family=recipe.family,
                     line=recipe.line or None,
                     approach_runway=recipe.approach_runway,
                     landing_runway=recipe.landing_runway,
                     navaid=recipe.navaid.ident if recipe.navaid else None,
                     freq_mhz=(round(recipe.navaid.freq_mhz, 3)
                               if recipe.navaid else None),
                     minima_ft=recipe.minima_ft,
                     circle_minima_ft=recipe.circle_minima_ft or None,
                     why=recipe.why or None)
        return recipe

    def _maybe_tune_nav(self, state, recipe, now: float) -> None:
        """NAV1 to the approach's navaid, once, with readback.

        The localizer, the VOR or the NDB the procedure is flown on -- the
        needles and the station callouts are only there if the radio is
        tuned, and until now nothing ever tuned it. Tried again every ten
        seconds until the frequency reads back; an aeroplane whose radios
        the FO cannot reach simply keeps the old guidance.
        """
        nav = getattr(recipe, "navaid", None) if recipe is not None else None
        if nav is None or not nav.freq_mhz:
            return
        sim = self.sim
        if sim is None or not getattr(sim, "connected", False):
            return
        ndb = nav.freq_mhz < 108.0 or str(getattr(nav, "kind", "")).upper() == "NDB"
        if ndb:
            adf_khz = round(nav.freq_mhz * 1000.0, 3)
            tuned_adf = float(getattr(state, "adf1_freq_khz", 0.0) or 0.0)
            if tuned_adf and abs(tuned_adf - adf_khz) < 0.5:
                if not self.state.approach_tuned:
                    self.state.approach_tuned = True
                    self._emit("info",
                               f"ADF1 showing {nav.ident} {adf_khz:.1f} kHz",
                               "autonomous.nav_tuned")
                return
            if now - self.state.nav_tune_at < 10.0:
                return
            self.state.nav_tune_at = now
            if hasattr(sim, "set_adf") and sim.set_adf(adf_khz, 1):
                # Real ADF readbacks are not yet universal across the two
                # simulators; a successful write is the command record here.
                self.state.approach_tuned = True
                self._emit("info",
                           f"Tuning ADF1 to {nav.ident} {adf_khz:.1f} kHz",
                           "autonomous.nav_tune")
            return
        tuned = float(getattr(state, "nav1_freq", 0.0) or 0.0)
        if tuned and abs(tuned - nav.freq_mhz) < 0.005:
            if not self.state.approach_tuned:
                self.state.approach_tuned = True
                self._emit("info",
                           f"NAV1 showing {nav.ident} "
                           f"{nav.freq_mhz:.3f} MHz",
                           "autonomous.nav_tuned")
            return
        if now - self.state.nav_tune_at < 10.0:
            return
        self.state.nav_tune_at = now
        if hasattr(sim, "set_nav") and sim.set_nav(nav.freq_mhz, 1):
            self._emit("info",
                       f"Tuning NAV1 to {nav.ident} {nav.freq_mhz:.3f} MHz",
                       "autonomous.nav_tune")

    @staticmethod
    def _nav1_matches(recipe, state) -> bool:
        """Whether NAV1 is tuned to the station these needles belong to.

        A live localizer flag is not evidence of the approach: the radio may
        still be showing the last field's ILS. Flying APR on it is worse
        than flying the computed path, so needle guidance is gated on the
        frequency readback matching the recipe's navaid. Where the procedure
        has no navaid frequency there is nothing safe to trust.
        """
        nav = getattr(recipe, "navaid", None) if recipe is not None else None
        if nav is None or not nav.freq_mhz:
            return False
        tuned = float(getattr(state, "nav1_freq", 0.0) or 0.0)
        return bool(tuned) and abs(tuned - nav.freq_mhz) < 0.005

    @staticmethod
    def _magnetic(true_heading: float, state) -> float:
        """A true course as the heading bug wants it: magnetic."""
        from ...navdata.magvar import to_magnetic, variation

        return to_magnetic(true_heading,
                           variation(state.latitude, state.longitude)) % 360.0

    def _fly_recipe(self, state, recipe, now: float) -> bool:
        """The cleared approach's own guidance; False for the fallback.

        What the aeroplane can actually fly decides the mode: an ILS with
        live needles gets the autopilot's approach mode; a localizer
        without a glideslope gets LOC mode and the path's vertical speed;
        everything else -- VOR, NDB, RNAV, an ILS whose needles never came
        alive -- is the computed final: the gate-FAF-threshold path flown
        by heading and a three-degree vertical speed.
        """
        d = self.director
        family = recipe.family
        on_station = self._nav1_matches(recipe, state)
        has_loc = on_station and bool(getattr(state, "nav1_has_localizer", False))
        has_gs = on_station and bool(getattr(state, "nav1_has_glideslope", False))

        # A circle, once it has started, owns the aeroplane until it is
        # back on the landing runway's final.
        if recipe.circling and self._circling(state, recipe):
            return self._fly_circle(state, recipe)
        if recipe.circling and getattr(self.state, "circle_done", False):
            # The published RNAV/VOR-A legs end at the missed-approach
            # point. Once the visual manoeuvre has put the aeroplane on
            # the landing runway, flying that same path again steers it
            # back off the runway it is trying to land on. The remainder
            # is an ordinary short final to the landing threshold.
            return self._fly_visual_final(state)

        if (family in ("ils", "loc") and self.session.ifr
                and self._until_established_floor(state, recipe)):
            # "Maintain three thousand until established" binds the
            # vertical even where the needles are awake. Until the final
            # is genuinely joined the computed path owns the intercept;
            # APR/LOC mode is armed after that, not instead of the level.
            self._fly_computed(state, recipe)
            return True

        if family == "ils" and has_loc and has_gs and self.session.ifr:
            d.approach(True)
            self.state.ap_apr_mode = True
            d.vs_hold(False)
            self.state.ap_vs_mode = False
            # The needles own the flight path, not the levers: approach
            # mode with no speed answer is a decelerating aeroplane on
            # the glide, whatever the descent left the throttle at.
            speed = self._approach_speed(state)
            if speed:
                d.speed(speed)
                eng_type = int(getattr(state, "engine_type", -1) if getattr(state, "engine_type", None) is not None else -1)
                has_at = (eng_type == 1 or bool(getattr(state, "autothrottle", False))
                          or (eng_type not in (0, 2, 3, 4, 5) and float(getattr(self.performance, "cruise_kt", 0.0) or 0.0) >= 280.0))
                at_on = bool(has_at and not getattr(self, "_at_distrusted", False))
                d.airspeed_hold(at_on)
                self.state.ap_speed_mode = at_on
                self._manage_throttle(state, speed)
            return True
        if family == "loc" and has_loc and self.session.ifr \
                and not getattr(recipe, "back_course", False):
            # The localizer for the lateral, the path for the vertical:
            # there is no glideslope on this approach to capture. A back
            # course is excluded: its needles sense reversed, and a
            # front-course hold on them flies away from the runway --
            # it takes the computed final like a VOR.
            d.localizer(True)
            self.state.ap_apr_mode = False
            self._fly_path_vertical(state, recipe)
            return True
        if family in ("ils", "loc", "vor", "ndb", "rnav"):
            self._fly_computed(state, recipe)
            return True
        return False

    # The deceleration the planned final slowdown is budgeted at, knots
    # per nautical mile: a configured light aeroplane on the glide sheds
    # far more at idle, but the schedule plans for the gentle end so the
    # slowdown begins while there is still room to be stable at the gate.
    APPROACH_DECEL_KT_NM = 6.0
    # The stabilization gate stands at a thousand feet over the field;
    # on the three-degree path that is a little over three miles. The
    # checklist's own figure is flown from a touch before it, with the
    # three-second stable window inside the margin.
    APPROACH_GATE_NM = 3.3
    # How far under the assigned figure the aeroplane may be before the
    # restriction is un-flyable: enough for servo lag and a gust, never
    # enough to turn "maintain" into "accelerate to".
    APPROACH_SPEED_LAG_KT = 12.0

    def _approach_speed(self, state) -> float:
        """The speed the approach is flown at: the controller's where
        one was given, eased down to Vapp over the miles the
        deceleration needs, and the checklist's own figure from there.

        "Maintain one-four-zero to four DME" is a reduction, never an
        increase: an aeroplane already under the figure is not
        accelerated to it -- on final that is the firewall-and-dive the
        stabilization gate then calls. The figure is held only while
        the aeroplane is at or above it; once the planned slowdown
        begins the assignment is retired (the deviation watch flags a
        speed below it) and the plan's anchor carries the glide to the
        gate without a step.
        """
        vapp = self._vapp(state) or self.performance.approach_kt
        assigned = float(self.session.assigned_speed_kt or 0.0)
        anchor = float(getattr(self.state, "speed_plan_anchor_kt", 0.0)
                       or 0.0)
        hold = assigned if assigned > 0.0 else anchor
        if hold <= 0.0:
            return vapp
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0)
                    or getattr(state, "ground_speed_kt", 0.0) or 0.0)
        if assigned > 0.0 and ias > 20.0 \
                and ias < hold - self.APPROACH_SPEED_LAG_KT \
                and getattr(self.state, "sub", "") == "final":
            # Already well under the figure on the final: the restriction
            # was issued to a faster aeroplane and is spent the way a
            # crew spends it -- unable, not accelerated to. On the
            # intercept the same gap is ordinary and the figure is flown.
            self.session.assigned_speed_kt = None
            self.state.speed_plan_anchor_kt = 0.0
            return vapp
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        if 0.0 < agl < 1500.0:
            # Inside the stabilization window the checklist's figure
            # governs wherever the distance measure disagrees -- the
            # call is made on height, so the speed has to be there first.
            self.session.assigned_speed_kt = None
            self.state.speed_plan_anchor_kt = 0.0
            return vapp
        distance = self._distance_to_landing_threshold_nm(state)
        delta = max(0.0, hold - vapp)
        span = delta / self.APPROACH_DECEL_KT_NM + 0.4
        start = self.APPROACH_GATE_NM + span
        if distance is not None and distance >= start \
                and assigned <= 0.0:
            # No live assignment and the aeroplane is back outside the
            # plan's window: the anchor belongs to a restriction that
            # was lifted or a pass that was gone around -- it does not
            # follow the aeroplane to the next one.
            self.state.speed_plan_anchor_kt = 0.0
            return vapp
        if distance is None or distance >= start:
            return hold
        if distance <= self.APPROACH_GATE_NM:
            self.session.assigned_speed_kt = None
            self.state.speed_plan_anchor_kt = 0.0
            return vapp
        target = vapp + delta * (distance - self.APPROACH_GATE_NM) / span
        if assigned > 0.0:
            # The slowdown is underway: the figure is spent, the plan's
            # anchor carries it from here so the watch does not flag a
            # deceleration the schedule itself ordered.
            self.session.assigned_speed_kt = None
            self.state.speed_plan_anchor_kt = hold
        return target

    def _path_vertical(self, state, recipe) -> float:
        """The vertical speed the three-degree path asks for here."""
        return self._three_degree_vs(
            state, recipe.threshold_lat, recipe.threshold_lon,
            recipe.field_elev_ft, recipe.final_course,
            angle_deg=getattr(recipe, "glide_angle_deg", 0.0) or 3.0)

    def _three_degree_vs(self, state, thr_lat: float, thr_lon: float,
                         elev_ft: float, course: float = -1.0,
                         angle_deg: float = 3.0) -> float:
        """The vertical speed that holds a three-degree path to a
        threshold: the path's own sink at this groundspeed, corrected by
        where the aeroplane sits against it. Shared by every final that
        has no glideslope needle -- the computed procedures and the
        visual alike -- so none of them descends by the clock alone.

        ``course`` is the final's true course where it is known: the
        distance is then measured along it, so an aeroplane past the
        threshold is over the runway, not a growing distance from a
        point behind it that the path would have it climb away from.
        """
        distance = None
        if getattr(state, "has_position", False):
            distance = state.distance_to(thr_lat, thr_lon)
            if course >= 0.0:
                distance = max(0.0, -auto_nav.align(
                    state.latitude, state.longitude, thr_lat, thr_lon,
                    course)["along_m"] / 1852.0)
        desired = (elev_ft + approach_flight.TCH_FT
                   + max(0.0, distance if distance is not None else 10.0)
                   * approach_flight.ft_per_nm(angle_deg))
        alt = state.altitude_ft or 0.0
        vs = approach_flight.sink_fpm(state.ground_speed_kt or 0.0,
                                       angle_deg)
        # One continuous proportional law the whole way, for the PID
        # configuration and the fallback alike. What it replaces was the
        # porpoising engine, twice over: the PID path deliberately
        # climbed back up to the path after every overshoot -- sink hard
        # past it, climb back out of it, sink again, a thousand feet a
        # minute either way with the integrator winding through it --
        # and the deadband steps underneath did the same in bang-bang.
        # A final is two minutes: the profile's own figure plus a share
        # of the error is all the correction there is time for, the
        # integrator is never given the chance to wind, and low on the
        # path the rate merely eases off -- climbing back up to a
        # glidepath low on final is a second unstable manoeuvre invented
        # inside the first.
        if self._use_pids:
            self._pid("vertical").reset()
        error = alt - desired
        # The cap is the envelope's own descent limit (or the profile's
        # published path, whichever is deeper), not a flat thousand feet
        # a minute: a steep published approach such as London City's
        # 5.5 degrees legitimately asks for more than that.
        limit = 1800.0
        try:
            profile = abs(float(self._limits(state).get("vs_dn_fpm", 0.0)
                                or 0.0))
            if profile > 0.0:
                limit = min(1800.0, max(1000.0, profile))
        except Exception:
            limit = 1800.0
        limit = max(limit, vs)
        vs = max(0.0, min(limit, vs + error * 2.0))
        return -vs

    def _vpa_distance_nm(self, recipe, steer) -> float | None:
        """Path miles still to run before the vertical path's anchor fix."""
        if not (getattr(recipe, "vpa_lat", 0.0)
                or getattr(recipe, "vpa_lon", 0.0)) or steer is None:
            return None
        path = approach_flight.legs(recipe)
        if len(path) < 2:
            return None
        anchor = min(
            range(len(path)),
            key=lambda i: approach_flight.haversine_nm(
                path[i][0], path[i][1], recipe.vpa_lat, recipe.vpa_lon))
        # The anchor should be one of the published fixes. If it is not,
        # do not invent a profile against a mismatched path.
        if approach_flight.haversine_nm(
                path[anchor][0], path[anchor][1],
                recipe.vpa_lat, recipe.vpa_lon) > 0.25:
            return None
        anchor_remaining_m = 0.0
        for i in range(anchor, len(path) - 1):
            anchor_remaining_m += approach_flight.haversine_nm(
                path[i][0], path[i][1], path[i + 1][0],
                path[i + 1][1]) * 1852.0
        remaining_m = float(steer.get("remaining_m") or 0.0)
        return max(0.0, (remaining_m - anchor_remaining_m) / 1852.0)

    def _vpa_vertical(self, state, recipe, steer) -> float | None:
        """Vertical speed on the published VPA, or None before it starts.

        This is the continuous path a baro-VNAV flies: the angle back
        upwards from its anchor fix, not a staircase that levels at every
        RF sample. It is armed only close enough to the anchor for the
        FAF-to-anchor segment; before the FAF the leg constraints govern.
        """
        angle = float(getattr(recipe, "glide_angle_deg", 0.0) or 0.0)
        anchor_alt = float(getattr(recipe, "vpa_alt_ft", 0.0) or 0.0)
        if angle <= 0.0 or anchor_alt <= 0.0:
            return None
        distance = self._vpa_distance_nm(recipe, steer)
        if distance is None:
            return None
        per_nm = approach_flight.ft_per_nm(angle)
        faf_alt = float(getattr(recipe, "faf_alt_ft", 0.0) or 0.0)
        faf_distance = (max(0.0, (faf_alt - anchor_alt) / per_nm)
                      if faf_alt > anchor_alt else 0.0)
        if faf_distance and distance > faf_distance + 0.75:
            return None
        desired = anchor_alt + distance * per_nm
        alt = state.altitude_ft or 0.0
        base = approach_flight.sink_fpm(state.ground_speed_kt or 0.0,
                                        angle)
        if alt < desired - 60.0:
            if self._use_pids:
                self._pid("vertical").reset()
            return 0.0
        if self._use_pids:
            corr = self._pid("vertical").update(alt - desired,
                                                measurement=-alt)
            return max(-1800.0, min(250.0, -base - corr))
        if alt > desired + 300.0:
            base = min(1800.0, base * 1.5)
        elif alt < desired - 150.0:
            return 0.0
        return -base

    def _recipe_vertical(self, state, recipe, steer=None) -> float:
        """The vertical speed the approach's own profile asks for here.

        Published legs carry their own steps: each fix's constraint is
        the target, flown to before the next is taken. A leg path that
        has run out -- the missed-approach point behind, the visual
        manoeuvre done -- falls back to the three-degree path to the
        threshold, which is where every other final comes from.
        """
        if not recipe.leg_path:
            return self._path_vertical(state, recipe)
        if steer is None:
            steer = self._procedure_steer(state, recipe, lookahead_m=1200.0)
        def _rollout_vs() -> float:
            if recipe.offset_final:
                alt_now = state.altitude_ft or 0.0
                # The MDA is a hard floor until the visual manoeuvre is
                # complete: the live LECO RNAV-A rolled past the MAPt and
                # simply kept descending on the runway line, arriving at
                # the circle entry a hundred feet over the ground. A
                # circling aeroplane levels at the MDA and stays there
                # until the landing runway is genuinely being flown.
                if not getattr(self.state, "circle_done", False):
                    mda = recipe.field_elev_ft + float(
                        recipe.circle_minima_ft or recipe.minima_ft
                        or 200.0)
                    vs = max(-500.0, min(400.0, (mda - alt_now) * 1.5))
                    if abs(mda - alt_now) <= 40.0:
                        vs = 0.0
                    return vs
                # Out of the visual manoeuvre the aeroplane sits at the
                # MDA -- under the three-degree path by construction, and
                # climbing back to it is not how a circling rollout ends.
                # It keeps coming down to the runway on the height it
                # has, the way the VPT's own profile does.
                agl = alt_now - recipe.field_elev_ft
                return -max(150.0, min(700.0, max(0.0, agl) * 0.9))
            return self._three_degree_vs(
                state, recipe.threshold_lat, recipe.threshold_lon,
                recipe.field_elev_ft, recipe.final_course,
                angle_deg=getattr(recipe, "glide_angle_deg", 0.0) or 3.0)

        if steer is None or steer.get("done"):
            return _rollout_vs()
        vpa = self._vpa_vertical(state, recipe, steer)
        if vpa is not None:
            return vpa
        pts = recipe.leg_path
        idx = int(steer.get("nearest", 0))
        if idx >= len(pts) - 1:
            # On the stretch legs() adds past the last fix -- the
            # missed-approach point to the threshold -- the profile is
            # the runway's three degrees again, not the MAPt's level.
            return _rollout_vs()
        idx = max(0, idx)
        # The constraint of the fix ahead is the target -- a step is
        # flown to, not stepped past.
        target = pts[min(idx + 1, len(pts) - 1)][2] or pts[-1][2] \
            or recipe.field_elev_ft
        alt = state.altitude_ft or 0.0
        if alt > target + 150.0:
            sink = approach_flight.sink_fpm(state.ground_speed_kt or 0.0)
            return -min(900.0, max(300.0, sink,
                                   (alt - target) * 0.6))
        if alt < target - 150.0:
            return min(300.0, (target - alt) * 0.5)
        return (target - alt) * 0.5

    def _fly_path_vertical(self, state, recipe) -> None:
        """Vertical speed and speed for a mode that owns the lateral."""
        vs = self._recipe_vertical(state, recipe)
        # A circling MDA is a floor for the whole final, not only past
        # the MAPt: the live LECO RNAV-A crossed it still descending on
        # the published legs and reached the visual manoeuvre a hundred
        # feet over the ground. Until the manoeuvre is complete the
        # aeroplane levels at the MDA and stays there.
        floor_capture = False
        selector = self._final_alt_bug(recipe.field_elev_ft)
        if getattr(recipe, "circling", False)                 and not getattr(self.state, "circle_done", False):
            floor = recipe.field_elev_ft + float(
                recipe.circle_minima_ft or recipe.minima_ft or 200.0)
            selector = max(selector, floor)
            floor_capture = True
            alt = float(state.altitude_ft or 0.0)
            if alt <= floor + 80.0:
                vs = max(vs, min(400.0, (floor - alt) * 1.5))
            now = time.monotonic()
            if now - float(getattr(self, "_vtrace_at", 0.0) or 0.0) >= 5.0:
                self._vtrace_at = now
                log.info("vertical trace: alt %.0f floor %.0f vs %.0f "
                         "circle_min %.0f minima %.0f elev %.0f "
                         "offset %s done %s circling %s",
                         alt, floor, vs,
                         float(recipe.circle_minima_ft or 0.0),
                         float(recipe.minima_ft or 0.0),
                         float(recipe.field_elev_ft or 0.0),
                         getattr(recipe, "offset_final", False),
                         getattr(self.state, "circle_done", False),
                         getattr(self.state, "circling", False))
        self._apply_flight_director(
            state, altitude=selector,
            vs_fpm=vs,
            speed_kt=self._approach_speed(state),
            max_sink_fpm=1800.0,
            arm_capture=floor_capture)

    def _established_on_final(self, state, recipe) -> bool:
        """Close on the final's course and centreline, strictly enough
        that "maintain ... until established" is genuinely spent."""
        frame = self._final_frame(state, recipe)
        if frame is None or not getattr(state, "has_position", False):
            return False
        t_lat, t_lon, course, _elev = frame
        where = auto_nav.align(state.latitude, state.longitude,
                               t_lat, t_lon, course)
        out = -where["along_m"] / 1852.0
        side = where["offset_m"] / 1852.0
        raw_track = getattr(state, "track_true", None)
        track = raw_track if raw_track is not None else (getattr(state, "heading_true", 0.0) or 0.0)
        off_course = abs((course - track + 540.0) % 360.0 - 180.0)
        return out > 0.0 and abs(side) <= 0.3 and off_course <= 20.0

    def _until_established_floor(self, state, recipe) -> float:
        """The level ATC required to be kept until established, or zero.

        Clearing the approach does not by itself spend "maintain three
        thousand until established": the final is first joined, then the
        published/needle descent releases the level. Once established the
        assignment is spent rather than kept as a false floor all the way
        to the flare.
        """
        floor = float(getattr(self.session, "assigned_altitude_ft", 0.0)
                      or 0.0)
        if floor <= 0.0:
            return 0.0
        if self._established_on_final(state, recipe):
            self.session.assigned_altitude_ft = None
            return 0.0
        return floor

    def _procedure_steer(self, state, recipe, lookahead_m: float):
        """Steering on the published path, with progress kept monotonic.

        Procedure shapes are not taxiways: feeder legs, procedure turns and
        the final can pass close beside one another. Pure nearest-segment
        steering may therefore jump backwards beside the runway -- the live
        LEST ILS final did exactly that at five miles and the heading bug
        swung from the inbound course to northwest. Once a segment has been
        reached the approach may sequence onward, never backward, until a
        new approach or a go-around starts the path again.
        """
        path = approach_flight.legs(recipe)
        key = (recipe.ident, recipe.name, recipe.approach_runway,
               recipe.landing_runway, len(path),
               tuple(path[0]) if path else None,
               tuple(path[-1]) if path else None,
               int(getattr(self.state, "go_arounds", 0) or 0))
        if getattr(self, "_procedure_path_key", None) != key:
            self._procedure_path_key = key
            self._procedure_path_index = 0
        start = max(0, min(int(getattr(self, "_procedure_path_index", 0)),
                           max(0, len(path) - 1)))
        if start:
            barriers = tuple(
                index - start for index in getattr(path, "barriers", ())
                if index >= start)
            follow = auto_nav.SteeringPath(path[start:], barriers=barriers)
        else:
            follow = path
        steer = auto_nav.path_steering(
            state.latitude, state.longitude, follow,
            lookahead_m=lookahead_m)
        if steer is not None:
            nearest = start + int(steer.get("nearest", 0))
            self._procedure_path_index = max(start, nearest)
            steer = dict(steer)
            steer["nearest"] = nearest
        return steer

    def _fly_computed(self, state, recipe) -> None:
        """The computed final: path steering for the lateral, the
        three-degree profile for the vertical. What an RNAV, a VOR, an NDB
        or an ILS whose needles never arrived all share -- the geometry is
        the same, the minima and the tuned station are what differ."""
        d = self.director
        d.localizer(False)
        if self.state.ap_apr_mode:
            # APR was flying this approach a moment ago; the needles are
            # gone or the procedure changed, and approach mode with no
            # guidance behind it is worse than none.
            d.approach(False)
            self.state.ap_apr_mode = False
        steer = self._procedure_steer(
            state, recipe,
            lookahead_m=max(400.0, min(2500.0, 926.0 * state.distance_to(
                recipe.threshold_lat, recipe.threshold_lon))))
        heading = steer.get("heading")
        if heading is None:
            heading = recipe.final_course
        heading = self._into_wind(state, heading)
        floor = self._until_established_floor(state, recipe)
        vs = self._recipe_vertical(state, recipe, steer)
        altitude = self._final_alt_bug(recipe.field_elev_ft)
        # A circling MDA is a hard floor for the whole final in this
        # mode too: the managed path carries the clamp, but a computed
        # final -- the way the live LECO RNAV-A King Air is actually
        # flown -- levelled at the MDA only while the procedural
        # constraints agreed, then fell through it at five hundred a
        # minute the moment the published path pointed at the runway.
        # The rate is tapered into the floor and the selector itself is
        # floored at it, so neither the rate law nor the autopilot's
        # own capture can carry the aeroplane below the minima before
        # the visual manoeuvre is complete.
        if getattr(recipe, "circling", False)                 and not getattr(self.state, "circle_done", False):
            mda = recipe.field_elev_ft + float(
                recipe.circle_minima_ft or recipe.minima_ft or 200.0)
            alt_now = self._flown_altitude_ft(state)
            vs = max(vs, min(400.0, (mda - alt_now) * 1.5))
            altitude = max(altitude, mda)
        if floor:
            altitude = max(altitude, floor)
            # The selector is the hard protection; the rate is also
            # tapered into the floor so VS-only/no-sim autopilots do not
            # simply sweep through it. The taper is not only a ceiling on
            # the sink: a computed final far below its own glideslope asks
            # for level flight while it waits for the path, and taking that
            # answer literally parked the aeroplane hundreds of feet above
            # the very "maintain until established" level it had not reached.
            # Above the floor there is therefore always a downward component
            # toward it; at or below it the descent stops and no climb is
            # invented.
            height_above = max(0.0, self._flown_altitude_ft(state) - floor)
            if height_above <= 0.0:
                vs = 0.0
            else:
                limited = -height_above * 2.0
                vs = max(vs, limited)
                if vs >= 0.0:
                    vs = limited
        floor_capture = bool(floor) or (
            getattr(recipe, "circling", False)
            and not getattr(self.state, "circle_done", False))
        self._apply_flight_director(
            state, altitude=altitude,
            vs_fpm=vs,
            heading=self._magnetic(heading, state),
            speed_kt=self._approach_speed(state),
            max_sink_fpm=1800.0,
            # A stepdown/MDA selector is a real level to capture; the low
            # runway selector after it is not.
            arm_capture=floor_capture)

    def _fly_visual_final(self, state) -> bool:
        """The final with no procedure behind it: the extended centreline
        tracked like a procedure leg and the three-degree path held by
        reference to the distance still to run. False where the runway
        is not known -- there is nothing to aim at.

        The descent used to be the path's sink rate flown from wherever
        the aeroplane happened to be: begun low, it met the ground short
        of the runway at exactly three degrees."""
        # The runway can change ends of the flight -- the departure's
        # pick still sits on the state coming in -- so the key check
        # inside _find_runway decides, not a blind "only when empty".
        self._find_runway(state)
        if self.state.runway_heading <= 0:
            return False
        rwy_hdg = self.state.runway_heading
        heading = self._magnetic(rwy_hdg, state)
        offset = None
        if getattr(state, "has_position", False):
            # The centreline is flown the way a localizer is flown:
            # the correction is the angle that closes the cross-track
            # error over the distance still to run, capped at a thirty-
            # degree intercept. Pure pursuit never did the last mile:
            # its lookahead stretches with the distance out, the intercept
            # shallows the closer the runway gets, and the aeroplane
            # arrives beside the centreline flying the right heading --
            # the live EDNK final touched down twenty-nine metres right
            # of it, off a runway fifteen metres wide, never having
            # been on the pavement at all.
            offset = self._centreline_offset_m(state)
            if offset is not None:
                # The correction reference is a fixed few hundred
                # metres, not a share of the distance still to run:
                # scaled by the range it is the direct line to the
                # threshold flown at a shallowing angle, and an offset
                # final never actually gets onto the line -- the way
                # the closed-loop circuit rejoin four hundred metres
                # off still had seventy in hand a mile out. A pilot
                # intercepts at a real angle and holds it until
                # established; seven hundred and fifty metres of
                # reference is that, capped at thirty degrees.
                # The capture is led, not followed: an intercept flown
                # at the angle the bare offset asks for is still being
                # flown when the line arrives, and the rollout's own
                # arc carries the nose through the course -- the live
                # LECO final crossing thirty degrees of intercept and
                # bursting twenty-seven out the far side, the whole
                # rest of the final spent buying it back. Close the
                # offset the aeroplane will have in a rollout's time
                # rather than the one it has now: convergence is
                # groundspeed along the intercept, and as the line
                # nears the angle shallows in time to be wings-level
                # on it instead of through it.
                offset_now = offset
                try:
                    gs_ms = float(getattr(state, "ground_speed_kt", 0.0)
                                  or 0.0) * 0.5144
                    raw_track = getattr(state, "track_true", None)
                    track = float(raw_track if raw_track is not None else (getattr(state, "heading_true", 0.0) or 0.0))
                    off_course = (track - rwy_hdg + 540.0) % 360.0 - 180.0
                    # Signed cross-track rate: converging moves the
                    # offset toward zero whichever side it is on, so the
                    # prediction needs no case work -- the geometry of
                    # the velocity vector carries the sign itself.
                    drift = gs_ms * math.sin(math.radians(off_course))
                    predicted = offset + drift * 6.0
                    # The prediction may not cross the line: a lead long
                    # enough to overshoot it is a lead into the rollout
                    # the law is trying to time, and the angle that
                    # remains is the capture's own shallow end.
                    if offset > 0.0:
                        predicted = max(0.0, predicted)
                    elif offset < 0.0:
                        predicted = min(0.0, predicted)
                    offset = predicted
                except Exception:
                    offset = offset_now
                corr = math.degrees(math.atan2(offset, 750.0))
                # Thirty degrees is the cap only while thirty degrees
                # can do the job. A visual final that joins two and a
                # half thousand metres off the line with two miles to
                # run cannot close it at thirty before the threshold --
                # the live LECO circle-to-land exactly, converging
                # gently all the way into the ground at twenty-two
                # degrees out. The angle the geometry actually wants is
                # the one that closes the offset over the distance
                # there is, with margin for the rollout, bounded between
                # the comfortable thirty and the steepest intercept a
                # light aeroplane still holds wings-level out of.
                cap = 30.0
                try:
                    dist_m = state.distance_to(
                        self.state.runway_lat, self.state.runway_lon)                         * 1852.0
                except Exception:
                    dist_m = 0.0
                if dist_m > 600.0:
                    need = math.degrees(math.asin(min(
                        1.0, abs(offset) / max(dist_m * 0.75, 1.0))))
                    cap = max(30.0, min(60.0, need + 8.0))
                corr = max(-cap, min(cap, corr))
                heading = self._magnetic(
                    self._into_wind(state, (rwy_hdg - corr) % 360.0),
                    state)
            else:
                gate = project(self.state.runway_lat, self.state.runway_lon,
                               (rwy_hdg + 180.0) % 360.0, 10.0)
                far = project(
                    self.state.runway_lat, self.state.runway_lon, rwy_hdg,
                    max(approach_flight.PAST_THRESHOLD_NM,
                        (self.state.runway_length_ft or 0.0) / 6076.0))
                steer = auto_nav.path_steering(
                    state.latitude, state.longitude, [gate, far],
                    lookahead_m=self._final_lookahead_m(state))
                if steer and steer.get("heading") is not None:
                    heading = self._magnetic(
                        self._into_wind(state, steer["heading"]), state)
        # The wheels are the landing's own: commanded every tick the way
        # the circle commands them, because the live LECO visual final
        # arrived at the flare with the handle back up and nobody owns
        # putting it down again once the circle has been left.
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        if agl < 1500.0 and self._gear_allowed(state) \
                and callable(getattr(self.director, "gear", None)):
            # Every tick, whatever the handle says: the switch is
            # idempotent, and a stale True default would otherwise keep
            # the command from ever firing.
            self.director.gear(True)
        field_elev = self._field_elevation(state)
        recipe = getattr(self.state, "approach_recipe", None)
        glide_angle = float(getattr(recipe, "glide_angle_deg", 0.0)
                            or 0.0) or 3.0
        vs_fpm = self._three_degree_vs(
            state, self.state.runway_lat, self.state.runway_lon,
            field_elev, rwy_hdg, angle_deg=glide_angle)
        if offset is not None and getattr(state, "has_position", False):
            # Do not come down off the circuit while still turning onto
            # the final. At a light-aircraft pattern height the old path
            # law descended through the thousand-foot gate during the
            # intercept itself, so a normal visual join was a mandatory
            # go-around before the centreline had ever been reached.
            # Hold what height remains until the line is made to the
            # stabilized-approach tolerance, with margin; above the gate
            # the descent continues while the intercept is flown.
            raw_track = getattr(state, "track_true", None)
            track = raw_track if raw_track is not None else (getattr(state, "heading_true", 0.0) or 0.0)
            course_err = abs((rwy_hdg - track + 540.0) % 360.0 - 180.0)
            try:
                to_go_m = state.distance_to(
                    self.state.runway_lat, self.state.runway_lon) * 1852.0
            except Exception:
                to_go_m = 0.0
            line_limit = max(25.0, to_go_m * 0.05)
            established = course_err <= 10.0 and abs(offset) <= line_limit
            height_above_field = (getattr(state, "altitude_ft", 0.0)
                                  or 0.0) - field_elev
            if height_above_field <= 0.0:
                height_above_field = float(
                    getattr(state, "altitude_agl_ft", 0.0) or 0.0)
            gate = 1000.0 if getattr(self.session, "ifr", True) else 500.0
            if not established and height_above_field <= gate + 200.0:
                vs_fpm = max(0.0, vs_fpm)
        self._apply_flight_director(
            state,
            altitude=self._final_alt_bug(field_elev),
            vs_fpm=vs_fpm,
            heading=heading,
            speed_kt=self._approach_speed(state),
            # The path law already presses to a thousand a minute when
            # the final is joined high; the envelope clamp was trimming
            # it back to five hundred the pass after, which is the
            # relax-then-go-around the live LECO final kept showing.
            max_sink_fpm=1800.0,
            # The field-height altitude bug is deliberately below the
            # descent path, not a level to capture. Arming it lets the
            # capture start hundreds of feet early and float the runway.
            arm_capture=False)
        return True

    def _final_lookahead_m(self, state) -> float:
        """How far ahead the final's steering point sits: long out on the
        approach, drawn in close to the runway so the last mile is flown
        on the centreline rather than toward a point beyond it."""
        if not getattr(state, "has_position", False) \
                or self.state.runway_heading <= 0:
            return 2000.0
        to_go_m = state.distance_to(self.state.runway_lat,
                                    self.state.runway_lon) * 1852.0
        return max(400.0, min(2500.0, to_go_m * 0.5))

    def _fly_short_final(self, state, now: float) -> None:
        """Below five hundred feet and cleared to land: the same guidance
        the approach flew, carried to the flare."""
        d = self.director
        recipe = self._approach_recipe(state)
        if recipe is not None and recipe.family != "visual"                 and not recipe.circling                 and self._fly_recipe(state, recipe, now):
            return
        has_ils = (
            getattr(state, "nav1_has_localizer", False)
            and getattr(state, "nav1_has_glideslope", False)
            and (recipe is None or (
                recipe.family != "visual" and not recipe.circling
                and self._nav1_matches(recipe, state)))
        )
        if has_ils and self.session.ifr:
            d.approach(True)
            self.state.ap_apr_mode = True
            vapp = self._vapp(state) or self.performance.approach_kt
            d.speed(vapp)
            eng_type = int(getattr(state, "engine_type", -1) if getattr(state, "engine_type", None) is not None else -1)
            has_at = (eng_type == 1 or bool(getattr(state, "autothrottle", False))
                      or (eng_type not in (0, 2, 3, 4, 5) and float(getattr(self.performance, "cruise_kt", 0.0) or 0.0) >= 280.0))
            at_on = bool(has_at and not getattr(self, "_at_distrusted", False))
            d.airspeed_hold(at_on)
            self.state.ap_speed_mode = at_on
            self._manage_throttle(state, vapp)
            return
        self._fly_visual_final(state)

    def _centreline_offset_m(self, state) -> float | None:
        """Metres right of the landing runway's centreline, or None where
        the runway or the position is not known."""
        if self.state.runway_heading <= 0                 or not getattr(state, "has_position", False):
            return None
        return auto_nav.align(
            state.latitude, state.longitude, self.state.runway_lat,
            self.state.runway_lon, self.state.runway_heading)["offset_m"]

    def _rollout_runway_remaining_m(self, state) -> float | None:
        """Metres of landing runway still ahead of the aeroplane.

        The rollout cannot be judged by speed alone: twenty knots is taxi
        speed with three thousand metres in front and far too much with
        eighty left. ``None`` means the runway frame is not known, never
        that the end does not matter.
        """
        if (self.state.runway_heading <= 0
                or not getattr(state, "has_position", False)
                or not getattr(self.state, "runway_length_ft", 0.0)):
            return None
        frame = auto_nav.align(
            state.latitude, state.longitude, self.state.runway_lat,
            self.state.runway_lon, self.state.runway_heading)
        return max(0.0, float(self.state.runway_length_ft) * 0.3048
                   - float(frame.get("along_m", 0.0) or 0.0))

    def _centreline_heading(self, state, max_cut_deg: float) -> float:
        """The true heading that holds the runway and closes on its
        centreline: the runway's own, cut toward the line by a degree
        for every few metres off it, capped -- a heading hold alone
        keeps the aeroplane parallel to the runway, which is how a
        rollout ends in the grass beside it."""
        rwy = self.state.runway_heading
        offset = self._centreline_offset_m(state)
        if offset is None or abs(offset) < 1.0:
            return rwy
        cut = max(-max_cut_deg, min(max_cut_deg, offset * 0.3))
        return (rwy - cut) % 360.0

    def _into_wind(self, state, course_true: float) -> float:
        """The heading that makes a course good: the course, plus the
        crab the aeroplane is wearing.

        The path steering answers with a direction to travel, and a
        heading bug set to it travels somewhere else in a crosswind --
        the aeroplane settles parallel to the final, downwind of it by
        the lookahead times the drift, and a ten-knot crosswind is the
        runway missed by a quarter mile. The drift is read off the
        difference between where the nose points and where the
        aeroplane goes, smoothed: the track is a slow figure.
        """
        track = getattr(state, "track_true", None)
        unavailable = getattr(state, "unavailable", ()) or ()
        gs = state.ground_speed_kt or 0.0
        if track is None or "track_true" in unavailable \
                or state.on_ground is not False or gs < 40.0:
            self._crab_deg = 0.0
            return course_true % 360.0
        raw = ((state.heading_true or 0.0) - track + 540.0) % 360.0 - 180.0
        raw = max(-30.0, min(30.0, raw))
        held = getattr(self, "_crab_deg", 0.0)
        self._crab_deg = held + (raw - held) * 0.15
        return (course_true + self._crab_deg) % 360.0

    def _final_frame(self, state, recipe):
        """(threshold lat, lon, course, field elevation) of the final
        being flown, or None where neither the recipe nor the runway
        says."""
        if recipe is not None and recipe.leg_path \
                and recipe.map_course > 0:
            # The published final's frame -- what "established" means on
            # an approach whose legs are known. The runway frame would
            # position onto an extended centreline the chart never flies;
            # an offset final like LECO's RNP 03 cannot be joined from it.
            return (recipe.map_lat, recipe.map_lon,
                    recipe.map_course, recipe.field_elev_ft)
        if recipe is not None and recipe.final_course > 0                 and (recipe.threshold_lat or recipe.threshold_lon):
            return (recipe.threshold_lat, recipe.threshold_lon,
                    recipe.final_course, recipe.field_elev_ft)
        # Same stale-departure case as _fly_visual_final: refresh on
        # every call, the method early-returns when the pick matches.
        self._find_runway(state)
        if self.state.runway_heading <= 0:
            return None
        return (self.state.runway_lat, self.state.runway_lon,
                self.state.runway_heading, self._field_elevation(state))

    def _join_final(self, state, recipe) -> bool:
        """Fly the aeroplane to where a final can be flown from; True
        while that is what this tick did.

        The final's guidance -- needles, computed path or the visual's
        centreline -- assumes an aeroplane out on the approach side and
        pointed roughly at the runway. One that is not -- upwind of the
        field after a missed approach, abeam it, arriving from behind
        it -- was steered at the runway anyway and let down toward a
        threshold it was flying away from. Such an aeroplane holds its
        altitude and positions first: on the controller's vector where
        one is assigned, otherwise round a circuit of its own --
        downwind, base, final -- the way it would be flown by hand.
        """
        frame = self._final_frame(state, recipe)
        if frame is None or not getattr(state, "has_position", False):
            self._rejoin_path = None
            return False
        t_lat, t_lon, course, elev = frame
        where = auto_nav.align(state.latitude, state.longitude,
                               t_lat, t_lon, course)
        out = -where["along_m"] / 1852.0
        side = where["offset_m"] / 1852.0
        raw_track = getattr(state, "track_true", None)
        track = raw_track if raw_track is not None else (state.heading_true or 0.0)
        off_course = abs((course - track + 540.0) % 360.0 - 180.0)
        length_nm = (self.state.runway_length_ft or 0.0) / 6076.0
        on_final = abs(side) <= max(0.0, out) + 0.5 and off_course <= 100.0
        if on_final and out > 0.0 and self.state.sub != "final":
            # Lateral alignment is not an approach by itself. After a
            # missed approach the aeroplane can re-enter the centreline
            # only a mile out still thousands of feet up: geometrically
            # "on final", physically a guaranteed dive at the threshold.
            # The EBSP no-sim chain did exactly that, rejoined inside a
            # mile at 2,200 ft above the field, then crossed the fence
            # hundreds high on every circuit. Such an arrival is not yet
            # a final; it positions again while there is still room.
            height_agl = float(getattr(state, "altitude_ft", 0.0) or 0.0) - elev
            if height_agl <= 0.0:
                height_agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
            # A final already being flown is the stabilised-approach
            # gates' business: far too high there is a go-around, not a
            # silent reposition. The published path angle sets the
            # height: a 5.5-degree steep final is not "too high" on the
            # three-degree model.
            angle = 0.0
            if recipe is not None:
                angle = float(getattr(recipe, "glide_angle_deg", 0.0) or 0.0)
            path_agl = (approach_flight.TCH_FT
                        + out * approach_flight.ft_per_nm(angle or 3.0))
            margin = max(500.0, out * 200.0)
            if height_agl > path_agl + margin:
                on_final = False

        light = self.performance.cruise_kt < 140.0
        fast = self.performance.cruise_kt >= 230.0
        pattern_ft = elev + (1000.0 if light else 1500.0)
        # The circuit is flown ten knots over the approach speed -- the
        # crew's own margin, which a speed the controller assigned is
        # not padded with: "speed one eight zero" is one eight zero.
        speed = self._approach_speed(state)
        if speed != float(self.session.assigned_speed_kt or 0.0):
            speed += 10.0
        assigned = self.session.assigned_heading

        # Out on the approach side inside the cone -- or already down the
        # last of it and over the runway itself, where the final's own
        # gates (and the go-around) own what happens next.
        # The over-the-runway repositioning guard belongs only to the
        # missed approach's re-entry, before final guidance has been
        # joined again. A positive short final on the retry is a landing --
        # or, when its own numbers say otherwise, a go-around -- never a
        # silent circuit reposition merely because an earlier approach
        # went around.
        missed_reentry = int(getattr(self.state, "go_arounds", 0) or 0) > 0 \
            and self.state.sub != "final"
        repositioning_overrun = missed_reentry and out < 0.0
        if on_final and (out >= 0.7 or (not repositioning_overrun
                                        and out > -max(length_nm, 0.5)
                                        and off_course <= 45.0
                                        and abs(side) <= 0.3)):
            if assigned is not None and assigned >= 0.0:
                # A vector survives the cone's edge: "right two nine
                # zero, cleared the approach" is flown until the final
                # is actually joined -- on the centreline, roughly on
                # course -- the way the intercept is flown by hand. The
                # angle's size alone is not the test: a seventy-degree
                # cut toward the line is still an intercept, while a
                # shallow heading pointed away from it never joins.
                joined = abs(side) <= 0.5 and off_course <= 45.0
                # The assigned heading is the heading bug's -- magnetic --
                # and the final's course is true. Measured against each
                # other raw they differ by the variation itself: Boston's
                # fourteen west pushed a lawful steep vector's cut over
                # the ninety-degree gate and the vector was retired as
                # diverging in the middle of the turn onto it.
                course_mag = self._magnetic(course, state) \
                    if getattr(state, "has_position", False) else course
                signed_cut = ((assigned - course_mag
                               + 540.0) % 360.0) - 180.0
                # Positive side is right of the final course, so it is
                # closed by a heading left of that course (negative cut);
                # the mirror applies from the left. A cut through ninety
                # degrees no longer has a useful along-final component.
                closing = (abs(signed_cut) < 90.0 and (
                    (side > 0.3 and signed_cut < -2.0)
                    or (side < -0.3 and signed_cut > 2.0)
                    or abs(side) <= 0.3))
                if not joined and closing:
                    target = max(self.session.assigned_altitude_ft
                                 or 0.0, pattern_ft)
                    self._rejoin_path = None
                    self._hold_level(state, target, assigned, speed)
                    return True
                # Joined -- or geometrically diverging for good: the vector
                # is spent, and with it the watch's reason to ask for it
                # back.
                self.session.assigned_heading = None
            self._rejoin_path = None
            return False

        if assigned is not None and assigned >= 0.0:
            broadcast = None
            try:
                broadcast = self._destination_broadcast(state, self.session)
            except Exception:
                broadcast = None
            if broadcast is not None:
                # A radar vector has an owner only while somebody remains
                # there to update it. On the destination CTAF/INFO channel
                # nobody can turn the pattern, clear the approach, or step
                # the flight down; holding the last assigned heading then
                # is not obedience, it is a straight line away from the
                # field. Retire the tactical assignment and let the crew's
                # own circuit positioning below sequence the arrival.
                self.session.assigned_heading = None
                self.session.assigned_altitude_ft = None
                self.session.assigned_speed_kt = None
                self.session.vector_leg = ""
                self.session.vector_side = None
                log.info("broadcast arrival: stale radar vector retired")
                assigned = None
            else:
                # Being vectored: the controller owns the heading and the
                # altitude until the final is there to be joined.
                target = max(self.session.assigned_altitude_ft or 0.0,
                             pattern_ft)
                self._rejoin_path = None
                self._hold_level(state, target, assigned, speed)
                return True

        if not getattr(self, "_rejoin_path", None):
            width = 1.0 if light else 2.0 if not fast else 2.5
            # The base leg sits where the three-degree path passes
            # through the circuit's height, so the final begins on it --
            # and never shorter than the final the width itself needs:
            # the intercept caps at thirty degrees, which closes the
            # width over width/tan30 of along-track, and the turn in
            # round the base consumes a mile or two of it before the
            # wings are even pointing down the final -- the live EDME
            # join, rolled out five miles out with two of width, still
            # closing when the threshold came. A final that cannot
            # close is a go-around designed in.
            geometry = width * 1.75 + 2.0 if light else                 width * 1.75 + 2.5 if not fast else width * 1.75 + 3.0
            base = max(3.0 if light else 5.0 if not fast else 6.0,
                       geometry)
            way = -1.0 if (self.session.pattern_direction
                           or "left") == "left" else 1.0
            if self.session.ifr or abs(side) > 0.3:
                # The side it is already on, unless it sits on the
                # centreline: then the circuit direction decides.
                way = (1.0 if side > 0 else -1.0)                     if abs(side) > 0.3 else way
            point = approach_flight.frame_point
            path = []
            if out < base:
                if out < 0.0:
                    path.append(point(t_lat, t_lon, course, 0.0,
                                      way * width))
                path.append(point(t_lat, t_lon, course, base, way * width))
                # The centreline point itself is not a fly-by waypoint:
                # steering at it until inside the reach radius flies the
                # whole base leg perpendicular to the final, then asks the
                # final guidance to make a ninety-degree turn at the line.
                # A pilot rolls the base-to-final turn in before the line.
                # Put the last circuit point one standard-rate turn radius
                # short of it instead; the final's intercept law owns the
                # rest of the capture. Speed is knots, the radius is its
                # nautical miles in a three-degree-per-second turn.
                turn_radius_nm = speed / 188.5
                lead_nm = min(abs(way * width) * 0.8, turn_radius_nm)
                path.append(point(t_lat, t_lon, course, base,
                                  way * lead_nm))
            else:
                path.append(point(t_lat, t_lon, course,
                                  min(out, 10.0), 0.0))
            path.append((t_lat, t_lon))
            self._rejoin_path = path
            self._rejoin_completed = False
            self._emit("info", "Positioning for the final",
                       "autonomous.rejoin_final")
        # One fix at a time, in order: the legs double back on each
        # other, and "the nearest leg" of a circuit is the wrong one for
        # half of it.
        path = self._rejoin_path
        if not path:
            # Every point sequenced past: the positioning is done and
            # the final's own guidance is what remains. Indexing the
            # empty list was the live LECO chain-killer -- an
            # IndexError in the last fix's shadow, a descent that never
            # stopped.
            self._rejoin_path = []
            return False
        reach = 0.3 if light else 0.6 if not fast else 1.0
        if len(path) == 1:
            if getattr(self, "_rejoin_completed", False):
                # The threshold is a sentinel, not a waypoint to steer at.
                # Once the genuine last circuit point has been consumed the
                # final's intercept and glidepath laws own the aeroplane;
                # resetting the circuit here was the live Bitburg loop that
                # repositioned again at the exact base-to-final handoff.
                self._rejoin_path = []
                self._rejoin_completed = False
                return False
            bearing = auto_nav.bearing_deg(
                state.latitude, state.longitude, *path[0])
            off = abs((bearing - track + 540.0) % 360.0 - 180.0)
            if off > 120.0:
                # Only the threshold itself is left and it is behind:
                # chasing it round is the two-minute wander the live
                # LECO re-entry traced. The positioning has collapsed;
                # scrap it and let the circuit be rebuilt from where
                # the aeroplane actually is.
                self._rejoin_path = []
                log.info("last circuit point behind the nose; "
                         "repositioning")
                return True
        # A point inside the turn circle is never reached and never
        # passed abeam: the bearing sits a constant few tens of degrees
        # off the nose while the aeroplane flies the circle round it --
        # the live EDME join orbited a base point for six minutes at a
        # steady thirty off the heading. Time on the point is the
        # honest test: a full circle at circuit speed is under two
        # minutes, and a point still ahead after that is being orbited,
        # not approached. Sequence past it -- the legs that follow are
        # the ones that matter.
        gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
        pursue_cap = max(60.0, min(120.0, 360.0 /
                                   max(1.5, (gs or 90.0) / 62.0)))
        since = getattr(self, "_circuit_pursue", None)
        if since is None or getattr(self, "_circuit_pursue_pt",
                                    None) != tuple(path[0]):
            self._circuit_pursue_pt = tuple(path[0])
            self._circuit_pursue = time.monotonic()
        elif time.monotonic() - since > pursue_cap:
            path.pop(0)
            self._circuit_pursue = None
            self._circuit_pursue_pt = None
            log.info("circuit point orbited, sequenced past, %d to go",
                     len(path))
            if not path:
                self._rejoin_path = []
                return True
        height_agl = float(getattr(state, "altitude_ft", 0.0) or 0.0) - elev
        if height_agl <= 0.0:
            height_agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        near_pattern = abs(height_agl - (pattern_ft - elev)) <= 500.0

        def complete_at_sentinel() -> bool:
            """The last real circuit point was consumed at circuit height.

            The threshold sentinel alone is not evidence that positioning
            worked: a close, very high re-entry can pass abeam the whole
            designed circuit without ever flying it. That shape is more
            positioning, not a final.
            """
            return len(path) == 1 and near_pattern

        while len(path) > 1:
            near = state.distance_to(*path[0])
            if near < reach:
                path.pop(0)
                if complete_at_sentinel():
                    self._rejoin_completed = True
                log.info("circuit point reached, %d to go", len(path))
                continue
            # Passed abeam counts as reached, the same fly-by the
            # enroute sequencing learned: a point that slips behind the
            # wing inside a mile and a half is turned for from where
            # the aeroplane is, not flown back to -- chasing it round
            # pulls the aeroplane inside its own turn circle, and the
            # base that never captured is the final that never
            # converges.
            bearing = auto_nav.bearing_deg(
                state.latitude, state.longitude, *path[0])
            raw_track = getattr(state, "track_true", None)
            track = raw_track if raw_track is not None else (state.heading_true or 0.0)
            off = abs((bearing - track + 540.0) % 360.0 - 180.0)
            if near < 1.5 and off > 100.0:
                path.pop(0)
                if complete_at_sentinel():
                    self._rejoin_completed = True
                log.info("circuit point passed abeam, %d to go",
                         len(path))
                continue
            # A point more than a hundred and twenty behind the nose is
            # stale geometry wherever it sits: the path was built for a
            # circuit entry the aeroplane never flew, and turning right
            # round for it is the two-minute wander away from the course
            # the live LECO re-entry traced verbatim. The final-intercept
            # point is the exception: it is deliberately behind the wing
            # through the base-to-final turn, and dropping it leaves only
            # the threshold, which collapses every circuit into another
            # repositioning loop. If the intercept is genuinely wrong the
            # orbit timer above abandons it after a full turn instead.
            if len(path) > 2 and off > 120.0:
                path.pop(0)
                log.info("circuit point behind the nose, sequenced "
                         "past, %d to go", len(path))
                continue
            break
        if len(path) == 1 and getattr(self, "_rejoin_completed", False):
            self._rejoin_path = []
            self._rejoin_completed = False
            return False
        heading = auto_nav.bearing_deg(state.latitude, state.longitude,
                                       *path[0])
        now_mono = time.monotonic()
        if now_mono - getattr(self, "_rejoin_trace_at", 0.0) >= 5.0:
            self._rejoin_trace_at = now_mono
            log.info(
                "rejoin trace: pts %d bearing %.0f hdg %.0f ias %.0f "
                "alt %.0f tgt %.0f dist %.1f",
                len(path), heading,
                float(getattr(state, "heading_true", 0.0) or 0.0),
                float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0),
                float(getattr(state, "altitude_ft", 0.0) or 0.0),
                pattern_ft, state.distance_to(*path[0]))
        self._hold_level(
            state, pattern_ft,
            self._magnetic(self._into_wind(state, heading), state), speed)
        return True

    def _hold_level(self, state, target_ft: float, heading: float,
                    speed_kt: float) -> None:
        """A heading, a speed and an altitude held or eased onto."""
        d = self.director
        d.localizer(False)
        # A heading flown through this hold is a heading-mode leg. NAV
        # left engaged keeps steering the FMS course while the bug says
        # otherwise -- exactly what a vector after a missed approach must
        # not do.
        d.nav(False)
        self.state.ap_nav_mode = False
        if self.state.ap_apr_mode:
            d.approach(False)
            self.state.ap_apr_mode = False
        alt = self._flown_altitude_ft(state)
        vs = 0.0
        if alt > target_ft + 100.0:
            vs = -500.0
        elif alt < target_ft - 100.0:
            vs = 500.0
        self._apply_flight_director(
            state, altitude=int(target_ft), vs_fpm=vs, heading=heading,
            speed_kt=speed_kt)

    @staticmethod
    def _final_alt_bug(elev_ft: float) -> float:
        """Where the altitude selector sits while a path is flown down:
        far enough under the runway that capture cannot own the flare.
        Left at the altitude the final was joined from, the autopilot's
        capture holds the aeroplane there and the path's vertical speed is
        never flown. A selector merely at field elevation is still a
        capture target: X-Plane begins that capture hundreds of feet early,
        which is exactly the high float a visual final must not have."""
        return max(1.0, float(elev_ft or 0.0) - 1000.0)

