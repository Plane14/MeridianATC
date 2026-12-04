"""Ground handling, directional steering, brake assist, and power-lever control."""

from __future__ import annotations

import contextlib

from ..adaptive_axis import (
    authority_for_band,
    committed_error,
    heading_error_deg,
    slew_toward,
)
from ..aircraft_class import (
    PISTON_SINGLE,
    PISTON_TWIN,
    SIM_PISTON,
    SIM_TURBOPROP,
    TURBOPROP_SINGLE,
    TURBOPROP_TWIN,
)
from ._shared import (
    _gs_band,
    _nws_fade,
    _yaw_rate_cap,
    log,
    real_adapter,
    time,
)


class GroundControlMixin:
    """Taxi, takeoff roll, rollout, steering, braking, and lever slew control."""

    # Maximum pedal deflection delta per tick at the fast control cadence.
    _PEDAL_SLEW = 0.15

    def _configure_for_takeoff(self, state) -> None:
        """Set flaps, trim, lights for takeoff."""
        d = self.director
        takeoff_flaps = self.performance.takeoff_flaps
        d.flaps(takeoff_flaps if takeoff_flaps >= 0.0 else 0.25)
        d.landing_light(True)
        d.strobes(True)

    def _slew_lever(self, want: float, up_per_s: float = 0.20,
                    down_per_s: float = 0.60) -> float:
        """Move lever toward ``want`` at human rate rather than jumping stops."""
        now = time.monotonic()
        last_at = getattr(self, "_lever_at", 0.0)
        dt = max(0.0, min(now - last_at, 1.0)) if last_at else 0.0
        self._lever_at = now
        prev = float(getattr(self, "_last_lever", 0.0) or 0.0)
        lever = slew_toward(prev, want, dt, up_per_s, down_per_s, 0.0, 1.0)
        self._last_lever = lever
        return lever

    def _turn_rate(self, hdg: float) -> float:
        """Smoothed ground/heading turn rate in degrees per second."""
        now = time.monotonic()
        last_at = getattr(self, "_steer_hdg_at", 0.0)
        prev = getattr(self, "_steer_last_hdg", None)
        self._steer_hdg_at = now
        self._steer_last_hdg = hdg
        if prev is None or not last_at:
            return 0.0
        dt = now - last_at
        if dt <= 0.0:
            return 0.0
        self._steer_dt = dt
        raw = heading_error_deg(hdg, prev) / dt
        raw = max(-90.0, min(90.0, raw))
        rate = 0.5 * getattr(self, "_turn_rate_dps", 0.0) + 0.5 * raw
        self._turn_rate_dps = rate
        return rate

    def _steer_lead(self, err: float, rate: float) -> float:
        """Lead heading error by a bounded loop horizon."""
        horizon = max(0.5, min(1.5, 1.5 * getattr(self, "_steer_dt", 2.0)))
        return err - rate * horizon

    def _pedal_dir(self) -> float:
        """Signed multiplier accounting for inverted steering axes."""
        return -1.0 if getattr(self, "_pedal_flip", False) else 1.0

    def _pedal_check(self, demand: float, rate: float,
                     gs: float, vote: bool = True) -> None:
        """Adapt yaw authority per groundspeed band and flip polarity if inverted."""
        prev = getattr(self, "_pedal_demand", 0.0)
        self._pedal_demand = demand
        streak = getattr(self, "_demand_streak", 0)
        streak = streak + 1 if prev and (demand > 0.0) == (prev > 0.0) else 0
        self._demand_streak = streak
        if abs(prev) >= 0.15 and abs(rate) >= 3.0 and gs >= 1.0 \
                and streak >= 2 and rate * prev > 0.0:
            sample = abs(rate) / abs(prev)
            if 5.0 <= sample <= 50.0 and abs(rate) <= 45.0:
                band = _gs_band(gs)
                bands = getattr(self, "_yaw_authority_b", None)
                if bands is None:
                    bands = self._yaw_authority_b = {}
                learned = bands.get(band, 0.0)
                bands[band] = sample if learned <= 0.0 else 0.5 * learned + 0.5 * sample
                self._yaw_authority = bands[band]
                adapt = getattr(self, "_adapt", None)
                if adapt is not None:
                    adapt.learn(f"steer.authority.{band}", bands[band], blend=0.5)
                    adapt.learn("steer.authority", bands[band], blend=0.5)
        est = self._yaw_authority_at(gs)
        if abs(prev) >= 0.15 and gs >= 1.0 \
                and abs(rate) < 0.30 * abs(prev) * est \
                and (rate * prev <= 0.0 or abs(rate) <= 0.5):
            weak = getattr(self, "_weak_streak", 0) + 1
        else:
            weak = 0
        self._weak_streak = weak
        if weak >= 6:
            self._weak_streak = 0
            band = _gs_band(gs)
            bands = getattr(self, "_yaw_authority_b", None)
            if bands is not None and bands.get(band, 0.0) > 0.0:
                bands[band] = max(5.0, bands[band] * 0.85)
                learned = bands[band]
            else:
                learned = max(5.0, getattr(self, "_yaw_authority", 0.0) * 0.85 or 25.0)
            self._yaw_authority = learned
            adapt = getattr(self, "_adapt", None)
            if adapt is not None:
                adapt.learn(f"steer.authority.{band}", learned, blend=0.5)
                adapt.learn("steer.authority", learned, blend=0.5)
        # Polarity evidence is not reserved for full pedal and a fast swing.
        # At taxi-in the demand may be only a couple of tenths and the answer
        # a slow creep; held the wrong way, that is still the axis answering
        # backwards, and waiting for a large rate leaves the aeroplane driving
        # itself onto the grass before the flip is even considered.
        if not vote or abs(prev) < 0.1 or abs(rate) < 1.0 \
                or gs < 0.5 or streak < 3:
            return
        adapt = getattr(self, "_adapt", None)
        votes = getattr(self, "_pedal_votes", 0)
        same_way = (rate > 0.0) == (prev > 0.0)
        if same_way and (abs(prev) < 0.3 or abs(rate) < 3.0):
            return
        votes += 1 if same_way else -1
        if votes <= -5:
            self._pedal_flip = not getattr(self, "_pedal_flip", False)
            votes = 3
            log.warning("steering axis answers backwards on this model; pedal sign flipped")
            if adapt is not None:
                adapt.set("steer.flip", 1.0 if self._pedal_flip else 0.0)
                from .. import adaptation
                adaptation.save(force=True)
        self._pedal_votes = votes
        if adapt is not None:
            adapt.learn_votes("steer", votes)

    def _yaw_authority_at(self, gs: float) -> float:
        """Degrees/s of yaw per unit of pedal at groundspeed ``gs``."""
        return authority_for_band(
            getattr(self, "_yaw_authority_b", None),
            getattr(self, "_yaw_authority", 0.0),
            gs,
            default=30.0,
            floor=5.0,
        )

    def _brake_authority_at(self, gs: float) -> float:
        got = authority_for_band(
            getattr(self, "_brake_authority_b", None),
            0.0,
            gs,
            default=80.0,
            floor=15.0,
        )
        return max(15.0, min(160.0, got))

    def _brake_check(self, signed_amount: float, rate: float,
                     gs: float) -> None:
        prev = getattr(self, "_brake_demand", 0.0)
        self._brake_demand = signed_amount
        if abs(prev) < 0.025 or abs(rate) < 1.5 or gs < 1.0 or rate * prev <= 0.0:
            return
        sample = abs(rate) / abs(prev)
        if not 15.0 <= sample <= 160.0 or abs(rate) > 45.0:
            return
        band = _gs_band(gs)
        bands = getattr(self, "_brake_authority_b", None)
        if bands is None:
            bands = self._brake_authority_b = {}
        learned = bands.get(band, 0.0)
        bands[band] = sample if learned <= 0.0 else 0.5 * learned + 0.5 * sample
        adapt = getattr(self, "_adapt", None)
        if adapt is not None:
            adapt.learn(f"brake.authority.{band}", bands[band], blend=0.5)

    def _ground_directional(self, state, want_hdg: float, gs: float,
                            rate_cap: float = 5.0, pedal_max: float = 0.4,
                            demand: float = 1.0, rate_damp: float = 1.0,
                            err_share: float = 0.3,
                            err_gain: float = 0.02,
                            allow_learn: bool = True) -> float:
        """Signed pedal demand holding heading on a fast roll or de-crab."""
        hdg = state.heading_true or 0.0
        err = heading_error_deg(want_hdg, hdg)
        rate = self._turn_rate(hdg)
        lead = self._steer_lead(err, rate * rate_damp)
        want_rate = max(-rate_cap, min(rate_cap, lead / 4.0 * max(0.6, min(1.35, demand))))
        authority = self._yaw_authority_at(gs)
        pedal = max(-pedal_max, min(pedal_max, (want_rate - rate * rate_damp) / authority))
        if pedal * err > 0.0:
            pedal = max(-pedal_max, min(
                pedal_max, pedal + max(-err_share, min(err_share, err * err_gain))))
        if abs(err) < 0.8 and abs(rate) < 1.0:
            pedal = 0.0
        prev_pedal = getattr(self, "_roll_pedal_out", 0.0)
        pedal = prev_pedal + 0.35 * (pedal - prev_pedal)
        step = max(-self._PEDAL_SLEW, min(self._PEDAL_SLEW, pedal - prev_pedal))
        pedal = self._roll_pedal_out = prev_pedal + step
        if allow_learn and getattr(state, "on_ground", True):
            self._pedal_check(pedal, rate, gs, vote=False)
        return pedal * self._pedal_dir()

    def _takeoff_directional(self, state, want_hdg: float,
                             gs: float) -> float:
        """Physical pedal demand for the takeoff roll.

        The taxi servo is deliberately predictive over a multi-second
        horizon because nosewheel steering at walking pace has almost no
        aerodynamic lag. Reusing that horizon at eighty knots makes the
        roll chase its own yaw rate: the live King Air swung thirty
        degrees either side of the centreline while the pedal never
        meaningfully reversed. A takeoff roll is instead flown as a
        small proportional heading correction with direct yaw-rate
        damping. Positive logic is right rudder; the model's polarity
        flip is applied here, once, and the caller writes the result.
        """
        err = heading_error_deg(want_hdg, state.heading_true or 0.0)
        rate = self._turn_rate(state.heading_true or 0.0)
        logical = err * 0.012 - rate * 0.022
        logical += self._right_foot(state)
        limit = 0.35 if gs < 30.0 else 0.25
        logical = max(-limit, min(limit, logical))
        prev = getattr(self, "_takeoff_pedal_out", 0.0)
        step = max(-0.06, min(0.06, logical - prev))
        logical = self._takeoff_pedal_out = prev + step
        return logical * self._pedal_dir()

    def _prop_rotation_balance(self, state) -> float:
        """Signed propeller-turning moment (+1 clockwise to -1 opposite)."""
        raw_type = getattr(state, "engine_type", -1)
        engine_type = -1 if raw_type is None else int(raw_type)
        if engine_type in (SIM_PISTON, SIM_TURBOPROP):
            propellered = True
        elif engine_type >= 0:
            propellered = False
        else:
            aircraft_class = getattr(self, "_aircraft_class", "")
            propellered = not aircraft_class or aircraft_class in (
                PISTON_SINGLE, PISTON_TWIN,
                TURBOPROP_SINGLE, TURBOPROP_TWIN)
        if not propellered:
            return 0.0
        count = max(0, min(16, int(getattr(state, "engine_count", 0) or 0)))
        directions = []
        for value in getattr(state, "prop_rotation_dirs", ()):
            try:
                directions.append(1.0 if float(value) >= 0.0 else -1.0)
            except (TypeError, ValueError):
                continue
        if count:
            directions.extend([1.0] * (count - len(directions)))
            directions = directions[:count]
        if not directions:
            directions = [1.0]
        return sum(directions) / len(directions)

    def _right_foot(self, state) -> float:
        """Standing rudder feedforward for propeller P-factor/torque during takeoff roll."""
        throttle = max(0.0, min(1.0, (getattr(state, "throttle_pct", 0.0) or 0.0) / 100.0))
        ias = (getattr(state, "indicated_airspeed_kt", 0.0)
               or getattr(state, "ground_speed_kt", 0.0) or 0.0)
        rotate = ((getattr(self.state, "rotate_speed_kt", 0.0) or 0.0) or 55.0)
        balance = self._prop_rotation_balance(state)
        return 0.05 * throttle * balance * max(0.0, 1.0 - ias / max(1.0, rotate))

    def _roll_aileron(self, state, gs_kt: float, takeoff: bool) -> float:
        """Aileron into the crosswind during takeoff/landing ground roll."""
        xwind = float(getattr(state, "aircraft_wind_x_kt", 0.0) or 0.0)
        rotate = max(40.0, float(self.performance.rotate_kt or 60.0))
        if takeoff:
            scale = max(0.0, 1.0 - 0.9 * gs_kt / rotate)
        else:
            scale = max(0.15, min(1.0, 1.5 - gs_kt / 60.0))
        return max(-0.3, min(0.3, -xwind * 0.02)) * scale

    def _breakaway_lever(self) -> float:
        """Momentary throttle lever target to start rolling from a standstill."""
        adapt = getattr(self, "_adapt", None)
        learned = adapt.value("taxi.breakaway", 0.0) if adapt is not None else 0.0
        if learned >= 0.15:
            return max(0.15, min(0.50, learned))
        cruise = self.performance.cruise_kt
        if cruise >= 230.0:
            return 0.38
        if cruise >= 140.0:
            return 0.30
        return 0.22

    def _prop_levers(self, prop: float = 1.0, mixture: float = 1.0) -> None:
        """Set prop/mixture/condition levers forward for prop aircraft only."""
        from .. import aircraft_class as ac
        cls = getattr(self, "_aircraft_class", "")
        if cls not in (ac.PISTON_SINGLE, ac.PISTON_TWIN,
                       ac.TURBOPROP_SINGLE, ac.TURBOPROP_TWIN):
            return
        d = self.director
        d.prop(prop)
        d.mixture(mixture)
        if cls in (ac.TURBOPROP_SINGLE, ac.TURBOPROP_TWIN):
            d.condition(2.0)

    def _set_takeoff_power(self, state=None) -> None:
        """Advance power progressively to takeoff rating and notify model adapter."""
        d = self.director
        self._prop_levers(mixture=self._takeoff_mixture(state))
        cap = self._engine_limit_cap(state, takeoff=True) if state is not None else 1.0
        from .. import aircraft_class as ac
        rate = (0.18 if getattr(self, "_aircraft_class", "") in (
                    ac.TURBOPROP_SINGLE, ac.TURBOPROP_TWIN) else 0.45)
        lever = self._slew_lever(min(1.0, cap), up_per_s=rate)
        d.throttle(lever)
        if lever >= 1.0 and cap >= 0.99:
            d.takeoff_power()
        if cap >= 0.99:
            d.toga(True)
        adapter = real_adapter(d)
        if adapter is not None:
            with contextlib.suppress(Exception):
                adapter.on_takeoff_power(state)

    def _takeoff_mixture(self, state) -> float:
        """Rich takeoff mixture at sea level, leaned at high density altitude."""
        from .. import aircraft_class as ac
        if getattr(self, "_aircraft_class", "") not in (
                ac.PISTON_SINGLE, ac.PISTON_TWIN) or state is None:
            return 1.0
        density_alt = self._density_altitude(state)
        if density_alt is not None and density_alt > 3000.0:
            return 0.8
        return 1.0

    def _airborne_confirmed(self, state, now: float) -> bool:
        """Debounce on_ground=False for >= 0.8s before treating liftoff as real."""
        if state.on_ground is not False:
            self._off_ground_since = 0.0
            return False
        since = getattr(self, "_off_ground_since", 0.0)
        if not since:
            self._off_ground_since = now
            return False
        return now - since >= 0.8

    def _roll_note(self, state, ias: float, rotate_at: float, sub: str) -> None:
        """Log takeoff roll telemetry."""
        gs = state.ground_speed_kt or 0.0
        pitch = float(getattr(state, "pitch_deg", 0.0) or 0.0)
        vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        along = getattr(self, "_roll_along", None)
        left = getattr(self, "_roll_left", None)
        pedal = getattr(self, "_roll_demand", None)
        dist = (f" along {along:.0f} m left {left:.0f} m"
                if along is not None and left is not None else "")
        ask = f" pedal {pedal:+.2f}" if pedal is not None else ""
        log.info(
            "%s: ias %.1f gs %.1f pitch %+.1f vs %+.0f rotate %.0f%s%s",
            sub, ias, gs, pitch, vs, rotate_at, dist, ask)

    def _stuck_probe(self, state, now: float) -> int:
        """Escalate breakaway power gradually when wheels refuse to roll."""
        if (state.ground_speed_kt or 0.0) > 1.0:
            self._ground_still_since = 0.0
            return 0
        if not getattr(self, "_ground_still_since", 0.0):
            self._ground_still_since = now
            return 0
        stuck = now - self._ground_still_since
        if stuck <= 12.0:
            return 0
        return min(4, int((stuck - 12.0) // 20.0) + 1)

    def _ground_steer_limit(self, state) -> float:
        """Speed-tapered rudder/nosewheel deflection limit."""
        if not state.on_ground:
            return 0.5
        gs = state.ground_speed_kt or 0.0
        if gs >= 35.0:
            return 0.15
        return max(0.15, 0.5 - gs * 0.012)

    def _steer(self, state, desired_hdg: float, target_kt: float,
               max_aileron: float = 0.35, demand: float = 1.0,
               brake_turn: bool = False,
               brake_margin_kt: float = 4.0) -> None:
        """Hand-fly heading and speed on the ground or in visual taxi/lineup."""
        d = self.director
        d.parking_brake(False)
        self._prop_levers()
        hdg = state.heading_true or 0.0
        prev_want = getattr(self, "_steer_want", None)
        if prev_want is not None:
            jump = heading_error_deg(desired_hdg, prev_want)
            step = min(abs(jump), max(10.0, 0.45 * abs(jump)))
            desired_hdg = (prev_want + (step if jump >= 0.0 else -step)) % 360.0
        self._steer_want = desired_hdg
        err = heading_error_deg(desired_hdg, hdg)
        err, self._turn_commit = committed_error(err, getattr(self, "_turn_commit", 0))
        commit = self._turn_commit
        rate = self._turn_rate(hdg)
        gs = state.ground_speed_kt or 0.0
        tail = False
        castor = False
        if state.on_ground:
            from .. import tailwheel
            tail = tailwheel.is_tailwheel(state)
            castor = tailwheel.is_castoring(state)
        if state.on_ground and gs > 6.0 and abs(rate) > 6.0 and abs(err) > 8.0:
            target_kt = min(target_kt, 4.0)
        rate_cap = _yaw_rate_cap(gs)
        authority = self._yaw_authority_at(gs)
        limit = self._ground_steer_limit(state)
        rate_cap = min(rate_cap, max(2.0, authority * limit * 0.9))
        want_rate = max(-rate_cap, min(
            rate_cap,
            self._steer_lead(err, rate) / 4.0
            * max(0.6, min(1.35, demand * (1.2 if commit else 1.0)))))
        rate_need = 1.5 * want_rate - 0.5 * rate
        rudder = max(-0.5, min(0.5, rate_need / authority))
        if rudder * err > 0.0:
            rudder += max(-0.3, min(0.3, err * 0.015))
        rudder = max(-limit, min(limit, rudder))
        if state.on_ground and target_kt > 0.0 and gs < 1.5:
            # A nosewheel at full lock is a chock before the wheels are
            # rolling: the LOWS grass recovery sat at high power without
            # moving while the steering was held at the stop. Ease the
            # castor enough to break away; once rolling, the turn can be
            # tightened again.
            breakaway_limit = 0.20 + 0.20 * max(0.0, gs) / 1.5
            rudder = max(-breakaway_limit, min(breakaway_limit, rudder))
        sharp_low_speed_turn = gs < 4.0 and abs(err) >= 25.0
        if state.on_ground and not castor \
                and not (brake_turn or commit or abs(err) >= 45.0
                         or sharp_low_speed_turn):
            tracking_cap = max(0.08, min(limit, 0.07 + min(30.0, abs(err)) * 0.004))
            if gs > 8.0:
                tracking_cap = min(tracking_cap, max(0.09, 0.24 - (gs - 8.0) * 0.008))
            rudder = max(-tracking_cap, min(tracking_cap, rudder))
        if abs(err) < 1.5 and abs(rate) < 1.0:
            rudder = 0.0
        prev_pedal = getattr(self, "_pedal_out", 0.0)
        step = rudder - prev_pedal
        slew = self._PEDAL_SLEW
        if rudder * prev_pedal < 0.0 or (rudder and abs(rudder) < abs(prev_pedal)):
            slew *= 3.0
        step = max(-slew, min(slew, step))
        rudder = self._pedal_out = prev_pedal + step
        sent = rudder * self._pedal_dir()
        log.info(
            "steer: hdg %.0f want %.0f err %+.0f rate %+.1f "
            "pedal %+.2f gs %.1f->%.1f kt at %.5f %.5f thr %.0f",
            hdg, desired_hdg, err, rate, sent, gs, target_kt,
            getattr(state, "latitude", 0.0) or 0.0,
            getattr(state, "longitude", 0.0) or 0.0,
            getattr(state, "throttle_pct", 0.0) or 0.0)
        now = time.monotonic()
        probe = self._stuck_probe(state, now)
        add_left, add_right = (0.0, 0.0)
        signed_brake = 0.0
        # Brakes cannot create the breakaway motion a stopped turn needs;
        # held on the inside wheel they are a chock, exactly as the LOWS
        # grass recovery showed at full power. Differential braking is
        # therefore only a rolling-turn aid.
        using_diff_brake = bool(
            state.on_ground and (tail or castor or self._turn_commit or brake_turn)
            and gs >= 1.0
        )
        if using_diff_brake:
            if castor:
                brake_rate = max(-rate_cap, min(rate_cap, rate_need))
                brake_amount = (0.0 if abs(brake_rate) < 0.75 else
                                min(0.25, abs(brake_rate) / self._brake_authority_at(gs)))
                add_left, add_right = ((0.0, brake_amount)
                                       if brake_rate > 0.0 else
                                       (brake_amount, 0.0))
                signed_brake = brake_amount if brake_rate > 0.0 else -brake_amount
            else:
                add_left, add_right = tailwheel.brake_assist(rudder, gs)
                signed_brake = add_right if add_right > 0.0 else -add_left
        # Pause rudder authority/polarity learning while differential brakes or
        # tailwheel S-turns inject unmodeled yaw moments.
        diff_braking = (add_left > 0.0 or add_right > 0.0)
        if not diff_braking and not (tail and gs < 15.0):
            pedal_rate = 0.0 if castor and gs < 25.0 else rate
            self._pedal_check(rudder, pedal_rate, gs, vote=not (castor and gs < 25.0))
        d.rudder(sent)
        if not castor:
            d.steering(sent * _nws_fade(gs))
        if state.on_ground and gs < 25.0:
            elevator, aileron = tailwheel.taxi_controls(
                getattr(state, "ambient_wind_direction", 0.0) or 0.0,
                getattr(state, "ambient_wind_velocity", 0.0) or 0.0,
                hdg, tail)
            d.elevator(elevator)
            d.aileron(aileron)
        if self._use_pids:
            try:
                want = self._pid("taxi").update(
                    target_kt - gs,
                    measurement=gs,
                    learn=not (bool(probe) or target_kt <= 0.0),
                )
            except TypeError:
                want = self._pid("taxi").update(target_kt - gs, measurement=gs)
            if gs > target_kt + 4.0 and state.on_ground:
                want = 0.0
                self._pid("taxi").reset(0.0)
        elif gs < target_kt - 2.0:
            want = max(0.05, min(0.6, 0.10 + (target_kt - gs) * 0.01))
        elif gs > target_kt + 4.0 and state.on_ground:
            want = 0.0
        else:
            want = self._last_lever
        if state.on_ground and target_kt > 0.0 and gs < 2.0 and want > 0.0:
            want = max(want, self._breakaway_lever())
        if probe:
            want = max(want, self._breakaway_lever() + 0.20 * (probe - 1))
            lever = self._slew_lever(min(want, 1.0), up_per_s=0.25, down_per_s=0.15)
        else:
            lever = self._slew_lever(max(0.0, min(0.6, want)), up_per_s=0.05, down_per_s=0.15)
        if state.on_ground and gs < 2.0 and target_kt > 0.0 and lever > 0.05:
            self._broke_lever = lever
        elif gs >= 2.0 and getattr(self, "_broke_lever", None) is not None:
            took = self._broke_lever
            self._broke_lever = None
            adapt = getattr(self, "_adapt", None)
            if adapt is not None:
                adapt.learn("taxi.breakaway", max(0.15, min(0.50, took)), blend=0.5)
        d.throttle(lever)
        if state.on_ground:
            brake = (min(0.5, 0.08 + (gs - target_kt) * 0.03)
                     if gs > target_kt + brake_margin_kt else 0.0)
            if using_diff_brake:
                self._brake_check(signed_brake, rate, gs)
                d.brakes_split(max(brake, add_left), max(brake, add_right))
            else:
                d.brakes(brake)

    def _stop(self, state, target_kt: float = 0.0) -> None:
        """Roll out to a stop: idle, braking, controls centred."""
        d = self.director
        d.throttle(0.0)
        d.throttle_idle()
        self._last_lever = 0.0
        self._turn_commit = 0
        gs = state.ground_speed_kt or 0.0
        if state.on_ground:
            d.autopilot(False)
        if gs <= 1.0:
            d.brakes(0.0)
            d.parking_brake(True)
            d.rudder(0.0)
            d.steering(0.0)
            d.center_controls()
        elif state.on_ground:
            d.brakes(min(0.5, 0.10 + gs * 0.02))
            d.rudder(0.0)
            d.steering(0.0)
            d.elevator(0.0)
            d.aileron(0.0)
