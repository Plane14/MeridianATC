"""Ground handling, directional steering, brake assist, and power-lever control."""

from __future__ import annotations

import contextlib

from .. import tailwheel
from ..adaptive_axis import (
    authority_for_band,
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
from .shared_helpers import (
    brake_grip_scale_for,
    castor_brake_steered,
    castor_direct_steer,
    castor_rate_cap,
    sim_is_msfs,
    surface_friction_for,
)


def _castor_overswing(rate: float, want_rate: float, *, release: bool = False) -> bool:
    """Whether measured yaw is a genuine castor overswing in power terms.

    Lagging behind a commanded turn (rate 5 against a 10 deg/s ask) is
    not an overswing: cutting power there starves the turn it asked
    for. Only same-direction yaw already past the ask by a margin, an
    opposing significant swing, or uncommanded yaw with no rate ask is.
    ``release`` narrows the thresholds for hysteresis.
    """
    abs_rate = abs(rate)
    floor = 2.5 if release else 4.0
    if abs_rate <= floor:
        return False
    if abs(want_rate) <= 0.5:
        return True
    if rate * want_rate < 0.0:
        return True
    margin = 0.5 if release else 2.0
    return abs_rate > abs(want_rate) + margin


class GroundControlMixin:
    """Taxi, takeoff roll, rollout, steering, braking, and lever slew control."""

    # Maximum pedal deflection delta per tick at the fast control cadence.
    _PEDAL_SLEW = 0.15

    def _configure_for_takeoff(self, state) -> None:
        """Set flaps, trim, lights for takeoff."""
        d = self.director
        takeoff_flaps = self.performance.takeoff_flaps
        self._set_flaps(state, takeoff_flaps if takeoff_flaps >= 0.0 else 0.25)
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

    def _reset_steer_memory(self) -> None:
        """Clear the hand-flown steering memory shared by every taxi law.

        Called on phase/sub changes, when ``_stop`` settles the aircraft,
        and when a taxi route is replaced/replanned: stale pedal slew,
        turn commitment, rate filter, S-turn phase and the brake-check /
        stall / soft-rollout clocks must not fly the next movement.
        """
        self._pedal_out = 0.0
        self._roll_pedal_out = 0.0
        self._takeoff_pedal_out = 0.0
        self._roll_integral = 0.0
        self._steer_want = None
        self._turn_commit = 0
        self._turn_rate_dps = 0.0
        self._steer_last_hdg = None
        self._steer_hdg_at = 0.0
        self._pedal_demand = 0.0
        self._pedal_sent_demand = 0.0
        self._pedal_last_rate = None
        self._pedal_check_at = 0.0
        self._demand_streak = 0
        self._weak_streak = 0
        self._brake_demand = 0.0
        self._brake_check_until = 0.0
        self._turn_stall_since = 0.0
        self._soft_rollout_until = 0.0
        self._castor_swing_latch = False
        s_turn = getattr(self, "_s_turn", None)
        if s_turn is not None and hasattr(s_turn, "reset"):
            s_turn.reset()

    def _sync_steer_regime(self) -> None:
        """Clear hand-flown steering memory when the phase/sub changes.

        ``_transition`` wipes ``state.sub`` on the way into LINE_UP /
        TAXI_OUT and the phase handlers read the blank as their default
        sub without calling ``_goto_sub``, so ``_SUB_RESETS`` never runs.
        Watching the (phase, sub) key here clears the same channels the
        explicit transitions do -- stale pedal slew, turn commitment and
        the S-turn phase from the previous regime must not fly the new
        one. The first call only records the key so tests that seed
        ``_steer_want`` before the first steer still work.
        """
        state = getattr(self, "state", None)
        if state is None:
            return
        key = (getattr(state, "phase", None), getattr(state, "sub", ""))
        previous = getattr(self, "_steer_regime_key", None)
        if previous is not None and key != previous:
            self._reset_steer_memory()
        self._steer_regime_key = key

    def _steer_override_live(self, state, gs: float | None = None) -> bool:
        """Whether the steering write reaches a castering gear directly.

        Shared source-aware rule: X-Plane (or an unidentified source)
        uses the wheel-steer override, MSFS uses the inside brake.
        Both the sim object and ``state.source`` are consulted so the
        taxi and line-up laws make the same decision.
        """
        return castor_direct_steer(self, state, gs)

    def _steer_lead(self, err: float, rate: float) -> float:
        """The error a steering write will still be answering to when it
        lands, not the one a stale read reports: while the nose is
        already coming around the lead shrinks the ask, so the wheel is
        centred as it arrives rather than thrown over after it has
        passed. The horizon is short and bounded: reads arrive late and
        the measured rate is itself noisy, so projecting it for the
        loop's whole period turns a sampled weave into the next
        reversal. Without the rate term a saturated law under lag
        bang-bangs -- or with the correction arriving late enough,
        orbits the apron.
        """
        # A second or so is about all the writes and reads can honestly
        # predict: the two-to-three second horizon this used to project
        # turned a sampled weave into a steering reversal of its own.
        horizon = max(0.5, min(1.5, 1.5 * getattr(self, "_steer_dt", 2.0)))
        return err - rate * horizon


    def _pedal_dir(self) -> float:
        """Signed multiplier accounting for inverted steering axes."""
        return -1.0 if getattr(self, "_pedal_flip", False) else 1.0

    def _pedal_check(self, demand: float, rate: float,
                     gs: float, vote: bool = True,
                     state=None, learn_authority: bool = True) -> None:
        """Adapt yaw authority per groundspeed band and flip polarity if inverted.

        ``demand`` is the logical steering ask before the model's
        polarity flip. The observations -- yaw rate, authority samples
        and the vote -- are compared in the physical axis frame the
        simulator actually sees (``demand * _pedal_dir()``), so a flipped
        axis stays latched and its authority can still be learned.
        ``learn_authority=False`` keeps bookkeeping only for brake-steered
        castoring where zero yaw authority is the brake's work, not a
        weak rudder answer.
        """
        sent_demand = demand * self._pedal_dir()
        if not learn_authority:
            self._pedal_demand = demand
            self._pedal_sent_demand = sent_demand
            self._pedal_last_rate = rate
            self._pedal_check_at = time.monotonic()
            self._weak_streak = 0
            return
        prev = getattr(self, "_pedal_sent_demand", None)
        if prev is None:
            prev = float(getattr(self, "_pedal_demand", 0.0) or 0.0) \
                * self._pedal_dir()
        self._pedal_demand = demand
        self._pedal_sent_demand = sent_demand
        streak = getattr(self, "_demand_streak", 0)
        streak = streak + 1 if prev and (sent_demand > 0.0) == (prev > 0.0) else 0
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
                or gs < 0.5 or streak < 4:
            self._pedal_last_rate = rate
            self._pedal_check_at = time.monotonic()
            return
        now_pc = time.monotonic()
        last_at = float(getattr(self, "_pedal_check_at", 0.0) or 0.0)
        dt_pc = now_pc - last_at if last_at > 0.0 else 0.0
        last_rate = getattr(self, "_pedal_last_rate", None)
        self._pedal_last_rate = rate
        self._pedal_check_at = now_pc
        # Skip stale/slow frames (>0.5 s) and skip when yaw acceleration is
        # actively arresting the current turn rate (correct counter-steering),
        # while still detecting persistent constant wrong-way creep.
        if last_rate is not None and dt_pc >= 0.5:
            return
        if last_rate is not None and (rate - float(last_rate)) * rate < -0.15:
            return
        adapt = getattr(self, "_adapt", None)
        votes = getattr(self, "_pedal_votes", 0)
        same_way = (rate > 0.0) == (prev > 0.0)
        if same_way and (abs(prev) < 0.3 or abs(rate) < 3.0):
            return
        votes += 1 if same_way else -1
        # X-Plane's polarity is the sim's own and universal -- positive
        # on the heading axis is right rudder everywhere -- so the vote
        # can never be evidence of a backwards axis there, only of the
        # lag in what it reads. The flip is the MSFS transport's
        # accommodation and it stays the MSFS transport's -- positively,
        # not by elimination.
        if votes <= -5 and sim_is_msfs(self, state):
            self._pedal_flip = not getattr(self, "_pedal_flip", False)
            votes = 3
            # The physical axis just changed sign: start the evidence
            # fresh, and persist the explicit polarity beside the tally.
            self._pedal_sent_demand = 0.0
            self._demand_streak = 0
            self._weak_streak = 0
            self._pedal_last_rate = None
            self._pedal_check_at = 0.0
            self._castor_swing_latch = False
            log.warning("steering axis answers backwards on this model; pedal sign flipped")
            if adapt is not None:
                adapt.set("steer.flip", 1.0 if self._pedal_flip else 0.0)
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
        # A taildragger or free-castering nosewheel at low speed turns on
        # differential brake as much as on rudder. The rollout/abort
        # callers pass this demand straight into ``brake_assist`` whose
        # deadband is 0.35, so a 0.4 pedal cap left almost nothing for
        # the brake (max assist 0.05, faded out by 28 kt). Let the ground
        # castor/tailwheel law reach a civil pedal range while the speed
        # fade in brake_assist keeps it absent at high speed.
        if getattr(state, "on_ground", True) is not False \
                and gs < tailwheel.DIFF_BRAKE_MAX_KT \
                and (tailwheel.is_tailwheel(state)
                     or tailwheel.is_castoring(state)):
            pedal_max = max(pedal_max, 0.90)
            err_share = max(err_share, 0.60)
            err_gain = max(err_gain, 0.04)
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
            self._pedal_check(pedal, rate, gs, vote=False, state=state)
        return pedal * self._pedal_dir()

    def _roll_yaw_rate(self, hdg: float) -> float:
        """Yaw rate for the takeoff law, with almost no smoothing lag:
        the experiment series showed the half-and-half EMA's damping
        arriving half a tick stale at the fast cadence, which in the
        fastest part of the roll is the difference between damping and
        driving. Mostly raw, clamped against noise spikes."""
        now = time.monotonic()
        prev_hdg = getattr(self, "_tk_prev_hdg", None)
        prev_at = getattr(self, "_tk_prev_at", 0.0)
        raw = 0.0
        if prev_hdg is not None and now - prev_at > 0.02:
            raw = heading_error_deg(hdg, prev_hdg) / (now - prev_at)
            raw = max(-90.0, min(90.0, raw))
        self._tk_prev_hdg = hdg
        self._tk_prev_at = now
        rate = 0.15 * getattr(self, "_tk_rate", 0.0) + 0.85 * raw
        self._tk_rate = rate
        return rate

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
        rate = self._roll_yaw_rate(state.heading_true or 0.0)
        # The equilibrium is the whole design: whatever the torque asks
        # steady-state, the law has to produce it at an error small
        # enough to still be on the runway. A gain of 0.012 balanced
        # the swing at forty degrees off the nose -- the live C172's
        # trace exactly, err +17.5 and growing at the reject -- because
        # the correction it could buy never equalled what the slipstream
        # was taking. Three times that, with the damping to match, is
        # the difference between hunting the drift and ending it.
        # The feedforward is what fixed the first third; the gain was
        # never the deficit there. Tripling it on the equilibrium
        # argument bought the mid-roll a hunting oscillation instead --
        # alternating signs at five knots a second of swing, the live
        # trace exactly -- because the authority it drives doubles and
        # redoubles as the slipstream builds. Halved back, with the
        # damping kept, the error term is the trim on the feedforward's
        # answer rather than a second steering input of its own.
        # Rudder authority is dynamic pressure: the correction that is
        # plenty at eighty knots is a whisper at five, which is exactly
        # where torque, swirl and the crosswind are spent dragging the
        # nose off the centreline. The live Baron veered off the side of
        # 24 at ELLX with the pedal never asked for more than a tenth of
        # its travel. Gain therefore tapers with speed -- full strength
        # at walking pace where the nosewheel does the work, one times
        # once the slipstream has built -- and the damping, which is a
        # ratio, not an authority, is left alone.
        # -- but the amplification must not reach far into the
        # nosewheel's own regime: at walking pace the wheel is the
        # steering, and it is anything but weak. Three and a half times
        # the proportional ask there is a violent input -- the live
        # Baron's first roll with the integrator opened with the pedal
        # jumping four-tenths of the travel in a second at eight knots,
        # the nose whipping seven degrees a second past the heading and
        # the weave that followed never coming back. The nosewheel
        # needs no help being strong; the amplification is for the
        # speed at which the rudder is still waking up, and one and a
        # half is all of it.
        # The control law proven against the live sim in the
        # closed-loop experiment series (C:\temp\closedloop.py,
        # evidence chain in the testing log): proportional and
        # derivative terms both diminish with dynamic pressure, because
        # the rudder's own authority grows with it -- the scheduling
        # asks for a constant *response*, not a constant input. The
        # integrator is the pilot leaning harder against a persistent
        # disturbance until the nose comes back, wound in real time so
        # the tick rate does not change the trim it builds. No slew
        # limiter of the law's own -- the write pipeline slews at a
        # human rate already, and a second one here is pure lag in the
        # fastest regime of the roll. The feedforward is gone: the
        # experiments measured the actual disturbance at a fraction of
        # what the guesses had been standing on the pedal with.
        # One more thing the series proved: past the mid-sixties in
        # knots the XP12 ground model itself weaves divergently with no
        # input at all -- a tuning-invariant wall no gain schedule
        # survives. The law's job there is only to keep the weave
        # small until rotation arrives.
        sched = min(3.0, (50.0 / max(gs, 50.0)) ** 1.5)
        dt = max(0.05, min(1.0, getattr(self, "_steer_dt", 0.25) or 0.25))
        integ = getattr(self, "_roll_integral", 0.0) + err * dt
        integ = max(-20.0, min(20.0, integ))
        self._roll_integral = integ
        logical = (err * 0.022 - rate * 0.025) * sched + integ * 0.018
        ff = self._right_foot(state)
        self._last_right_foot = ff
        self._roll_err = err
        self._roll_rate = rate
        # Half the travel is a taxi cap, not a takeoff one: above thirty
        # knots the nosewheel is fading or gone, the rudder is the only
        # steering there is, and a pilot fighting a swing at seventy
        # knots uses all of it.
        limit = 0.45 if gs < 30.0 else 0.85
        logical = max(-limit, min(limit, logical))
        self._takeoff_pedal_out = logical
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
        # Five hundredths of a pedal is no answer to a swinging single:
        # the live C172 at LOWI rode full right pedal the whole roll and
        # still left the runway inside seventy metres, because what a
        # high-power piston single actually wants at walking speed is a
        # bootful -- a fifth to a third of the travel, fed in with the
        # throttle and washed out as the rudder comes alive. The gain is
        # the pilot's right leg, tapered by power and speed exactly the
        # way the leg is.
        # A fifth of the travel is the answer for a mild single in a
        # hurry; the slipstream swirl of even a hundred and sixty
        # horses at full power and walking speed wants twice that
        # standing on the pedal before the error term has anything
        # left to do.
        # The bootful is the single's: the swirl and the swing are the
        # propeller's own, and they scale with what one engine bolted
        # to the nose does to the airframe behind it. A twin's pair
        # sits out on the wings pushing symmetric air past a tail that
        # feels none of the swirl, and a turbine's torque arrives
        # smooth where a piston's kicks -- the King Air given the
        # C172's leg rode a phantom right yaw its whole roll, weaving
        # off the pavement the feedforward was meant to hold it on.
        aircraft_class = getattr(self, "_aircraft_class", "")
        scale = (0.40 if aircraft_class in (PISTON_SINGLE, "") else
                 0.06 if aircraft_class == PISTON_TWIN else
                 0.15 if aircraft_class == TURBOPROP_SINGLE else
                 0.05 if aircraft_class == TURBOPROP_TWIN else 0.0)
        # The washout cannot zero at rotate: rotation is precisely when
        # the pitch-up drives propeller alpha, and P-factor with it, to
        # the roll's maximum -- the live Baron's feedforward died at
        # 0.00 exactly as the nose came up at 80 kt and the nose went
        # left nineteen degrees in twelve seconds. Slipstream swirl is
        # a power effect, not a speed effect; it fades with the climbout
        # instead.
        return scale * throttle * balance * max(0.0, 1.0 - ias / max(1.0, rotate * 1.6))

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
        # Power arrives with the speed it can be steered against: full
        # throttle in two seconds is the whole torque swing delivered
        # while the rudder is still dead air. A piston single feeds it
        # in over four, the way the hand does.
        rate = (0.18 if getattr(self, "_aircraft_class", "") in (
                    ac.TURBOPROP_SINGLE, ac.TURBOPROP_TWIN)
                else 0.25 if getattr(self, "_aircraft_class", "") in (
                    ac.PISTON_SINGLE,) else 0.45)
        lever = self._slew_lever(min(1.0, cap), up_per_s=rate)
        d.throttle(lever)
        if lever >= 1.0 and cap >= 0.99:
            d.takeoff_power()
        if cap >= 0.99 and getattr(self, "_aircraft_class", "") in (
                ac.BUSINESS_JET, ac.AIRLINER):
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
        # The demand is only half the story: what the airframe's pedal
        # actually reads is the other. A saturated correct-direction
        # demand that cannot hold a runway either never reaches the
        # sim or reaches it without authority, and the two want very
        # different answers -- the actual position alongside the demand
        # is the whole diagnosis in one line.
        actual = getattr(state, "tail_rotor_pedal_position", None)
        got = (f" actual {float(actual) / 100.0:+.2f}"
               if isinstance(actual, (int, float)) else "")
        rerr = getattr(self, "_roll_err", None)
        rrate = getattr(self, "_roll_rate", None)
        think = (f" hdg {float(getattr(state, 'heading_true', 0.0) or 0.0):.0f}"
                 f" err {rerr:+.1f} rate {rrate:+.1f}"
                 if rerr is not None and rrate is not None else "")
        log.info(
            "%s: ias %.1f gs %.1f pitch %+.1f vs %+.0f rotate %.0f%s%s%s%s",
            sub, ias, gs, pitch, vs, rotate_at, dist, ask, got, think)

    def _stuck_probe(self, state, now: float,
                     turn_rate: float | None = None) -> int:
        """Escalate breakaway power gradually when wheels refuse to roll.

        "Moving" is not one noisy knot over the threshold. Soft ground
        repeatedly gave the live C172 a two-knot lurch, the probe was
        immediately forgotten, the lever came back down, and the same
        tyre lug caught again. Once a probe level has started the aeroplane
        moving it is held until the roll is sustained; only then has the
        recovery actually worked.
        """
        gs = float(state.ground_speed_kt or 0.0)
        level = int(getattr(self, "_stuck_probe_level", 0) or 0)
        # A turn is not a stuck wheel. The probe only knows speed, and a
        # tight taxi corner at probe power holds five knots for ever --
        # under the sustained-roll ceiling, so the level never clears,
        # the power stays in, and the corner tightens into the spin the
        # LEST apron showed. An aeroplane swinging its nose is plainly
        # rolling, and one that has kept rolling a quarter of a minute
        # at any pace is plainly not mired either: both end the probe.
        measured_rate = (self._turn_rate(
            getattr(state, "heading_true", 0.0) or 0.0)
            if turn_rate is None else turn_rate)
        rate = abs(measured_rate)
        if gs > 2.0 and (abs(rate) > 8.0 or (
                getattr(self, "_unstick_roll_since", 0.0)
                and now - self._unstick_roll_since > 15.0)):
            self._stuck_probe_level = 0
            self._ground_still_since = 0.0
            self._unstick_roll_since = 0.0
            return 0
        if gs > 2.0:
            rolling_at = getattr(self, "_unstick_roll_since", 0.0)
            if not rolling_at:
                self._unstick_roll_since = now
                return level
            # Four seconds above two knots is only evidence that the
            # tyre has broken loose, not that the aeroplane is back on
            # pavement and rolling freely. The live LOWI recovery met
            # that clock at four knots on dirt, dropped the lever the
            # next tick, and was mired again before it ever became a
            # roll. Weak motion must not clear the stuck clock even
            # before the first probe has armed: otherwise the ordinary
            # pull-away lurch repeatedly resets the evidence and the
            # escalation never begins. Hold the level -- and the clock --
            # until the roll is genuinely sustained.
            if gs < 8.0 or now - rolling_at < 4.0:
                return level
            self._stuck_probe_level = 0
            self._ground_still_since = 0.0
            self._unstick_roll_since = 0.0
            # Breaking loose is not the end of soft ground. The live
            # LOWI recovery met the sustained-roll test, the ordinary
            # two-knot corner law immediately pulled the lever off, and
            # the same dirt stopped the aeroplane again. Keep momentum
            # for a short rollout: six knots is still walking-pace taxi
            # on pavement, but is enough not to sink straight back into
            # the soft patch.
            self._soft_rollout_until = now + 20.0
            return 0
        self._unstick_roll_since = 0.0
        # Pivoting in place is slow going, not soft going: the clock
        # that escalates breakaway power must not run while the nose is
        # already swinging, or every hard corner on dry pavement buys
        # the very power that makes it a spin.
        if abs(measured_rate) > 8.0:
            self._ground_still_since = now
            return level
        if not getattr(self, "_ground_still_since", 0.0):
            self._ground_still_since = now
            return 0
        stuck = now - self._ground_still_since
        if stuck <= 12.0:
            return 0
        # Five steps take the recovery to the stop; holding a lower
        # ceiling forever is what keeps a bogged aeroplane mired on
        # soft ground. The twenty-second spacing keeps the escalation
        # progressive rather than a power slam.
        level = min(5, int((stuck - 12.0) // 20.0) + 1)
        self._stuck_probe_level = level
        return level

    def _ground_steer_limit(self, state) -> float:
        """Speed-tapered rudder/nosewheel deflection limit."""
        if not state.on_ground:
            return 0.5
        gs = state.ground_speed_kt or 0.0
        if gs >= 35.0:
            return 0.15
        return max(0.15, 0.5 - gs * 0.012)

    def _taxi_wind_controls(self, state, hdg: float) -> tuple[float, float]:
        """Taxi wind correction control positions for every class.

        Aileron into the wind (climb into a headwind component, dive away
        from a tailwind component) and tailwheel back-stick follow the
        shared ``tailwheel.taxi_controls`` law. Transport-category types
        use a reduced amplitude suited to their larger flight controls;
        light aircraft and taildraggers keep the full law.
        """
        from .. import aircraft_class as _ac
        wind_from = float(getattr(state, "ambient_wind_direction", 0.0) or 0.0)
        wind_kt = float(getattr(state, "ambient_wind_velocity", 0.0) or 0.0)
        tail = tailwheel.is_tailwheel(state)
        elevator, aileron = tailwheel.taxi_controls(
            wind_from, wind_kt, hdg, tail)
        if not tail:
            cls = getattr(self, "_aircraft_class", "") or ""
            if cls in (_ac.BUSINESS_JET, _ac.AIRLINER):
                elevator *= 0.55
                aileron *= 0.55
            elif cls == _ac.TURBOPROP_TWIN:
                elevator *= 0.75
                aileron *= 0.80
        return (max(-1.0, min(1.0, elevator)),
                max(-1.0, min(1.0, aileron)))

    def _maintain_hold_brake(self, state) -> None:
        """Assert the holding brake, including trapped-pressure toe brakes.

        Called every hold tick and after ``center_controls`` in shutdown:
        an X-Plane centre releases the toe-brake override and zeroes its
        datarefs, so the final holding brake must be written after it.
        """
        if getattr(state, "on_ground", True) is False:
            return
        on_water = (self._on_water(state) if hasattr(self, "_on_water")
                    else int(getattr(state, "surface_type", -1) or -1) == 2)
        if on_water:
            return
        ground_brake = getattr(self, "_ground_brake", None)
        if callable(ground_brake):
            ground_brake(state, True)

    def _steer(self, state, desired_hdg: float, target_kt: float,
               max_aileron: float = 0.35, demand: float = 1.0,
               brake_turn: bool = False,
               brake_margin_kt: float = 4.0) -> None:
        """Hand-fly a heading and a speed on the ground or in the air.

        The rudder (which is the nosewheel on the ground) takes the
        heading error; the throttle takes the speed. Used for taxi,
        line-up, the takeoff roll's directional control and the rollout --
        the places an autopilot's heading mode does not reach.

        ``demand`` is the situation's press on the rate the law asks
        for: over one where the caller wants the nose around now -- a
        rejoin from far off the line, a corner -- under one where the
        aeroplane is already tracking it, bounded so neither a firmer
        nor a softer pass becomes a different law. ``brake_turn`` says a
        real corner is being made, so the inside wheel may help it
        around the way it does for the castoring gears.
        ``brake_margin_kt`` is how far over target the speed may drift
        before the brakes answer it -- wide where speed only has to be
        close, narrow where a slowdown is owed by a point on the map.
        """
        self._sync_steer_regime()
        d = self.director
        if getattr(state, "parking_brake_trap", False) \
                and hasattr(self, "_ground_brake"):
            # A trapped-pressure system's holding brake is the toe brake:
            # release that too when the taxi starts moving again.
            self._ground_brake(state, False)
        else:
            d.parking_brake(False)
        # The levers power is made with, owned the way the throttle is:
        # a prop lever left at low pitch governs its engine to a
        # propeller that cannot pull the aeroplane away, and the
        # pilot's hardware axis holds it there until an override takes
        # it -- the parked Baron that would not taxi.
        self._prop_levers()
        hdg = state.heading_true or 0.0
        # The pursuit point can teleport between legs of the route --
        # where two taxiway edges sit close, the nearest-point pick
        # ping-pongs and the demanded heading jumps tens of degrees a
        # tick, which no loop can converge on. A jump that size is still
        # taken a share at a time, as a brisk turn order rather than a
        # teleport; but a small jump is a real correction, and easing
        # that was the trail the pursuit wove behind the turn -- so the
        # step never comes in under what a tick of turning answers to.
        prev_want = getattr(self, "_steer_want", None)
        if prev_want is not None:
            jump = (desired_hdg - prev_want + 540.0) % 360.0 - 180.0
            step = min(abs(jump), max(10.0, 0.45 * abs(jump)))
            desired_hdg = (prev_want
                           + (step if jump >= 0.0 else -step)) % 360.0
        self._steer_want = desired_hdg
        err = ((desired_hdg - hdg + 540.0) % 360.0 - 180.0)
        # A near-reversal is the shortest-path law's singular case: at
        # ~180 degrees out a degree of wobble flips which way is
        # "shorter", and a loop free to re-pick slams the wheel from
        # stop to stop while the aeroplane pivots in place -- the donut
        # the apron shows. Commit to the side the first big error
        # showed, the way a pilot picks a side for the turnaround, and
        # keep it until the turn is genuinely made.
        commit = getattr(self, "_turn_commit", 0)
        if commit and abs(err) < 60.0:
            commit = 0
        if not commit and abs(err) > 150.0:
            commit = 1 if err > 0.0 else -1
        self._turn_commit = commit
        if commit:
            err = commit * max(60.0, abs(err))
        gs = state.ground_speed_kt or 0.0
        rate = self._turn_rate(hdg)
        probe = self._stuck_probe(state, time.monotonic(), rate)
        if state.on_ground and probe:
            # Soft-ground recovery is a pull-out, not a turn. Steering a
            # bogged nosewheel at walking pace makes the tyres scrub and
            # pivot around their own footprint -- the LOWI C172 donut --
            # which spends the very power the probe is adding without
            # pulling the aeroplane free. Keep the wheel essentially
            # straight until there is a roll, then admit a small
            # correction as speed returns.
            if gs < 2.0:
                err = 0.0
                commit = 0
                self._turn_commit = 0
            elif gs < 8.0:
                err = max(-15.0, min(15.0, err))
        # A rate servo, not a bare proportional law: the error asks for
        # a yaw rate -- capped at a brisk taxi turn -- and the pedal
        # answers the difference between the rate wanted and the rate
        # measured. Braking is then built in: a nose already swinging
        # gets counter-pedal whether or not the error has even shrunk,
        # which is the damping a loop running on seconds-old reads needs
        # and a proportional term cannot supply -- the apron showed the
        # slalom the other shape makes.
        tail = False
        castor = False
        if state.on_ground:
            tail = tailwheel.is_tailwheel(state)
            castor = tailwheel.is_castoring(state)
        # A weave is a slow-down first: ten knots of taxi cannot be
        # steered out of a six-degree-per-second swing, and adding power
        # back toward the cruise target only gives the next reversal
        # more energy.
        weaving = bool(state.on_ground and gs > 6.0
                       and abs(rate) > 6.0 and abs(err) > 8.0)
        if weaving:
            target_kt = min(target_kt, 4.0)
        if (state.on_ground and not weaving and target_kt > 4.0
                and (probe or time.monotonic() < getattr(
                    self, "_soft_rollout_until", 0.0))):
            target_kt = max(target_kt, 6.0)
        on_water = (self._on_water(state) if hasattr(self, "_on_water")
                    else int(getattr(state, "surface_type", -1) or -1) == 2)
        if on_water and state.on_ground and gs < 20.0 and hasattr(d, "water_rudder"):
            d.water_rudder(True, current_down=getattr(state, "water_rudder_down", None))
        override_live = castor and gs < 25.0 and castor_direct_steer(
            self, state, gs)
        # Only a source whose wheel-steer override actually reaches the
        # castered strut flies it directly (X-Plane, or unknown); MSFS's
        # castering behaviour on the same event is unproven, so the
        # conservative answer there -- and wherever the override is
        # unavailable -- is differential braking on the inside wheel.
        msfs_castor_brake = (
            castor and gs < 25.0 and castor_brake_steered(self, state, gs)
        )
        direct_castor_steer = bool(
            castor and gs < 25.0 and override_live)
        # The ask also comes down with speed; brake-steered castoring has
        # a lower shared ceiling than a direct-steer castor or steerable
        # gear so taxi geometry and controller agree.
        rate_cap = castor_rate_cap(self, state, gs)
        # The gain autoadjusts to the airframe *at this speed*: the
        # degrees a second one unit of pedal buys on this model, learned
        # in ``_pedal_check`` per groundspeed band -- authority grows
        # with the knots, so the apron's figure steered at rollout speed
        # is the weave, not the answer. Until a band has evidence the
        # nearest one -- or a middling guess -- corrects it.
        authority = self._yaw_authority_at(gs)
        limit = self._ground_steer_limit(state)
        if direct_castor_steer and gs < 8.0:
            # On the direct-steer path the castered wheel is the whole
            # low-speed steering effector: there is no inside brake
            # pivoting the turn the way the brake-steered castor has, and
            # half the tiller's travel is only nine degrees of caster --
            # the corner the live SR22 could not bring its nose around
            # on the apron in minutes. Walking pace is where a caster's
            # angle is cheapest, so most of the wheel's travel is the
            # turn's own, tapering back to the ordinary limit as the
            # knots return and scrub starts to cost.
            limit = max(limit, 0.70 - gs * 0.04)
        # And the ask is capped at what this model's tiller still gives
        # at the limit the ground allows: a rate ordered past that
        # saturates the pedal, and the swing the rate term was meant to
        # brake arrives as the weave itself. A tenth of the travel stays
        # in hand as the counter-pedal that ends the turn.
        rate_cap = min(rate_cap, max(2.0, authority * limit * 0.9))
        # The led error is the one the next write answers to -- the
        # swing is braked before the line is crossed, not corrected
        # after.
        # The situation's press is on the ask before the cap: firmer
        # for the caller's demand and for a committed turnaround,
        # softer under a quarter of each, bounded so a firmer pass is
        # the same law leaning, not a different one -- and never past
        # the authority the cap was just cut to.
        want_rate = max(-rate_cap, min(
            rate_cap,
            self._steer_lead(err, rate) / 4.0
            * max(0.6, min(1.35, demand * (1.2 if commit else 1.0)))))
        # The pedal to make the rate, plus the correction for the rate
        # it differs by: the bare difference this used to be settled
        # halfway to the ask -- every corner twice as wide as its
        # speed made necessary. The full feed-forward -- demand twice
        # and damp once -- delivered the ask in the plant but wove in
        # the sim, whose reads arrive a beat late: half that kick still
        # kills the droop and keeps the extra gain under what the lag
        # can ring.
        if msfs_castor_brake:
            # Differential braking is an acceleration input, not a steering
            # angle to hold: once the measured swing is the asked rate the
            # inside pedal must come off, or the pivot keeps winding past
            # the heading. Steerable gears need feed-forward to hold the
            # wheel; a castered gear without override needs damping.
            rate_need = want_rate - rate
        else:
            rate_need = 1.5 * want_rate - 0.5 * rate
            if castor and gs < 25.0 and (
                    (rate * want_rate > 0.0
                     and abs(rate) > abs(want_rate) + 1e-6)
                    or (rate * want_rate <= 0.0 and abs(rate) > 4.0)):
                # The nose is already outrunning the asked turn: damp to
                # the rate difference so the wheel counter-steers instead
                # of the feed-forward holding it into the swing.
                rate_need = want_rate - rate
        rudder = max(-0.5, min(0.5, rate_need / authority))
        # The same droop the roll's law gets a share against: an error
        # held by an authority figure that flatters the model is never
        # answered at the pedal it needs -- the lineup's centreline
        # approached for a minute at a constant few degrees off. A
        # bounded error share is the ask the estimate cannot divide
        # away -- but only where it agrees with the rate term: a nose
        # already swinging for the mark gets the counter-pedal it was
        # promised, not a lean the other way.
        if rudder * err > 0.0:
            rudder += max(-0.3, min(0.3, err * 0.015))
        rudder = max(-limit, min(limit, rudder))
        if state.on_ground and not castor \
                and not (brake_turn or commit or abs(err) >= 45.0
                         or (abs(err) >= 20.0 and gs < 8.0)):
            # Straight and gently curved taxiway does not take large
            # nosewheel angles. At ten knots 0.18 of the Baron's
            # forty-degree steering is already seven degrees at the
            # wheel; a walking-pace error past twenty degrees is not
            # tracking though -- it is the corner itself, and capping
            # the wheel there is what wedged the live Baron in the
            # 24/India line-up pivot for five minutes.
            # The old law could command twice that for a
            # twenty-degree correction and start the next overshoot.
            tracking_cap = max(
                0.08, min(limit, 0.07 + min(30.0, abs(err)) * 0.004))
            if gs > 8.0:
                tracking_cap = min(
                    tracking_cap, max(0.09, 0.24 - (gs - 8.0) * 0.008))
            rudder = max(-tracking_cap, min(tracking_cap, rudder))
        elif state.on_ground and castor and gs < 8.0 \
                and not direct_castor_steer:
            # Rudder in a powered low-speed turn is a second steering
            # input on top of the inside brake. The Cirrus technique is
            # rudder plus the minimum differential braking, not full
            # pedal against a braked wheel: keep its share small while
            # the brake does the low-speed turning. On the direct-steer
            # path this same demand *is* the caster's tiller write and
            # there is no inside brake to lean on -- clamping it small
            # here capped the wheel at nine degrees, which is the
            # reversal the live SR22 spent minutes not making.
            rudder = max(-0.30, min(0.30, rudder))
        quiet_err = 3.0 if castor and gs < 8.0 else 1.5
        quiet_rate = 1.5 if castor and gs < 8.0 else 1.0
        if abs(err) < quiet_err and abs(rate) < quiet_rate:
            # On the heading with no swing: a twitch of tiller is a
            # weave nobody feels, so nothing is written at all. The
            # castering aeroplane gets the wider band its lagged brake
            # steering needs; the alternative is a pedal reversal for
            # every degree of nosewheel wander.
            rudder = 0.0
            rate_need = 0.0
        # The wheel is walked to the answer, not thrown: a demand that
        # teleports between ticks is a kick the nose answers with a
        # swing of its own, in whichever sim -- the slew is the
        # continuous correction a hand makes, at the loop's own pace.
        if state.on_ground and target_kt > 0.0 and gs < 1.5:
            breakaway_limit = 0.20 + 0.20 * max(0.0, gs) / 1.5
            rudder = max(-breakaway_limit, min(breakaway_limit, rudder))
        prev_pedal = getattr(self, "_pedal_out", 0.0)
        step = rudder - prev_pedal
        slew = self._PEDAL_SLEW
        if rudder * prev_pedal < 0.0 or abs(rudder) < abs(prev_pedal):
            # Backing off and reversing are the swing's arrest, not a
            # kick fed further in: a hand arresting a swerve does not
            # take a second and a half crossing the detent -- at the
            # taxi's steering cadence the walk over was most of the
            # overshoot the arrest then had to answer.
            slew *= 3.0
        step = max(-slew, min(slew, step))
        rudder = self._pedal_out = prev_pedal + step
        tail_schedule = None
        if tail and state.on_ground:
            full_demand = max(-1.0, min(1.0, rudder / max(limit, 0.08)))
            tail_schedule = tailwheel.tailwheel_steering(full_demand, gs)
        sent = rudder * self._pedal_dir()
        rudder_write = (sent * tail_schedule.steer_scale
                        if tail_schedule is not None else sent)
        log.info(
            "steer: hdg %.0f want %.0f err %+.0f rate %+.1f "
            "pedal %+.2f gs %.1f->%.1f kt at %.5f %.5f thr %.0f",
            hdg, desired_hdg, err, rate, rudder_write, gs, target_kt,
            getattr(state, "latitude", 0.0) or 0.0,
            getattr(state, "longitude", 0.0) or 0.0,
            getattr(state, "throttle_pct", 0.0) or 0.0)
        if castor and gs < 25.0 and not override_live:
            # Brake-steered castoring: the yaw axis is the brake's work,
            # so a zero/absent pedal-rate answer must not decay the yaw
            # authority table to its floor.
            self._pedal_check(rudder, 0.0, gs, vote=False,
                              state=state, learn_authority=False)
        else:
            self._pedal_check(rudder, rate, gs, vote=True, state=state)
        d.rudder(rudder_write)
        if state.on_ground:
            if direct_castor_steer:
                d.steering(rudder * _nws_fade(gs))
            elif tail:
                # Conventional gear steers through the tailwheel's
                # spring linkage/free caster, not a nosewheel tiller.
                d.steering(tail_schedule.nosewheel_steer
                           if tail_schedule is not None else 0.0)
            elif not castor:
                d.steering(sent * _nws_fade(gs))
        if on_water and state.on_ground:
            # Displacement taxi keeps the bow clear with aft elevator; ease
            # toward neutral once transitioning onto the step.
            d.elevator(0.45 if gs < 10.0 else (0.15 if gs < 25.0 else 0.0))
        elif state.on_ground and gs < 25.0:
            elevator, aileron = self._taxi_wind_controls(state, hdg)
            d.elevator(elevator)
            d.aileron(aileron)
        # Taxi and rollout speeds are throttle jobs, not AP jobs -- and
        # progressive ones: the further below target, the more asked for,
        # and the lever is walked to the answer at a hand's rate rather
        # than put there. A lever write that jumps the travel is the
        # full-throttle departure from the stand this exists to prevent.
        castering_taxi = state.on_ground and castor \
            and 0.0 < target_kt <= 15.0
        if castering_taxi:
            # A Cirrus-type free-castering nosewheel is not traded
            # against taxi speed the way a steerable strut is: the same
            # inside brake that turns it also drags it, so power added
            # while the nose is still moving is what makes the pivot.
            # Taxi-speed work is therefore walking pace while any turn
            # is being made, and only a slow taxi once the aeroplane is
            # genuinely straight and settled. The speed ceiling leaves
            # the takeoff roll's high-speed steering law untouched.
            turning = bool(commit) or brake_turn or abs(err) > 8.0 \
                or abs(rate) > 2.0
            # A genuinely tight castering turn must keep rolling: at a
            # two-knot target the pull-away power lurches the airframe
            # straight past it, the overspeed cut then parks the lever at
            # idle, and the nosewheel simply casters back to straight on
            # every power-off -- the live SR22 crept forward for minutes
            # off the LOWS join without the nose ever coming round. A
            # little more speed is what keeps the inside brake steering
            # continuously; small corrections stay at walking pace.
            big_turn = bool(commit) or brake_turn or abs(err) > 30.0
            target_kt = min(target_kt, 5.0 if big_turn else
                            (3.0 if turning else 7.0))
            if big_turn:
                # The deadband is real even so: the simulator's low-speed
                # ground friction stops a creeping airframe outright, and
                # the pull-away lurch then parks the lever at idle in the
                # overspeed cut's turn. A walk, not a brisk one: fast
                # enough to keep the tyres rolling through the swing,
                # slow enough that the swing fits inside the junction.
                target_kt = max(target_kt, 3.0)
        else:
            turning = False
        tight_turn = state.on_ground and (
            bool(commit) or brake_turn or abs(err) > 45.0 or turning)
        if castor and gs < 10.0:
            # A commanded castering turn is not itself a runaway: the
            # emergency is yaw outrunning the rate the law just asked
            # for, whatever the heading error happens to read on a stale
            # sample. Lagging behind the ask is not an overswing; latch
            # only true overswing with hysteresis so power is cut once
            # and released when the yaw has actually been arrested.
            raw_swing = bool(state.on_ground
                             and _castor_overswing(rate, want_rate))
            if raw_swing:
                self._castor_swing_latch = True
            elif getattr(self, "_castor_swing_latch", False):
                if _castor_overswing(rate, want_rate, release=True):
                    raw_swing = True
                else:
                    self._castor_swing_latch = False
            swinging = bool(state.on_ground
                            and (raw_swing
                                 or getattr(self, "_castor_swing_latch", False)))
        else:
            self._castor_swing_latch = False
            swinging = state.on_ground and abs(rate) > 10.0 \
                and (abs(err) > 8.0 or commit or brake_turn)
        if swinging:
            # Power fed into an already fast yaw is the energy the next
            # reversal uses. A pilot comes off the throttle and lets the
            # brake arrest the swing before asking the aeroplane to roll
            # again; the steering rate, not the speed target, owns power
            # here.
            target_kt = min(target_kt, 2.0)
        # A braked castering corner cannot coast off excess speed the
        # way a straight taxi leg can: two knots over a two-knot target
        # is already double the corner's speed, and power held there is
        # exactly what pushes the SR22 wide through the join. Cut the
        # lever and discharge the loop on a much narrower margin.
        overspeed_margin = (1.5 if castering_taxi and tight_turn
                            else 1.8)
        if self._use_pids:
            want = self._pid("taxi").update(target_kt - gs,
                                            measurement=gs)
            if gs > target_kt + overspeed_margin and state.on_ground:
                want = 0.0
                # Over target the throttle is off: keeping the integral
                # charged through it is how the speed-off swing starts.
                self._pid("taxi").reset(0.0)
        elif swinging:
            want = 0.0
        elif gs < target_kt - 2.0:
            want = max(0.05, min(0.6,
                                 0.10 + (target_kt - gs) * 0.01))
        elif gs > target_kt + overspeed_margin and state.on_ground:
            want = 0.0
        else:
            want = self._last_lever
        if swinging:
            want = 0.0
            if self._use_pids:
                # The swing's power-off interval is not a speed error to
                # integrate through; otherwise the first calm tick reapplies
                # the whole charged lever and starts the next swing.
                self._pid("taxi").reset(0.0)
        elif tight_turn:
            # The inside brake the turn is steered with is also drag:
            # a quarter of the lever against a fifth of the brake is a
            # balance, not a turn -- the power has to beat the braking
            # it is paying for, the way a pilot feeds the throttle
            # against the pedal in the pivot.
            want = min(want, 0.40 if castor else 0.50)
        # Breakaway: from a standstill the lever gets the momentary push
        # that starts a loaded aeroplane rolling -- removed again by the
        # law once it is moving, the way the power comes back to idle as
        # soon as the wheels are turning.
        if state.on_ground and target_kt > 0.0 and gs < 2.0 \
                and want > 0.0:
            breakaway = self._breakaway_lever()
            if tight_turn:
                # A pull-away figure learned on the straight is far too
                # much power while the inside brake is already turning
                # the airframe. In the corner the lever is only there to
                # keep the wheels creeping; the brakes do the turning.
                # Fifteen percent is not that figure on the Cirrus: the
                # live SR22 held the brakes and the grass edge at 1,300
                # RPM without moving at all. The quarter lever is still
                # a squeeze rather than a pull-away slam, but it is the
                # breakaway power the type actually asks for.
                breakaway = min(breakaway, 0.25 if castor else 0.40)
            want = max(want, breakaway)
        # The pivot deadlock, watched live on the Baron at ELLX 24/India
        # and on the C750 in the plant: nosewheel cocked for the turn,
        # power capped for the corner, speed target a crawl -- and the
        # sideways scrub of the steered tyre at walking pace exactly
        # balances the little power the turn is allowed. The airframe
        # rotates at a tenth of a degree a second for ever, every
        # protection satisfied: it is not soft ground, not a swing, not
        # a pivot fast enough to reset the stuck clock. A pilot does not
        # balance there -- the power comes in, the aeroplane rolls at a
        # brisk walk, and the momentum is what the steering answers to.
        # When the turn measurably is not happening -- error held, no
        # yaw rate, no roll, all sustained -- the floor is rolling speed
        # and the ceiling comes off until the nose is moving again.
        turn_stalled = False
        if state.on_ground and not castor and target_kt > 0.0 \
                and abs(err) > 15.0 and gs < 2.0:
            if abs(rate) < 0.6:
                since = getattr(self, "_turn_stall_since", 0.0)
                if not since:
                    self._turn_stall_since = time.monotonic()
                elif time.monotonic() - since > 8.0:
                    turn_stalled = True
            else:
                self._turn_stall_since = 0.0
        else:
            self._turn_stall_since = 0.0
        if turn_stalled:
            target_kt = max(target_kt, 5.5)
            want = max(want, 0.55)
        if probe:
            probe_want = self._breakaway_lever() + 0.15 * probe
            if tight_turn:
                # The tight-turn ceiling is the first ask, not the answer
                # to a probe that has already failed. Grass and soft
                # apron edges can hold a light aeroplane beyond quarter
                # power, so each unanswered probe is allowed further up
                # the lever -- ultimately to the stop -- while the speed
                # law still owns what happens once the tyres begin to
                # roll.
                turn_cap = min(1.0, (0.25 if castor else 0.40)
                               + 0.15 * probe)
                probe_want = min(probe_want, turn_cap)
            # Probe power exists to break a mired tyre loose at walking
            # pace. It is not a cruise setting: the same lurch that frees
            # the wheel is airframe-speed energy once the aeroplane is
            # rolling, and a probe held at the stop through the pull-away
            # is the seventy-five-per-cent lever the live C185 carried
            # past twenty knots across the LECU apron. As the roll builds
            # the probe's share fades -- whole below four knots, nothing
            # by eight, which the soft-ground rollout already calls
            # walking pace -- and the ordinary speed law owns the lever
            # again.
            if gs > 4.0:
                probe_want *= max(0.0, 1.0 - (gs - 4.0) / 4.0)
            want = max(want, probe_want)
            lever = self._slew_lever(min(want, 1.0), up_per_s=0.25,
                                     down_per_s=0.4 if gs > 4.0 else 0.15)
        else:
            overspeed_cut = state.on_ground \
                and gs > target_kt + overspeed_margin
            lever = self._slew_lever(
                max(0.0, min(0.6, want)), up_per_s=0.05,
                down_per_s=0.60 if swinging or overspeed_cut else 0.15)
        # What a pull-away took is what the next one starts with: the
        # lever under way while the wheels were still stopped is noted,
        # and the first pass over two knots writes it down -- bounded,
        # so a pull-away measured against a chock does not poison it.
        if state.on_ground and gs < 2.0 and target_kt > 0.0 \
                and lever > 0.05 and not (tight_turn or swinging):
            self._broke_lever = lever
        elif gs >= 2.0 and getattr(self, "_broke_lever", None) is not None:
            took = self._broke_lever
            self._broke_lever = None
            adapt = getattr(self, "_adapt", None)
            if adapt is not None and not (tight_turn or swinging):
                # A lever that pulled the aeroplane through a braked
                # corner is not a breakaway measurement: the inside
                # wheel's drag, not free rolling resistance, is what it
                # overcame. Learning it is how half throttle became the
                # next pull-away's starting point.
                adapt.learn("taxi.breakaway",
                            max(0.15, min(0.50, took)), blend=0.5)
        d.throttle(lever)
        if state.on_ground and not on_water:
            # Fast is brought down on the brakes, not coasted out on the
            # idle: a squeeze that grows with how far over the speed is,
            # released again once it is not. Wet/icy/soft surfaces scale
            # the command by the shared grip factor (1.0 dry unchanged).
            grip = brake_grip_scale_for(self, state)
            eff_margin = min(brake_margin_kt, 2.0)
            brake = (min(0.65, 0.12 + (gs - target_kt) * 0.035) * grip
                     if gs > target_kt + eff_margin else 0.0)
            # The inside wheel joins the steering where it can help: a
            # taildragger at taxi speed, whose free-castering tail and
            # unblown rudder have nothing to give; a castoring-nosewheel
            # aeroplane, whose tiller never steers at all -- the Cirrus
            # POH's "minimum differential braking" is the whole answer
            # below rudder authority; and the apron pivot turn either
            # gear flies on the inside brake.
            if gs >= 1.0 \
                    and (tail or castor or self._turn_commit
                         or brake_turn):
                # The law's demand, not ``sent``: a model whose pedal
                # axis answers backwards still wants the inside wheel
                # for the turn it is making, not the wire's sign. And
                # the assist is a rolling turn's tool only: braked on
                # the inside wheel at a standstill it is not a pivot,
                # it is a chock -- the aeroplane sat on the runway's
                # edge for over a minute holding exactly the brake that
                # kept the nosewheel's turn from being made.
                if direct_castor_steer:
                    # The steering override flies the nosewheel directly
                    # now; the inside brake that used to pivot the turn
                    # is retired -- dragging it was the weave, the stalls
                    # and the grass. Speed braking alone remains.
                    add_left, add_right = 0.0, 0.0
                    signed_brake = 0.0
                elif castor and gs < tailwheel.DIFF_BRAKE_MAX_KT:
                    brake_rate = max(-rate_cap, min(rate_cap, rate_need))
                    brake_amount = (0.0 if abs(brake_rate) < 0.75 else
                                    min(0.25, abs(brake_rate)
                                        / self._brake_authority_at(gs)))
                    brake_amount *= tailwheel.brake_speed_fade(gs)
                    if gs < 10.0:
                        # Minimum differential braking is a squeeze, not
                        # a held quarter-pedal: more than this at walking
                        # pace stops the inside tyre and pivots the airframe
                        # around it, which is the donut rather than a turn.
                        # But the squeeze scales with the turn being asked:
                        # a firmer press against a full-rate demand is how
                        # the corner is made at all -- the flat eight
                        # percent cap measured out barely four percent on
                        # the live SR22's learned authority, and its nose
                        # never came onto the runway heading in minutes of
                        # creeping.
                        cap = 0.08 + 0.12 * min(
                            1.0, abs(brake_rate) / max(1.0, rate_cap))
                        brake_amount = min(brake_amount, cap)
                        # And a demand worth answering at all is worth a
                        # press the tyre can feel: single-digit braking is
                        # noise against a rolling airframe in either sim,
                        # whatever the learned authority divides out to.
                        if brake_amount > 0.0:
                            brake_amount = max(brake_amount, 0.08)
                    brake_amount *= grip
                    add_left, add_right = ((0.0, brake_amount)
                                           if brake_rate > 0.0 else
                                           (brake_amount, 0.0))
                    signed_brake = (brake_amount if brake_rate > 0.0
                                    else -brake_amount)
                elif castor:
                    add_left, add_right = 0.0, 0.0
                    signed_brake = 0.0
                elif tail:
                    brake_demand = (tail_schedule.brake_demand
                                    if tail_schedule is not None else rudder)
                    add_left, add_right = tailwheel.brake_assist(
                        brake_demand, gs)
                    add_left *= grip
                    add_right *= grip
                    signed_brake = (add_right if add_right > 0.0
                                    else -add_left)
                else:
                    add_left, add_right = tailwheel.brake_assist(rudder, gs)
                    add_left *= grip
                    add_right *= grip
                    signed_brake = (add_right if add_right > 0.0
                                    else -add_left)
                self._brake_check(signed_brake, rate, gs)
                left_brake, right_brake = tailwheel.split_brakes(
                    brake, add_left, add_right)
                d.brakes_split(left_brake, right_brake)
            else:
                d.brakes(brake)


    def _lineup_steer(self, state, correction_deg: float,
                      geom_ready: bool = False) -> None:
        """Confined-area line-up controller for steerable-gear aircraft.

        The general taxi servo cannot close this capture: its pursuit
        target keeps moving as the airframe rotates beside the line, the
        patchwork of corner, weave, commit and soft-ground protections
        then balances power against the scrub of the cocked nosewheel,
        and the aeroplane either pivots at a tenth of a degree a second
        for ever -- the live Baron at ELLX 24/India -- or spins through
        the runway heading once the deadlock breaks. A pilot lines up on
        two fixed references, not a moving point: the runway heading,
        and the centreline drifting closer under the wing. This is that
        controller. The heading capture is a proportional rate command:
        the ask bleeds away as the error closes, so the nose arrives
        without the overshoot the bang-bang laws buy.
        """
        self._sync_steer_regime()
        d = self.director
        if getattr(state, "parking_brake_trap", False) \
                and hasattr(self, "_ground_brake"):
            self._ground_brake(state, False)
        else:
            d.parking_brake(False)
        self._prop_levers()
        hdg = state.heading_true or 0.0
        rwy = float(self.state.runway_heading or 0.0)
        gs = float(state.ground_speed_kt or 0.0)
        tail = tailwheel.is_tailwheel(state)
        castor = tailwheel.is_castoring(state)
        direct_castor = bool(castor and castor_direct_steer(self, state, gs))
        grip = brake_grip_scale_for(self, state)
        on_water = (self._on_water(state) if hasattr(self, "_on_water")
                    else int(getattr(state, "surface_type", -1) or -1) == 2)
        err_rwy = heading_error_deg(rwy, hdg)
        corr = max(-35.0, min(35.0, correction_deg))
        rate = self._turn_rate(hdg)
        probe = self._stuck_probe(state, time.monotonic(), rate)
        if probe and gs < 8.0:
            # A cocked nosewheel is itself the brake on soft or rough
            # ground. While the probe is trying to get the tyres rolling,
            # the centreline correction is secondary and its large asks are
            # scrub, not steering.
            corr = max(-15.0, min(15.0, corr))
        settle = geom_ready or getattr(self, "_lineup_settling", False)
        if geom_ready and not getattr(self, "_lineup_settling", False):
            self._lineup_settling = True
        elif abs(err_rwy) > 4.0 or abs(corr) > 6.0:
            # The release cannot sit looser than the completion gate
            # itself: any band between them is a parked aeroplane the
            # gate never accepts and the nosewheel cannot correct
            # without rolling -- a settle entered at three degrees
            # whose momentum carries the nose to five is then stuck
            # forever. Releasing exactly at the gate means the settle
            # holds only while completion remains possible, and a
            # genuine excursion falls back to the capture, whose
            # correction pulses converge instead of deadlocking.
            self._lineup_settling = False
        if settle and getattr(self, "_lineup_settling", False):
            # Aligned geometry is the end of the capture, not a slower
            # one: a pilot stops on the paint and lets the nose settle
            # before the roll. Creeping after the last metre keeps the
            # nosewheel correcting at walking speed, where even the
            # small proportional asks swing the nose several degrees a
            # second forever -- the rotational gate the roll needs then
            # never passes, which is how the live Baron spent six
            # minutes creeping down ELLX 06 without ever being "lined
            # up". Stand still instead; stopped, the swing decays and
            # the gate takes itself. The settle is latched: geometry
            # noise straddling the gate must not alternate the aircraft
            # between parked and creeping, or the last fraction of a
            # degree never closes -- the nosewheel cannot steer a
            # stationary airframe.
            self._stop(state)
            return
        # Capture the runway heading first; the centreline offset is bought
        # after the nose points down the pavement, exactly as a pilot squares
        # the turn before drifting to the line. Fade that priority in rather
        # than switching it at twenty degrees: the old step made the demanded
        # heading jump fifteen degrees at the boundary, and the capture then
        # pumped the nose back and forth while the airframe drifted.
        corr *= 0.3 + 0.7 * max(0.0, 1.0 - abs(err_rwy) / 30.0)
        want_hdg = (rwy + corr) % 360.0
        # The no-sim plant steers to the published demand, exactly as it
        # does for the taxi servo: the orbit its stale read drew around
        # the live capture was the harness steering to the last taxi
        # want while the capture pedalled into a servo that was not
        # listening.
        self._steer_want = want_hdg
        err = heading_error_deg(want_hdg, hdg)
        if probe and gs < 2.0:
            # A stationary aircraft cannot steer around its nosewheel.
            # Straighten the wheel first; rolling authority comes back
            # before the capture asks for the turn again.
            err = 0.0
        # Proportional rate command, capped at a brisk walking turn: the
        # capture exponential is built in -- a small error is a small
        # rate ask, so the swing dies on the mark instead of crossing
        # it. The counter-pedal falls out of the same equation: error
        # nearly closed but still swinging is a negative rate error.
        rate_cap = castor_rate_cap(self, state, gs)
        if not castor:
            rate_cap = min(9.0, rate_cap)
        want_rate = max(-rate_cap, min(rate_cap, err * 0.5))
        authority = max(4.0, self._yaw_authority_at(gs))
        pedal = max(-0.5, min(0.5, (want_rate - rate) * 1.5 / authority))
        if abs(err) < 1.2 and abs(rate) < 1.0:
            pedal = 0.0
        prev_pedal = getattr(self, "_pedal_out", 0.0)
        step = max(-self._PEDAL_SLEW * 2.0,
                   min(self._PEDAL_SLEW * 2.0, pedal - prev_pedal))
        pedal = self._pedal_out = prev_pedal + step
        sent = pedal * self._pedal_dir()
        tail_schedule = None
        if tail:
            full_demand = max(-1.0, min(1.0, pedal / 0.5))
            tail_schedule = tailwheel.tailwheel_steering(full_demand, gs)
        rudder_write = (sent * tail_schedule.steer_scale
                        if tail_schedule is not None else sent)
        d.rudder(rudder_write)
        if tail:
            # Conventional gear: no nosewheel tiller; the tailwheel law
            # and differential braking fly the line-up turn.
            d.steering(tail_schedule.nosewheel_steer)
        elif castor and not direct_castor:
            d.steering(0.0)
        else:
            d.steering(sent * _nws_fade(gs))
        if state.on_ground and gs < 25.0:
            elevator, aileron = self._taxi_wind_controls(state, hdg)
            d.elevator(elevator)
            d.aileron(aileron)
        # Rolling speed is the steering's authority: too slow and the
        # nosewheel's scrub is a brake, which is the deadlock this
        # controller exists to end. The capture gets a brisk walk;
        # nearly squared away the speed comes back to a creep so the
        # numbers are not run through.
        target_kt = (3.0 if abs(err_rwy) < 10.0 and abs(corr) < 10.0
                     else 7.0 if abs(err_rwy) > 30.0 else 5.0)
        if probe:
            target_kt = max(target_kt, 5.0)
        if gs < target_kt - 1.0:
            want = 0.35
        elif gs > target_kt + 2.0:
            want = 0.0
        else:
            want = 0.18
        if probe:
            probe_want = self._breakaway_lever() + 0.15 * probe
            if gs > 4.0:
                probe_want *= max(0.0, 1.0 - (gs - 4.0) / 4.0)
            want = max(want, probe_want)
        lever = self._slew_lever(min(want, 1.0), up_per_s=0.20,
                                 down_per_s=0.40)
        d.throttle(lever)
        base_brake = 0.0
        if gs > target_kt + 1.5 and not on_water:
            cap_b = 0.45 if tail else 0.60
            base_brake = (min(cap_b, 0.15 + (gs - target_kt) * 0.04)
                          * grip)
        if tail or castor:
            add_left = add_right = 0.0
            if state.on_ground and gs >= 1.0 and not on_water:
                if tail and tail_schedule is not None:
                    brake_demand = tail_schedule.brake_demand
                elif castor and not direct_castor:
                    brake_demand = max(-1.0, min(1.0, pedal / 0.5))
                else:
                    brake_demand = 0.0
                add_left, add_right = tailwheel.brake_assist(
                    brake_demand, gs)
                add_left *= grip
                add_right *= grip
            left_brake, right_brake = tailwheel.split_brakes(
                base_brake, add_left, add_right)
            d.brakes_split(left_brake, right_brake)
        elif gs <= target_kt + 1.5:
            d.brakes(0.0)
        elif not on_water:
            d.brakes(base_brake)
        log.info(
            "lineup steer: hdg %.0f want %.0f err %+.0f rate %+.1f "
            "pedal %+.2f gs %.1f corr %+.0f",
            hdg, want_hdg, err, rate, sent, gs, corr)

    def _stop(self, state, target_kt: float = 0.0) -> None:
        """Roll out to a stop: idle, braking, controls centred."""
        d = self.director
        if getattr(self.state, "crank_engaged", False):
            # An engine being cranked needs its throttle cracked open:
            # fuel-injected engines do not fire on a closed throttle,
            # and the idle stomp here is what pinned the Baron at
            # 30-65 RPM without combustion through every cold-start
            # attempt of the validation campaign.
            d.throttle(0.25)
        else:
            d.throttle(0.0)
            d.throttle_idle()
        self._last_lever = 0.0
        self._turn_commit = 0
        self._ground_still_since = 0.0
        self._stuck_probe_level = 0
        self._unstick_roll_since = 0.0
        self._sync_steer_regime()
        s_turn = getattr(self, "_s_turn", None)
        if s_turn is not None:
            s_turn.reset()
        gs = state.ground_speed_kt or 0.0
        on_water = (self._on_water(state) if hasattr(self, "_on_water")
                    else int(getattr(state, "surface_type", -1) or -1) == 2)
        grip = brake_grip_scale_for(self, state)
        if state.on_ground:
            d.autopilot(False)
        if gs <= 1.0:
            now = time.monotonic()
            since = getattr(self, "_stop_since", None)
            if since is None:
                since = now
            self._stop_since = since
            self._rolling_stop_since = None
            self._reset_steer_memory()
            d.rudder(0.0)
            d.steering(0.0)
            # Centre first: X-Plane's CENTER_AILER_RUDDER writes the
            # brake ratios to zero and releases the toe-brake override,
            # so the holding brake written before it was erased the same
            # tick. The final brake application follows the centring.
            d.center_controls()
            if not on_water:
                if now - since >= 15.0:
                    self._ground_brake(state, True)
                else:
                    d.brakes(min(1.0, 0.4 * grip))
        elif state.on_ground:
            now = time.monotonic()
            roll_since = getattr(self, "_rolling_stop_since", None)
            if roll_since is None:
                roll_since = now
            self._rolling_stop_since = roll_since
            self._stop_since = None
            if not on_water:
                press = 1.0 if (now - roll_since >= 3.0) else min(1.0, 0.35 + gs * 0.04)
                d.brakes(min(1.0, press * grip))
            d.rudder(0.0)
            d.steering(0.0)
            d.elevator(0.0)
            d.aileron(0.0)
