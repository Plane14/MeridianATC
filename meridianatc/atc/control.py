"""Closed-loop axis controllers for the autonomous pilots.

What a first officer does with a hand on the lever, written down: a
proportional term for how far off the number is, an integral for the
trim the model never publishes, a derivative for the swing. Each axis
carries the protections that keep a bad model or a bad gain inside the
envelope: output clamps, a slew limit so the controls never jump, an
integral that stops winding when the output is already at its stop, a
derivative taken on the measurement so a step in the target does not
kick the aeroplane, and a deadband so a lever does not chase the last
knot forever.

The gains live in :mod:`meridianatc.atc.control_gains`, one bundle per
aircraft class, refinable per add-on through the autofly profiles.
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable
from dataclasses import dataclass


@dataclass(frozen=True)
class PidTerms:
    """The three numbers a channel tunes with.

    Units are the caller's: a throttle channel is lever-fraction per
    knot of error, a collective channel per-cent of collective per foot.
    ``deadband`` is |error| below which nothing accumulates or moves;
    ``integral_cap`` bounds what the integrator may hold, in output
    units; ``low``/``high`` clamp the output; ``slew`` bounds how fast
    it may move, in output units per second; ``wrap`` names a periodic
    error span (360 for degrees) so the derivative does not see a jump
    where the angle wrapped.
    """

    kp: float = 0.0
    ki: float = 0.0
    kd: float = 0.0
    deadband: float = 0.0
    integral_cap: float = math.inf
    low: float = -math.inf
    high: float = math.inf
    slew: float = math.inf
    wrap: float | None = None


def _wrap_delta(delta: float, span: float | None) -> float:
    """A difference folded onto the short way round a periodic axis."""
    if span is None or span <= 0.0:
        return delta
    half = span / 2.0
    return (delta + half) % span - half


class Pid:
    """One axis of closed-loop control.

    ``update(error, dt=None, measurement=None)`` returns the output,
    clamped and slew-limited. ``dt`` may be omitted: the controller
    keeps its own clock then, which is what the per-tick call sites do.
    A stalled or negative ``dt`` contributes no integral or derivative,
    so a paused simulator does not poison the loop; a very large one is
    folded down rather than trusted.
    """

    # A dt beyond this is a pause/resume, not a sample: the integral is
    # trusted with no more than this, and the derivative is skipped.
    DT_MAX = 5.0
    DT_MIN = 0.02
    DERIV_TAU = 0.10

    def __init__(self, terms: PidTerms,
                 clock: Callable[[], float] = time.monotonic):
        self.terms = terms
        self._clock = clock
        self._i = 0.0
        self._prev_error: float | None = None
        self._prev_measure: float | None = None
        self._prev_t: float | None = None
        self._d_filt: float | None = None
        self._out: float | None = None
        self._saturated: bool = False

    @property
    def output(self) -> float | None:
        """The last output, or None before the first update."""
        return self._out

    def update(self, error: float, dt: float | None = None,
               measurement: float | None = None,
               rate: float | None = None,
               effort: float = 1.0) -> float:
        t = self.terms
        previous = self._out if self._out is not None else 0.0
        # Non-finite inputs are a bad sample, not a control demand: reject
        # them before touching the integrator, derivative filter, or any
        # history, so one NaN cannot poison every output after it.
        if not math.isfinite(error) \
                or (measurement is not None
                    and not math.isfinite(measurement)) \
                or (rate is not None and not math.isfinite(rate)) \
                or (dt is not None and not math.isfinite(dt)):
            return previous
        now = self._clock()
        if not math.isfinite(now):
            return previous
        if dt is None:
            dt = 0.0 if self._prev_t is None else now - self._prev_t
        if not math.isfinite(dt):
            return previous
        self._prev_t = now
        fresh = 0.0 < dt <= self.DT_MAX
        if dt > self.DT_MAX:
            dt = self.DT_MAX

        # The pass's effort: how hard the hand presses right now. Over one
        # is a firmer hand -- the correction the situation wants is made
        # decisively rather than worked up to; under one is a soft one --
        # the hand that is arriving does not drive through the target.
        # It scales the proportional and derivative terms only: the
        # integrator holds the model's learned trim, and an urgent pass
        # must not inflate the figure a quiet one measured.
        effort = max(0.25, min(2.5, effort)) if effort != 1.0 else effort

        # Proportional, deadbanded.
        err = 0.0 if abs(error) < t.deadband else error
        p_term = t.kp * err * effort

        # Derivative computed BEFORE anti-windup so full P+I+D (and slew
        # clamping) guards integrator windup accurately. High-rate finite
        # differences are 1st-order low-pass filtered to curb sensor noise.
        d_term = 0.0
        if t.kd and fresh:
            dt_d = max(self.DT_MIN, dt)
            if rate is not None:
                d_raw = rate
            elif measurement is not None and self._prev_measure is not None:
                d_raw = -_wrap_delta(measurement - self._prev_measure, t.wrap) / dt_d
            elif self._prev_error is not None:
                d_raw = _wrap_delta(error - self._prev_error, t.wrap) / dt_d
            else:
                d_raw = 0.0
            if rate is not None or dt >= 0.5 or self._d_filt is None:
                d = d_raw
            else:
                alpha = dt / (self.DERIV_TAU + dt)
                d = self._d_filt + alpha * (d_raw - self._d_filt)
            if rate is None:
                self._d_filt = d
            d_term = t.kd * d * effort

        # Integral with back-checking against full P+I+D rails and slew bounds.
        if t.ki > 0.0 and fresh:
            trial = self._i + err * dt
            cap = t.integral_cap / t.ki
            trial = max(-cap, min(cap, trial))
            would = p_term + t.ki * trial + d_term
            hi = t.high
            lo = t.low
            if self._out is not None and t.slew < math.inf:
                step = t.slew * min(dt, self.DT_MAX)
                hi = min(hi, self._out + step)
                lo = max(lo, self._out - step)
            saturating_up = hi < math.inf and would >= hi
            saturating_dn = lo > -math.inf and would <= lo
            pushing = (saturating_up and err > 0.0) or (saturating_dn and err < 0.0)
            if not pushing:
                self._i = trial
        out = p_term + t.ki * self._i + d_term
        self._prev_error = error
        if measurement is not None:
            self._prev_measure = measurement

        # Output clamp, then the slew limit: keep slew active even on resume.
        raw_clamped = max(t.low, min(t.high, out))
        out = raw_clamped
        slew_clamped = False
        if self._out is not None and t.slew < math.inf and dt >= 0.0:
            step = t.slew * min(dt, self.DT_MAX)
            slewed = max(self._out - step, min(self._out + step, out))
            slew_clamped = slewed != out
            out = max(t.low, min(t.high, slewed))
        self._saturated = (
            (t.high < math.inf and out >= t.high - 1e-9)
            or (t.low > -math.inf and out <= t.low + 1e-9)
            or slew_clamped
        )
        self._out = out
        return out

    __call__ = update

    def reset(self, output: float | None = None) -> None:
        """Drop the memory for a phase change or a bumpless transfer.

        ``output`` re-seeds where the loop starts: the last output, and
        -- where the law has an integral term -- the integrator itself,
        preloaded so the first update comes out at that output rather
        than at whatever the proportional term alone would say. Taking
        over a lever that is already somewhere starts there.
        """
        t = self.terms
        self._i = 0.0
        if output is not None and t.ki > 0.0:
            self._i = output / t.ki
            cap = t.integral_cap / t.ki
            self._i = max(-cap, min(cap, self._i))
        self._prev_error = None
        self._prev_measure = None
        self._prev_t = None
        self._d_filt = None
        self._saturated = False
        self._out = output


__all__ = ["Pid", "PidTerms"]
