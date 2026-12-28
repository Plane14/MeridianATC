"""What the first officer has learned about the aeroplane it is flying.

Every add-on model is a little different: a collective that needs 62 %
rather than the 55 % the gains were tuned at, a steering axis that steers
the wrong way, a nosewheel whose authority is nothing like the book figure.
None of that is in any published number, so the FO measures it. What is
learned on one flight -- a trim, a gain scale, a control polarity, a
steering authority -- is kept per aircraft model and preloaded on the
next, so the second flight in the same add-on starts where the first one
ended rather than from scratch.

What is learned
---------------

Trims
    Where a lever actually rests. Every PID channel with an integral
    term converges to the output that holds its error at zero -- that
    value *is* the trim -- so it is written down at phase changes and
    while the channel sits inside its deadband, and the integrator is
    preloaded with it when the channel next resets. A model whose
    flare lever wants to sit at 18 % rather than 30 % opens there on
    the next landing instead of hunting for it.

Scales
    A multiplier on a channel's gains, grown when the loop saturates
    and the error is not coming in (the aeroplane responds less than
    the tuned model, so ask more) and shrunk when the error keeps
    changing sign under a working lever (it responds more, so ask
    less). Bounded both ways, so a bad model is met with firmer or
    gentler hands, never with an open loop or a dead one.

Assist
    The per-instant version of the same idea, working in ticks where
    the scale works in flights. While an error is not coming in the
    loop presses harder this pass; once it is coming in the hand eases
    back, and an error that has just collapsed under its recent size
    is met softly, so the arrival is braked before the crossing rather
    than hunted after it. It is never written down -- the situation
    that asked for it is gone the next tick.

Signs
    Which way a control works. The taxi code already measures whether
    applying steering turns the nose left or right and flips the input
    to match; that measurement is kept, so a model whose steering is
    wired backwards is known backwards before the first metre is
    taxied on the next flight.

Values
    Anything else a piece of code wants to remember about the model,
    by name: the measured steering authority (deg/s of yaw per unit of
    tiller), the rotorcraft collective trim, and the like.

The store lives at ``data/control_adaptations.json``, one entry per
aircraft title (or ICAO type where no title is known), written at the
end of each leg and once a minute while flying. Everything fails
closed: a file that cannot be read, an add-on that reports no title,
a store that was never written -- each just means the FO flies on the
tuned defaults, exactly as it did before this existed.
"""

from __future__ import annotations

import contextlib
import json
import logging
import math
import os
import tempfile
import threading
import time
from dataclasses import replace
from pathlib import Path

from ..paths import data_dir
from .control import Pid, PidTerms, _effective_bounds

log = logging.getLogger(__name__)

#: Bounds for a learned gain scale: firmer than tuned, never more than
#: two and a half times; gentler, never less than forty per cent.
SCALE_LO, SCALE_HI = 0.4, 2.5

#: How long a channel may sit on its clamp with the error still outside
#: the deadband before its gains are grown a step.
SAT_S = 2.5

#: The gain step on saturation, and its inverse on oscillation. The
#: steps are decisive rather than timid: a model that answers badly is
#: found quickly on the first flight, and the bounds below are what keep
#: a fast verdict from overshooting into the next one.
SCALE_UP, SCALE_DOWN = 1.25, 0.78

#: How long a bounded integrating loop must hold cleanly -- off its
#: output clamps, inside its deadband, not saturated -- before a shrunken
#: scale recovers one slow step toward neutral. Integrating channels are
#: not grown by saturation (a lever on its physical stop has no more
#: authority to give), so without this path an oscillation verdict would
#: ratchet them down to SCALE_LO and leave them there forever.
SCALE_RECOVER_S = 20.0
SCALE_RECOVER_STEP = 1.15

#: Error sign flips inside this window while the lever is past half
#: travel mean the loop is chasing itself; the gains come down a step.
OSC_WINDOW_S, OSC_FLIPS = 15.0, 6

#: After a gain step the loop is left alone to show the new gain before
#: another may be taken. Without it the saturation "ask more" and the
#: oscillation "ask less" chase each other -- a lever swinging onto a
#: rail looks saturated while it hunts, so the two verdicts must not be
#: allowed to alternate in quick succession.
BUMP_GAP_S = 7.0

#: How long a loop must hold inside its deadband, off its output clamps,
#: before the output is trim rather than a transient crossing. A porpoising
#: lever passes through the speed window twice a cycle; neither crossing is
#: the power the aeroplane settles at.
TRIM_SETTLE_S = 3.0

#: How fast a trim observation is blended in: an exponential blend, so a
#: single odd phase cannot move a trim that took a flight to learn.
TRIM_BLEND = 0.10

#: How fast a named scalar is blended in when a caller ``learn``s it.
VALUE_BLEND = 0.5

#: Bounds for the per-instant assist: harder than neutral, never past
#: 1.8 times; softer, never below 0.55. It works in ticks where the
#: learned scale works in flights -- a pass's press, not a model's
#: figure, so it is never written down.
ASSIST_LO, ASSIST_HI = 0.55, 1.8

#: How fast the assist climbs while an error is not coming in, eases
#: off once it has collapsed under its recent size, and drifts back to
#: neutral between the two, per second of evidence.
ASSIST_UP_S, ASSIST_DOWN_S, ASSIST_HOME_S = 0.45, 0.9, 1.5
#: How long a sign reversal is protected before it may be pressed hard again.
ASSIST_REVERSAL_S = 1.0

#: The trailing figure the "is the error coming in" question is asked
#: against: an exponential of |error| at this per-second blend -- slow
#: enough that a tick of noise is not a verdict, fast enough that an
#: error holding its own is seen within a couple of seconds.
ERR_REF_BLEND_S = 0.5

#: The most aircraft models kept: enough for a large fleet, bounded so a
#: pilot who flies everything does not grow the file without limit.
MAX_MODELS = 200

#: A control store is a few kilobytes; a file beyond this is corrupt or
#: foreign and is ignored rather than read into memory. Read one byte past
#: the limit in ``_load_store`` so an oversized file is never slurped.
MAX_STORE_BYTES = 2 * 1024 * 1024

#: Cap on each section's entries when parsing a store or an entry, so a
#: crafted file of millions of keys cannot turn into an unbounded dict.
MAX_SECTION_ENTRIES = 1024

#: Stored-learning format. Version three followed three measurement fixes:
#: PID scales used to grow merely for sitting on a clamp even while the
#: error was closing, steering authority counted alternating sides of a
#: weave as valid samples, and trims were written while an oscillating
#: lever crossed its deadband. Version four follows the adaptive-control
#: hardening pass -- finite-sample rejection, derivative deadband/rate
#: filtering, external-clamp anti-windup, integrating-scale recovery and
#: bounded named values -- and drops the rotor AdaptivePid trim channels
#: written through the double-trim path. Values written by older
#: measurements are not a safe starting point, so an older store keeps
#: what is still safe (polarities, unrelated scalars) and relearns the
#: tainted evidence cleanly.
STORE_SCHEMA = 4

#: Known named values are clamped to physically plausible bounds when a
#: store is loaded (and when written, so a poisoned calculation cannot
#: persist). Unknown names are kept as finite numbers only.
VALUE_BOUNDS: dict[str, tuple[float, float]] = {
    "cyclic.trim": (-4800.0, 4800.0),
    "coll_trim": (0.0, 100.0),
    "coll.trim.cruise": (0.0, 100.0),
    "pedals.anti_torque": (-50.0, 50.0),
    "steer.flip": (0.0, 1.0),
    "pedals.flip": (0.0, 1.0),
    "cyclic.flip": (0.0, 1.0),
    "taxi.breakaway": (0.15, 0.50),
    "rotate.pitch": (0.0, 25.0),
    "flare.bias": (-50.0, 150.0),
}
VALUE_PREFIX_BOUNDS: tuple[tuple[str, tuple[float, float]], ...] = (
    ("steer.authority", (0.0, 120.0)),
    ("brake.authority", (0.0, 300.0)),
    ("pedals.authority", (0.0, 400.0)),
)

#: Learned channel trims stay inside their actuator's plausible range.
TRIM_BOUNDS: dict[str, tuple[float, float]] = {
    "taxi": (0.0, 1.0),
    "steer": (-1.0, 1.0),
    "rotation": (-1.0, 1.0),
    "flare": (-1.0, 1.0),
    "collective": (-100.0, 100.0),
    "collective_cruise": (-100.0, 100.0),
    "cyclic": (-4800.0, 4800.0),
    "pedals": (-5000.0, 5000.0),
    "rotor": (-100.0, 100.0),
}

#: Rotorcraft channels whose AdaptivePid trims were written through the
#: old double-trim path (the store preloaded the integrator while the
#: rotor controller also carried its own state trim).
ROTOR_TRIM_CHANNELS = frozenset({
    "collective", "collective_cruise", "cyclic", "pedals", "rotor",
})

#: One process-wide lock serialises store mutation, loading and disk writes.
_STORE_LOCK = threading.RLock()


def _store_path() -> Path:
    return data_dir() / "control_adaptations.json"


def _number(value) -> float | None:
    """A finite JSON number, rejecting booleans and numeric strings."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return number if math.isfinite(number) else None


def _integer(value) -> int | None:
    """A finite integral JSON number, rejecting booleans and strings."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    if isinstance(value, float):
        if not math.isfinite(value) or not value.is_integer():
            return None
        return int(value)
    return int(value)


def _schema_version(data: dict) -> int:
    """The entry schema as an integer; malformed values read as legacy."""
    raw = data.get("schema", 1)
    if raw is None:
        return 1
    if isinstance(raw, bool):
        log.warning("control adaptation schema is a boolean; treating as legacy")
        return 1
    if isinstance(raw, int):
        version = raw
    elif isinstance(raw, float) and math.isfinite(raw) and raw.is_integer():
        version = int(raw)
    else:
        log.warning("control adaptation schema %r is not numeric; treating as legacy",
                    raw)
        return 1
    if version < 1:
        log.warning("control adaptation schema %r is invalid; treating as legacy",
                    raw)
        return 1
    return version


def _value_bounds(name: str) -> tuple[float, float] | None:
    if name in VALUE_BOUNDS:
        return VALUE_BOUNDS[name]
    for prefix, bounds in VALUE_PREFIX_BOUNDS:
        if name == prefix or name.startswith(prefix + "."):
            return bounds
    return None


def _bounded_value(name: str, value: float) -> float:
    bounds = _value_bounds(name)
    if bounds is None:
        return value
    low, high = bounds
    return max(low, min(high, value))


def _bounded_trim(channel: str, value: float) -> float:
    bounds = TRIM_BOUNDS.get(channel)
    if bounds is None:
        return value
    low, high = bounds
    return max(low, min(high, value))


def _numbers(raw) -> dict[str, float]:
    """Finite numeric entries of a store section, rejecting strings/bools."""
    out: dict[str, float] = {}
    if not isinstance(raw, dict):
        return out
    for index, (key, value) in enumerate(raw.items()):
        if index >= MAX_SECTION_ENTRIES:
            log.warning("control adaptation section has too many entries; "
                        "ignoring the rest")
            break
        number = _number(value)
        if number is None:
            continue
        out[str(key)] = number
    return out


def _normalise_key(text: str) -> str:
    return " ".join(str(text or "").split()).casefold()


class Adaptation:
    """One aircraft model's learned control values.

    ``enabled`` False is the no-store case -- an aircraft with no title
    and no type, or the setting off: reads hand back the defaults and
    writes are dropped, so the loops behave exactly as they did before.
    """

    __slots__ = ("enabled", "trims", "scales", "signs", "values", "_touched",
                 "_last_used")

    def __init__(self, enabled: bool = True) -> None:
        self.enabled = enabled
        self.trims: dict[str, float] = {}
        self.scales: dict[str, float] = {}
        self.signs: dict[str, int] = {}
        self.values: dict[str, float] = {}
        self._touched = False
        self._last_used = 0

    # -- trims ------------------------------------------------------------

    def trim(self, channel: str, default: float = 0.0) -> float:
        """The learned resting output of a channel, in output units."""
        return self.trims.get(channel, default) if self.enabled else default

    def learn_trim(self, channel: str, output: float,
                   blend: float = TRIM_BLEND) -> None:
        """Blend an observed resting output into the channel's trim."""
        if not self.enabled or not math.isfinite(output):
            return
        with _STORE_LOCK:
            output = _bounded_trim(channel, output)
            old = self.trims.get(channel)
            if old is None:
                self.trims[channel] = output
            else:
                self.trims[channel] = old + (output - old) * blend
            self._touched = True

    # -- scales -----------------------------------------------------------

    def scale(self, channel: str) -> float:
        """The learned gain multiplier of a channel; 1.0 until learned."""
        if not self.enabled:
            return 1.0
        return max(SCALE_LO, min(SCALE_HI, self.scales.get(channel, 1.0)))

    def learn_scale(self, channel: str, scale: float) -> None:
        if not self.enabled or not math.isfinite(scale):
            return
        scale = max(SCALE_LO, min(SCALE_HI, scale))
        with _STORE_LOCK:
            if scale != self.scales.get(channel):
                self.scales[channel] = scale
                self._touched = True

    # -- signs ------------------------------------------------------------

    def sign(self, channel: str) -> int:
        """The learned control polarity: +1 normal, -1 reversed, 0 unknown."""
        if not self.enabled:
            return 0
        votes = self.signs.get(channel, 0)
        return (votes > 0) - (votes < 0)

    def vote(self, channel: str, direction: int) -> int:
        """One observation of which way a control worked.

        ``direction`` +1 says the response was the expected one, -1 the
        reversed one. Votes run to five either way; the tally is what is
        stored, so a model already known reversed starts there.
        """
        if not self.enabled:
            return 0
        with _STORE_LOCK:
            votes = max(-5, min(5, self.signs.get(channel, 0) + direction))
            if votes != self.signs.get(channel, 0):
                self.signs[channel] = votes
                self._touched = True
            return votes

    def learn_votes(self, channel: str, votes: int) -> None:
        """Write a vote tally back -- the flip code re-seeds the count."""
        if not self.enabled:
            return
        votes = max(-5, min(5, int(votes)))
        with _STORE_LOCK:
            if votes != self.signs.get(channel, 0):
                self.signs[channel] = votes
                self._touched = True

    # -- named scalars ----------------------------------------------------

    def value(self, name: str, default: float = 0.0) -> float:
        """A remembered figure -- a steering authority, a collective trim."""
        return self.values.get(name, default) if self.enabled else default

    def set(self, name: str, value: float) -> None:
        """Write a named figure outright -- a learned polarity, a trim."""
        if not self.enabled or not math.isfinite(value):
            return
        value = _bounded_value(name, value)
        with _STORE_LOCK:
            if self.values.get(name) != value:
                self.values[name] = value
                self._touched = True

    def learn(self, name: str, sample: float,
              blend: float = VALUE_BLEND) -> None:
        if not self.enabled or not math.isfinite(sample):
            return
        sample = _bounded_value(name, sample)
        with _STORE_LOCK:
            old = self.values.get(name)
            if old is None:
                self.values[name] = sample
            else:
                self.values[name] = old + (sample - old) * blend
            self._touched = True

    # -- serialisation ----------------------------------------------------

    def as_dict(self) -> dict:
        return {
            "schema": STORE_SCHEMA,
            "trims": self.trims, "scales": self.scales,
            "signs": self.signs, "values": self.values,
        }

    @classmethod
    def from_dict(cls, data: dict) -> Adaptation:
        found = cls()
        if not isinstance(data, dict):
            return found
        schema = _schema_version(data)
        if schema > STORE_SCHEMA:
            log.warning(
                "control adaptation entry schema %s is newer than this "
                "build supports (%s); ignoring rather than downgrading it",
                schema, STORE_SCHEMA)
            return found
        found.trims = {
            channel: _bounded_trim(channel, value)
            for channel, value in _numbers(data.get("trims")).items()
        }
        found.scales = {
            key: max(SCALE_LO, min(SCALE_HI, value))
            for key, value in _numbers(data.get("scales")).items()
        }
        signs = data.get("signs", {})
        if isinstance(signs, dict):
            for index, (key, value) in enumerate(signs.items()):
                if index >= MAX_SECTION_ENTRIES:
                    log.warning("control adaptation signs section has too "
                                "many entries; ignoring the rest")
                    break
                votes = _integer(value)
                if votes is not None:
                    found.signs[str(key)] = max(-5, min(5, votes))
        found.values = {
            name: _bounded_value(name, value)
            for name, value in _numbers(data.get("values")).items()
        }
        # A vertical-path correction has no resting value at zero
        # error, and an airborne throttle has no single resting value
        # across speed/height/configuration. Stores written while either
        # was treated as a lever trim are not merely stale, they are the
        # wrong physical quantity.
        for channel in TRIMLESS_CHANNELS:
            found.trims.pop(channel, None)
        if schema < 3:
            # Schema three is the trim/scale measurement fix. Values
            # written before it include exactly the poison seen live:
            # throttle and taxi gains at their upper stop, and lever
            # positions captured while a porpoise crossed its speed
            # deadband. Neither is safe seed memory.
            found.trims = {}
            found.scales = {}
            found.values = {
                k: v for k, v in found.values.items()
                if not k.startswith("steer.authority")
                and k != "rotate.pitch"}
        elif schema < 4:
            # Schema four: rotor AdaptivePid trims came from a double-trim
            # path (the integrator preload and the rotor's own state trim
            # both carried the same figure), and the cyclic named trim was
            # poison from that winding. Drop them for a clean relearn.
            for channel in ROTOR_TRIM_CHANNELS:
                found.trims.pop(channel, None)
            found.values.pop("cyclic.trim", None)
        return found


#: Channels whose zero-error output is not one durable lever position.
#: A path-error vertical-speed correction is zero once the aeroplane is on
#: the path, so remembering it only invents a descent or climb. Throttle is
#: trimless for the opposite reason: the power that holds the bug is a
#: function of altitude, speed, configuration and vertical profile, so a
#: cruise-lever figure carried into an approach is not a trim at all -- the
#: live King Air opened every speed loop near the 80 per cent it had needed
#: earlier and stayed fast around the circling pattern. The loop's online
#: integrator still finds the present condition's power; it simply is not
#: carried into another condition as though it were constant rigging.
TRIMLESS_CHANNELS = {"vertical", "throttle"}


class AdaptivePid(Pid):
    """A :class:`Pid` whose gains and trim learn from the aircraft.

    ``channel`` names the loop ("throttle", "collective", ...) and
    ``adapt`` is the aircraft's store; a disabled store makes this a
    plain ``Pid`` with a preload step that costs nothing. The learned
    trim preloads the integrator on every reset -- the phase changes
    where the base class clears its memory are exactly where the learned
    figure should be put back.
    """

    def __init__(self, channel: str, adapt: Adaptation, terms: PidTerms,
                 clock=time.monotonic) -> None:
        self.channel = channel
        self._adapt = adapt
        self._base_terms = terms
        self._scale = adapt.scale(channel)
        super().__init__(self._scaled(terms, self._scale), clock)
        self._sat_t = 0.0
        self._last_sign = 0
        self._flips: list[float] = []
        # The last gain step, well in the past so the first evidence may act.
        self._bump_t = float("-inf")
        # The instant assist and the error reference it is judged
        # against: neutral and unreferenced until the first pass.
        self._assist = 1.0
        self._assist_sign = 0
        self._assist_reversal_s = 0.0
        self._err_ref = 0.0
        self._learn_err = None
        self._vtime = 0.0
        self._last_err: float | None = None
        self._osc_samples: list[tuple[float, float]] = []
        self._learns_trim = channel not in TRIMLESS_CHANNELS
        self._settled_t = 0.0
        self._clean_t = 0.0
        if terms.ki:
            self.reset()

    @staticmethod
    def _scaled(terms: PidTerms, scale: float) -> PidTerms:
        if scale == 1.0:
            return terms
        return replace(terms, kp=terms.kp * scale, ki=terms.ki * scale,
                       kd=terms.kd * scale)

    def update(self, error: float, dt: float | None = None,
               measurement: float | None = None,
               rate: float | None = None,
               effort: float | None = None,
               external_low: float | None = None,
               external_high: float | None = None,
               learn: bool = True) -> float:
        previous = self._out if self._out is not None else 0.0
        # Reject a bad sample before the assist, timers, timestamps or
        # learning see it. The parent PID has the same finite guard, but
        # this wrapper touches its own adaptive memory before delegating.
        if not math.isfinite(error) \
                or (measurement is not None
                    and not math.isfinite(measurement)) \
                or (rate is not None and not math.isfinite(rate)) \
                or (effort is not None
                    and (isinstance(effort, bool)
                         or not isinstance(effort, (int, float))
                         or not math.isfinite(effort))) \
                or (external_low is not None
                    and not math.isfinite(external_low)) \
                or (external_high is not None
                    and not math.isfinite(external_high)):
            return previous
        explicit_dt = dt is not None
        if explicit_dt:
            try:
                dt = float(dt)
            except (TypeError, ValueError):
                return previous
            if not math.isfinite(dt):
                return previous
            if 0.0 < dt <= self.DT_MAX:
                self._vtime += dt
            now = self._vtime
        else:
            now = self._clock()
            if not math.isfinite(now):
                return previous
            dt = 0.0 if self._prev_t is None else now - self._prev_t
            if not math.isfinite(dt):
                return previous
        if effort is None:
            effort = (self._assist_for(error, dt)
                      if learn and self._adapt.enabled and 0.0 < dt <= self.DT_MAX
                      else 1.0)
        out = super().update(error, dt=dt, measurement=measurement,
                             rate=rate, effort=effort,
                             external_low=external_low,
                             external_high=external_high)
        # Keep PID timestamp consistent with single clock source when explicit dt used.
        self._prev_t = now if not explicit_dt else self._prev_t
        # A deliberately non-learning pass -- the helicopter's cascade
        # feeding a shaped demand rather than the aircraft's answer -- is
        # not trim evidence. Keeping its error would let the next phase
        # reset write a trim measured from the wrong signal.
        self._last_err = error if learn else None
        if not self._adapt.enabled or not (0.0 < dt <= self.DT_MAX):
            return out
        if learn:
            if math.isfinite(out) and math.isfinite(error) \
                    and math.isfinite(dt) and math.isfinite(now):
                self._learn(error, out, dt, now,
                            external_low=external_low,
                            external_high=external_high)
        else:
            self._sat_t = max(0.0, self._sat_t - 2.0 * dt)
        return out

    __call__ = update

    def _assist_for(self, error: float, dt: float) -> float:
        """This pass's press: how hard the loop leans right now.

        The learned scale is the model's answer over a flight; the
        assist is the situation's answer this tick. An error that is
        holding its own against the loop -- the aeroplane not coming
        round, a stale read, an axis the model answers weakly -- is
        pressed against harder now rather than after the saturation
        verdict lands; an error that has collapsed well under its
        recent size is met softly, the braking a weave needs before
        the crossing and not the correction it chases after it.
        """
        if not math.isfinite(error) or not math.isfinite(dt) or dt <= 0.0:
            return self._assist
        t = self.terms
        err = 0.0 if abs(error) < t.deadband else error
        size = abs(err)
        ref = self._err_ref
        had_reference = ref > 0.0
        self._err_ref = (size if not ref
                         else ref + (size - ref)
                         * min(1.0, dt * ERR_REF_BLEND_S))
        sign = (err > 0.0) - (err < 0.0)
        reversed_sign = bool(sign and self._assist_sign
                             and sign != self._assist_sign)
        if sign:
            self._assist_sign = sign
        if not err:
            # In the deadband: the hand is already neutral, no opinion.
            self._assist += (1.0 - self._assist) * min(1.0, dt * 2.0)
        elif reversed_sign or self._assist_reversal_s > 0.0:
            # The error has crossed onto the other side: the correction
            # has already done its work. Do not press harder against the
            # new sign -- that is the second half of a pilot-induced
            # oscillation. Bring the hand back to neutral for the first
            # second after the crossing; if the new error is a real step
            # rather than overshoot it can earn a firmer press after that.
            if reversed_sign:
                self._assist_reversal_s = ASSIST_REVERSAL_S
            self._assist += (1.0 - self._assist)                 * min(1.0, dt * ASSIST_HOME_S)
        elif ref > 0.0 and size <= ref * 0.45:
            # Collapsed to under half of where it was: arriving -- ease
            # off so it lands rather than drives through.
            self._assist = max(ASSIST_LO, self._assist - ASSIST_DOWN_S * dt)
        elif had_reference and size >= ref * 0.92:
            # Not coming in -- holding or growing: press harder now. The
            # first sample is the reference itself, not evidence that the
            # error is refusing to close.
            self._assist = min(ASSIST_HI, self._assist + ASSIST_UP_S * dt)
        else:
            # Coming in but not yet arrived: back toward a neutral hand.
            self._assist += (1.0 - self._assist) \
                * min(1.0, dt * ASSIST_HOME_S)
        self._assist_reversal_s = max(0.0, self._assist_reversal_s - dt)
        return self._assist

    def _learn(self, error: float, out: float, dt: float, now: float,
               external_low: float | None = None,
               external_high: float | None = None) -> None:
        if not (math.isfinite(error) and math.isfinite(out)
                and math.isfinite(dt) and math.isfinite(now)) or dt <= 0.0:
            return
        t = self.terms
        err = 0.0 if abs(error) < t.deadband else error
        eff_low, eff_high = _effective_bounds(t, external_low, external_high)

        # Inside the deadband the output that is holding is the trim --
        # holding, not crossing. Clamp positions (including an external
        # effective clamp) are disqualified too: trim is where the control
        # rests, never where the travel stops.
        clamped = (eff_high < math.inf and out >= eff_high - 1e-9) \
            or (eff_low > -math.inf and out <= eff_low + 1e-9)
        if self._learns_trim and t.ki and not err and not clamped:
            self._settled_t += dt
            if self._settled_t >= TRIM_SETTLE_S:
                self._adapt.learn_trim(self.channel, out,
                                       blend=min(dt * TRIM_BLEND, 0.25))
        else:
            self._settled_t = 0.0

        # Clean flight is the integrating loop's recovery evidence: off
        # its stops, inside the deadband, not saturated. Recovery is slow
        # and only returns toward neutral, never past it.
        if self._base_terms.ki:
            clean = not err and not clamped and not self._saturated
            if clean:
                self._clean_t += dt
                if self._clean_t >= SCALE_RECOVER_S:
                    self._clean_t = 0.0
                    if abs(self._scale - 1.0) > 1e-9:
                        if self._scale < 1.0:
                            target = min(1.0, self._scale * SCALE_RECOVER_STEP)
                        else:
                            target = max(1.0, self._scale / SCALE_RECOVER_STEP)
                        self._bump(target / self._scale, now)
            else:
                self._clean_t = 0.0
        else:
            self._clean_t = 0.0

        bounded = t.high < math.inf and t.low > -math.inf
        if not bounded:
            return

        # Saturation evidence is only against the controller's own rails;
        # an external cap is the caller's operating limit, not proof the
        # model is under-gained.
        pushing = (t.high < math.inf and out >= t.high - 1e-9
                   and err > t.deadband) \
            or (t.low > -math.inf and out <= t.low + 1e-9
                and err < -t.deadband)
        # Saturation alone is not under-gain: a clamped lever cannot
        # become more clamped, and a loop whose error is already coming
        # in needs time rather than a hotter hand. Only an error that
        # holds or grows against the rail counts as unanswered.
        closing = self._learn_err is not None \
            and abs(err) < abs(self._learn_err) - 1e-9
        if pushing and not closing:
            self._sat_t += dt
        else:
            self._sat_t = max(0.0, self._sat_t - 2.0 * dt)
        self._learn_err = err

        # An error that keeps crossing zero while the lever swings across
        # meaningful amplitude is the loop chasing itself (not steady unipolar
        # cruise/taxi holding near an edge).
        self._osc_samples = [
            (ts, val) for ts, val in self._osc_samples if now - ts < OSC_WINDOW_S
        ]
        self._osc_samples.append((now, out))
        sign = (err > t.deadband) - (err < -t.deadband)
        if sign and self._last_sign and sign != self._last_sign:
            span = t.high - t.low
            vals = [val for _, val in self._osc_samples]
            swing = (max(vals) - min(vals)) if vals else 0.0
            symmetric = t.low < 0.0 < t.high
            working = (
                swing > 0.25 * span
                or (symmetric and abs(out - (t.high + t.low) / 2.0) > 0.25 * span)
            )
            if working:
                self._flips = [f for f in self._flips
                               if now - f < OSC_WINDOW_S]
                self._flips.append(now)
        if sign:
            self._last_sign = sign

        # The oscillation verdict wins over the saturation one: a lever
        # that swings onto a rail and back looks saturated while it
        # hunts, and growing the gains on that evidence is exactly
        # backwards. Saturation grows them only against a settled sign.
        if len(self._flips) >= OSC_FLIPS:
            self._bump(SCALE_DOWN, now)
            # Spent either way: a rejected bump still means this tally
            # cannot count toward the next one.
            self._flips.clear()
            self._sat_t = 0.0
        elif self._sat_t >= SAT_S:
            # A hard-clamped actuator is already at all the authority it
            # has. Scaling the gains cannot make ninety-seven per cent
            # throttle into a hundred and ten; on an integrating channel
            # it only makes the next unsaturated second hotter. Such a
            # channel's unanswered saturation is a performance or energy
            # problem, not a gain measurement. P-only channels may still
            # learn firmer authority this way.
            if not self._base_terms.ki:
                self._bump(SCALE_UP, now)
            self._sat_t = 0.0

    def _bump(self, factor: float, now: float) -> bool:
        if not math.isfinite(factor) or factor <= 0.0:
            return False
        if now - self._bump_t < BUMP_GAP_S:
            return False
        scale = max(SCALE_LO, min(SCALE_HI, self._scale * factor))
        if scale == self._scale:
            return False
        old_ki = self.terms.ki
        self._scale = scale
        self._bump_t = now
        self._adapt.learn_scale(self.channel, scale)
        self.terms = self._scaled(self._base_terms, scale)
        # The integrator's contribution is ki * _i: rescale _i so the
        # bump itself is not a step into the loop it is calming.
        new_ki = self.terms.ki
        if new_ki and old_ki:
            self._i *= old_ki / new_ki
        return True

    def reset(self, output: float | None = None) -> None:
        # What the loop converged to is learned before it is forgotten,
        # but only an open reset of a trim-learning channel can write it:
        # an explicit output is a caller's override, not convergence, and
        # a transient crossing of the deadband is not a resting lever.
        t = self._base_terms
        settled = self._settled_t >= TRIM_SETTLE_S
        if (
            output is None
            and self._adapt.enabled
            and t.ki
            and self._learns_trim
            and self._out is not None
            and not self._saturated
            and settled
        ):
            self._adapt.learn_trim(self.channel, self._out, blend=0.5)
        super().reset(output)
        # A phase boundary is not evidence of anything: the saturation
        # and oscillation tallies belong to the phase that made them.
        self._sat_t = 0.0
        self._flips.clear()
        self._osc_samples.clear()
        self._last_sign = 0
        self._assist = 1.0
        self._assist_sign = 0
        self._assist_reversal_s = 0.0
        self._err_ref = 0.0
        self._learn_err = None
        self._last_err = None
        self._settled_t = 0.0
        self._clean_t = 0.0
        # The learned trim preloads the integrator only: ``_out`` stays
        # cleared so a caller's bumpless transfer still wins, and the
        # loop's first real update opens near the trim the model wants
        # rather than at zero.
        if output is None and self._adapt.enabled \
                and self._base_terms.ki and self._learns_trim:
            trim = self._adapt.trim(self.channel, default=0.0)
            if trim:
                t = self.terms
                trim = max(t.low, min(t.high, trim))
                cap = t.integral_cap / t.ki
                self._i = max(-cap, min(cap, trim / t.ki))


# -- the fleet's stores -----------------------------------------------------

_STORE: dict[str, Adaptation] | None = None
#: Entries written by a newer schema are kept byte-for-byte and never
#: downgraded by this build's writer.
_PRESERVED: dict[str, dict] = {}
_LAST_SAVE: float | None = None
_USE_COUNTER = 0
#: The store is written at most this often between saves; the end of a leg
#: forces one regardless.
SAVE_GAP_S = 60.0


def _next_use() -> int:
    global _USE_COUNTER
    _USE_COUNTER += 1
    return _USE_COUNTER


def _load_store() -> dict[str, Adaptation]:
    global _STORE
    with _STORE_LOCK:
        if _STORE is not None:
            return _STORE
        _STORE = {}
        _PRESERVED.clear()
        try:
            with open(_store_path(), "rb") as handle:
                raw_bytes = handle.read(MAX_STORE_BYTES + 1)
        except OSError:
            return _STORE
        if len(raw_bytes) > MAX_STORE_BYTES:
            log.warning("control adaptation store exceeds %d bytes; ignoring it",
                        MAX_STORE_BYTES)
            return _STORE
        try:
            raw = json.loads(raw_bytes.decode("utf-8"))
        except (ValueError, RecursionError, MemoryError):
            log.warning("control adaptation store is unreadable; ignoring it",
                        exc_info=True)
            return _STORE
        if isinstance(raw, dict):
            limit = max(1, int(MAX_MODELS))
            loaded = 0
            for raw_key, data in raw.items():
                if not isinstance(data, dict):
                    continue
                key = _normalise_key(raw_key)
                if not key:
                    continue
                if loaded >= limit:
                    log.warning("control adaptation store has more than %d "
                                "entries; ignoring the rest", limit)
                    break
                if _schema_version(data) > STORE_SCHEMA:
                    try:
                        json.dumps(data, allow_nan=False)
                    except (TypeError, ValueError, RecursionError):
                        log.warning(
                            "control adaptation entry %r cannot be preserved; "
                            "ignoring it", key)
                        continue
                    log.warning(
                        "control adaptation entry %r has a newer schema; "
                        "preserving it without loading", key)
                    _PRESERVED[key] = data
                    loaded += 1
                    continue
                _STORE[key] = Adaptation.from_dict(data)
                loaded += 1
        else:
            log.warning("control adaptation store is unreadable; ignoring it")
        return _STORE


def aircraft_key(title: str = "", type_code: str = "") -> str:
    """The normalised store key for an aircraft identity.

    Title wins where known; the ICAO type is the fallback when no title
    exists. Case and runs of whitespace are folded so a simulator title
    that changes capitalisation between sessions still finds its entry.
    """
    return _normalise_key(title) or _normalise_key(type_code)


def for_aircraft(title: str, type_code: str,
                 enabled: bool = True) -> Adaptation:
    """The learned store for one aircraft model.

    Keyed on the simulator title where there is one -- "PMDG 737-800"
    and "Asobo 737 Max" learn separately -- and on the ICAO type where
    there is not, so two liveries of one add-on share what is learned.
    A legacy type-keyed entry seeds the titled aircraft's own entry so
    earlier learning is inherited without two titled models sharing it.
    """
    if not enabled:
        return Adaptation(enabled=False)
    title_key = _normalise_key(title)
    type_key = _normalise_key(type_code)
    key = title_key or type_key
    if not key:
        return Adaptation(enabled=False)
    with _STORE_LOCK:
        store = _load_store()
        if key in _PRESERVED:
            return Adaptation(enabled=False)
        found = store.get(key)
        seed = None
        if found is None and title_key and type_key and type_key != key:
            if type_key in _PRESERVED:
                return Adaptation(enabled=False)
            # Seed from the legacy type-keyed learning, but copy it: two
            # titled models of the same type must learn apart from here on.
            seed = store.get(type_key)
        if found is None:
            limit = max(1, int(MAX_MODELS))
            while len(store) >= limit:
                victim = min(store.items(),
                             key=lambda item: item[1]._last_used)
                store.pop(victim[0], None)
            found = store[key] = (
                Adaptation.from_dict(seed.as_dict())
                if seed is not None else Adaptation())
        found._last_used = _next_use()
        return found


def for_session(session, enabled: bool = True, state=None,
                title: str | None = None,
                type_code: str | None = None) -> Adaptation:
    """The store for the session's aircraft; a disabled one if unknown.

    Live identification wins over the session's filed aircraft where it
    is present: the session ``Aircraft`` carries no simulator title, and
    its type can be empty at creation until the first live state arrives.
    """
    aircraft = getattr(session, "aircraft", None)
    aircraft_title = getattr(aircraft, "title", "") or ""
    aircraft_type = getattr(aircraft, "type_code", "") or ""
    if state is not None:
        live_title = getattr(state, "title", "") or ""
        live_type = getattr(state, "type_code", "") or ""
        if isinstance(live_title, str) and live_title.strip():
            aircraft_title = live_title
        if isinstance(live_type, str) and live_type.strip():
            aircraft_type = live_type
    if title is None:
        title = aircraft_title
    if type_code is None:
        type_code = aircraft_type
    return for_aircraft(title, type_code, enabled=enabled)


def save(force: bool = False) -> None:
    """Write the learned values that changed since the last write.

    Serialisation and the write happen under the store lock with a
    unique temporary file, fsync and atomic replace. Touched flags and
    the save clock move only after the replace succeeds, so a failed
    write or serialisation leaves every change dirty for the retry.
    """
    global _LAST_SAVE
    with _STORE_LOCK:
        store = _STORE
        if store is None:
            return
        now = time.monotonic()
        if not force and _LAST_SAVE is not None and now - _LAST_SAVE < SAVE_GAP_S:
            return
        dirty = [a for a in store.values() if a._touched]
        if not dirty:
            return
        try:
            payload: dict[str, dict] = dict(_PRESERVED)
            for key, adapt in store.items():
                payload[key] = adapt.as_dict()
            text = json.dumps(payload, indent=1, allow_nan=False)
        except Exception:
            log.warning("control adaptation store serialisation failed",
                        exc_info=True)
            return
        path = _store_path()
        tmp_name = ""
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            fd, tmp_name = tempfile.mkstemp(
                prefix=f".{path.name}.", suffix=".tmp",
                dir=str(path.parent))
            with os.fdopen(fd, "w", encoding="utf-8") as handle:
                handle.write(text)
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(tmp_name, path)
            tmp_name = ""
        except OSError:
            log.warning("control adaptation store write failed", exc_info=True)
            return
        finally:
            if tmp_name:
                with contextlib.suppress(OSError):
                    os.unlink(tmp_name)
        for adapt in store.values():
            adapt._touched = False
        _LAST_SAVE = now


def reset() -> None:
    """Forget everything learned; for tests."""
    global _STORE, _LAST_SAVE, _USE_COUNTER
    with _STORE_LOCK:
        _STORE = None
        _PRESERVED.clear()
        _LAST_SAVE = 0.0
        _USE_COUNTER = 0


__all__ = ["Adaptation", "AdaptivePid", "aircraft_key", "for_aircraft",
           "for_session", "save", "reset"]
