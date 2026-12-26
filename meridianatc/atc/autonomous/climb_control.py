"""Pure, simulator-independent initial-climb flight control and handover logic.

This module implements a bumpless, rate-damped longitudinal/lateral initial
climb controller with energy/VS governance, elevator trim offload, and a
strict continuous-hold autopilot handover evaluator. It has no imports from
``AutonomousFlight``, ``FlightDirector``, or any simulator backend.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


def _clamp(value: float, lo: float, hi: float) -> float:
    return lo if value < lo else (hi if value > hi else value)


def _wrap_deg(angle_deg: float) -> float:
    return ((angle_deg + 180.0) % 360.0) - 180.0


def _slew(current: float, target: float, max_rate_per_s: float, dt: float) -> float:
    if dt <= 0.0 or max_rate_per_s <= 0.0:
        return current
    step = max_rate_per_s * dt
    delta = target - current
    if delta > step:
        return current + step
    if delta < -step:
        return current - step
    return target


@dataclass
class RateEstimator:
    """Rate estimator immune to high-rate polling over low-rate telemetry.

    Uses ``live_rate`` whenever provided and finite (pass ``None`` when the
    simulator does not publish that body rate). Otherwise differentiates
    across distinct value changes separated by at least ``min_dt_s``, holding
    the last estimate across repeated samples until ``stale_reset_s``.
    """

    min_dt_s: float = 0.15
    eps: float = 1e-3
    max_abs_rate: float = 90.0
    wrap_deg: bool = False
    stale_reset_s: float = 0.6
    last_value: float | None = None
    last_time: float | None = None
    last_rate: float = 0.0

    def reset(self) -> None:
        self.last_value = None
        self.last_time = None
        self.last_rate = 0.0

    def update(
        self,
        value: float | None,
        now: float,
        live_rate: float | None = None,
    ) -> float:
        now_f = float(now)
        if live_rate is not None:
            try:
                lr = float(live_rate)
            except (TypeError, ValueError):
                lr = math.nan
            if math.isfinite(lr):
                clamped = _clamp(lr, -self.max_abs_rate, self.max_abs_rate)
                if value is not None:
                    try:
                        vf = float(value)
                    except (TypeError, ValueError):
                        vf = math.nan
                    if math.isfinite(vf):
                        self.last_value = vf
                        self.last_time = now_f
                self.last_rate = clamped
                return clamped

        if value is None:
            return self.last_rate
        try:
            vf = float(value)
        except (TypeError, ValueError):
            return self.last_rate
        if not math.isfinite(vf):
            return self.last_rate

        if self.last_value is None or self.last_time is None or now_f <= self.last_time:
            self.last_value = vf
            self.last_time = now_f
            self.last_rate = 0.0
            return 0.0

        dt = now_f - self.last_time
        delta = _wrap_deg(vf - self.last_value) if self.wrap_deg else (vf - self.last_value)
        if abs(delta) <= self.eps:
            if dt >= self.stale_reset_s:
                self.last_value = vf
                self.last_time = now_f
                self.last_rate = 0.0
                return 0.0
            return self.last_rate
        if dt < self.min_dt_s:
            return self.last_rate

        rate = _clamp(delta / dt, -self.max_abs_rate, self.max_abs_rate)
        self.last_value = vf
        self.last_time = now_f
        self.last_rate = rate
        return rate


@dataclass(frozen=True)
class ClimbConfig:
    """Tuning and envelope parameters for initial climb and AP handover."""

    base_pitch_deg: float = 12.0
    min_pitch_deg: float = 2.0
    max_pitch_deg: float = 14.0
    target_ias_kt: float = 105.0
    floor_ias_kt: float = 90.0
    flap_up_kt: float = 0.0
    climb_kt: float = 120.0
    min_vs_fpm: float = 200.0
    target_max_vs_fpm: float = 2000.0
    max_handover_vs_fpm: float = 2500.0
    elev_min: float = -0.45
    elev_max: float = 0.45
    zoom_elev_min: float = -0.55
    elev_slew_per_s: float = 0.65
    pitch_tgt_slew_dps: float = 1.5
    kp_pitch: float = 0.038
    kd_pitch: float = 0.026
    ki_pitch: float = 0.006
    pitch_int_limit: float = 0.12
    rate_filter_tau_s: float = 0.22
    trim_offload_gain: float = 0.07
    trim_deadband_elev: float = 0.08
    trim_sustain_s: float = 0.8
    trim_delta_max: float = 0.02
    trim_max_pitch_rate_dps: float = 2.5
    bank_kp: float = 0.8
    bank_max_deg: float = 12.0
    min_handover_agl_ft: float = 400.0
    accel_alt_agl_ft: float = 1000.0
    climb_power_ratio: float = 0.85
    handover_hold_s: float = 1.5
    max_handover_bank_deg: float = 10.0
    max_handover_pitch_rate_dps: float = 2.5
    max_handover_roll_rate_dps: float = 5.0


def climb_config_for(
    *,
    aircraft_class: str,
    engine_type: int = -1,
    cruise_kt: float = 0.0,
    climb_kt: float = 0.0,
    climb_fpm: float = 0.0,
    vr_kt: float = 0.0,
    v2_kt: float = 0.0,
    flap_up_kt: float = 0.0,
    base_pitch_deg: float = 0.0,
) -> ClimbConfig:
    """Build a :class:`ClimbConfig` tuned for the aircraft class/engine.

    Turboprops (``TURBOPROP_SINGLE``/``TURBOPROP_TWIN`` or ``engine_type`` in
    ``(3, 5)``) are classified before any ``cruise_kt >= 230`` jet heuristic so
    fast twins like the BE9L receive turboprop climb targets (12 deg, not 15).
    """
    cls = str(aircraft_class or "").upper()
    eng = int(engine_type)
    cruise_f = max(0.0, float(cruise_kt or 0.0))
    climb_kt_f = max(0.0, float(climb_kt or 0.0))
    perf_fpm = max(0.0, float(climb_fpm or 0.0))
    vr_f = max(0.0, float(vr_kt or 0.0))
    v2_f = max(0.0, float(v2_kt or 0.0))
    flap_up_f = max(0.0, float(flap_up_kt or 0.0))
    override_pitch = float(base_pitch_deg or 0.0)

    is_turboprop = ("TURBOPROP" in cls) or (eng in (3, 5))
    is_jet = (not is_turboprop) and (
        ("JET" in cls)
        or ("FIGHTER" in cls)
        or ("AIRLINER" in cls)
        or (eng == 1)
        or (
            cruise_f >= 230.0
            and "PISTON" not in cls
            and "PROP" not in cls
            and eng != 0
        )
    )

    if is_turboprop:
        default_base_pitch = 12.0
        max_pitch = 14.0
        target_max_vs = max(perf_fpm * 1.2, 2000.0)
        max_handover_vs = max(perf_fpm * 1.6, 2500.0)
        power_ratio = 0.85
        fallback_floor, fallback_target, fallback_climb = 85.0, 105.0, 130.0
    elif is_jet:
        default_base_pitch = 15.0
        max_pitch = 18.0
        target_max_vs = max(perf_fpm * 1.2, 3500.0)
        max_handover_vs = max(perf_fpm * 1.6, 4500.0)
        power_ratio = 0.90
        fallback_floor, fallback_target, fallback_climb = 125.0, 155.0, 250.0
    else:
        default_base_pitch = 8.0
        max_pitch = 12.0
        target_max_vs = max(perf_fpm * 1.2, 1100.0)
        max_handover_vs = max(perf_fpm * 1.6, 1400.0)
        power_ratio = 1.0
        fallback_floor, fallback_target, fallback_climb = 60.0, 75.0, 85.0

    chosen_base = override_pitch if override_pitch > 0.0 else default_base_pitch
    if chosen_base > max_pitch:
        max_pitch = chosen_base

    if v2_f > 0.0:
        floor_ias = v2_f
    elif vr_f > 0.0:
        floor_ias = vr_f + 5.0
    elif flap_up_f > 0.0:
        floor_ias = max(0.0, flap_up_f - 5.0)
    elif climb_kt_f > 0.0:
        floor_ias = climb_kt_f * 0.8
    else:
        floor_ias = fallback_floor

    if flap_up_f > 0.0:
        target_ias = max(floor_ias + 5.0, flap_up_f)
    elif v2_f > 0.0:
        target_ias = v2_f + 10.0
    elif climb_kt_f > 0.0:
        target_ias = max(floor_ias + 5.0, climb_kt_f)
    else:
        target_ias = max(floor_ias + 5.0, fallback_target)

    resolved_climb_kt = climb_kt_f if climb_kt_f > 0.0 else max(target_ias, fallback_climb)
    resolved_climb_kt = max(resolved_climb_kt, target_ias)

    return ClimbConfig(
        base_pitch_deg=chosen_base,
        min_pitch_deg=2.0,
        max_pitch_deg=max_pitch,
        target_ias_kt=target_ias,
        floor_ias_kt=floor_ias,
        flap_up_kt=flap_up_f,
        climb_kt=resolved_climb_kt,
        min_vs_fpm=200.0,
        target_max_vs_fpm=target_max_vs,
        max_handover_vs_fpm=max_handover_vs,
        climb_power_ratio=power_ratio,
    )


@dataclass(frozen=True)
class ClimbSample:
    """Instantaneous telemetry sample for the initial climb loop."""

    now: float
    agl_ft: float
    ias_kt: float
    pitch_deg: float
    bank_deg: float
    vs_fpm: float
    heading_deg: float = 0.0
    runway_heading_deg: float = 0.0
    pitch_rate_degs: float | None = None
    roll_rate_degs: float | None = None
    windshear: bool = False
    flap_ratio: float = 0.0


@dataclass
class ClimbState:
    """Mutable controller state carried across fast ticks of initial climb."""

    initialized: bool = False
    last_time: float | None = None
    rate_time: float | None = None
    pitch_tgt_deg: float = 0.0
    pitch_int: float = 0.0
    last_elev: float = 0.0
    last_throttle: float = 1.0
    trim_hold_s: float = 0.0
    handover_since: float | None = None
    pitch_rate_est: RateEstimator = field(
        default_factory=lambda: RateEstimator(min_dt_s=0.15, eps=1e-3, max_abs_rate=60.0)
    )
    roll_rate_est: RateEstimator = field(
        default_factory=lambda: RateEstimator(min_dt_s=0.15, eps=1e-3, max_abs_rate=90.0)
    )
    last_pitch_rate_degs: float = 0.0
    last_roll_rate_degs: float = 0.0
    filt_pitch_rate_degs: float = 0.0
    filt_roll_rate_degs: float = 0.0
    rates_filtered: bool = False

    def reset(self) -> None:
        self.initialized = False
        self.last_time = None
        self.rate_time = None
        self.pitch_tgt_deg = 0.0
        self.pitch_int = 0.0
        self.last_elev = 0.0
        self.last_throttle = 1.0
        self.trim_hold_s = 0.0
        self.handover_since = None
        self.pitch_rate_est.reset()
        self.roll_rate_est.reset()
        self.last_pitch_rate_degs = 0.0
        self.last_roll_rate_degs = 0.0
        self.filt_pitch_rate_degs = 0.0
        self.filt_roll_rate_degs = 0.0
        self.rates_filtered = False


@dataclass(frozen=True)
class ClimbCommand:
    """Control outputs computed by :func:`compute_climb_command`."""

    elevator: float
    aileron: float
    rudder: float
    throttle: float
    trim_delta: float
    pitch_target_deg: float
    pitch_rate_degs: float
    roll_rate_degs: float


@dataclass(frozen=True)
class HandoverDecision:
    """Result of :func:`evaluate_handover`."""

    ready: bool
    reasons: tuple[str, ...]
    held_s: float = 0.0


def _refresh_rates(
    sample: ClimbSample,
    state: ClimbState,
    tau_s: float = 0.0,
) -> tuple[float, float]:
    if state.rate_time != sample.now:
        prev_time = state.rate_time
        raw_q = state.pitch_rate_est.update(
            sample.pitch_deg, sample.now, sample.pitch_rate_degs
        )
        raw_p = state.roll_rate_est.update(
            sample.bank_deg, sample.now, sample.roll_rate_degs
        )
        state.last_pitch_rate_degs = raw_q
        state.last_roll_rate_degs = raw_p
        if tau_s > 0.0 and state.rates_filtered and prev_time is not None and sample.now > prev_time:
            dt = _clamp(sample.now - prev_time, 0.0, 0.5)
            alpha = _clamp(dt / (tau_s + dt), 0.15, 0.75)
            state.filt_pitch_rate_degs += alpha * (raw_q - state.filt_pitch_rate_degs)
            state.filt_roll_rate_degs += alpha * (raw_p - state.filt_roll_rate_degs)
        else:
            state.filt_pitch_rate_degs = raw_q
            state.filt_roll_rate_degs = raw_p
            state.rates_filtered = True
        state.rate_time = sample.now
    return state.last_pitch_rate_degs, state.last_roll_rate_degs


def compute_climb_command(
    cfg: ClimbConfig,
    sample: ClimbSample,
    state: ClimbState,
    *,
    seed_elev: float = 0.0,
) -> ClimbCommand:
    """Compute one tick of initial-climb pitch, roll, throttle, and trim commands."""
    dt = 0.0 if state.last_time is None else _clamp(sample.now - state.last_time, 0.0, 0.5)
    state.last_time = sample.now

    q, p = _refresh_rates(sample, state, tau_s=cfg.rate_filter_tau_s)
    q_filt = state.filt_pitch_rate_degs if state.rates_filtered else q
    p_filt = state.filt_roll_rate_degs if state.rates_filtered else p

    just_initialized = not state.initialized
    if just_initialized:
        state.pitch_tgt_deg = _clamp(sample.pitch_deg, cfg.min_pitch_deg, cfg.max_pitch_deg)
        state.pitch_int = 0.0
        seed_f = float(seed_elev) if math.isfinite(float(seed_elev or 0.0)) else 0.0
        state.last_elev = _clamp(seed_f, cfg.elev_min, cfg.elev_max)
        state.last_throttle = 1.0
        state.trim_hold_s = 0.0
        state.initialized = True

    # Outer loop: blend target IAS toward climb_kt past acceleration altitude.
    if sample.agl_ft <= cfg.accel_alt_agl_ft:
        blended_target_ias = cfg.target_ias_kt
    else:
        blend_frac = _clamp((sample.agl_ft - cfg.accel_alt_agl_ft) / 500.0, 0.0, 1.0)
        blended_target_ias = cfg.target_ias_kt + blend_frac * (cfg.climb_kt - cfg.target_ias_kt)

    raw_tgt = cfg.base_pitch_deg + _clamp((sample.ias_kt - blended_target_ias) * 0.25, -6.0, 4.0)

    # Smooth VS/energy governor: lower nose smoothly when climbing too fast.
    if sample.vs_fpm > cfg.target_max_vs_fpm:
        raw_tgt -= min(8.0, (sample.vs_fpm - cfg.target_max_vs_fpm) / 400.0)

    # Under floor IAS or sinking, relax minimum pitch to 0.0 and bias nose down.
    low_energy = (sample.ias_kt < cfg.floor_ias_kt) or (sample.vs_fpm < -100.0)
    if low_energy:
        min_pitch = 0.0
        if sample.ias_kt < cfg.floor_ias_kt:
            raw_tgt -= min(4.0, (cfg.floor_ias_kt - sample.ias_kt) * 0.3)
        if sample.vs_fpm < -100.0:
            raw_tgt -= min(4.0, (-100.0 - sample.vs_fpm) / 150.0)
    else:
        min_pitch = cfg.min_pitch_deg

    raw_tgt = _clamp(raw_tgt, min_pitch, cfg.max_pitch_deg)
    if dt > 0.0:
        state.pitch_tgt_deg = _slew(state.pitch_tgt_deg, raw_tgt, cfg.pitch_tgt_slew_dps, dt)

    # Inner loop: PID with live/deduplicated pitch-rate damping and anti-windup.
    err = state.pitch_tgt_deg - sample.pitch_deg
    zoom_active = (
        sample.pitch_deg > cfg.max_pitch_deg + 2.0
        or sample.vs_fpm > cfg.max_handover_vs_fpm
    )
    elev_min = cfg.zoom_elev_min if zoom_active else cfg.elev_min
    elev_max = cfg.elev_max

    p_term = cfg.kp_pitch * err
    d_term = -cfg.kd_pitch * q_filt
    if dt > 0.0:
        cand_int = _clamp(
            state.pitch_int + err * dt * cfg.ki_pitch,
            -cfg.pitch_int_limit,
            cfg.pitch_int_limit,
        )
        unsat = p_term + d_term + cand_int
        if not ((unsat > elev_max and err > 0.0) or (unsat < elev_min and err < 0.0)):
            state.pitch_int = cand_int

    elev_raw = _clamp(p_term + d_term + state.pitch_int, elev_min, elev_max)
    if just_initialized and abs(state.last_elev) > 1e-4:
        # Hold a non-zero bumpless rotation seed on the entry tick instead of
        # dropping the stick to 0.0 when dt == 0.0; when no seed is provided
        # (direct entry or low-speed recovery), command elev_raw immediately.
        elev = _clamp(state.last_elev, elev_min, elev_max)
    else:
        elev = _slew(state.last_elev, elev_raw, cfg.elev_slew_per_s, dt) if dt > 0.0 else elev_raw
        elev = _clamp(elev, elev_min, elev_max)
    state.last_elev = elev

    # Trim offload: let trim carry steady pitch pressure once pitch rate has
    # settled, so trim never chases a dynamic pitch oscillation.
    trim_delta = 0.0
    if abs(elev) > cfg.trim_deadband_elev and abs(q_filt) <= cfg.trim_max_pitch_rate_dps:
        state.trim_hold_s += dt
    else:
        state.trim_hold_s = max(0.0, state.trim_hold_s - 2.0 * dt)
    if state.trim_hold_s >= cfg.trim_sustain_s and dt > 0.0:
        excess = elev - math.copysign(cfg.trim_deadband_elev, elev)
        trim_delta = _clamp(
            excess * cfg.trim_offload_gain * dt,
            -cfg.trim_delta_max,
            cfg.trim_delta_max,
        )

    # Lateral: damped wings-level capture toward runway heading.
    if sample.runway_heading_deg > 0.0:
        hdg_err = _wrap_deg(sample.runway_heading_deg - sample.heading_deg)
    else:
        hdg_err = 0.0
    bank_want = _clamp(0.3 * hdg_err, -cfg.bank_max_deg, cfg.bank_max_deg)
    roll_rate_want = _clamp((bank_want - sample.bank_deg) * cfg.bank_kp, -12.0, 12.0)
    aileron = _clamp((roll_rate_want - p_filt) / 30.0, -0.7, 0.7)

    # Throttle: takeoff power below handover/flap-up gate or in windshear,
    # ramped smoothly to climb_power_ratio above accel_alt or near target_ias.
    below_power_gate = (
        sample.windshear
        or sample.agl_ft < cfg.min_handover_agl_ft
        or (cfg.flap_up_kt > 0.0 and sample.ias_kt < cfg.flap_up_kt)
    )
    if below_power_gate:
        raw_thr = 1.0
    elif sample.agl_ft >= cfg.accel_alt_agl_ft or sample.ias_kt >= cfg.target_ias_kt - 5.0:
        raw_thr = cfg.climb_power_ratio
    else:
        span = max(1.0, cfg.accel_alt_agl_ft - cfg.min_handover_agl_ft)
        frac = _clamp((sample.agl_ft - cfg.min_handover_agl_ft) / span, 0.0, 1.0)
        raw_thr = 1.0 + frac * (cfg.climb_power_ratio - 1.0)

    thr = _slew(state.last_throttle, raw_thr, 0.25, dt) if dt > 0.0 else raw_thr
    thr = _clamp(thr, 0.0, 1.0)
    state.last_throttle = thr

    return ClimbCommand(
        elevator=elev,
        aileron=aileron,
        rudder=0.0,
        throttle=thr,
        trim_delta=trim_delta,
        pitch_target_deg=state.pitch_tgt_deg,
        pitch_rate_degs=q,
        roll_rate_degs=p,
    )


def evaluate_handover(
    cfg: ClimbConfig,
    sample: ClimbSample,
    state: ClimbState,
) -> HandoverDecision:
    """Evaluate whether the aircraft is stable enough for AP handover.

    Every stability condition must hold continuously for ``cfg.handover_hold_s``
    seconds; any violation clears ``state.handover_since`` immediately.
    """
    q, p = _refresh_rates(sample, state)

    reasons: list[str] = []
    if sample.agl_ft < cfg.min_handover_agl_ft:
        reasons.append("low_agl")
    min_ias = max(cfg.floor_ias_kt, cfg.flap_up_kt)
    if sample.ias_kt < min_ias:
        reasons.append("low_ias")
    if sample.vs_fpm < cfg.min_vs_fpm:
        reasons.append("low_vs")
    if sample.vs_fpm > cfg.max_handover_vs_fpm:
        reasons.append("high_vs")
    if sample.pitch_deg < cfg.min_pitch_deg:
        reasons.append("low_pitch")
    if sample.pitch_deg > cfg.max_pitch_deg:
        reasons.append("high_pitch")
    if abs(sample.bank_deg) > cfg.max_handover_bank_deg:
        reasons.append("bank")
    if abs(q) > cfg.max_handover_pitch_rate_dps:
        reasons.append("pitch_rate")
    if abs(p) > cfg.max_handover_roll_rate_dps:
        reasons.append("roll_rate")
    if sample.windshear:
        reasons.append("windshear")

    if reasons:
        state.handover_since = None
        return HandoverDecision(ready=False, reasons=tuple(reasons), held_s=0.0)

    if state.handover_since is None:
        state.handover_since = sample.now
    held = max(0.0, sample.now - state.handover_since)
    if held >= cfg.handover_hold_s:
        return HandoverDecision(ready=True, reasons=(), held_s=held)
    return HandoverDecision(ready=False, reasons=("holding",), held_s=held)
