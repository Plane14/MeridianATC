"""Pure, simulator-independent upset detection and UPRT recovery controller.

Implements the FAA/AOPA upset prevention and recovery sequence
(Power -> Roll -> Pull -> Stabilize) with bank-gated pull-out, active G-load
limiting, autopilot-dropout detection with bounded retries, and spiral-dive
classification shared with ``stall.py``. It has no imports from
``AutonomousFlight``, ``FlightDirector``, or any simulator backend.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum

from .climb_control import RateEstimator, _clamp, _slew

_AP_FLOWN_PHASES = frozenset({"climb", "cruise", "descent", "approach"})


class UpsetKind(StrEnum):
    """Classified upset or AP-dropout regime."""

    NONE = "none"
    AP_DROPOUT = "ap_dropout"
    BANK_EXCESS = "bank_excess"
    NOSE_LOW_SPIRAL = "nose_low_spiral"
    NOSE_HIGH = "nose_high"
    EXCESS_SINK = "excess_sink"
    OVERSPEED_DIVE = "overspeed_dive"


@dataclass(frozen=True)
class UpsetConfig:
    """Thresholds and control gains for upset monitoring and recovery."""

    is_jet: bool = False
    stall_kt: float = 0.0
    vmo_kt: float = 0.0
    stall_aoa_deg: float = 0.0
    pos_g_limit: float = 3.5
    climb_pitch_deg: float = 10.0
    min_agl_ft: float = 50.0
    bank_enter_deg: float = 40.0
    bank_immediate_deg: float = 55.0
    bank_debounce_s: float = 0.25
    spiral_bank_deg: float = 35.0
    spiral_pitch_deg: float = -5.0
    nose_low_pitch_deg: float = -12.0
    nose_high_pitch_deg: float = 22.0
    sink_enter_fpm: float = -3500.0
    ap_dropout_s: float = 1.5
    clear_hold_s: float = 1.5
    ap_confirm_s: float = 0.5
    ap_retry_cooldown_s: float = 10.0
    max_ap_retries: int = 3
    aileron_max: float = 0.9
    elev_min: float = -0.6
    elev_max: float = 0.6
    elev_slew_per_s: float = 1.8
    roll_rate_kp: float = 1.2
    roll_rate_max_dps: float = 25.0
    roll_rate_full_authority_dps: float = 25.0
    pitch_kp: float = 0.045
    pitch_kd: float = 0.030


@dataclass(frozen=True)
class UpsetSample:
    """Instantaneous telemetry sample for upset monitoring and recovery."""

    now: float
    on_ground: bool = False
    agl_ft: float | None = 1000.0
    ias_kt: float = 0.0
    pitch_deg: float = 0.0
    bank_deg: float = 0.0
    vs_fpm: float = 0.0
    heading_deg: float = 0.0
    phase: str = ""
    sub: str = ""
    autopilot: bool = False
    ap_expected: bool = False
    emergency_descent: bool = False
    stall_warning: bool = False
    aoa_deg: float | None = None
    pitch_rate_degs: float | None = None
    roll_rate_degs: float | None = None
    load_factor_g: float | None = None


@dataclass
class UpsetState:
    """Mutable state carried across ticks for upset monitoring and recovery."""

    active: UpsetKind = UpsetKind.NONE
    entered_at: float | None = None
    pending_kind: UpsetKind = UpsetKind.NONE
    trigger_since: float | None = None
    ap_off_since: float | None = None
    ap_on_since: float | None = None
    clear_since: float | None = None
    throttle_cut: bool = False
    last_elev: float = 0.0
    last_time: float | None = None
    rate_time: float | None = None
    ap_retries: int = 0
    last_ap_retry_at: float | None = None
    pitch_rate_est: RateEstimator = field(
        default_factory=lambda: RateEstimator(min_dt_s=0.15, eps=1e-3, max_abs_rate=90.0)
    )
    roll_rate_est: RateEstimator = field(
        default_factory=lambda: RateEstimator(min_dt_s=0.15, eps=1e-3, max_abs_rate=120.0)
    )
    last_pitch_rate_degs: float = 0.0
    last_roll_rate_degs: float = 0.0
    count: int = 0

    def reset(self) -> None:
        self.active = UpsetKind.NONE
        self.entered_at = None
        self.pending_kind = UpsetKind.NONE
        self.trigger_since = None
        self.ap_off_since = None
        self.ap_on_since = None
        self.clear_since = None
        self.throttle_cut = False
        self.last_elev = 0.0
        self.last_time = None
        self.rate_time = None
        self.ap_retries = 0
        self.last_ap_retry_at = None
        self.pitch_rate_est.reset()
        self.roll_rate_est.reset()
        self.last_pitch_rate_degs = 0.0
        self.last_roll_rate_degs = 0.0


@dataclass(frozen=True)
class UpsetCommand:
    """Control outputs computed by :func:`compute_upset_command`."""

    kind: UpsetKind
    aileron: float
    elevator: float
    rudder: float
    throttle: float | None
    spoilers: bool
    immediate: bool
    retry_ap: bool = False
    pull_scale: float = 0.0
    g_scale: float = 1.0
    target_pitch_deg: float = 0.0
    roll_rate_degs: float = 0.0
    pitch_rate_degs: float = 0.0


def _refresh_rates(sample: UpsetSample, state: UpsetState) -> tuple[float, float]:
    if state.rate_time != sample.now:
        state.last_pitch_rate_degs = state.pitch_rate_est.update(
            sample.pitch_deg, sample.now, sample.pitch_rate_degs
        )
        state.last_roll_rate_degs = state.roll_rate_est.update(
            sample.bank_deg, sample.now, sample.roll_rate_degs
        )
        state.rate_time = sample.now
    return state.last_pitch_rate_degs, state.last_roll_rate_degs


def is_spiral_dive(sample: UpsetSample, cfg: UpsetConfig) -> bool:
    """Return True when the aircraft is in a high-speed, unstalled spiral dive.

    Shared between ``upset_recovery.py`` and ``stall.py`` so a steep spiral
    with high yaw rate is never misclassified and flown as an aerodynamic spin.
    """
    if abs(float(sample.bank_deg)) <= 35.0:
        return False
    if cfg.stall_kt > 0.0 and float(sample.ias_kt) < cfg.stall_kt * 1.25:
        return False
    if bool(sample.stall_warning):
        return False
    aoa = sample.aoa_deg
    if aoa is not None and cfg.stall_aoa_deg > 0.0 and float(aoa) >= cfg.stall_aoa_deg - 2.0:
        return False
    return True


def _detect_attitude_upset(cfg: UpsetConfig, sample: UpsetSample) -> tuple[UpsetKind, bool]:
    """Return ``(kind, immediate)`` for attitude/energy upset breaches."""
    abs_bank = abs(sample.bank_deg)
    # Classify spiral dive before overspeed so a fast deep spiral always enters
    # NOSE_LOW_SPIRAL (throttle cut + spoilers on jets still apply below).
    if sample.pitch_deg <= cfg.nose_low_pitch_deg or (
        abs_bank > cfg.spiral_bank_deg and sample.pitch_deg < cfg.spiral_pitch_deg
    ):
        return UpsetKind.NOSE_LOW_SPIRAL, True
    if cfg.vmo_kt > 0.0 and sample.ias_kt >= 0.96 * cfg.vmo_kt and sample.pitch_deg < -3.0:
        return UpsetKind.OVERSPEED_DIVE, True
    if abs_bank >= cfg.bank_enter_deg:
        return UpsetKind.BANK_EXCESS, abs_bank >= cfg.bank_immediate_deg
    nose_high_lim = 28.0 if cfg.is_jet else cfg.nose_high_pitch_deg
    if sample.pitch_deg >= nose_high_lim:
        return UpsetKind.NOSE_HIGH, False
    if not sample.emergency_descent and sample.vs_fpm <= cfg.sink_enter_fpm:
        return UpsetKind.EXCESS_SINK, False
    return UpsetKind.NONE, False


def _enter_upset(state: UpsetState, kind: UpsetKind, now: float) -> None:
    if state.active == UpsetKind.NONE:
        state.count += 1
    state.active = kind
    state.entered_at = now
    state.pending_kind = UpsetKind.NONE
    state.trigger_since = None
    state.clear_since = None
    if kind == UpsetKind.AP_DROPOUT:
        state.ap_retries = 0
        state.last_ap_retry_at = now


def _is_stabilized(cfg: UpsetConfig, sample: UpsetSample, p: float, q: float) -> bool:
    if abs(sample.bank_deg) > 10.0:
        return False
    if not (-3.0 <= sample.pitch_deg <= 15.0):
        return False
    if sample.vs_fpm < -500.0:
        return False
    if cfg.stall_kt > 0.0 and sample.ias_kt < cfg.stall_kt * 1.15:
        return False
    if cfg.vmo_kt > 0.0 and sample.ias_kt > 0.92 * cfg.vmo_kt:
        return False
    if abs(p) > 5.0 or abs(q) > 5.0:
        return False
    return True


def monitor_upset(cfg: UpsetConfig, sample: UpsetSample, state: UpsetState) -> UpsetKind:
    """Update upset detection/hysteresis state and return the active kind."""
    q, p = _refresh_rates(sample, state)

    agl = 9999.0 if sample.agl_ft is None else float(sample.agl_ft)
    if sample.on_ground or agl < cfg.min_agl_ft:
        state.active = UpsetKind.NONE
        state.entered_at = None
        state.pending_kind = UpsetKind.NONE
        state.trigger_since = None
        state.ap_off_since = None
        state.ap_on_since = None
        state.clear_since = None
        state.throttle_cut = False
        state.last_elev = 0.0
        return UpsetKind.NONE

    phase = str(sample.phase or "").lower()
    sub = str(sample.sub or "").lower()
    ap_phase = phase in _AP_FLOWN_PHASES and sub != "go_around"
    ap_lost = sample.ap_expected and ap_phase and not sample.autopilot

    if ap_lost:
        state.ap_on_since = None
        if state.ap_off_since is None:
            state.ap_off_since = sample.now
        ap_immediate = (
            abs(sample.bank_deg) > 20.0
            or sample.pitch_deg < -5.0
            or (phase == "climb" and sample.vs_fpm < -1000.0)
        )
        ap_dropout_ready = ap_immediate or (
            sample.now - state.ap_off_since >= cfg.ap_dropout_s
        )
    else:
        state.ap_off_since = None
        if sample.autopilot:
            if state.ap_on_since is None:
                state.ap_on_since = sample.now
        else:
            state.ap_on_since = None
        ap_dropout_ready = False

    att_kind, att_immediate = _detect_attitude_upset(cfg, sample)

    if state.active == UpsetKind.NONE:
        if att_kind != UpsetKind.NONE:
            if att_immediate:
                _enter_upset(state, att_kind, sample.now)
            else:
                if state.pending_kind != att_kind or state.trigger_since is None:
                    state.pending_kind = att_kind
                    state.trigger_since = sample.now
                elif sample.now - state.trigger_since >= cfg.bank_debounce_s:
                    _enter_upset(state, att_kind, sample.now)
        else:
            state.pending_kind = UpsetKind.NONE
            state.trigger_since = None
            if ap_dropout_ready:
                _enter_upset(state, UpsetKind.AP_DROPOUT, sample.now)
        return state.active

    # Upgrade AP_DROPOUT or lesser upsets immediately when a severer regime appears.
    if att_kind != UpsetKind.NONE:
        if state.active == UpsetKind.AP_DROPOUT:
            if att_immediate:
                _enter_upset(state, att_kind, sample.now)
            else:
                if state.pending_kind != att_kind or state.trigger_since is None:
                    state.pending_kind = att_kind
                    state.trigger_since = sample.now
                elif sample.now - state.trigger_since >= cfg.bank_debounce_s:
                    _enter_upset(state, att_kind, sample.now)
        elif state.active in (
            UpsetKind.BANK_EXCESS,
            UpsetKind.NOSE_HIGH,
            UpsetKind.EXCESS_SINK,
        ) and att_kind in (UpsetKind.NOSE_LOW_SPIRAL, UpsetKind.OVERSPEED_DIVE):
            _enter_upset(state, att_kind, sample.now)
    else:
        state.pending_kind = UpsetKind.NONE
        state.trigger_since = None

    # Hysteresis exit: stabilized continuously for clear_hold_s.
    clear = _is_stabilized(cfg, sample, p, q)
    if state.active == UpsetKind.AP_DROPOUT and sample.ap_expected:
        ap_confirmed = (
            sample.autopilot
            and state.ap_on_since is not None
            and (sample.now - state.ap_on_since) >= cfg.ap_confirm_s
        )
        clear = clear and ap_confirmed

    if not clear:
        state.clear_since = None
        return state.active

    if state.clear_since is None:
        state.clear_since = sample.now
        return state.active

    if sample.now - state.clear_since >= cfg.clear_hold_s:
        state.active = UpsetKind.NONE
        state.entered_at = None
        state.pending_kind = UpsetKind.NONE
        state.trigger_since = None
        state.clear_since = None
        state.throttle_cut = False
        state.last_elev = 0.0
        state.ap_retries = 0
        state.last_ap_retry_at = None

    return state.active


def compute_upset_command(
    cfg: UpsetConfig,
    sample: UpsetSample,
    state: UpsetState,
) -> UpsetCommand:
    """Compute one tick of UPRT recovery control outputs."""
    dt = 0.0 if state.last_time is None else _clamp(sample.now - state.last_time, 0.0, 0.5)
    state.last_time = sample.now
    q, p = _refresh_rates(sample, state)

    kind = state.active
    if kind == UpsetKind.NONE:
        return UpsetCommand(
            kind=UpsetKind.NONE,
            aileron=0.0,
            elevator=0.0,
            rudder=0.0,
            throttle=None,
            spoilers=False,
            immediate=False,
            pull_scale=0.0,
            g_scale=1.0,
            target_pitch_deg=0.0,
            roll_rate_degs=p,
            pitch_rate_degs=q,
        )

    abs_bank = abs(sample.bank_deg)

    # 1. Power: idle for diving/excess-sink/overspeed energy regimes.
    overspeed = cfg.vmo_kt > 0.0 and sample.ias_kt > 0.85 * cfg.vmo_kt
    cut_cond = sample.pitch_deg < -8.0 or sample.vs_fpm < -2500.0 or overspeed
    restore_cond = (
        abs_bank <= 20.0
        and sample.pitch_deg >= -3.0
        and (cfg.vmo_kt <= 0.0 or sample.ias_kt <= 0.85 * cfg.vmo_kt)
    )
    if kind in (UpsetKind.NOSE_LOW_SPIRAL, UpsetKind.EXCESS_SINK, UpsetKind.OVERSPEED_DIVE):
        if cut_cond:
            state.throttle_cut = True
        elif restore_cond:
            state.throttle_cut = False
    else:
        state.throttle_cut = False

    throttle = 0.0 if state.throttle_cut else None
    spoilers = bool(
        cfg.is_jet
        and (
            kind == UpsetKind.OVERSPEED_DIVE
            or (cfg.vmo_kt > 0.0 and sample.ias_kt > 0.90 * cfg.vmo_kt)
        )
    )

    # 2. Roll wings level FIRST.
    if kind == UpsetKind.AP_DROPOUT:
        rate_want = _clamp(-sample.bank_deg * 0.8, -12.0, 12.0)
        aileron = _clamp((rate_want - p) / 30.0, -0.7, 0.7)
    else:
        rate_want = _clamp(
            -sample.bank_deg * cfg.roll_rate_kp,
            -cfg.roll_rate_max_dps,
            cfg.roll_rate_max_dps,
        )
        aileron = _clamp(
            (rate_want - p) / cfg.roll_rate_full_authority_dps,
            -cfg.aileron_max,
            cfg.aileron_max,
        )
    immediate = abs_bank >= cfg.bank_enter_deg

    # 3. Bank-gated pull-out + active G-limiter.
    if abs_bank >= 45.0:
        pull_scale = 0.0
    elif abs_bank <= 15.0:
        pull_scale = 1.0
    else:
        pull_scale = (45.0 - abs_bank) / 30.0

    force_no_pull = False
    if sample.load_factor_g is None or cfg.pos_g_limit <= 0.0:
        g_scale = 1.0
    else:
        g_ratio = sample.load_factor_g / cfg.pos_g_limit
        if g_ratio >= 0.95:
            g_scale = 0.0
            force_no_pull = True
        elif g_ratio >= 0.90:
            g_scale = 0.0
        elif g_ratio <= 0.75:
            g_scale = 1.0
        else:
            g_scale = (0.90 - g_ratio) / 0.15

    if kind == UpsetKind.NOSE_HIGH:
        target_pitch = 8.0
        elev_lo, elev_hi = cfg.elev_min, cfg.elev_max
    elif kind == UpsetKind.AP_DROPOUT:
        phase = str(sample.phase or "").lower()
        if phase == "climb":
            target_pitch = cfg.climb_pitch_deg
        elif phase == "descent":
            target_pitch = -2.0
        else:
            target_pitch = 2.0
        elev_lo, elev_hi = -0.35, 0.35
    else:
        agl = 9999.0 if sample.agl_ft is None else float(sample.agl_ft)
        target_pitch = 8.0 if agl < 1500.0 else 5.0
        elev_lo, elev_hi = cfg.elev_min, cfg.elev_max

    elev_raw = _clamp(
        (target_pitch - sample.pitch_deg) * cfg.pitch_kp - cfg.pitch_kd * q,
        elev_lo,
        elev_hi,
    )
    if elev_raw > 0.0:
        elev_raw *= pull_scale * g_scale
    if force_no_pull:
        elev_raw = min(elev_raw, 0.0)

    elev = _slew(state.last_elev, elev_raw, cfg.elev_slew_per_s, dt) if dt > 0.0 else elev_raw
    # Bypass positive-elevator lag when bank gate or G-limiter demands zero pull.
    if (pull_scale == 0.0 or force_no_pull) and elev > 0.0:
        elev = min(elev_raw, 0.0)
    elev = _clamp(elev, elev_lo, elev_hi)
    state.last_elev = elev

    # 4. Bounded AP re-engagement retry signalling during AP_DROPOUT.
    retry_ap = False
    if kind == UpsetKind.AP_DROPOUT and not sample.autopilot and sample.ap_expected:
        if state.ap_retries < cfg.max_ap_retries and (
            state.last_ap_retry_at is None
            or (sample.now - state.last_ap_retry_at) >= cfg.ap_retry_cooldown_s
        ):
            retry_ap = True
            state.ap_retries += 1
            state.last_ap_retry_at = sample.now

    return UpsetCommand(
        kind=kind,
        aileron=aileron,
        elevator=elev,
        rudder=0.0,
        throttle=throttle,
        spoilers=spoilers,
        immediate=immediate,
        retry_ap=retry_ap,
        pull_scale=pull_scale,
        g_scale=g_scale,
        target_pitch_deg=target_pitch,
        roll_rate_degs=p,
        pitch_rate_degs=q,
    )
