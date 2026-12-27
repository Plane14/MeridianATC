"""Autopilot-dropout guard and UPRT upset-recovery mixin for AutonomousFlight.

Wraps the pure :mod:`meridianatc.atc.autonomous.upset_recovery` controller so
fixed-wing flights detect attitude upsets and unexpected autopilot disconnects
on the fast tick, execute Power -> Roll -> Pull -> Stabilize recovery with
bounded AP re-engagement retries, and hand back bumplessly once stabilized.
"""

from __future__ import annotations

import math
from dataclasses import replace

from ._shared import capabilities
from .upset_recovery import (
    UpsetConfig,
    UpsetKind,
    UpsetSample,
    UpsetState,
    compute_upset_command,
    monitor_upset,
)

_SKIP_FLIGHT_MODES = frozenset((
    "airship",
    "gyroplane",
    "glider",
    "lighter_than_air",
    "manual_only",
    "rotorcraft",
    "helicopter",
    "powered_lift",
))

_AP_FLOWN_PHASES = frozenset(("climb", "cruise", "descent", "approach"))

_HAND_FLOWN_SUBS = frozenset((
    "go_around",
    "flare",
    "rollout",
    "initial_climb",
    "rotate",
    "roll",
    "align",
    "wait_clearance",
))

_UPSET_WARN_INTERVAL_S = 15.0


def _opt_float(value, default: float = 0.0) -> float:
    if value is None or isinstance(value, bool):
        return default
    try:
        out = float(value)
    except (TypeError, ValueError):
        return default
    return out if math.isfinite(out) else default


def _opt_nullable_float(value) -> float | None:
    if value is None or isinstance(value, bool):
        return None
    try:
        out = float(value)
    except (TypeError, ValueError):
        return None
    return out if math.isfinite(out) else None


def _phase_name(state_obj) -> str:
    phase = getattr(state_obj, "phase", "")
    raw = getattr(phase, "value", phase)
    return str(raw or "").lower()


class AutopilotGuardMixin:
    """Monitors AP-dropout and attitude upsets and flies UPRT recovery."""

    def _ensure_upset_state(self) -> UpsetState:
        us = getattr(self, "_upset_state", None)
        if us is None:
            us = UpsetState()
            self._upset_state = us
        return us

    def _reset_upset_guard(self) -> None:
        """Clear upset detector and mirrored ``self.state`` guard fields."""
        us = getattr(self, "_upset_state", None)
        if us is not None:
            us.reset()
        self._upset_state = None
        self._upset_warn_at = 0.0
        self._upset_warn_kind = ""
        st = getattr(self, "state", None)
        if st is not None:
            st.ap_dropout_since = 0.0
            st.ap_retry_count = 0
            st.ap_last_retry_at = 0.0
            st.ap_fallback_active = False
            st.ap_fallback_reason = ""
            st.ap_confirm_since = 0.0
            st.upset_active = False
            st.upset_kind = ""

    def _upset_guard_skipped(self) -> bool:
        if getattr(self, "_heli", None) is not None:
            return True
        if getattr(self, "_powered_lift", None) is not None:
            return True
        if getattr(self, "_specialty", None) is not None:
            return True
        mode = str(getattr(self, "_flight_mode", "fixed_wing") or "fixed_wing").lower()
        if mode in _SKIP_FLIGHT_MODES:
            return True
        return bool(getattr(self, "_delegated", False))

    def _ap_expected(self, state) -> bool:
        source = str(getattr(state, "source", "") or "")
        if not bool(capabilities(source).flight_axes):
            return False
        st = self.state
        if not bool(getattr(st, "ap_wanted", False)):
            return False
        if _phase_name(st) not in _AP_FLOWN_PHASES:
            return False
        sub = str(getattr(st, "sub", "") or "").lower()
        if sub in _HAND_FLOWN_SUBS:
            return False
        if bool(getattr(st, "stall_recovering", False)):
            return False
        return not bool(getattr(self, "_delegated", False))

    def _build_upset_config(self, state) -> UpsetConfig:
        cls = str(getattr(self, "_aircraft_class", "") or "").upper()
        eng_raw = getattr(state, "engine_type", -1)
        try:
            eng = -1 if eng_raw is None else int(eng_raw)
        except (TypeError, ValueError):
            eng = -1

        perf = getattr(self, "_perf", None)
        if perf is None:
            try:
                perf = self.performance
            except Exception:
                perf = None
        cruise_kt = _opt_float(getattr(perf, "cruise_kt", 0.0), 0.0)

        is_turboprop = ("TURBOPROP" in cls) or (eng in (3, 5))
        is_jet = (not is_turboprop) and (
            ("JET" in cls)
            or ("FIGHTER" in cls)
            or ("AIRLINER" in cls)
            or (eng == 1)
            or (
                cruise_kt >= 230.0
                and "PISTON" not in cls
                and "PROP" not in cls
                and eng != 0
            )
        )

        try:
            lim = self._limits(state) or {}
        except Exception:
            lim = {}

        stall_kt = _opt_float(lim.get("stall_kt"), 0.0)
        env = lim.get("envelope")
        vmo_kt = _opt_float(lim.get("vmo_kt"), 0.0)
        if vmo_kt <= 0.0 and env is not None:
            vmo_kt = (
                _opt_float(getattr(env, "vmo_kt", 0.0), 0.0)
                or _opt_float(getattr(env, "vne_kt", 0.0), 0.0)
            )
        if vmo_kt <= 0.0:
            vmo_kt = _opt_float(lim.get("max_ias_kt"), 0.0)
        if vmo_kt <= 0.0:
            vmo_kt = (
                _opt_float(getattr(state, "barber_pole_kt", 0.0), 0.0)
                or _opt_float(getattr(state, "max_indicated_kt", 0.0), 0.0)
            )

        unavailable = getattr(state, "unavailable", ()) or ()
        stall_aoa_deg = (
            0.0
            if "stall_aoa_deg" in unavailable
            else _opt_float(getattr(state, "stall_aoa_deg", 0.0), 0.0)
        )

        pos_g = _opt_float(lim.get("g_pos"), 0.0)
        if pos_g <= 0.0 and perf is not None:
            pos_g = _opt_float(getattr(perf, "pos_g", 0.0), 0.0)
        if pos_g <= 0.0:
            pos_g = 2.5 if (is_jet or cruise_kt >= 140.0) else 3.8

        if is_turboprop:
            climb_pitch_deg = 12.0
        elif is_jet:
            climb_pitch_deg = 15.0
        else:
            climb_pitch_deg = 8.0

        return UpsetConfig(
            is_jet=is_jet,
            stall_kt=stall_kt,
            vmo_kt=vmo_kt,
            stall_aoa_deg=stall_aoa_deg,
            pos_g_limit=pos_g,
            climb_pitch_deg=climb_pitch_deg,
        )

    def _build_upset_sample(self, state, now: float, *, ap_expected: bool) -> UpsetSample:
        unavailable = getattr(state, "unavailable", ()) or ()
        st = self.state
        return UpsetSample(
            now=float(now),
            on_ground=bool(getattr(state, "on_ground", True)),
            agl_ft=(
                None
                if "altitude_agl_ft" in unavailable
                else _opt_nullable_float(getattr(state, "altitude_agl_ft", None))
            ),
            ias_kt=_opt_float(getattr(state, "indicated_airspeed_kt", 0.0), 0.0),
            pitch_deg=_opt_float(getattr(state, "pitch_deg", 0.0), 0.0),
            bank_deg=_opt_float(getattr(state, "bank_deg", 0.0), 0.0),
            vs_fpm=_opt_float(getattr(state, "vertical_speed_fpm", 0.0), 0.0),
            heading_deg=_opt_float(getattr(state, "heading_true", 0.0), 0.0),
            phase=_phase_name(st),
            sub=str(getattr(st, "sub", "") or "").lower(),
            autopilot=bool(getattr(state, "autopilot", False)),
            ap_expected=ap_expected,
            emergency_descent=bool(getattr(st, "emergency_descent", False)),
            stall_warning=(
                False
                if "stall_warning" in unavailable
                else bool(getattr(state, "stall_warning", False))
            ),
            aoa_deg=(
                None
                if "aoa_deg" in unavailable
                else _opt_nullable_float(getattr(state, "aoa_deg", None))
            ),
            pitch_rate_degs=(
                None
                if "pitch_rate_degs" in unavailable
                else _opt_nullable_float(getattr(state, "pitch_rate_degs", None))
            ),
            roll_rate_degs=(
                None
                if "roll_rate_degs" in unavailable
                else _opt_nullable_float(getattr(state, "roll_rate_degs", None))
            ),
            load_factor_g=(
                None
                if "g_force" in unavailable
                else _opt_nullable_float(getattr(state, "g_force", None))
            ),
        )

    def _emit_upset_warning(self, kind: UpsetKind, now: float) -> None:
        if kind == UpsetKind.NONE:
            return
        last_kind = str(getattr(self, "_upset_warn_kind", "") or "")
        last_at = float(getattr(self, "_upset_warn_at", 0.0) or 0.0)
        if kind == UpsetKind.AP_DROPOUT and kind.value == last_kind:
            # Warn once per AP-dropout episode instead of spamming every 15 s
            # until the autopilot reconnects.
            return
        if kind.value == last_kind and (now - last_at) < _UPSET_WARN_INTERVAL_S:
            return
        if kind == UpsetKind.AP_DROPOUT:
            self._emit(
                "warning",
                "Autopilot disconnected -- holding attitude manually",
                "autonomous.ap.fallback",
            )
        else:
            self._emit(
                "warning",
                f"Upset recovery ({kind.value}) -- restoring wings level and pitch",
                "autonomous.upset.recovery",
            )
        self._upset_warn_kind = kind.value
        self._upset_warn_at = now

    def _release_upset_recovery(
        self,
        state,
        now: float,
        *,
        cfg: UpsetConfig,
        ap_expected: bool,
    ) -> None:
        d = getattr(self, "director", None)
        if d is not None:
            d.center_controls()

        st = self.state
        st.upset_active = False
        st.upset_kind = ""
        st.ap_fallback_active = False
        st.ap_fallback_reason = ""
        st.ap_dropout_since = 0.0
        st.ap_confirm_since = 0.0
        st.ap_retry_count = 0
        st.ap_last_retry_at = 0.0
        self._upset_warn_at = 0.0
        self._upset_warn_kind = ""

        unavailable = getattr(state, "unavailable", ()) or ()
        agl = (
            9999.0
            if "altitude_agl_ft" in unavailable or getattr(state, "altitude_agl_ft", None) is None
            else _opt_float(getattr(state, "altitude_agl_ft", 9999.0), 9999.0)
        )
        airborne = (not bool(getattr(state, "on_ground", True))) and agl >= cfg.min_agl_ft
        if not airborne:
            return

        st.vs_bug_cmd = _opt_float(getattr(state, "vertical_speed_fpm", 0.0), 0.0)
        st.vs_bug_at = now
        raw_hdg_mag = getattr(state, "heading_magnetic", None)
        if "heading_magnetic" not in unavailable and raw_hdg_mag is not None:
            hdg_mag = _opt_float(raw_hdg_mag, 0.0)
        elif "heading_true" not in unavailable and getattr(state, "heading_true", None) is not None:
            hdg_true = _opt_float(getattr(state, "heading_true", 0.0), 0.0)
            hdg_mag = (
                self._magnetic(hdg_true, state)
                if hasattr(self, "_magnetic") and getattr(state, "has_position", False)
                else hdg_true
            )
        else:
            hdg_mag = 0.0
        st.hdg_bug_cmd = hdg_mag % 360.0
        st.hdg_bug_at = now

        if ap_expected and not bool(getattr(state, "autopilot", False)) and d is not None:
            d.flight_director(True)
            d.autopilot(True)
            st.ap_master = True

        self._emit(
            "info",
            "Attitude stabilized -- resuming normal flight",
            "autonomous.upset.recovered",
        )

    def _monitor_upset(self, state, now: float) -> None:
        """Update upset/AP-dropout detection and mirror state onto ``self.state``."""
        if self._upset_guard_skipped():
            self._reset_upset_guard()
            return

        st = self.state
        if bool(getattr(st, "ap_wanted", False)) and bool(getattr(state, "autopilot", False)):
            st.ap_engaged_seen = True

        env_prot = bool(getattr(self, "_envelope_protection", True))
        ap_expected = self._ap_expected(state)
        if not env_prot and not ap_expected:
            self._reset_upset_guard()
            return

        us = self._ensure_upset_state()
        cfg = self._build_upset_config(state)
        sample = self._build_upset_sample(state, now, ap_expected=ap_expected)

        was_active = us.active != UpsetKind.NONE or bool(getattr(st, "upset_active", False))

        if not env_prot:
            if us.active not in (UpsetKind.NONE, UpsetKind.AP_DROPOUT):
                us.active = UpsetKind.NONE
                us.entered_at = None
                us.pending_kind = UpsetKind.NONE
                us.trigger_since = None
                us.clear_since = None
                us.throttle_cut = False
                us.last_elev = 0.0
                self._release_upset_recovery(state, now, cfg=cfg, ap_expected=ap_expected)
                was_active = False
            monitor_cfg = replace(
                cfg,
                is_jet=False,
                vmo_kt=0.0,
                nose_low_pitch_deg=-999.0,
                spiral_bank_deg=999.0,
                bank_enter_deg=999.0,
                bank_immediate_deg=999.0,
                nose_high_pitch_deg=999.0,
                sink_enter_fpm=-1e9,
            )
        else:
            monitor_cfg = cfg

        active = monitor_upset(monitor_cfg, sample, us)

        if active == UpsetKind.NONE:
            if was_active:
                self._release_upset_recovery(state, now, cfg=cfg, ap_expected=ap_expected)
            else:
                st.upset_active = False
                st.upset_kind = ""
                st.ap_fallback_active = False
                st.ap_fallback_reason = ""
                st.ap_dropout_since = float(us.ap_off_since or 0.0)
                st.ap_confirm_since = float(us.ap_on_since or 0.0)
                st.ap_retry_count = int(us.ap_retries)
                st.ap_last_retry_at = float(us.last_ap_retry_at or 0.0)
            return

        st.upset_active = True
        st.upset_kind = active.value
        st.ap_dropout_since = float(us.ap_off_since or 0.0)
        st.ap_confirm_since = float(us.ap_on_since or 0.0)
        st.ap_retry_count = int(us.ap_retries)
        st.ap_last_retry_at = float(us.last_ap_retry_at or 0.0)
        if active == UpsetKind.AP_DROPOUT:
            st.ap_fallback_active = True
            st.ap_fallback_reason = "ap_dropout"
        else:
            st.ap_fallback_active = False
            st.ap_fallback_reason = ""

        self._emit_upset_warning(active, now)

    def _fly_upset_recovery(self, state, now: float) -> None:
        """Compute and apply one fast-tick UPRT or AP-dropout control output."""
        if self._upset_guard_skipped():
            self._reset_upset_guard()
            return
        d = getattr(self, "director", None)
        if d is None:
            return
        us = self._ensure_upset_state()
        if us.active == UpsetKind.NONE:
            return
        env_prot = bool(getattr(self, "_envelope_protection", True))
        if not env_prot and us.active != UpsetKind.AP_DROPOUT:
            return

        ap_expected = self._ap_expected(state)
        cfg = self._build_upset_config(state)
        if us.active == UpsetKind.AP_DROPOUT and _phase_name(self.state) == "climb":
            target_fn = getattr(self, "_altitude_target", None)
            alt_fn = getattr(self, "_flown_altitude_ft", None)
            if callable(target_fn) and callable(alt_fn):
                try:
                    target_ft = _opt_float(target_fn(state), 0.0)
                    alt_ft = _opt_float(alt_fn(state), 0.0)
                    if target_ft > 0.0 and alt_ft >= target_ft - 200.0:
                        cfg = replace(cfg, climb_pitch_deg=2.0)
                except Exception:
                    pass
        sample = self._build_upset_sample(state, now, ap_expected=ap_expected)
        cmd = compute_upset_command(cfg, sample, us)
        if cmd.kind == UpsetKind.NONE:
            return

        if cmd.kind != UpsetKind.AP_DROPOUT and bool(getattr(state, "autopilot", False)):
            d.autopilot(False)
            self.state.ap_master = False

        d.aileron(cmd.aileron, immediate=cmd.immediate)
        elev_immediate = bool(cmd.immediate or cmd.pull_scale == 0.0 or cmd.g_scale == 0.0)
        d.elevator(cmd.elevator, immediate=elev_immediate)
        d.rudder(cmd.rudder, immediate=cmd.immediate)
        if cmd.throttle is not None:
            d.throttle(cmd.throttle)
        if cmd.spoilers:
            d.spoilers(1.0)
        if cmd.retry_ap:
            d.flight_director(True)
            d.autopilot(True)
            self.state.ap_retry_count = max(
                int(getattr(self.state, "ap_retry_count", 0) or 0) + 1,
                int(us.ap_retries),
            )
            self.state.ap_last_retry_at = now

        self._emit_upset_warning(cmd.kind, now)
