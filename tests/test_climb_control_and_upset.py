"""Unit and closed-loop tests for climb_control, upset_recovery, and ground_math."""

from __future__ import annotations

import math
from dataclasses import replace
from types import SimpleNamespace

from meridianatc.atc.autonomous.climb_control import (
    ClimbSample,
    ClimbState,
    RateEstimator,
    climb_config_for,
    compute_climb_command,
    evaluate_handover,
)
from meridianatc.atc.autonomous.ground_math import (
    CROSSING_BARS_MARGIN_M,
    CROSSING_NOSE_MARGIN_M,
    CROSSING_REQUEST_HYSTERESIS_M,
    _bounded_intercept,
    _pursuit_leg,
    brake_grip_scale_for,
    castor_brake_steered,
    castor_direct_steer,
    castor_rate_cap,
    crossing_hold_geometry,
    sim_is_msfs,
    sim_is_xplane,
    surface_friction_for,
    surface_kind,
)
from meridianatc.atc.autonomous.upset_recovery import (
    UpsetConfig,
    UpsetKind,
    UpsetSample,
    UpsetState,
    compute_upset_command,
    is_spiral_dive,
    monitor_upset,
)


def _be9l_climb_cfg():
    return climb_config_for(
        aircraft_class="TURBOPROP_TWIN",
        engine_type=5,
        cruise_kt=240.0,
        climb_kt=140.0,
        climb_fpm=1800.0,
        vr_kt=90.0,
        v2_kt=98.0,
        flap_up_kt=110.0,
    )


def test_climb_config_turboprop_not_classified_as_jet():
    be9l = _be9l_climb_cfg()
    assert be9l.base_pitch_deg == 12.0
    assert be9l.max_pitch_deg == 14.0
    assert be9l.climb_power_ratio == 0.85
    assert be9l.target_max_vs_fpm == 2160.0
    assert be9l.max_handover_vs_fpm == 2880.0
    assert be9l.floor_ias_kt == 98.0
    assert be9l.target_ias_kt == 110.0
    assert be9l.flap_up_kt == 110.0

    # Fast single turboprop with unknown engine_type must still stay turboprop.
    tp_single = climb_config_for(
        aircraft_class="TURBOPROP_SINGLE",
        engine_type=-1,
        cruise_kt=260.0,
    )
    assert tp_single.base_pitch_deg == 12.0
    assert tp_single.max_pitch_deg == 14.0
    assert tp_single.climb_power_ratio == 0.85

    jet = climb_config_for(
        aircraft_class="LIGHT_JET",
        engine_type=1,
        cruise_kt=400.0,
        climb_fpm=2500.0,
    )
    assert jet.base_pitch_deg == 15.0
    assert jet.max_pitch_deg == 18.0
    assert jet.climb_power_ratio == 0.90
    assert jet.max_handover_vs_fpm == 4500.0

    piston = climb_config_for(
        aircraft_class="PISTON_SINGLE",
        engine_type=0,
        cruise_kt=120.0,
        climb_fpm=700.0,
    )
    assert piston.base_pitch_deg == 8.0
    assert piston.max_pitch_deg == 12.0
    assert piston.climb_power_ratio == 1.0
    assert piston.max_handover_vs_fpm == 1400.0

    override = climb_config_for(
        aircraft_class="TURBOPROP_TWIN",
        engine_type=5,
        base_pitch_deg=10.5,
    )
    assert override.base_pitch_deg == 10.5


def test_rate_estimator_dedup_20hz_over_4hz():
    est = RateEstimator(min_dt_s=0.15, eps=1e-3, max_abs_rate=60.0)
    rates = []
    # 20 Hz polling over 4 Hz held samples stepping +2.5 deg every 0.25 s (10 deg/s).
    for i in range(25):
        t = i * 0.05
        val = (i // 5) * 2.5
        rates.append(est.update(val, t))

    assert max(rates) <= 10.0 + 1e-6
    assert abs(rates[5] - 10.0) < 1e-6
    assert abs(rates[-1] - 10.0) < 1e-6

    # Live finite rate takes precedence over finite difference.
    assert est.update(10.0, 1.25, live_rate=3.5) == 3.5
    # Holds briefly on repeated sample without live rate, then resets when stale.
    assert est.update(10.0, 1.30, live_rate=None) == 3.5
    assert est.update(10.0, 1.90, live_rate=None) == 0.0

    # Wrapped angular difference across north.
    hdg_est = RateEstimator(min_dt_s=0.15, wrap_deg=True)
    assert hdg_est.update(359.0, 0.0) == 0.0
    assert abs(hdg_est.update(1.0, 0.25) - 8.0) < 1e-6


def test_be9l_closed_loop_initial_climb_no_phugoid_and_handover():
    cfg = _be9l_climb_cfg()
    state = ClimbState()
    dt = 0.05

    # Liftoff snapshot from 69d435e97f37.
    agl = 20.0
    ias = 96.4
    pitch = 5.3
    vs = 97.0
    bank = 0.5
    hdg = 270.0
    rwy_hdg = 270.0
    q = 0.0
    p = 0.0
    trim = 0.0
    bias_accel = 5.5  # Full twin-PT6 thrust + nose-up pitch moment bias.

    min_elev = 0.0
    pitches = []
    vss = []
    times = []
    handover_at = None
    handover_agl = None
    handover_vs = None

    for step in range(800):
        now = step * dt
        sample = ClimbSample(
            now=now,
            agl_ft=agl,
            ias_kt=ias,
            pitch_deg=pitch,
            bank_deg=bank,
            vs_fpm=vs,
            heading_deg=hdg,
            runway_heading_deg=rwy_hdg,
            pitch_rate_degs=q,
            roll_rate_degs=p,
        )
        cmd = compute_climb_command(cfg, sample, state)
        decision = evaluate_handover(cfg, sample, state)

        min_elev = min(min_elev, cmd.elevator)
        pitches.append(pitch)
        vss.append(vs)
        times.append(now)

        if decision.ready:
            handover_at = now
            handover_agl = agl
            handover_vs = vs
            break

        trim = max(-0.5, min(0.5, trim + cmd.trim_delta))
        q_dot = 26.0 * (cmd.elevator + trim) + bias_accel - 3.2 * q
        q += q_dot * dt
        pitch += q * dt

        p_dot = 45.0 * cmd.aileron - 2.5 * p
        p += p_dot * dt
        bank += p * dt

        aoa_trim = max(2.5, 4.7 - 0.03 * max(0.0, ias - 96.4))
        gamma_rad = math.radians(pitch - aoa_trim)
        vs_target = ias * 101.2686 * math.sin(gamma_rad)
        vs += (vs_target - vs) * (dt / 0.6)

        ias_dot = 7.0 * cmd.throttle - 0.022 * ias - 19.063 * math.sin(gamma_rad)
        ias += ias_dot * dt
        agl += (vs / 60.0) * dt

    assert min_elev < -0.08
    assert handover_at is not None
    assert handover_agl is not None and handover_agl < 2000.0
    assert handover_vs is not None and handover_vs > 1400.0
    assert min(pitches) >= 2.0
    assert max(pitches) <= 16.5
    assert trim < -0.05

    # No sustained phugoid in the established climb window.
    tail_pitches = [pt for t, pt in zip(times, pitches, strict=True) if t >= 8.0]
    tail_vss = [v for t, v in zip(times, vss, strict=True) if t >= 10.0]
    if tail_pitches:
        assert max(tail_pitches) - min(tail_pitches) < 3.5
    if tail_vss:
        assert max(tail_vss) - min(tail_vss) < 800.0


def test_evaluate_handover_conditions():
    cfg = _be9l_climb_cfg()

    def good(now: float, **overrides) -> ClimbSample:
        base = ClimbSample(
            now=now,
            agl_ft=600.0,
            ias_kt=120.0,
            pitch_deg=11.0,
            bank_deg=1.0,
            vs_fpm=1600.0,
            pitch_rate_degs=0.4,
            roll_rate_degs=0.5,
            windshear=False,
        )
        return replace(base, **overrides)

    # Steady 1,600 fpm held 1.5 s accepted.
    state = ClimbState()
    assert not evaluate_handover(cfg, good(0.0), state).ready
    assert not evaluate_handover(cfg, good(0.5), state).ready
    assert not evaluate_handover(cfg, good(1.0), state).ready
    done = evaluate_handover(cfg, good(1.5), state)
    assert done.ready is True
    assert done.reasons == ()

    # Single-tick dip resets the continuous hold timer.
    state = ClimbState()
    assert not evaluate_handover(cfg, good(0.0), state).ready
    assert not evaluate_handover(cfg, good(1.0), state).ready
    dip = evaluate_handover(cfg, good(1.2, vs_fpm=100.0), state)
    assert dip.ready is False
    assert "low_vs" in dip.reasons
    resumed = evaluate_handover(cfg, good(1.5), state)
    assert resumed.ready is False
    assert resumed.reasons == ("holding",)
    assert resumed.held_s == 0.0
    assert evaluate_handover(cfg, good(3.0), state).ready is True

    # Individual rejection gates.
    assert "bank" in evaluate_handover(cfg, good(0.0, bank_deg=11.0), ClimbState()).reasons
    assert "low_ias" in evaluate_handover(cfg, good(0.0, ias_kt=105.0), ClimbState()).reasons
    assert "pitch_rate" in evaluate_handover(cfg, good(0.0, pitch_rate_degs=3.0), ClimbState()).reasons
    assert "roll_rate" in evaluate_handover(cfg, good(0.0, roll_rate_degs=-6.0), ClimbState()).reasons
    assert "low_agl" in evaluate_handover(cfg, good(0.0, agl_ft=350.0), ClimbState()).reasons
    assert "windshear" in evaluate_handover(cfg, good(0.0, windshear=True), ClimbState()).reasons


def test_upset_ap_dropout_before_25_deg_bank():
    cfg = UpsetConfig(
        is_jet=False,
        stall_kt=80.0,
        vmo_kt=226.0,
        pos_g_limit=3.5,
        climb_pitch_deg=12.0,
    )
    state = UpsetState()

    triggered_bank = None
    for step in range(40):
        t = step * 0.05
        bank = 1.9 + 25.0 * t
        sample = UpsetSample(
            now=t,
            agl_ft=3000.0,
            ias_kt=140.0,
            pitch_deg=10.0,
            bank_deg=bank,
            vs_fpm=1200.0,
            phase="climb",
            autopilot=False,
            ap_expected=True,
        )
        kind = monitor_upset(cfg, sample, state)
        if kind == UpsetKind.AP_DROPOUT:
            triggered_bank = bank
            break

    assert triggered_bank is not None
    assert triggered_bank < 25.0

    # Gentle AP loss triggers after ap_dropout_s and retries at most max_ap_retries.
    state = UpsetState()
    s0 = UpsetSample(
        now=0.0,
        agl_ft=5000.0,
        ias_kt=150.0,
        pitch_deg=10.0,
        bank_deg=2.0,
        vs_fpm=1000.0,
        phase="climb",
        autopilot=False,
        ap_expected=True,
    )
    assert monitor_upset(cfg, s0, state) == UpsetKind.NONE
    assert monitor_upset(cfg, replace(s0, now=1.4), state) == UpsetKind.NONE
    assert monitor_upset(cfg, replace(s0, now=1.5), state) == UpsetKind.AP_DROPOUT

    cmd0 = compute_upset_command(cfg, replace(s0, now=1.5), state)
    assert cmd0.retry_ap is False
    assert compute_upset_command(cfg, replace(s0, now=11.5), state).retry_ap is True
    assert compute_upset_command(cfg, replace(s0, now=21.5), state).retry_ap is True
    assert compute_upset_command(cfg, replace(s0, now=31.5), state).retry_ap is True
    held = compute_upset_command(cfg, replace(s0, now=41.5, bank_deg=8.0), state)
    assert held.retry_ap is False
    assert state.ap_retries == cfg.max_ap_retries
    assert held.aileron < 0.0  # Still holding wings level; never drops the yoke.


def test_upset_deep_spiral_replay_and_g_limiter():
    cfg = UpsetConfig(
        is_jet=False,
        stall_kt=80.0,
        vmo_kt=226.0,
        stall_aoa_deg=14.0,
        pos_g_limit=3.5,
    )
    spiral = UpsetSample(
        now=0.0,
        agl_ft=5000.0,
        ias_kt=250.0,
        pitch_deg=-24.7,
        bank_deg=78.2,
        vs_fpm=-11123.0,
        phase="climb",
        autopilot=False,
        ap_expected=False,
        stall_warning=False,
        aoa_deg=2.0,
        pitch_rate_degs=-4.0,
        roll_rate_degs=12.0,
        load_factor_g=2.0,
    )

    assert is_spiral_dive(spiral, cfg) is True
    assert is_spiral_dive(replace(spiral, stall_warning=True), cfg) is False
    assert is_spiral_dive(replace(spiral, ias_kt=90.0), cfg) is False
    assert is_spiral_dive(replace(spiral, aoa_deg=12.5), cfg) is False

    state = UpsetState()
    assert monitor_upset(cfg, spiral, state) == UpsetKind.NOSE_LOW_SPIRAL
    cmd = compute_upset_command(cfg, spiral, state)
    assert cmd.throttle == 0.0
    assert cmd.immediate is True
    assert cmd.aileron < -0.5
    assert cmd.pull_scale == 0.0
    assert cmd.elevator <= 0.0
    assert cmd.spoilers is False

    # Active G-limiter tapers pull across 0.75..0.90 pos_g and clamps <= 0 past 0.95.
    level_dive = replace(spiral, bank_deg=5.0, pitch_deg=-15.0, ias_kt=200.0, pitch_rate_degs=0.0, roll_rate_degs=0.0)
    c_low = compute_upset_command(
        cfg, replace(level_dive, load_factor_g=0.70 * cfg.pos_g_limit), UpsetState(active=UpsetKind.NOSE_LOW_SPIRAL)
    )
    assert c_low.g_scale == 1.0
    assert c_low.elevator > 0.0

    c_mid = compute_upset_command(
        cfg, replace(level_dive, load_factor_g=0.825 * cfg.pos_g_limit), UpsetState(active=UpsetKind.NOSE_LOW_SPIRAL)
    )
    assert 0.4 < c_mid.g_scale < 0.6

    c_high = compute_upset_command(
        cfg, replace(level_dive, load_factor_g=0.92 * cfg.pos_g_limit), UpsetState(active=UpsetKind.NOSE_LOW_SPIRAL)
    )
    assert c_high.g_scale == 0.0
    assert c_high.elevator <= 0.0

    clamp_state = UpsetState(active=UpsetKind.NOSE_LOW_SPIRAL, last_elev=0.4, last_time=0.0)
    c_over = compute_upset_command(
        cfg, replace(level_dive, now=0.05, load_factor_g=0.97 * cfg.pos_g_limit), clamp_state
    )
    assert c_over.g_scale == 0.0
    assert c_over.elevator <= 0.0

    # Hysteresis exit requires 1.5 s continuously stabilized.
    stable = UpsetSample(
        now=10.0,
        agl_ft=4000.0,
        ias_kt=150.0,
        pitch_deg=5.0,
        bank_deg=2.0,
        vs_fpm=200.0,
        phase="climb",
        pitch_rate_degs=0.5,
        roll_rate_degs=0.5,
    )
    assert monitor_upset(cfg, stable, state) == UpsetKind.NOSE_LOW_SPIRAL
    assert monitor_upset(cfg, replace(stable, now=10.5), state) == UpsetKind.NOSE_LOW_SPIRAL
    assert monitor_upset(cfg, replace(stable, now=11.0), state) == UpsetKind.NOSE_LOW_SPIRAL
    assert monitor_upset(cfg, replace(stable, now=11.5), state) == UpsetKind.NONE


def test_upset_closed_loop_spiral_recovery_g_safe():
    cfg = UpsetConfig(
        is_jet=False,
        stall_kt=80.0,
        vmo_kt=226.0,
        stall_aoa_deg=14.0,
        pos_g_limit=3.5,
    )
    state = UpsetState()
    dt = 0.05

    agl = 6000.0
    ias = 250.0
    pitch = -24.7
    bank = 78.2
    vs = -11123.0
    p = 0.0
    q = 0.0
    max_g = 0.0
    throttle_was_cut = False
    elev_when_steep = []
    exited_cleanly = False

    for step in range(500):
        now = step * dt
        v_fps = ias * 1.68781
        g_pull = (v_fps * math.radians(q)) / 32.174
        load_g = max(
            0.0,
            math.cos(math.radians(pitch)) / max(0.5, math.cos(math.radians(min(60.0, abs(bank)))))
            + g_pull,
        )
        max_g = max(max_g, load_g)

        sample = UpsetSample(
            now=now,
            agl_ft=agl,
            ias_kt=ias,
            pitch_deg=pitch,
            bank_deg=bank,
            vs_fpm=vs,
            phase="climb",
            autopilot=False,
            ap_expected=False,
            aoa_deg=2.0,
            pitch_rate_degs=q,
            roll_rate_degs=p,
            load_factor_g=load_g,
        )
        kind = monitor_upset(cfg, sample, state)
        if step > 0 and kind == UpsetKind.NONE:
            exited_cleanly = True
            break

        cmd = compute_upset_command(cfg, sample, state)
        if cmd.throttle == 0.0:
            throttle_was_cut = True
        if abs(bank) >= 45.0:
            elev_when_steep.append(cmd.elevator)

        thr = 0.85 if cmd.throttle is None else cmd.throttle
        p_dot = 65.0 * cmd.aileron - 2.2 * p
        p += p_dot * dt
        bank += p * dt

        q_dot = 25.0 * cmd.elevator - 3.0 * q
        q += q_dot * dt
        pitch += q * dt

        pitch_rad = math.radians(pitch)
        vs_target = ias * 101.2686 * math.sin(pitch_rad)
        vs += (vs_target - vs) * (dt / 0.6)
        ias_dot = 6.0 * thr - 0.025 * ias - 19.063 * math.sin(pitch_rad)
        ias = max(0.0, ias + ias_dot * dt)
        agl += (vs / 60.0) * dt

    assert throttle_was_cut is True
    assert elev_when_steep and all(e <= 0.0 for e in elev_when_steep)
    assert max_g < cfg.pos_g_limit
    assert exited_cleanly is True
    assert abs(bank) < 5.0
    assert vs > 0.0
    assert agl > 2000.0


def test_ground_math_smoke():
    xp_owner = SimpleNamespace(sim=SimpleNamespace(kind="xplane"))
    msfs_owner = SimpleNamespace(sim=SimpleNamespace(kind="simconnect"))
    unknown_owner = SimpleNamespace(sim=None)

    sr22 = SimpleNamespace(
        source="",
        on_ground=True,
        tail_dragger=False,
        type_code="SR22",
        title="Cirrus SR22",
        surface_type=-1,
        ambient_precip_rate_mmh=0.0,
        ambient_precip_state=0,
        ambient_temperature_c=15.0,
        structural_ice_pct=0.0,
        snow=False,
    )

    assert sim_is_xplane(xp_owner, sr22) is True
    assert sim_is_msfs(xp_owner, sr22) is False
    assert sim_is_msfs(msfs_owner, sr22) is True
    assert sim_is_xplane(msfs_owner, sr22) is False

    assert castor_direct_steer(xp_owner, sr22, gs=5.0) is True
    assert castor_direct_steer(msfs_owner, sr22, gs=5.0) is False
    assert castor_direct_steer(msfs_owner, sr22, gs=30.0) is False

    assert castor_brake_steered(msfs_owner, sr22, gs=5.0) is True
    assert castor_brake_steered(xp_owner, sr22, gs=5.0) is False

    assert castor_rate_cap(msfs_owner, sr22, 5.0) == 3.0
    assert castor_rate_cap(xp_owner, sr22, 5.0) == 15.0
    assert castor_rate_cap(unknown_owner, sr22, 5.0) == 5.0

    assert surface_kind(xp_owner, sr22) == "paved"
    assert surface_kind(xp_owner, SimpleNamespace(surface_type=1)) == "grass"
    assert surface_kind(xp_owner, SimpleNamespace(surface_type=3)) == "dirt"
    assert surface_kind(xp_owner, SimpleNamespace(surface_type=5)) == "snow"
    assert surface_kind(xp_owner, SimpleNamespace(surface_type=6)) == "ice"
    assert surface_kind(xp_owner, SimpleNamespace(surface_type=2)) == "water"
    water_owner = SimpleNamespace(_on_water=lambda _s: True)
    assert surface_kind(water_owner, sr22) == "water"

    dry_grip = surface_friction_for(xp_owner, sr22)
    assert dry_grip == 1.0
    assert brake_grip_scale_for(xp_owner, sr22) == 1.0
    icy_state = SimpleNamespace(**{**sr22.__dict__, "surface_type": 6})
    icy_grip = surface_friction_for(xp_owner, icy_state)
    assert icy_grip <= 0.35
    assert brake_grip_scale_for(xp_owner, icy_state) == 0.5 + 0.5 * icy_grip

    hold_m, stop_dry, req_dry = crossing_hold_geometry(22.5, 45.0, gs_kt=10.0, grip=1.0)
    expected_hold = max(22.5 + CROSSING_NOSE_MARGIN_M, 22.5 + 45.0 + CROSSING_BARS_MARGIN_M)
    assert hold_m == expected_hold
    assert stop_dry > hold_m
    assert req_dry == stop_dry + CROSSING_REQUEST_HYSTERESIS_M
    _, stop_icy, _ = crossing_hold_geometry(22.5, 45.0, gs_kt=10.0, grip=0.35)
    assert stop_icy > stop_dry

    # Hairpin apex: outbound leg heading south (~180) chosen over inbound north (~0).
    hairpin = [(0.0, 0.0), (0.01, 0.0), (0.0, 0.001)]
    leg = _pursuit_leg(heading=175.0, path=hairpin, seg=0)
    assert 150.0 < leg < 210.0

    # Bounded intercept caps at 45 deg on-line and 65 deg when rejoining.
    assert abs(_bounded_intercept(120.0, 0.0, rejoining=False) - 45.0) < 1e-6
    assert abs(_bounded_intercept(120.0, 0.0, rejoining=True) - 65.0) < 1e-6


def test_initial_climb_bumpless_seed_filtered_rate_and_settled_trim():
    cfg = _be9l_climb_cfg()
    state = ClimbState()

    # First tick seeds last_elev from rotation pull instead of dropping to 0.
    s0 = ClimbSample(
        now=0.0, agl_ft=15.0, ias_kt=96.0, pitch_deg=6.8,
        bank_deg=0.5, vs_fpm=150.0, pitch_rate_degs=0.5, roll_rate_degs=0.0,
    )
    compute_climb_command(cfg, s0, state, seed_elev=0.22)
    assert abs(state.last_elev - 0.22) < 1e-6

    # A sudden -11.2 deg/s spike on tick 2 is low-pass filtered and slewed so
    # elevator cannot slam violently, and trim offload waits for settled q.
    s1 = ClimbSample(
        now=0.25, agl_ft=30.0, ias_kt=100.0, pitch_deg=9.5,
        bank_deg=0.5, vs_fpm=500.0, pitch_rate_degs=-11.2, roll_rate_degs=0.0,
    )
    cmd1 = compute_climb_command(cfg, s1, state)
    assert state.filt_pitch_rate_degs > -11.2
    assert abs(cmd1.elevator - 0.22) <= cfg.elev_slew_per_s * 0.25 + 1e-6
    assert cmd1.trim_delta == 0.0

    # Sustained high |q| keeps trim offload frozen (no chasing oscillations).
    for i in range(2, 8):
        si = ClimbSample(
            now=i * 0.25, agl_ft=50.0 + i * 10.0, ias_kt=105.0, pitch_deg=9.0,
            bank_deg=0.0, vs_fpm=800.0, pitch_rate_degs=-5.0, roll_rate_degs=0.0,
        )
        ci = compute_climb_command(cfg, si, state)
        assert ci.trim_delta == 0.0

    # Once settled with sustained elevator pressure, trim offloads gently.
    state_settled = ClimbState()
    trim_seen = []
    for i in range(10):
        si = ClimbSample(
            now=i * 0.25, agl_ft=300.0 + i * 15.0, ias_kt=110.0, pitch_deg=4.0,
            bank_deg=0.0, vs_fpm=1000.0, pitch_rate_degs=0.2, roll_rate_degs=0.0,
        )
        ci = compute_climb_command(cfg, si, state_settled, seed_elev=0.25)
        trim_seen.append(ci.trim_delta)
    assert trim_seen[0] == 0.0
    assert trim_seen[1] == 0.0
    assert any(d > 0.0 for d in trim_seen)
    assert max(abs(d) for d in trim_seen) <= cfg.trim_delta_max


def test_be9l_closed_loop_4hz_with_delay_remains_smooth():
    cfg = _be9l_climb_cfg()
    state = ClimbState()
    dt_sim = 0.01
    dt_ctrl = 0.25
    delay_s = 0.20
    pitch, q, ias, vs, agl, trim = 6.8, 0.0, 96.4, 150.0, 15.0, 0.0
    elev_app = 0.15
    queue: list[tuple[float, float]] = []
    next_ctrl = 0.0
    qs: list[float] = []
    pitches: list[float] = []
    for step in range(3000):
        t = step * dt_sim
        if t >= next_ctrl:
            next_ctrl = t + dt_ctrl
            sample = ClimbSample(
                now=t, agl_ft=agl, ias_kt=ias, pitch_deg=pitch,
                bank_deg=0.5, vs_fpm=vs, heading_deg=270.0,
                runway_heading_deg=270.0, pitch_rate_degs=q, roll_rate_degs=0.0,
            )
            cmd = compute_climb_command(cfg, sample, state, seed_elev=0.15)
            trim = max(-0.5, min(0.5, trim + cmd.trim_delta))
            queue.append((t + delay_s, cmd.elevator))
        while queue and queue[0][0] <= t:
            elev_app = queue.pop(0)[1]
        q_dot = 26.0 * (elev_app + trim) - 2.0 - 2.2 * q
        q += q_dot * dt_sim
        pitch += q * dt_sim
        aoa = max(2.5, 4.7 - 0.03 * max(0.0, ias - 96.4))
        g = math.radians(pitch - aoa)
        vs += (ias * 101.2686 * math.sin(g) - vs) * (dt_sim / 0.6)
        ias += (7.0 * 0.85 - 0.022 * ias - 19.063 * math.sin(g)) * dt_sim
        agl += (vs / 60.0) * dt_sim
        qs.append(abs(q))
        pitches.append(pitch)

    assert max(qs) < 4.0
    assert min(pitches) >= 3.0
    assert max(pitches) <= 15.5
