"""Integration tests for external PID throttle clamps and tailwheel
takeoff-roll crosswind fallback."""

from __future__ import annotations

import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc.adaptation import Adaptation, AdaptivePid
from meridianatc.atc.autonomous import (
    AutonomousFlight,
    AutonomousPhase,
    AutonomousState,
)
from meridianatc.atc.control import Pid, PidTerms


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def step(self, dt):
        self.t += dt


def _airspeed_state(**kw):
    base = dict(
        on_ground=False, engines_running=True, engine_count=1,
        eng2_combustion=None, eng3_combustion=None, eng4_combustion=None,
        autothrottle=False, autothrottle_enabled=0.0,
        indicated_airspeed_kt=90.0, altitude_ft=7900.0,
        indicated_altitude_ft=7900.0, vertical_speed_fpm=-500.0,
        barber_pole_kt=0.0, mach_max_operate=0.0,
        barber_pole_mach=0.0, airspeed_mach=0.0,
        flaps_index=0.0, throttle_pct=40.0)
    base.update(kw)
    return SimpleNamespace(**base)


def _throttle_flight(pid):
    flight = AutonomousFlight.__new__(AutonomousFlight)
    flight.state = AutonomousState()
    flight.state.phase = AutonomousPhase.DESCENT
    flight.state.sub = ""
    flight.config = SimpleNamespace(
        immersion=SimpleNamespace(autonomous_pid=True,
                                  autonomous_adaptive=True))
    writes = []
    flight._dir = SimpleNamespace(
        sim=None,
        throttle=lambda lever: writes.append(lever),
        autothrottle_disconnect=Mock(), airspeed_hold=Mock())
    flight.sim = None
    flight.session = SimpleNamespace(
        assigned_altitude_ft=6000.0, phase=None)
    flight.brain = SimpleNamespace(route=None)
    flight.crew = SimpleNamespace(
        transmit=Mock(), radio_busy=None, checklists=Mock())
    flight._perf = SimpleNamespace(
        approach_kt=70.0, rotate_kt=60.0, cruise_kt=120.0,
        taxi_kt=10.0, touchdown_kt=60.0, goaround_kt=70.0,
        takeoff_kt_s=4.0, turn_rate=5.0)
    flight._aircraft_class = "piston_single"
    flight._adapt = Adaptation()
    flight._pids = {"throttle": pid}
    flight._pid = lambda _channel: pid
    flight._last_lever = 0.4
    flight._lever_position = (
        lambda _state: writes[-1] if writes else 0.4)
    flight._altitude_target = lambda _state: 6000.0
    flight._engine_limit_cap = lambda _state: 1.0
    flight._slew_lever = lambda lever, **_k: lever
    flight._emit = Mock()
    return flight, writes


# -- 1. throttle PID external clamp anti-windup -----------------------------


def test_throttle_pid_descent_cap_does_not_wind_up_or_step_when_lifted():
    clock = Clock()
    adapt = Adaptation()
    pid = AdaptivePid(
        "throttle", adapt,
        PidTerms(kp=0.006, ki=0.002, kd=0.004, deadband=2.0,
                 integral_cap=1.0, low=0.05, high=0.97, slew=5.0),
        clock=clock)
    flight, writes = _throttle_flight(pid)
    # Fifteen knots slow while descending above the cleared level gives a
    # 0.50 descent power ceiling (0.20 + 15 * 0.02).
    state = _airspeed_state(indicated_airspeed_kt=90.0)
    for _ in range(160):
        clock.step(0.5)
        flight._manage_throttle(state, 105.0)
    assert writes[-1] == pytest.approx(0.50, abs=0.01)
    assert pid.output == pytest.approx(0.50, abs=0.01)
    # The integrator was held at the external stop rather than winding up
    # to the controller's own 0.97 rail behind the post-PID cap.
    assert pid.terms.ki * pid._i <= 0.50 + 1e-6
    assert adapt.scale("throttle") == pytest.approx(1.0)

    # Lift the cap with the speed now on target. A hidden windup would say
    # ~0.97 here; the loop instead stays near the integrator's capped charge.
    flight.state.phase = AutonomousPhase.CRUISE
    state.altitude_ft = 6000.0
    state.indicated_altitude_ft = 6000.0
    clock.step(0.5)
    flight._manage_throttle(state, 90.0)
    assert 0.35 < writes[-1] < 0.55
    assert writes[-1] < 0.60


def test_throttle_engine_limit_cap_is_passed_to_pid_as_external_ceiling():
    clock = Clock()
    adapt = Adaptation()
    pid = AdaptivePid(
        "throttle", adapt,
        PidTerms(kp=0.01, ki=0.004, kd=0.0, deadband=0.0,
                 integral_cap=1.0, low=0.05, high=0.97, slew=5.0),
        clock=clock)
    flight, writes = _throttle_flight(pid)
    flight.state.phase = AutonomousPhase.CRUISE
    flight._altitude_target = lambda _state: 0.0
    flight._engine_limit_cap = lambda _state: 0.40
    state = _airspeed_state(indicated_airspeed_kt=90.0)
    for _ in range(80):
        clock.step(0.5)
        flight._manage_throttle(state, 105.0)
    assert writes[-1] == pytest.approx(0.40, abs=0.01)
    assert pid.terms.ki * pid._i <= 0.40 + 1e-6


# -- 2. external clamp edge cases -------------------------------------------


def test_pid_external_bounds_conflict_resolves_to_upper_bound():
    clock = Clock()
    pid = Pid(PidTerms(kp=1.0, ki=1.0, low=0.0, high=1.0), clock=clock)
    for _ in range(40):
        clock.step(0.5)
        out = pid.update(1.0, dt=0.5,
                         external_low=0.8, external_high=0.4)
        assert out == pytest.approx(0.4, abs=1e-9)
    assert pid._i <= 0.4 + 1e-6

    # Bounds wider than the controller rails cannot widen its own stops.
    loose = Pid(PidTerms(kp=10.0, low=0.1, high=0.9), clock=clock)
    assert loose.update(100.0, dt=0.5, external_low=-2.0,
                        external_high=2.0) == pytest.approx(0.9)


def test_adaptive_pid_external_clamp_does_not_learn_saturation_or_trim():
    clock = Clock()
    adapt = Adaptation()
    p_only = AdaptivePid(
        "throttle", adapt,
        PidTerms(kp=0.01, ki=0.0, low=0.05, high=0.97),
        clock=clock)
    for _ in range(200):
        clock.step(0.5)
        out = p_only.update(100.0, dt=0.5, external_high=0.45)
    assert out == pytest.approx(0.45)
    # A P-only loop would scale up on its own rail; an external cap is not
    # evidence of under-gain.
    assert adapt.scale("throttle") == pytest.approx(1.0)

    trim_adapt = Adaptation()
    trimmed = AdaptivePid(
        "throttle", trim_adapt,
        PidTerms(kp=0.0, ki=0.01, low=0.05, high=0.97),
        clock=clock)
    trimmed.reset(output=0.40)
    for _ in range(200):
        clock.step(0.5)
        out = trimmed.update(0.0, dt=0.5, external_high=0.40)
        assert out == pytest.approx(0.40)
    # Resting on an external clamp is not a resting trim.
    assert trim_adapt.trim("throttle") == pytest.approx(0.0)


# -- 3. tailwheel takeoff-roll crosswind fallback ---------------------------


def _air_flight(aircraft_class="piston_single"):
    flight = AutonomousFlight.__new__(AutonomousFlight)
    flight.state = AutonomousState()
    flight.state.phase_entered_at = 0.0
    flight.session = SimpleNamespace(
        ifr=True, cleared_landing=True, going_around=False,
        destination=SimpleNamespace(ident="LPPT"),
        departure=SimpleNamespace(ident="LPPT"),
        departure_runway="", arrival_runway="",
        expedite_until=0.0, taxi_path=None, taxi_route=None,
        taxi_split_at=None, cleared_takeoff=False, lined_up=False,
        pushback_direction="", pushback_target_heading=-1.0)
    flight._aircraft_class = aircraft_class
    flight._perf = SimpleNamespace(
        taxi_kt=10.0, cruise_kt=120.0, rotate_kt=60.0,
        approach_kt=70.0, touchdown_kt=60.0, goaround_kt=70.0,
        takeoff_kt_s=4.0, turn_rate=5.0, climb_kt=75.0,
        climb_fpm=700.0)
    flight.sim = None
    flight._dir = Mock()
    flight._dir.sim = None
    flight._last_lever = 0.0
    flight._weather_reactions = False
    flight._ga_flag_seen = False
    flight._ap_mode = "direct"
    flight._g_pull_cap = lambda state, want=1.0: want
    flight.crew = SimpleNamespace(
        checklists=Mock(), transmit=Mock(), radio_busy=None)
    flight._transition = Mock()
    flight._set_error = Mock()
    flight._emit = Mock()
    flight._run_checklist_for_phase = Mock()
    flight._configure_final = Mock()
    flight._compute_speeds = Mock()
    flight._set_takeoff_power = Mock()
    flight._start_go_around = Mock()
    flight._fo_say = Mock(return_value=True)
    flight._runway_blocked = Mock(return_value=False)
    flight._engines_out = Mock(return_value=(False, ""))
    flight.TAKEOFF_TIMEOUT = 240.0
    return flight


def _takeoff_roll_flight():
    flight = _air_flight()
    flight.sim = SimpleNamespace(kind="simconnect")
    flight._dir.sim = flight.sim
    flight.state.phase = AutonomousPhase.TAKEOFF
    flight.state.sub = "roll"
    flight.state.sub_entered_at = time.monotonic() - 1.0
    flight.state.runway_heading = 30.0
    flight.state.runway_lat = 0.0
    flight.state.runway_lon = 0.0
    flight.state.vr_kt = 60.0
    flight.state.v1_kt = 9999.0
    flight._takeoff_directional = Mock(return_value=0.35)
    return flight


def _roll_state(**kw):
    base = dict(
        on_ground=True, ground_speed_kt=12.0, indicated_airspeed_kt=12.0,
        heading_true=0.0, latitude=41.0, longitude=-8.0,
        parking_brake=False, engine_count=1, engine_type=-1,
        type_code="PA18", title="Piper PA-18 Super Cub",
        source="simconnect", surface_type=0, pitch_deg=0.0,
        altitude_agl_ft=0.0, vertical_speed_fpm=0.0, landing_light=True,
        ambient_wind_direction=0.0, ambient_wind_velocity=0.0,
        ambient_precip_rate_mmh=0.0, ambient_precip_state=0,
        ambient_temperature_c=15.0, structural_ice_pct=0.0,
        has_position=False, aircraft_wind_x_kt=0.0)
    base.update(kw)
    return SimpleNamespace(**base)


def test_tailwheel_takeoff_roll_pure_crosswind_writes_into_wind_aileron():
    flight = _takeoff_roll_flight()
    state = _roll_state(
        ambient_wind_direction=90.0, ambient_wind_velocity=12.0,
        aircraft_wind_x_kt=0.0)
    flight._phase_takeoff(state, 10.0)
    assert flight.director.elevator.call_args.args[0] > 0.0
    ail = flight.director.aileron.call_args.args[0]
    assert ail > 0.0
    # Same crosswind aileron as the rollout law.
    _roll_elev, roll_ail = flight._tailwheel_rollout_controls(state, 12.0)
    assert ail == pytest.approx(roll_ail)


def test_tailwheel_takeoff_roll_uses_roll_aileron_fallback_without_ambient():
    for drop_fields in (False, True):
        flight = _takeoff_roll_flight()
        state = _roll_state(
            ambient_wind_direction=0.0, ambient_wind_velocity=0.0,
            aircraft_wind_x_kt=-10.0)   # right crosswind in roll convention
        if drop_fields:
            del state.ambient_wind_direction
            del state.ambient_wind_velocity
        flight._phase_takeoff(state, 10.0)
        ail = flight.director.aileron.call_args.args[0]
        assert ail > 0.0, (drop_fields, ail)


def test_tailwheel_takeoff_roll_calm_wind_keeps_neutral_aileron_and_backstick():
    flight = _takeoff_roll_flight()
    state = _roll_state(
        ambient_wind_direction=0.0, ambient_wind_velocity=0.0,
        aircraft_wind_x_kt=0.0)
    flight._phase_takeoff(state, 10.0)
    assert flight.director.aileron.call_args.args[0] == pytest.approx(0.0)
    assert flight.director.elevator.call_args.args[0] > 0.0
