"""Regression tests for free-castoring / tailwheel air-phase handling."""

from __future__ import annotations

import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc import aircraft_catalog
from meridianatc.atc import taxi as taxiplan
from meridianatc.atc.autonomous import (
    AutonomousFlight,
    AutonomousPhase,
    AutonomousState,
)
from meridianatc.atc.autonomous.pushback_helpers import PushbackHelpersMixin
from meridianatc.atc.autonomous.shared_helpers import SharedHelpersMixin
from meridianatc.sim.msfs_pushback import MsfsPushback
from meridianatc.sim.state import AircraftState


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
        pushback_direction="", pushback_target_heading=-1.0,
    )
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


def _takeoff_roll_flight(source, type_code="SR22", title="Cirrus SR22"):
    flight = _air_flight()
    flight.sim = SimpleNamespace(kind=source)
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


def _roll_state(source="simconnect", type_code="SR22",
                title="Cirrus SR22", gs=18.0, **kw):
    base = dict(
        on_ground=True, ground_speed_kt=gs, indicated_airspeed_kt=gs,
        heading_true=0.0, latitude=41.0, longitude=-8.0,
        parking_brake=False, engine_count=1, engine_type=-1,
        type_code=type_code, title=title, source=source,
        surface_type=0, pitch_deg=0.0, altitude_agl_ft=0.0,
        vertical_speed_fpm=0.0, landing_light=True,
        ambient_wind_direction=0.0, ambient_wind_velocity=0.0,
        ambient_precip_rate_mmh=0.0, ambient_precip_state=0,
        ambient_temperature_c=15.0, structural_ice_pct=0.0,
        has_position=False,
    )
    base.update(kw)
    return SimpleNamespace(**base)


def _install_directional(flight, value=0.6):
    flight._ground_directional = Mock(return_value=value)
    flight._turn_rate = Mock(return_value=0.0)
    flight._pedal_dir = Mock(return_value=1.0)


# -- 1. split_brakes preserves differential with nonzero base ---------------


def test_rollout_and_abort_preserve_differential_braking_with_base_brake():
    for phase in ("rollout", "abort"):
        flight = _air_flight()
        _install_directional(flight, 0.6)
        state = _roll_state("simconnect", "SR22", "Cirrus SR22", gs=18.0)
        flight.state.phase = (
            AutonomousPhase.LANDING if phase == "rollout"
            else AutonomousPhase.TAKEOFF)
        flight.state.sub = phase
        flight.state.runway_heading = 20.0
        flight.state.stopping_call = True
        if phase == "rollout":
            flight._phase_landing(state, 10.0)
        else:
            flight._phase_takeoff(state, 10.0)
        assert flight.director.brakes_split.called, phase
        left, right = flight.director.brakes_split.call_args.args
        assert max(left, right) > min(left, right) > 0.0, (phase, left, right)
        # Nonzero base brake is still applied (not replaced by 0/assist).
        assert min(left, right) > 0.1, (phase, left, right)


# -- 2. source-appropriate castor steering on takeoff/abort/rollout ---------


@pytest.mark.parametrize("phase", ["takeoff", "abort", "rollout"])
def test_castor_sr22_uses_source_appropriate_steering_in_air_phases(phase):
    for source in ("xplane", "simconnect"):
        flight = _air_flight()
        flight.sim = SimpleNamespace(kind=source)
        flight._dir.sim = flight.sim
        _install_directional(flight, 0.6)
        state = _roll_state(
            source, "SR22", "Cirrus SR22",
            gs=18.0 if phase == "rollout" else 14.0)
        if phase == "takeoff":
            flight = _takeoff_roll_flight(source)
            flight._ground_directional = Mock(return_value=0.6)
            flight._turn_rate = Mock(return_value=0.0)
            flight.state.sub_entered_at = time.monotonic() - 1.0
            flight._phase_takeoff(
                _roll_state(source, "SR22", "Cirrus SR22", gs=10.0), 10.0)
        elif phase == "abort":
            flight.state.phase = AutonomousPhase.TAKEOFF
            flight.state.sub = "abort"
            flight.state.runway_heading = 20.0
            flight.state.stopping_call = True
            flight._phase_takeoff(state, 10.0)
        else:
            flight.state.phase = AutonomousPhase.LANDING
            flight.state.sub = "rollout"
            flight.state.runway_heading = 20.0
            flight._phase_landing(state, 10.0)
        if source == "xplane":
            assert flight.director.steering.call_count > 0, phase
            assert abs(flight.director.steering.call_args.args[0]) > 0.0, phase
            assert not flight.director.brakes_split.called, phase
        else:
            assert flight.director.brakes_split.call_count > 0, phase
            left, right = flight.director.brakes_split.call_args.args
            assert max(left, right) > min(left, right), phase
            if phase != "takeoff":
                assert min(left, right) > 0.0
            assert flight.director.steering.call_count == 0, phase


# -- 3. tailwheel zero nosewheel steering / roll law ------------------------


def test_tailwheel_takeoff_roll_writes_zero_nosewheel_steering_and_brake():
    flight = _takeoff_roll_flight("simconnect", "PA18",
                                  "Piper PA-18 Super Cub")
    flight._takeoff_directional = Mock(return_value=0.6)
    state = _roll_state("simconnect", "PA18", "Piper PA-18 Super Cub", gs=12.0)
    flight._phase_takeoff(state, 10.0)
    assert flight.director.steering.called
    assert flight.director.steering.call_args.args[0] == 0.0
    assert flight.director.brakes_split.called
    left, right = flight.director.brakes_split.call_args.args
    assert max(left, right) > 0.0
    assert left != right
    # Stick back / tail pinned through the roll.
    assert flight.director.elevator.call_args.args[0] > 0.0


# -- 4. blank-sub transition resets dirty taxi state ----------------------


def test_dirty_taxi_state_does_not_leak_into_lineup_or_takeoff():
    flight = _air_flight()
    del flight._transition          # exercise the real transition reset
    flight.state.phase = AutonomousPhase.TAXI_OUT
    flight.state.sub = "taxi"
    flight._pedal_out = 0.42
    flight._steer_want = 120.0
    flight._turn_commit = 1
    flight._turn_rate_dps = 6.0
    flight._pedal_demand = 0.31
    flight._brake_demand = 0.2
    flight._roll_integral = 9.0
    flight._transition(AutonomousPhase.LINE_UP)
    assert flight.state.sub == ""
    assert flight._pedal_out == 0.0
    assert flight._steer_want is None
    assert flight._turn_commit == 0
    assert flight._turn_rate_dps == 0.0
    assert flight._pedal_demand == 0.0
    assert flight._brake_demand == 0.0

    # Same dirty state read through a blank-sub handler guard on a fresh
    # phase entry (no transition helper called).
    flight2 = _air_flight()
    flight2.state.phase = AutonomousPhase.TAXI_OUT
    flight2.state.sub = "taxi"
    flight2._pedal_out = 0.33
    flight2._steer_want = 90.0
    flight2._turn_commit = -1
    flight2._roll_integral = 4.0
    flight2.state.phase = AutonomousPhase.LINE_UP
    flight2.state.sub = ""
    flight2._sync_blank_sub_reset("align")
    assert flight2._pedal_out == 0.0
    assert flight2._steer_want is None
    assert flight2._turn_commit == 0

    flight._roll_integral = 5.0
    flight._goto_sub("roll")
    assert flight._roll_integral == 0.0
    assert flight._roll_pedal_out == 0.0


# -- 5. tailwheel rotation/flare attitudes ---------------------------------


@pytest.mark.parametrize("code,title,pitch", [
    ("PA18", "Piper PA-18 Super Cub", 12.0),
    ("C180", "Cessna 180 Skywagon", 12.0),
])
def test_tailwheel_rotation_with_pitch_above_ten_is_not_nose_down(
        code, title, pitch):
    flight = _air_flight()
    flight.state.phase = AutonomousPhase.TAKEOFF
    flight.state.sub = "rotate"
    flight.state.rotate_at = time.monotonic() - 1.0
    flight.state.rotate_speed_kt = 55.0
    flight.state.v1_kt = 45.0
    flight.state.runway_heading = 0.0
    state = AircraftState(
        on_ground=True, type_code=code, title=title,
        pitch_deg=pitch, indicated_airspeed_kt=60.0, ground_speed_kt=60.0,
        heading_true=0.0, source="simconnect", surface_type=0)
    assert flight._pitch_target_deg(state) > 10.0
    flight._phase_takeoff(state, time.monotonic())
    pull = flight.director.elevator.call_args.args[0]
    assert pull > 0.0, (code, pull, pitch)


@pytest.mark.parametrize("code,title", [
    ("PA18", "Piper PA-18 Super Cub"),
    ("C180", "Cessna 180 Skywagon"),
])
def test_tailwheel_flare_with_pitch_above_ten_stays_tail_down(code, title):
    flight = _air_flight()
    flight.state.phase = AutonomousPhase.LANDING
    flight.state.sub = "flare"
    flight.state.runway_heading = 0.0
    state = AircraftState(
        on_ground=False, altitude_agl_ft=25.0, type_code=code, title=title,
        pitch_deg=12.0, indicated_airspeed_kt=65.0, ground_speed_kt=65.0,
        vertical_speed_fpm=-300.0, heading_true=0.0, source="simconnect",
        surface_type=0, landing_light=True)
    flight._phase_landing(state, time.monotonic())
    pull = flight.director.elevator.call_args.args[0]
    assert pull > 0.0, (code, pull)


# -- 6. tailwheel touchdown/rollout stick + wind correction ----------------


def test_tailwheel_touchdown_and_fast_rollout_keep_back_stick_and_wind_aileron():
    flight = _air_flight()
    flight.state.phase = AutonomousPhase.LANDING
    flight.state.sub = "flare"
    td = _roll_state(
        "simconnect", "PA18", "Piper PA-18 Super Cub", gs=50.0,
        ambient_wind_direction=45.0, ambient_wind_velocity=15.0)
    td.on_ground = True
    flight._phase_landing(td, time.monotonic())
    assert flight.director.elevator.call_args.args[0] > 0.0
    assert flight.director.aileron.call_args.args[0] != 0.0
    assert not flight.director.center_controls.called

    rollout = _air_flight()
    rollout.state.phase = AutonomousPhase.LANDING
    rollout.state.sub = "rollout"
    rollout.state.runway_heading = 0.0
    fast = _roll_state(
        "simconnect", "PA18", "Piper PA-18 Super Cub", gs=55.0,
        ambient_wind_direction=45.0, ambient_wind_velocity=15.0)
    rollout._phase_landing(fast, time.monotonic())
    assert rollout.director.elevator.call_args.args[0] > 0.0
    assert rollout.director.aileron.call_args.args[0] > 0.0
    left, right = rollout.director.brakes_split.call_args.args
    assert max(left, right) > 0.0


# -- 7. pushback fallback and tailwheel policy -----------------------------


def test_nose_in_gate_failed_tug_does_not_taxi_out():
    from meridianatc.atc.autonomous.phases_ground import PhasesGroundMixin

    class DummyGround(PhasesGroundMixin):
        pass

    flight = DummyGround()
    flight.director = Mock()
    flight.brain = SimpleNamespace(ground=None)
    flight.session = SimpleNamespace(phase="pushback")
    now = time.monotonic()
    flight.state = AutonomousState(
        phase=AutonomousPhase.PUSHBACK, sub="wait",
        sub_entered_at=now - 200.0, moved_since_push=False,
        push_stop_sent=False, push_radio=False, push_retries=3)
    flight._stand_clear = lambda: (True, "")
    flight._pushback_skippable = lambda: True
    flight._powerout_possible = lambda _s: False
    flight._ground_brake = Mock()
    flight._ground_confirm_push = Mock(return_value=False)
    flight._emit = Mock()
    flight._set_error = Mock()
    flight._transition = Mock()
    flight._goto_sub = Mock()
    flight._sub_age = lambda: now - flight.state.sub_entered_at
    state = SimpleNamespace(
        source="simconnect", pushback_wait=False, pushback_attached=False,
        ground_speed_kt=0.0, on_ground=True)
    flight._phase_pushback(state, now)
    assert not any(call.args and call.args[0] == "taxi"
                   for call in flight._goto_sub.call_args_list)
    flight._transition.assert_not_called()
    flight._set_error.assert_called_once()

    # With a genuine power-out path the fallback still taxies.
    flight2 = DummyGround()
    flight2.director = Mock()
    flight2.brain = SimpleNamespace(ground=None)
    flight2.session = SimpleNamespace(phase="pushback")
    flight2.state = AutonomousState(
        phase=AutonomousPhase.PUSHBACK, sub="wait",
        sub_entered_at=now - 200.0, moved_since_push=False,
        push_stop_sent=False, push_radio=False, push_retries=3)
    flight2._stand_clear = lambda: (True, "")
    flight2._pushback_skippable = lambda: True
    flight2._powerout_possible = lambda _s: True
    flight2._ground_brake = Mock()
    flight2._ground_confirm_push = Mock(return_value=False)
    flight2._emit = Mock()
    flight2._set_error = Mock()
    flight2._transition = Mock()
    flight2._goto_sub = Mock()
    flight2._sub_age = lambda: now - flight2.state.sub_entered_at
    flight2._phase_pushback(state, now)
    flight2._transition.assert_called_once_with(AutonomousPhase.TAXI_OUT)


def test_msfs_pushback_tailwheel_uses_straight_tug_policy():
    sent = []
    ctl = MsfsPushback(lambda event, value=0: sent.append((event, value)) or True)
    assert ctl.start("nose_right", 123.0, current_heading=90.0,
                     tailwheel=True)
    assert sent == [(b"TOGGLE_PUSHBACK", 0)]
    assert ctl.mode == "toggle"
    assert ctl.direction == "straight"
    assert ctl.tailwheel is True
    assert not ctl.guide(100.0, active=True)


def test_pushback_plan_forces_tailwheel_straight(monkeypatch):
    class DummyPB(PushbackHelpersMixin, SharedHelpersMixin):
        pass

    def make_pb():
        pb = DummyPB()
        pb.state = AutonomousState()
        pb.session = SimpleNamespace(
            departure=SimpleNamespace(ident="TEST"),
            departure_runway="09",
            pushback_direction="", pushback_target_heading=-1.0)
        pb.navdb = SimpleNamespace(runways=lambda ident: [])
        pb.brain = SimpleNamespace(ground_layout=lambda ident: object())
        pb._get_current_airport = lambda: pb.session.departure
        return pb

    p0 = (42.0, -8.0)
    p1 = (42.002, -8.0)                # ~220 m north
    p2 = (42.002, -7.997)              # then east -> ~90 deg target
    plan = SimpleNamespace(points=[p0, p1, p2], stand=object())
    monkeypatch.setattr(taxiplan, "runway_lines", lambda layout, rows: [])
    monkeypatch.setattr(
        taxiplan, "plan_departure",
        lambda *a, **k: (plan, ""))

    trike = make_pb()
    trike._plan_pushback(SimpleNamespace(
        latitude=p0[0], longitude=p0[1], heading_true=0.0,
        type_code="C172", title="Cessna 172"))
    assert trike.state.push_direction == "nose_right"

    tail = make_pb()
    tail._plan_pushback(SimpleNamespace(
        latitude=p0[0], longitude=p0[1], heading_true=0.0,
        type_code="PA18", title="Piper PA-18 Super Cub"))
    assert tail.state.push_direction == "straight"


# -- 8. catalog float/amphibian/mismatch -----------------------------------


@pytest.mark.parametrize("code,title", [
    ("C172", "Cessna 172 Skyhawk"),
    ("C180", "Cessna 180 Skywagon"),
    ("PA18", "Piper PA-18 Super Cub"),
])
def test_float_variants_are_fixed_floatplanes_not_amphibians(code, title):
    state = AircraftState(type_code=code, title=title, on_floats=True)
    prof = aircraft_catalog.profile_for(code, title, state=state)
    assert prof.gear_kind == "float"
    assert prof.retractable_gear is False


def test_catalog_true_amphibians_and_mismatched_state_args():
    assert aircraft_catalog.profile_for("A5", "ICON A5").gear_kind == "amphib"
    assert aircraft_catalog.profile_for("LAKE", "Lake LA-4").gear_kind == "amphib"
    assert aircraft_catalog.profile_for("DHC6", "DHC-6 Twin Otter").gear_kind == "tricycle"
    assert aircraft_catalog.profile_for("C172", "Cessna 172").gear_kind == "tricycle"

    stale = AircraftState(type_code="C172", title="Cessna 172SP")
    prof = aircraft_catalog.profile_for("C180", "Cessna 180", state=stale)
    assert prof.icao == "C180"
    assert prof.gear_kind == "tailwheel"
    # Preserve the state's explicit gear flags even with effective args.
    truthy = AircraftState(type_code="C172", title="Cessna 172SP",
                           tail_dragger=False)
    assert aircraft_catalog.profile_for(
        "PA18", "Piper PA-18", state=truthy).gear_kind == "tricycle"


# -- 10. wet/ice braking and stopping distance -----------------------------


def test_wet_and_ice_stretch_stopping_distance_and_reduce_braking():
    flight = _air_flight()
    dry_state = _roll_state()
    wet_state = _roll_state(
        ambient_precip_rate_mmh=6.0, ambient_temperature_c=10.0)
    ice_state = _roll_state(
        ambient_precip_rate_mmh=4.0, ambient_temperature_c=-5.0,
        structural_ice_pct=60.0)
    dry = flight._stopping_distance_m(dry_state, 60.0)
    wet = flight._stopping_distance_m(wet_state, 60.0)
    ice = flight._stopping_distance_m(ice_state, 60.0)
    assert dry < wet < ice
    # Dry remains the historical figure exactly.
    speed_ms = 60.0 * 0.514444
    assert dry == pytest.approx(speed_ms * speed_ms / 6.0 + 12.0)

    # Rollout brakes are reduced on ice.
    def brakes_on(state):
        f = _air_flight()
        f.state.phase = AutonomousPhase.LANDING
        f.state.sub = "rollout"
        f.state.runway_heading = 0.0
        f._phase_landing(state, time.monotonic())
        return f.director.brakes.call_args.args[0]

    dry_brake = brakes_on(_roll_state(
        "simconnect", "C172", "Cessna 172", gs=50.0))
    ice_brake = brakes_on(_roll_state(
        "simconnect", "C172", "Cessna 172", gs=50.0,
        ambient_precip_rate_mmh=4.0, ambient_temperature_c=-5.0,
        structural_ice_pct=60.0))
    assert ice_brake < dry_brake

    # Tailwheel differential brake assist also scales down on ice.
    dry_add = flight._directional_actuation(
        _roll_state("simconnect", "PA18", "Piper PA-18 Super Cub"),
        0.8, 12.0)
    ice_add = flight._directional_actuation(
        _roll_state("simconnect", "PA18", "Piper PA-18 Super Cub",
                    ambient_precip_rate_mmh=4.0,
                    ambient_temperature_c=-5.0,
                    structural_ice_pct=60.0),
        0.8, 12.0)
    assert max(ice_add[1:]) < max(dry_add[1:])
