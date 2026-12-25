"""Regression tests for the castoring and tailwheel handling wave."""

from __future__ import annotations

import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc import auto_nav, tailwheel
from meridianatc.atc.autonomous import (
    AutonomousFlight,
    AutonomousPhase,
    AutonomousState,
)
from meridianatc.atc.autonomous import taxi as taxi_mod
from meridianatc.sim import xpcontrols
from meridianatc.sim.state import AircraftState

# -- helpers ---------------------------------------------------------------


def _flight():
    flight = AutonomousFlight.__new__(AutonomousFlight)
    flight.state = AutonomousState()
    flight.state.phase = AutonomousPhase.TAXI_OUT
    flight.state.sub = "taxi"
    flight.state.sub_entered_at = 0.0
    flight.session = SimpleNamespace(
        ifr=True, cleared_landing=True, going_around=False,
        destination=SimpleNamespace(ident="LPPT"),
        taxi_path=[], taxi_split_at=None, hold_position=False,
        cleared_takeoff=False, lined_up=False, phase="",
        runway_crossing_ahead=None, pending_crossing=None,
        crossing_granted="", hold_short_of="", expedite_until=0.0,
        departure=SimpleNamespace(ident="TEST"),
    )
    flight.sim = None
    flight._aircraft_class = "piston_single"
    flight._dir = Mock()
    flight._dir.sim = None
    flight._last_lever = 0.0
    flight._weather_reactions = False
    flight._perf = SimpleNamespace(
        taxi_kt=10.0, cruise_kt=120.0, rotate_kt=60.0,
        approach_kt=70.0, touchdown_kt=60.0, goaround_kt=70.0,
        takeoff_kt_s=4.0, turn_rate=5.0)
    flight.crew = SimpleNamespace(
        checklists=Mock(), transmit=Mock(), radio_busy=None)
    flight._transition = Mock()
    flight._set_error = Mock()
    flight._emit = Mock()
    flight._run_checklist_for_phase = Mock()
    flight._prop_levers = Mock()
    flight._stuck_probe = Mock(return_value=0)
    flight._turn_rate = Mock(return_value=0.0)
    flight._yaw_authority_at = Mock(return_value=30.0)
    flight._pedal_dir = Mock(return_value=1.0)
    flight._slew_lever = lambda value, **_k: value
    flight._brake_check = Mock()
    return flight


class _FakeXPlaneSource:
    def __init__(self, steer_deg):
        self.connected = True
        self._lock = threading.Lock()
        self._values = {}
        if steer_deg is not None:
            self._values["steer_deg"] = steer_deg
        self.writes = []
        self.commands = []

    def _dref(self, path, value):
        self.writes.append((path, value))
        return True

    def _command(self, command):
        self.commands.append(command)
        return True

    def set_variable(self, name, value):
        return True


# -- 1. X-Plane castoring STEERING_SET and source coherence ----------------


def test_xplane_steering_override_gives_castor_and_steerable_nonzero_travel():
    castor_source = _FakeXPlaneSource(0.0)
    castor = xpcontrols.XPlaneControls(castor_source)
    assert castor.send("STEERING_SET", 16383)
    written = dict(castor_source.writes)
    steer = written["sim/flightmodel2/gear/tire_steer_command_deg[0]"]
    assert steer == pytest.approx(xpcontrols.CASTOR_STEER_DEG)
    assert ("sim/operation/override/override_wheel_steer", 1) in castor_source.writes

    steerable_source = _FakeXPlaneSource(40.0)
    steerable = xpcontrols.XPlaneControls(steerable_source)
    assert steerable.send("STEERING_SET", 16383)
    written = dict(steerable_source.writes)
    assert written["sim/flightmodel2/gear/tire_steer_command_deg[0]"] == pytest.approx(40.0)

    # Missing travel still falls back to a sensible default, not zero.
    missing_source = _FakeXPlaneSource(None)
    missing = xpcontrols.XPlaneControls(missing_source)
    assert missing.send("AXIS_STEERING_SET", 8192)
    written = dict(missing_source.writes)
    assert written["sim/flightmodel2/gear/tire_steer_command_deg[0]"] > 0.0


def test_xplane_castor_uses_steering_override_while_msfs_castor_uses_brakes():
    xplane = _flight()
    xplane.sim = SimpleNamespace(kind="xplane")
    xplane._dir.sim = xplane.sim
    state = AircraftState(
        on_ground=True, ground_speed_kt=6.0, heading_true=0.0,
        type_code="SR22", title="Cirrus SR22", source="xplane",
        surface_type=0)
    for _ in range(3):
        xplane._steer(state, 35.0, 6.0)
    assert abs(xplane.director.steering.call_args.args[0]) > 0.0

    msfs = _flight()
    msfs.sim = SimpleNamespace(kind="simconnect")
    msfs._dir.sim = msfs.sim
    state = AircraftState(
        on_ground=True, ground_speed_kt=8.0, heading_true=0.0,
        type_code="SR22", title="Cirrus SR22", source="simconnect",
        surface_type=0)
    for _ in range(3):
        msfs._steer(state, 35.0, 8.0)
    assert msfs.director.steering.call_count == 0
    left, right = msfs.director.brakes_split.call_args.args
    assert max(left, right) > 0.0
    assert left != right


def test_xplane_castor_tiller_not_choked_by_brake_steer_clamp():
    """The walking-pace +-0.30 clamp was written for brake-steered
    castors, where rudder rides on top of the inside brake. On the
    X-Plane direct-steer path the same demand *is* the caster tiller
    write and there is no inside brake: clamped there, the wheel saw
    nine degrees of its thirty and the live SR22 could not bring its
    nose around on the apron in minutes."""
    flight = _flight()
    flight.sim = SimpleNamespace(kind="xplane")
    flight._dir.sim = flight.sim
    state = AircraftState(
        on_ground=True, ground_speed_kt=3.0, heading_true=0.0,
        type_code="SR22", title="Cirrus SR22", source="xplane",
        surface_type=0)
    for _ in range(6):
        flight._steer(state, 160.0, 4.0, brake_turn=True)
    written = abs(flight.director.steering.call_args.args[0])
    assert written > 0.30


def test_msfs_brake_steered_castor_keeps_small_pedal_share():
    """The same reversal on MSFS keeps the small pedal share: the
    caster pivots on the inside brake there, so the clamp is the
    correct Cirrus technique for the brake-steered path."""
    flight = _flight()
    flight.sim = SimpleNamespace(kind="simconnect")
    flight._dir.sim = flight.sim
    state = AircraftState(
        on_ground=True, ground_speed_kt=3.0, heading_true=0.0,
        type_code="SR22", title="Cirrus SR22", source="simconnect",
        surface_type=0)
    for _ in range(6):
        flight._steer(state, 160.0, 4.0, brake_turn=True)
    pedal = abs(flight.director.rudder.call_args.args[0])
    assert pedal <= 0.31
    assert flight.director.steering.call_count == 0
    left, right = flight.director.brakes_split.call_args.args
    assert max(left, right) > 0.0
    assert left != right


# -- 2. split_brakes with nonzero base ------------------------------------


def test_split_brakes_preserves_differential_when_base_is_saturated():
    assert tailwheel.split_brakes(1.0, 0.0, 0.30) == pytest.approx((0.70, 1.0))
    assert tailwheel.split_brakes(1.0, 0.30, 0.0) == pytest.approx((1.0, 0.70))
    assert tailwheel.split_brakes(0.9, 0.0, 0.25) == pytest.approx((0.75, 1.0))
    # Below saturation the assist is additive inside the pedal travel.
    assert tailwheel.split_brakes(0.45, 0.0, 0.25) == pytest.approx((0.45, 0.70))
    # No assist is just the symmetric pedal.
    assert tailwheel.split_brakes(0.45, 0.0, 0.0) == pytest.approx((0.45, 0.45))


def test_ground_braking_keeps_tailwheel_differential_with_base_brake():
    flight = _flight()
    state = AircraftState(
        on_ground=True, ground_speed_kt=12.0, heading_true=0.0,
        type_code="PA18", title="Piper PA-18 Super Cub", surface_type=0)
    for _ in range(4):
        flight._steer(state, 60.0, 6.0, brake_turn=True)
    left, right = flight.director.brakes_split.call_args.args
    assert max(left, right) > min(left, right) > 0.0
    # Tailwheel has no nosewheel tiller command.
    assert flight.director.steering.call_args.args[0] == 0.0


# -- 3. rollout/abort demand, castor/tailwheel split braking, probe sign ---


@pytest.mark.parametrize("code", ["SR22", "PA18"])
def test_rollout_brake_steering_demand_is_meaningful_at_low_speed(code):
    flight = _flight()
    state = SimpleNamespace(
        on_ground=True, heading_true=0.0, ground_speed_kt=10.0,
        type_code=code, title="", source="simconnect")
    pedal = 0.0
    for _ in range(8):
        pedal = flight._ground_directional(state, 25.0, 10.0, rate_cap=4.0)
    assert abs(pedal) > tailwheel.DIFF_BRAKE_AFTER
    add = tailwheel.brake_assist(pedal, 10.0)
    assert max(add) > 0.0
    left, right = tailwheel.split_brakes(0.45, *add)
    assert max(left, right) > min(left, right)

    state.ground_speed_kt = 15.0
    pedal = 0.0
    for _ in range(8):
        pedal = flight._ground_directional(state, 25.0, 15.0, rate_cap=4.0)
    assert abs(pedal) > tailwheel.DIFF_BRAKE_AFTER
    assert max(tailwheel.brake_assist(pedal, 15.0)) > 0.0
    # Gone at high speed.
    assert tailwheel.brake_assist(pedal, 30.0) == (0.0, 0.0)


def test_stuck_probe_clears_on_negative_turn_rate():
    flight = _flight()
    del flight._stuck_probe          # exercise the real probe
    flight._stuck_probe_level = 3
    flight._ground_still_since = 90.0
    flight._unstick_roll_since = 80.0
    # Negative (left) turn while rolling is still a turn, not a stuck wheel.
    state = SimpleNamespace(ground_speed_kt=4.0, heading_true=0.0)
    assert flight._stuck_probe(state, 100.0, turn_rate=-12.0) == 0
    assert flight._stuck_probe_level == 0
    assert flight._ground_still_since == 0.0
    # Stationary left-hand pivot must hold the stuck clock, not run it.
    state.ground_speed_kt = 0.0
    flight._ground_still_since = 50.0
    assert flight._stuck_probe(state, 100.0, turn_rate=-12.0) == 0  # level 0
    assert flight._ground_still_since == 100.0


# -- 4. tailwheel schedule, line-up law, blank-sub reset -------------------


def test_tailwheel_schedule_links_to_break_free_then_casters():
    linked = tailwheel.tailwheel_steering(0.4, 5.0)
    assert not linked.castoring
    assert linked.linkage_deg == pytest.approx(24.0)
    assert linked.nosewheel_steer == 0.0
    assert linked.brake_demand == 0.0

    edge = tailwheel.tailwheel_steering(0.5, 5.0)
    assert edge.linkage_deg == pytest.approx(tailwheel.TAILWHEEL_BREAK_FREE_DEG)
    assert not edge.castoring

    free = tailwheel.tailwheel_steering(1.0, 5.0)
    assert free.castoring
    assert free.angle_deg == pytest.approx(tailwheel.TAILWHEEL_CASTER_DEG)
    assert free.linkage_deg == pytest.approx(tailwheel.TAILWHEEL_BREAK_FREE_DEG)
    assert free.brake_demand == pytest.approx(1.0)
    assert free.nosewheel_steer == 0.0


def test_tailwheel_lineup_uses_zero_steering_wind_stick_and_brake_assist():
    flight = _flight()
    flight.state.runway_heading = 0.0
    state = AircraftState(
        on_ground=True, heading_true=0.0, ground_speed_kt=4.0,
        type_code="PA18", title="Piper PA-18 Super Cub", surface_type=0,
        ambient_wind_direction=0.0, ambient_wind_velocity=0.0)
    flight._lineup_steer(state, correction_deg=35.0)
    assert flight.director.steering.call_args.args[0] == 0.0
    # Calm tailwheel holds the stick back (taxi_controls) during line-up.
    assert flight.director.elevator.call_args.args[0] > 0.0
    left, right = flight.director.brakes_split.call_args.args
    assert max(left, right) > 0.0
    assert left != right
    assert flight.director.rudder.call_args.args[0] != 0.0


def test_blank_sub_phase_transition_resets_steering_memory():
    flight = _flight()
    flight.state.phase = AutonomousPhase.TAXI_OUT
    flight.state.sub = "taxi"
    flight._pedal_out = 0.42
    flight._steer_want = 120.0
    flight._turn_commit = 1
    flight._turn_rate_dps = 6.0
    flight._pedal_demand = 0.31
    flight._brake_demand = 0.2
    flight._sync_steer_regime()          # record the taxi key
    # A phase transition wipes sub to "" and the line-up handler reads
    # the blank without _goto_sub; the sync must still reset the hand.
    flight.state.phase = AutonomousPhase.LINE_UP
    flight.state.sub = ""
    flight._sync_steer_regime()
    assert flight._pedal_out == 0.0
    assert flight._steer_want is None
    assert flight._turn_commit == 0
    assert flight._turn_rate_dps == 0.0
    assert flight._pedal_demand == 0.0
    assert flight._brake_demand == 0.0


# -- 5. detection ----------------------------------------------------------


def test_tailwheel_detection_positives_and_false_positive_exclusions():
    def tail(code, title):
        return tailwheel.is_tailwheel(
            SimpleNamespace(type_code=code, title=title))
    # Real conventional gear still matches.
    assert tail("", "North American P-51D Mustang")
    assert tail("", "Piper PA-18-150 Super Cub")
    assert tail("", "Douglas C-47 Dakota")
    assert tail("", "North American T-6 Texan")
    assert tail("", "Bellanca Scout")
    assert tail("", "Aeronca 7AC Champ")
    assert tail("", "Sukhoi Su-31")
    assert tail("AT8T", "Air Tractor AT-802")
    assert tail("", "Air Tractor AT-802")
    assert tail("CC19", "CubCrafters NXCub")
    assert tail("SAVG", "Zlin Savage Cub")
    assert tail(" pa18 ", "  Piper   Super   Cub  ")
    # False positives excluded.
    for code, title in (
        ("", "Cessna Citation Mustang"),
        ("", "Piper PA-28-236 Dakota"),
        ("", "Sukhoi Su-30"),
        ("", "Sukhoi Su-27"),
        ("", "Beechcraft T-6 Texan II"),
        ("T6", "Beechcraft T-6A Texan II"),
        ("", "Westland Scout"),
    ):
        assert not tail(code, title), title


def test_cirrus_vision_jet_is_castoring_without_a_type_code():
    def cast(code, title, eng):
        return tailwheel.is_castoring(
            SimpleNamespace(type_code=code, title=title, engine_type=eng))
    assert cast("", "Cirrus Vision Jet", 1)
    assert cast("", "Cirrus SF50 Vision Jet G2", 1)
    assert cast("SF50", "Cirrus Vision Jet", 1)
    assert cast("SR22", "Cirrus SR22", 0)
    assert not cast("A320", "Tigerair A320", 1)
    assert not cast("", "Cessna Citation Mustang", 1)


# -- 6. taxi wind controls -------------------------------------------------


def test_taxi_controls_wind_components_are_smooth_and_semantic():
    head_tri = tailwheel.taxi_controls(0.0, 10.0, 0.0, False)
    assert head_tri[0] == pytest.approx(0.0, abs=1e-9)
    assert head_tri[1] == pytest.approx(0.0, abs=1e-9)
    head_tail = tailwheel.taxi_controls(0.0, 10.0, 0.0, True)
    assert head_tail[0] > 0.4
    assert head_tail[1] == pytest.approx(0.0, abs=1e-9)

    tail_tri = tailwheel.taxi_controls(180.0, 10.0, 0.0, False)
    assert tail_tri[0] < 0.0
    assert tail_tri[1] == pytest.approx(0.0, abs=1e-9)
    tail_tw = tailwheel.taxi_controls(180.0, 10.0, 0.0, True)
    assert tail_tw[0] < 0.0
    assert tail_tw[1] == pytest.approx(0.0, abs=1e-9)

    # Quartering head: yoke into the wind. Quartering tail: away.
    assert tailwheel.taxi_controls(45.0, 10.0, 0.0, False)[1] > 0.0
    assert tailwheel.taxi_controls(-45.0, 10.0, 0.0, False)[1] < 0.0
    assert tailwheel.taxi_controls(135.0, 10.0, 0.0, False)[1] < 0.0
    assert tailwheel.taxi_controls(-135.0, 10.0, 0.0, False)[1] > 0.0

    # Pure crosswind: the into-wind aileron is strongest at 90 degrees,
    # not neutral, and continuous through the head/tail boundary.
    for rel, sign in ((90.0, 1.0), (-90.0, -1.0)):
        tri = tailwheel.taxi_controls(rel, 10.0, 0.0, False)
        tw = tailwheel.taxi_controls(rel, 10.0, 0.0, True)
        assert tri[1] * sign > 0.5
        assert tw[1] * sign > 0.5
        assert tri[0] == pytest.approx(0.0, abs=1e-9)
        assert tw[0] > 0.0
        near = tailwheel.taxi_controls(rel - 0.5, 10.0, 0.0, False)
        assert abs(near[1] - tri[1]) < 0.05
    for rel in (45.0, 135.0, 180.0):
        below = tailwheel.taxi_controls(rel - 1.0, 10.0, 0.0, True)
        above = tailwheel.taxi_controls(rel + 1.0, 10.0, 0.0, True)
        assert abs(below[0] - above[0]) < 0.05
        assert abs(below[1] - above[1]) < 0.05

    # The old 4 kt branch jump is gone: values are continuous across it.
    for rel in (0.0, 45.0, 90.0, 135.0, 180.0):
        for tail in (False, True):
            low = tailwheel.taxi_controls(rel, 3.9, 0.0, tail)
            high = tailwheel.taxi_controls(rel, 4.1, 0.0, tail)
            assert abs(low[0] - high[0]) < 0.05
            assert abs(low[1] - high[1]) < 0.05


# -- 7. taildragger S-turns ------------------------------------------------


def test_s_turn_ramps_in_out_and_stays_below_the_weave_rate():
    state = tailwheel.STurnState()
    t = 0.0
    prev = 0.0
    offsets = []
    max_rate = 0.0
    for i in range(200):
        if i:
            t += 0.25
        offset = state.update(t, 10.0, True)
        offsets.append(offset)
        if i:
            max_rate = max(max_rate, abs(offset - prev) / 0.25)
        prev = offset
    assert max(abs(o) for o in offsets) <= tailwheel.S_TURN_DEG + 1e-6
    assert max_rate < 6.0
    assert abs(offsets[0]) < 0.5       # ramp-in starts from zero

    before = state.offset_deg()
    after = state.update(t + 0.25, 10.0, False)
    assert abs(after - before) < 2.0
    for _ in range(30):
        t += 0.25
        offset = state.update(t, 10.0, False)
    assert abs(offset) < 1e-6
    # A stopped aeroplane does not advance the S-turn phase.
    stopped = tailwheel.STurnState()
    stopped.update(0.0, 0.0, True)
    phase = stopped.phase
    stopped.update(5.0, 0.0, True)
    assert stopped.phase == phase


def _taxi_capture(monkeypatch, type_code, surface_type=0, seconds=6.0):
    flight = _flight()
    start = (42.23, -8.63)
    end_lon = start[1] + 0.015         # ~1.2 km east, far from a hold
    path = [start, (start[0], end_lon)]
    flight.session.taxi_path = path
    flight.session.taxi_route = None
    flight._taxi_route = path
    flight._clearance_strobes = Mock()
    flight._yield_to_traffic = Mock(return_value=None)
    flight._pending_crossing_distance = Mock(return_value=None)
    flight._runway_crossing_ahead = Mock(return_value=False)
    flight._bars_stop_m = Mock(return_value=25.0)
    flight._expedite_kt = lambda _state, kt: kt
    flight._on_water = Mock(return_value=surface_type == 2)
    flight._stand_reached_m = Mock(return_value=5.0)
    flight._stand_overshoot_m = Mock(return_value=15.0)
    flight._brake_checked = True
    captured = []
    flight._steer = Mock(
        side_effect=lambda state, desired, target, **kw: captured.append(desired))

    def steering(lat, lon, remaining, **_kw):
        return dict(heading=90.0, nearest=0, cross_track_m=0.0,
                    remaining_m=1000.0)

    monkeypatch.setattr(auto_nav, "turns_ahead", lambda *a, **k: [])
    monkeypatch.setattr(auto_nav, "path_steering", steering)
    clock = [1000.0]
    monkeypatch.setattr(taxi_mod.time, "monotonic", lambda: clock[0])
    state = AircraftState(
        on_ground=True, latitude=start[0], longitude=start[1],
        heading_true=90.0, ground_speed_kt=9.0, taxi_light=True,
        type_code=type_code, title="", surface_type=surface_type)
    ticks = int(seconds / 0.25)
    for _ in range(ticks):
        flight._taxi_along_path(state, outbound=True)
        clock[0] += 0.25
    return flight, captured


def test_taxi_s_turn_is_tailwheel_only_smooth_and_suppressed_on_water(monkeypatch):
    _flight_obj, tail_captured = _taxi_capture(monkeypatch, "PA18")
    assert tail_captured, "taxi did not steer"
    offsets = [((h - 90.0 + 540.0) % 360.0) - 180.0 for h in tail_captured]
    assert max(abs(o) for o in offsets) > 0.1
    assert max(abs(o) for o in offsets) <= tailwheel.S_TURN_DEG + 0.01
    # Continuous from the first tick: no jumping into a 9-degree weave.
    assert abs(offsets[0]) < 0.6
    assert max(abs(b - a) for a, b in zip(offsets, offsets[1:], strict=False)) < 1.5

    _flight_obj, trike_captured = _taxi_capture(monkeypatch, "C172")
    offsets = [((h - 90.0 + 540.0) % 360.0) - 180.0 for h in trike_captured]
    assert all(abs(o) < 1e-6 for o in offsets)

    _flight_obj, water_captured = _taxi_capture(
        monkeypatch, "PA18", surface_type=2)
    offsets = [((h - 90.0 + 540.0) % 360.0) - 180.0 for h in water_captured]
    assert all(abs(o) < 1e-6 for o in offsets)
