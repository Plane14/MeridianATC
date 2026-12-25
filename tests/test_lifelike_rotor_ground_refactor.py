"""Regression tests for rotorcraft ground, taxi and hover-taxi handling.

Covers the unified liftoff gate, airborne control continuity, fast-servo
fencing, wheel brake release, shared taxi/ATC safety gates, low-speed
hover-taxi control and the IGE/OGE collective schedule.
"""
from __future__ import annotations

import math
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc import autonomous_heli as hm
from meridianatc.atc.aircraft_class import HELICOPTER
from meridianatc.atc.autonomous import AutonomousState
from meridianatc.atc.autonomous_heli import (
    COLLECTIVE_SET,
    CYCLIC_LAT_SET,
    CYCLIC_LONG_SET,
    DEFAULT_HELI_PROFILE,
    HOVER_AGL_FT,
    HOVER_TAXI_AGL_FT,
    PEDAL_SET,
    HeliState,
    RotorcraftFlight,
    heli_profile_for,
)
from meridianatc.atc.powerplant import limits_for


class _Director:
    def __init__(self):
        self.steering_calls = []
        self.brake_splits = []
        self.brake_calls = []
        self.chocks_removed = 0
        self.gpu_calls = []
        self.taxi_lights = []
        self.strobe_calls = []

    def steering(self, value):
        self.steering_calls.append(value)
        return True

    def brakes_split(self, left, right):
        self.brake_splits.append((left, right))
        return True

    def brakes(self, value):
        self.brake_calls.append(value)
        return True

    def remove_chocks(self):
        self.chocks_removed += 1
        return True

    def gpu(self, on):
        self.gpu_calls.append(on)
        return True

    def taxi_light(self, on):
        self.taxi_lights.append(on)
        return True

    def strobes(self, on):
        self.strobe_calls.append(on)
        return True


class _Owner:
    def __init__(self, session=None, sim=None, director=None, state=None):
        self.config = SimpleNamespace(
            immersion=SimpleNamespace(autonomous_pid=False),
            flight=SimpleNamespace(aircraft_type=""))
        self.session = session or _session()
        self.sim = sim
        self.director = director
        self.get_state = lambda: state
        self.crew = SimpleNamespace(checklists=None)
        self.on_event = Mock()
        self.state = AutonomousState()
        self.sent = []
        self._send_event = self._send
        self._emit = Mock()
        self._engines_out = self._engines_out
        self._use_pids = False
        self._envelope_protection = True
        self._set_error = Mock()
        self._declare_emergency = Mock()
        self._transition = Mock()
        self._checklist_ready = lambda _name: True
        self._surface_contacts = lambda: []

    def _send(self, name, value=0):
        self.sent.append((name, value))
        return True

    @staticmethod
    def _engines_out(state):
        flags = hm.combustion(state)
        count = int(getattr(state, "engine_count", 0) or 0)
        if count > 0:
            flags = flags[:count]
        published = [flag for flag in flags if flag is not None]
        return sum(1 for flag in published if not flag), len(published)


def _session(*, taxi_path=None, type_code="R22"):
    session = SimpleNamespace(
        aircraft=SimpleNamespace(type_code=type_code, title=""),
        destination=None, departure=None, phase=None,
        taxi_path=list(taxi_path or []),
        taxi_route=[], taxi_crossings=[], crossing_index=0,
        crossing_granted="", hold_short_of="", hold_position=False,
        cleared_takeoff=False, cleared_landing=False,
        pending=None, current_station=None, assigned_altitude_ft=None,
        assigned_heading=None, assigned_speed_kt=None, ifr=False,
        runway_crossing_ahead=lambda: False,
    )
    session.pending_crossing = lambda: (
        session.taxi_crossings[session.crossing_index]
        if 0 <= session.crossing_index < len(session.taxi_crossings)
        else "")
    return session


def _state(**kw):
    base = SimpleNamespace(
        connected=True, on_ground=True, altitude_agl_ft=0.0,
        altitude_ft=0.0, radio_altitude_ft=0.0, vertical_speed_fpm=0.0,
        indicated_airspeed_kt=0.0, ground_speed_kt=0.0,
        heading_true=90.0, track_true=90.0, pitch_deg=0.0,
        bank_deg=0.0, pitch_rate_degs=0.0, roll_rate_degs=0.0,
        yaw_rate_degs=0.0, latitude=45.0, longitude=5.0,
        has_position=True, engines_running=True, engine_count=1,
        engine_type=-1, rotor_rpm_pct=100.0, rotor_clutch_active=True,
        rotor_brake_available=False, rotor_brake_active=False,
        rotor_lateral_trim_pct=0.0, collective_position=5.0,
        eng_torque_pct=0.0, unavailable=(), source="simconnect",
        castoring_wheel=None, retractable_gear=None,
    )
    for key, value in kw.items():
        setattr(base, key, value)
    return base


def _heli(*, stage="taxi", type_code="R22", gear_kind="skid",
          state=None, session=None, sim=None, director=None):
    session = session or _session(type_code=type_code)
    owner = _Owner(session=session, sim=sim, director=director, state=state)
    heli = RotorcraftFlight(owner)
    heli.state = HeliState(
        stage=stage, stage_entered_at=time.monotonic(), coll_trim=30.0,
        ias_approach_kt=60.0)
    heli._profile = heli_profile_for(type_code)
    heli._limits = limits_for(type_code, HELICOPTER)
    heli._cat_profile = SimpleNamespace(
        gear_kind=gear_kind,
        retractable_gear=gear_kind == "wheeled_retract",
        castoring=False)
    heli._checklist = lambda *args, **kwargs: None
    if state is not None:
        heli._last_state = state
    return heli, owner


def _values(owner, name):
    return [value for event, value in owner.sent if event == name]


def _names(owner):
    return [event for event, _value in owner.sent]


# -- 1. unified liftoff gate ------------------------------------------------


def test_r22_85pct_without_clearance_stays_flat_on_deck():
    state = _state(
        type_code="R22", rotor_rpm_pct=85.0, collective_position=5.0,
        heading_true=90.0)
    path = [(45.0, 5.0), (45.0, 5.002)]
    heli, owner = _heli(stage="taxi", type_code="R22",
                        session=_session(taxi_path=path), state=state)
    heli.state.stage_entered_at = time.monotonic() - 20.0
    heli._rotor_green_since = time.monotonic() - 3.0

    heli._taxi_skid(state, path)

    assert heli.state.stage == "taxi"
    coll = _values(owner, COLLECTIVE_SET)
    assert coll and coll[-1] <= int(0.06 * 16384)
    assert heli._lift_coll <= 5.0
    assert not _values(owner, b"PARKING_BRAKE_SET")
    assert heli._liftoff_ready(state) is False


def test_cleared_green_r22_enters_the_liftoff_capture():
    state = _state(
        type_code="R22", rotor_rpm_pct=102.0, collective_position=5.0,
        heading_true=90.0)
    path = [(45.0, 5.0), (45.0, 5.002)]
    session = _session(taxi_path=path)
    session.cleared_takeoff = True
    heli, owner = _heli(stage="taxi", type_code="R22",
                        session=session, state=state)
    heli.state.stage_entered_at = time.monotonic() - 20.0
    heli._rotor_green_since = time.monotonic() - 2.0
    called = []
    heli._hold_hover = lambda st: called.append(st)

    heli._taxi_skid(state, path)

    assert called, "cleared green-band skid machine should enter liftoff"
    assert heli._liftoff_ready(state) is True
    assert b"PARKING_BRAKE_SET" in _names(owner)


# -- 2. airborne hover-control continuity -----------------------------------


def test_first_airborne_taxi_to_hover_tick_writes_all_controls():
    state = _state(
        on_ground=False, altitude_agl_ft=HOVER_AGL_FT,
        altitude_ft=HOVER_AGL_FT, ground_speed_kt=0.0,
        indicated_airspeed_kt=0.0, rotor_rpm_pct=102.0,
        collective_position=30.0, heading_true=90.0, track_true=90.0)
    heli, owner = _heli(stage="taxi", type_code="R22", state=state)
    heli.state.stage_entered_at = time.monotonic() - 2.0
    heli._weightoff_at = time.monotonic() - 2.0
    heli._liftoff_coll = 30.0
    heli._lift_coll = 30.0
    heli._lift_coll_at = time.monotonic() - 0.1
    heli._deck_hdg = 90.0
    heli._checklist_ready = lambda _name: False  # before-takeoff pending

    heli._taxi_skid(state, [])

    assert heli.state.stage == "hover"
    names = _names(owner)
    assert COLLECTIVE_SET in names
    assert CYCLIC_LONG_SET in names
    assert CYCLIC_LAT_SET in names
    assert PEDAL_SET in names


# -- 3. fast inner loop fences on mode changes -------------------------------


def _fast_sim():
    return SimpleNamespace(
        _values={
            "pitch_deg": 0.0, "bank_deg": 0.0,
            "pitch_rate_degs": 0.0, "roll_rate_degs": 0.0,
            "vertical_speed_fpm": 0.0, "yaw_rate_degs": 0.0,
        },
        _lock=None)


def test_goto_autorotate_fences_active_fast_loop_and_autorotate_writes_low():
    state = _state(
        on_ground=False, altitude_agl_ft=500.0, altitude_ft=500.0,
        indicated_airspeed_kt=65.0, ground_speed_kt=65.0,
        vertical_speed_fpm=-1000.0, engines_running=False,
        rotor_rpm_pct=95.0)
    heli, owner = _heli(stage="cruise", type_code="R22", state=state,
                        sim=_fast_sim())
    heli._fast_active = True
    heli._fast_until = time.monotonic() + 5.0
    heli._fast_coll = 85.0
    heli._fast_trim_long = 5000.0
    heli._fast_bias_lat = 1200.0
    heli._fast_pedal_base = 1500.0
    heli._fast_att_long = True
    heli._fast_att_lat = True

    heli._goto("autorotate")
    assert not heli._fast_active
    assert heli._fast_coll == 0.0
    assert heli._fast_trim_long == 0.0
    assert heli._fast_bias_lat == 0.0
    assert heli._fast_pedal_base == 0.0

    owner.sent.clear()
    heli._autorotate(state)
    auto_coll = _values(owner, COLLECTIVE_SET)
    assert auto_coll and auto_coll[-1] < int(0.25 * 16384)

    owner.sent.clear()
    heli._fast_tick_locked(heli._send_generation)
    assert not _values(owner, COLLECTIVE_SET)
    assert not _values(owner, CYCLIC_LONG_SET)


def test_touchdown_then_shutdown_fences_fast_loop_collective():
    state = _state(
        on_ground=True, ground_speed_kt=0.0, rotor_rpm_pct=100.0,
        collective_position=5.0)
    heli, owner = _heli(stage="landing", type_code="R22", state=state,
                        sim=_fast_sim())
    heli._fast_active = True
    heli._fast_until = time.monotonic() + 5.0
    heli._fast_coll = 80.0
    heli._fast_trim_long = 4500.0
    heli._fast_bias_lat = 1000.0
    heli._fast_pedal_base = 1200.0

    for _ in range(hm.TOUCHDOWN_SETTLE_TICKS):
        heli._landing(state)
    assert heli.state.stage == "shutdown"
    owner.sent.clear()
    heli._fast_tick_locked(heli._send_generation)
    assert not _values(owner, COLLECTIVE_SET)

    heli._shutdown(state)
    owner.sent.clear()
    heli._fast_tick_locked(heli._send_generation)
    assert not _values(owner, COLLECTIVE_SET)
    assert heli.state.stage == "shutdown"


# -- 4. wheeled brake cleanup ------------------------------------------------


def test_wheeled_brake_latch_releases_when_ready_and_on_hover():
    path = [(45.0, 5.0), (45.0, 5.003)]
    director = _Director()
    session = _session(taxi_path=path, type_code="S76")
    session.cleared_takeoff = True
    state = _state(
        type_code="S76", latitude=path[0][0], longitude=path[0][1],
        ground_speed_kt=2.0, rotor_rpm_pct=102.0,
        collective_position=5.0, heading_true=90.0, track_true=90.0)
    heli, owner = _heli(stage="taxi", type_code="S76",
                        gear_kind="wheeled_retract", state=state,
                        session=session, director=director)
    heli.state.stage_entered_at = time.monotonic() - 20.0
    heli._checklist_ready = lambda _name: False
    heli._taxi_wheeled(state, path)
    assert director.brake_splits[-1] == (1.0, 1.0)

    heli._checklist_ready = lambda _name: True
    heli._taxi_wheeled(state, path)
    assert director.brake_splits[-1] == (0.0, 0.0)
    assert (b"PARKING_BRAKE_SET", 0) in owner.sent

    heli._taxi_stop_and_hold(state)
    assert director.brake_splits[-1] == (1.0, 1.0)
    heli._goto("hover")
    assert director.brake_splits[-1] == (0.0, 0.0)
    heli._hover_control(state)
    assert director.brake_splits[-1] == (0.0, 0.0)


def test_xplane_castor_always_writes_zero_base_brakes():
    path = [(45.0, 5.0), (45.0, 5.003)]
    director = _Director()
    session = _session(taxi_path=path, type_code="S76")
    session.cleared_takeoff = True
    sim = SimpleNamespace(kind="xplane")
    state = _state(
        type_code="S76", latitude=path[0][0], longitude=path[0][1],
        ground_speed_kt=2.0, rotor_rpm_pct=102.0,
        collective_position=5.0, heading_true=90.0, track_true=90.0,
        castoring_wheel=True, source="xplane")
    heli, binding = _heli(stage="taxi", type_code="S76",
                          gear_kind="wheeled_fixed", state=state,
                          session=session, sim=sim, director=director)
    heli._limits = limits_for("S76", HELICOPTER)
    heli._checklist_ready = lambda _name: True
    binding._cleared_to_taxi = lambda: True

    heli._taxi_wheeled(state, path)

    assert director.brake_splits[-1] == (0.0, 0.0)
    assert director.steering_calls


# -- 5. shared taxi safety and route identity -------------------------------


def _wheeled_state(path, **kw):
    base = dict(
        type_code="S76", latitude=path[0][0], longitude=path[0][1],
        ground_speed_kt=2.0, rotor_rpm_pct=102.0,
        collective_position=5.0, heading_true=90.0, track_true=90.0)
    base.update(kw)
    return _state(**base)


def _ready_wheeled(*, session=None):
    path = [(45.0, 5.0), (45.0, 5.003)]
    director = _Director()
    session = session or _session(taxi_path=path, type_code="S76")
    session.cleared_takeoff = True
    state = _wheeled_state(path)
    heli, owner = _heli(stage="taxi", type_code="S76",
                        gear_kind="wheeled_retract", state=state,
                        session=session, director=director)
    heli.state.stage_entered_at = time.monotonic() - 20.0
    return heli, owner, state, director, path, session


def test_pending_readback_holds_wheeled_heli_on_brakes():
    heli, owner, state, director, path, session = _ready_wheeled()
    session.pending = SimpleNamespace(
        readback_required=True, read_back=False)

    heli._taxi_wheeled(state, path)

    assert (b"PARKING_BRAKE_SET", 0) not in owner.sent
    assert director.brake_splits[-1] == (1.0, 1.0)


def test_hold_position_stops_heli_and_does_not_release_parking_brake():
    heli, owner, state, director, path, session = _ready_wheeled()
    session.hold_position = True

    heli._taxi_wheeled(state, path)

    assert (b"PARKING_BRAKE_SET", 0) not in owner.sent
    assert director.brake_splits[-1] == (1.0, 1.0)


def test_ungranted_crossing_stops_heli_taxi():
    heli, owner, state, director, path, session = _ready_wheeled()
    session.taxi_crossings = ["09"]
    session.crossing_index = 0
    session.crossing_granted = ""

    heli._taxi_wheeled(state, path)

    assert (b"PARKING_BRAKE_SET", 0) not in owner.sent
    assert director.brake_splits[-1] == (1.0, 1.0)


def test_traffic_ahead_stops_heli_taxi():
    heli, owner, state, director, path, session = _ready_wheeled()
    contact = SimpleNamespace(
        on_ground=True, latitude=path[0][0], longitude=path[0][1] + 0.0004)
    owner._surface_contacts = lambda: [contact]

    heli._taxi_wheeled(state, path)

    assert (b"PARKING_BRAKE_SET", 0) not in owner.sent
    assert director.brake_splits[-1] == (1.0, 1.0)


def test_mid_taxi_route_replacement_resets_progress():
    old_path = [(45.0, 5.0), (45.0, 5.001), (45.0, 5.002)]
    session = _session(taxi_path=old_path, type_code="S76")
    session.cleared_takeoff = True
    state = _wheeled_state(old_path, latitude=45.0, longitude=5.0015)
    heli, owner = _heli(stage="taxi", type_code="S76",
                        gear_kind="wheeled_retract", state=state,
                        session=session, director=_Director())
    hdg1, remaining1, _cross = heli._taxi_guidance(state, list(old_path))
    assert hdg1 is not None
    assert heli._taxi_progress > 0

    new_path = [(45.0, 5.0015), (45.0, 5.0015), (45.0, 5.003)]
    session.taxi_path = new_path
    state.longitude = 5.0015
    hdg2, remaining2, _cross2 = heli._taxi_guidance(state, new_path)
    assert heli._taxi_progress == 0
    assert hdg2 == pytest.approx(90.0, abs=5.0)
    assert remaining2 > 0.0


def test_skid_taxi_releases_stand_equipment_and_lights():
    path = [(45.0, 5.0), (45.0, 5.002)]
    director = _Director()
    session = _session(taxi_path=path, type_code="R22")
    session.cleared_takeoff = True
    state = _state(
        type_code="R22", rotor_rpm_pct=102.0,
        latitude=path[0][0], longitude=path[0][1],
        heading_true=90.0, track_true=90.0)
    heli, owner = _heli(stage="taxi", type_code="R22",
                        gear_kind="skid", state=state,
                        session=session, director=director)
    owner.state.chocks_removed = False
    owner.state.gpu_connected = True
    heli.state.stage_entered_at = time.monotonic() - 20.0
    heli._rotor_green_since = time.monotonic() - 2.0
    heli._hold_hover = lambda st: None

    heli._taxi_skid(state, path)

    assert director.taxi_lights
    assert director.chocks_removed >= 1
    assert director.gpu_calls == [False]
    assert owner.state.chocks_removed is True
    assert owner.state.gpu_connected is False


# -- 6. hover taxi closed-loop tracking -------------------------------------


def _run_hover_taxi_loop(monkeypatch):
    """A small point-mass hover-taxi bench: controls -> attitude/motion."""
    clock = [1000.0]
    monkeypatch.setattr(hm.time, "monotonic", lambda: clock[0])
    start_lat, start_lon = 45.0, 5.0
    end_lon = 5.006
    path = [(start_lat, start_lon), (start_lat, end_lon)]
    session = _session(taxi_path=path, type_code="R22")
    session.cleared_takeoff = True
    owner_director = None
    state = _state(
        type_code="R22", on_ground=False, altitude_agl_ft=HOVER_TAXI_AGL_FT,
        altitude_ft=HOVER_TAXI_AGL_FT, rotor_rpm_pct=102.0,
        collective_position=30.0, latitude=start_lat,
        longitude=start_lon, has_position=True, heading_true=90.0,
        track_true=90.0, ground_speed_kt=8.0,
        indicated_airspeed_kt=8.0)
    heli, owner = _heli(stage="taxi", type_code="R22",
                        gear_kind="skid", state=state,
                        session=session, director=owner_director)
    heli.state.stage_entered_at = clock[0] - 20.0
    heli._weightoff_at = clock[0] - 2.0
    heli._liftoff_coll = 30.0
    heli._lift_coll = 30.0
    heli._lift_coll_at = clock[0]
    heli._deck_hdg = 90.0

    lat, lon = start_lat, start_lon
    hdg = 90.0
    v_right = 0.0
    bank = 0.0
    yaw_rate = 0.0
    # Start 15 m left (north) of the easterly path with a crosswind from
    # the north pushing the aircraft south (right) at 1.5 m/s.
    lat += 15.0 / 111320.0
    wind_north, wind_east = -1.5, 0.0
    dt = 0.2
    m_per_deg_lat = 111320.0
    m_per_deg_lon = 111320.0 * math.cos(math.radians(start_lat))
    history = []
    for _ in range(180):
        owner.sent.clear()
        state.latitude, state.longitude = lat, lon
        state.heading_true = hdg % 360.0
        state.bank_deg = bank
        state.yaw_rate_degs = yaw_rate
        heli._taxi_skid(state, path)
        long_axis = (_values(owner, CYCLIC_LONG_SET) or [0])[-1]
        lat_axis = (_values(owner, CYCLIC_LAT_SET) or [0])[-1]
        pedal = (_values(owner, PEDAL_SET) or [0])[-1]
        # Simplified hover-taxi dynamics.
        v_right += (lat_axis / 6000.0 * 6.0 - 0.5 * v_right) * dt
        bank += ((lat_axis / 4500.0 * 15.0 - bank) * 2.0) * dt
        bank = max(-20.0, min(20.0, bank))
        yaw_rate += ((pedal / 5000.0 * 20.0 - yaw_rate) * 2.0) * dt
        hdg = (hdg + yaw_rate * dt) % 360.0
        u = 8.0 * 0.514444
        hrad = math.radians(hdg)
        north = u * math.cos(hrad) - v_right * math.sin(hrad) + wind_north
        east = u * math.sin(hrad) + v_right * math.cos(hrad) + wind_east
        lat += north * dt / m_per_deg_lat
        lon += east * dt / m_per_deg_lon
        gs = math.hypot(north, east) / 0.514444
        state.ground_speed_kt = gs
        state.track_true = math.degrees(math.atan2(east, north)) % 360.0
        state.indicated_airspeed_kt = u / 0.514444
        history.append((lat, lon, lat_axis, pedal, bank, yaw_rate,
                        heli._hover_taxi_cross_track_m))
        clock[0] += dt
    return history, heli


def test_hover_taxi_closed_loop_tracks_path_with_bounded_attitude_and_yaw(
        monkeypatch):
    history, heli = _run_hover_taxi_loop(monkeypatch)
    initial_off = abs(history[0][6])
    final_off = abs(history[-1][6])
    assert final_off < min(initial_off, 8.0) or final_off < 5.0
    lat_axes = [abs(row[2]) for row in history]
    pedals = [abs(row[3]) for row in history]
    banks = [abs(row[4]) for row in history]
    assert max(lat_axes) <= hm.CYCLIC_MAX
    assert max(pedals) <= hm.PEDAL_MAX
    assert max(banks) <= 20.0
    # The cross-track correction is not a fixed open-loop stick: it varies
    # as the aircraft rejoins the line.
    assert len(set(round(v) for v in lat_axes)) > 3


# -- 7. hover profile continuity and IGE/OGE trim ---------------------------


def test_hover_taxi_and_check_hover_share_one_profile_height():
    assert HOVER_TAXI_AGL_FT == pytest.approx(HOVER_AGL_FT)


def test_hover_hold_and_hover_taxi_stop_command_same_height():
    state = _state(
        on_ground=False, altitude_agl_ft=HOVER_AGL_FT,
        altitude_ft=HOVER_AGL_FT, rotor_rpm_pct=102.0)
    heli, _owner = _heli(stage="hover", type_code="R22", state=state)
    heli._weightoff_at = time.monotonic() - 20.0
    heli._capture_done = True
    heli._fly = Mock()
    heli._hold_hover(state)
    assert heli._fly.call_args.kwargs["agl_target"] == pytest.approx(
        HOVER_AGL_FT)

    heli._fly.reset_mock()
    heli._taxi_stop_and_hold(state, hover=True)
    assert heli._fly.call_args.kwargs["agl_target"] == pytest.approx(
        HOVER_TAXI_AGL_FT)


def test_departure_collective_trim_rises_out_of_ground_effect():
    heli, owner = _heli(stage="departure", type_code="R22",
                        state=_state(on_ground=False))
    heli.state.coll_trim = 30.0
    heli._profile = heli_profile_for("R22")

    low = heli._collective_trim_for_height(None, 2.0, 0.0)
    hover = heli._collective_trim_for_height(None, HOVER_AGL_FT, 0.0)
    oge = heli._collective_trim_for_height(None, 60.0, 0.0)
    fast_oge = heli._collective_trim_for_height(None, 60.0, 35.0)
    assert low == pytest.approx(hover, abs=0.05)
    assert oge > hover + 1.0
    assert fast_oge >= hover
    assert fast_oge < oge

    # The slow loop's departure demand itself uses the scheduled trim.
    state_low = _state(on_ground=False, altitude_agl_ft=10.0,
                       altitude_ft=10.0, vertical_speed_fpm=0.0,
                       indicated_airspeed_kt=0.0, ground_speed_kt=0.0,
                       rotor_rpm_pct=102.0)
    state_high = _state(on_ground=False, altitude_agl_ft=60.0,
                        altitude_ft=60.0, vertical_speed_fpm=0.0,
                        indicated_airspeed_kt=0.0, ground_speed_kt=0.0,
                        rotor_rpm_pct=102.0)
    heli._last_state = state_low
    heli._fly(state_low, agl_target=10.0, ias_target=0.0, vs_target=0.0,
              throttle=hm.THROTTLE_CLIMB)
    coll_low = heli._collective_last_pct
    heli._last_state = state_high
    heli._fly(state_high, agl_target=60.0, ias_target=0.0, vs_target=0.0,
              throttle=hm.THROTTLE_CLIMB)
    coll_high = heli._collective_last_pct
    assert coll_high > coll_low
