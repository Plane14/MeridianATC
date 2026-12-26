"""Tests for AutonomousFlight PoweredLiftFlight controller and Electric/VTOL workflow."""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock

from meridianatc.atc.autonomous import AutonomousPhase, AutonomousState
from meridianatc.atc.autonomous.powered_lift import PoweredLiftFlight
from meridianatc.sim.state import AircraftState


def _make_owner(state: AircraftState, icao: str = "ALIA", title: str = "BETA ALIA-250"):
    director = Mock()
    sim = Mock()
    sim.connected = True
    sim.release_overrides = Mock(return_value=True)
    crew = SimpleNamespace(checklists=Mock(waiting=False, done=set()))
    session = SimpleNamespace(
        aircraft=SimpleNamespace(type_code=icao, title=title),
        destination=SimpleNamespace(lat=44.5, lon=-73.1, elev_ft=330.0, ident="KBTV"),
        cruise_altitude_ft=4500.0,
        assigned_altitude_ft=None,
        assigned_heading=None,
        assigned_speed_kt=None,
        phase=SimpleNamespace(value="preflight"),
        ifr=False,
        cleared_takeoff=False,
        cleared_landing=False,
        current_station=None,
        pending=None,
    )
    owner = SimpleNamespace(
        config=SimpleNamespace(immersion=SimpleNamespace(autonomous_flight=True)),
        session=session,
        sim=sim,
        get_state=lambda: state,
        crew=crew,
        director=director,
        on_event=Mock(),
        state=AutonomousState(),
        _chained=False,
        _checklist_active="",
        _checklist_active_since=0.0,
        _checklist_seen_running=False,
        _emit=Mock(),
        _transition=lambda p: setattr(owner.state, "phase", p),
        _magnetic=lambda h, s: h,
        _send_event=Mock(return_value=True),
        _set_error=Mock(),
    )
    return owner


def test_powered_lift_electric_lifecycle_and_handoff():
    state = AircraftState(
        connected=True,
        type_code="ALIA",
        title="BETA ALIA-250",
        is_electric=True,
        is_vtol=True,
        battery_master=True,
        main_bus_volts=400.0,
        on_ground=True,
        altitude_ft=330.0,
        altitude_agl_ft=0.0,
        latitude=44.4,
        longitude=-73.1,
        engines_running=True,
    )
    owner = _make_owner(state, "ALIA", "BETA ALIA-250")
    pl = PoweredLiftFlight(owner)
    pl.begin(owner.session)
    assert pl.state.stage == "preflight"
    assert pl.state.is_electric is True
    assert pl.state.vtol_kind == "lift_cruise"

    # Preflight -> clearance -> start -> hover (holding for takeoff release).
    pl._last_tick = 0.0
    pl.tick(state)
    assert pl.state.stage == "clearance"

    pl._last_tick = 0.0
    pl.tick(state)
    assert pl.state.stage == "start"

    pl._last_tick = 0.0
    pl.tick(state)
    assert pl.state.stage == "hover"
    owner.director.thrust_vector.assert_called()

    # Without clearance, stays on ground at zero thrust.
    owner.director.throttle.reset_mock()
    owner.director.collective.reset_mock()
    pl._last_tick = 0.0
    pl.tick(state)
    assert pl.state.stage == "hover"
    owner.director.throttle.assert_called_with(0.0)
    owner.director.collective.assert_not_called()

    # Grant takeoff clearance, lift above 35 ft AGL -> transition_outbound.
    owner.session.cleared_takeoff = True
    state.on_ground = False
    state.altitude_agl_ft = 40.0
    pl._last_tick = 0.0
    pl.tick(state)
    assert pl.state.stage == "transition_outbound"
    # Lift+cruise eVTOL modulates throttle only (no dual collective write).
    owner.director.collective.assert_not_called()

    # Handoff centers controls and releases simulator overrides cleanly.
    pl.handoff()
    owner.director.center_controls.assert_called()
    owner.sim.release_overrides.assert_called_once()


def test_powered_lift_stovl_rolling_takeoff_and_corridor():
    state = AircraftState(
        connected=True,
        type_code="F35",
        title="F-35B Lightning II",
        is_vtol=True,
        thrust_vector_ratio=1.0,
        on_ground=True,
        altitude_ft=100.0,
        altitude_agl_ft=0.0,
        indicated_airspeed_kt=0.0,
        engines_running=True,
    )
    owner = _make_owner(state, "F35", "F-35B Lightning II")
    owner.session.cleared_takeoff = True
    pl = PoweredLiftFlight(owner)
    pl.begin(owner.session)
    assert pl.state.vtol_kind == "stovl"
    pl._goto("start")
    pl._last_tick = 0.0
    pl.tick(state)
    assert pl.state.stage == "rolling_takeoff"
    pl._last_tick = 0.0
    pl.tick(state)
    # STOVL uses throttle only, never collective.
    owner.director.collective.assert_not_called()
    # Outbound conversion corridor keeps vector above wingborne while slow.
    assert pl._corridor_clamp(0.0, ias_kt=30.0, agl_ft=50.0) > 0.0
    # Inbound conversion corridor refuses full hover tilt while fast in wingborne flight.
    pl.state.vector_ratio = 0.0
    assert pl._corridor_clamp(1.0, ias_kt=200.0, agl_ft=500.0) < 1.0


def test_powered_lift_midair_engage_tiltrotor():
    state = AircraftState(
        connected=True,
        type_code="V22",
        title="Bell Boeing V-22 Osprey",
        is_vtol=True,
        thrust_vector_ratio=0.0,
        on_ground=False,
        altitude_ft=5000.0,
        altitude_agl_ft=4500.0,
        indicated_airspeed_kt=210.0,
        latitude=44.4,
        longitude=-73.1,
        engines_running=True,
    )
    owner = _make_owner(state, "V22", "Bell Boeing V-22 Osprey")
    owner.session.cruise_altitude_ft = 5000.0
    pl = PoweredLiftFlight(owner)
    pl.begin(owner.session)
    assert pl.state.vtol_kind == "tiltrotor"
    assert pl.state.stage == "cruise"
    assert owner.state.phase == AutonomousPhase.CRUISE


def test_powered_lift_wingborne_climb_arms_and_respects_capture():
    state = AircraftState(
        connected=True, type_code="V22", title="Bell Boeing V-22 Osprey",
        is_vtol=True, on_ground=False, altitude_ft=4300.0,
        vertical_speed_fpm=800.0, heading_magnetic=90.0)
    owner = _make_owner(state, "V22", "Bell Boeing V-22 Osprey")
    status = {"control:altitude_hold_status": 1.0}
    owner.sim.value = lambda key: status.get(key)
    pl = PoweredLiftFlight(owner)
    pl.session = owner.session
    pl._set_vector = lambda *args, **kwargs: 0.0

    pl._engage_wingborne_ap(state, 5000.0, 180.0, 800.0)

    owner.director.altitude_arm.assert_called_with()
    owner.director.vs_hold.assert_called_with(True)

    status["control:altitude_hold_status"] = 2.0
    state.altitude_ft = 4995.0
    state.vertical_speed_fpm = 10.0
    owner.director.reset_mock()
    pl._engage_wingborne_ap(state, 5000.0, 180.0, 0.0)

    names = [call[0] for call in owner.director.method_calls]
    assert names.index("vs_hold") < names.index("alt_hold")
    owner.director.vs_hold.assert_called_with(False)
    owner.director.alt_hold.assert_called_with(True)
    owner.director.vertical_speed.assert_not_called()
