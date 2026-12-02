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

    pl._last_tick = 0.0
    pl.tick(state)
    assert pl.state.stage == "start"

    # Advance past start -> hover -> transition_outbound
    pl._last_tick = 0.0
    pl.tick(state)
    assert pl.state.stage == "hover"
    owner.director.thrust_vector.assert_called()

    # Climb above 35 ft AGL -> transition_outbound
    state.on_ground = False
    state.altitude_agl_ft = 40.0
    pl._last_tick = 0.0
    pl.tick(state)
    assert pl.state.stage == "transition_outbound"

    # Handoff centers controls and releases simulator overrides cleanly
    pl.handoff()
    owner.director.center_controls.assert_called()
    owner.sim.release_overrides.assert_called_once()


def test_powered_lift_midair_engage_tiltrotor():
    state = AircraftState(
        connected=True,
        type_code="V22",
        title="Bell Boeing V-22 Osprey",
        is_vtol=True,
        thrust_vector_ratio=1.0,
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
