"""The rotorcraft envelope follows the loaded model, not only the type table."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc.autonomous import AutonomousState
from meridianatc.atc.autonomous_heli import RotorcraftFlight


def _owner(state, ceiling=None):
    return SimpleNamespace(
        config=SimpleNamespace(immersion=SimpleNamespace(autonomous_pid=False)),
        session=SimpleNamespace(), sim=None,
        get_state=lambda: state, crew=Mock(), on_event=Mock(),
        state=AutonomousState(), _send_event=Mock(return_value=True),
        _emit=Mock(), _transition=Mock(), _use_pids=False,
        _model_ceiling=(lambda s: ceiling) if ceiling is not None else None)


def _session(cruise_ft=12000.0):
    return SimpleNamespace(
        aircraft=SimpleNamespace(type_code="R22"),
        destination=SimpleNamespace(lat=45.0, lon=5.0, elev_ft=500.0,
                                    ident="LFXX"),
        cruise_altitude_ft=cruise_ft)


def test_model_redline_narrows_the_rotorcraft_never_exceed_speed():
    state = SimpleNamespace(service_ceiling_ft=14000.0,
                            design_cruise_alt_ft=0.0,
                            barber_pole_kt=102.0, design_vc_kt=0.0)
    heli = RotorcraftFlight(_owner(state))
    heli.begin(_session())
    assert heli._profile.max_ias_kt == pytest.approx(102.0)


def test_shared_physiological_ceiling_caps_the_rotorcraft_cruise():
    state = SimpleNamespace(service_ceiling_ft=19000.0,
                            design_cruise_alt_ft=0.0,
                            barber_pole_kt=0.0, design_vc_kt=0.0)
    heli = RotorcraftFlight(_owner(state, ceiling=10000.0))
    heli.begin(_session(15000.0))
    assert heli.state.cruise_alt_ft == pytest.approx(10000.0)


def test_rotorcraft_flies_an_approved_weather_deviation_on_pedals():
    import time

    state = SimpleNamespace(service_ceiling_ft=14000.0,
                            design_cruise_alt_ft=0.0,
                            barber_pole_kt=0.0, design_vc_kt=0.0,
                            on_ground=False, heading_true=0.0,
                            track_true=0.0, has_position=False)
    owner = _owner(state)
    session = _session()
    owner.session = session
    heli = RotorcraftFlight(owner)
    heli.session = session
    heli.state.stage = "cruise"
    session.assigned_heading = None
    session.weather_deviation_at = time.monotonic()
    session.weather_deviation_side = "left"
    session.weather_deviation_degrees = 30
    session.weather_deviation_course = 0.0

    assert heli._weather_deviation_track(state) == pytest.approx(330.0)
    heli._weather_track = heli._weather_deviation_track(state)
    assert heli._desired_track(state) == pytest.approx(330.0)


def test_rotorcraft_weather_reclearance_scan_uses_the_package_weather_module():
    """A level-too-many relative import inside the broad weather fallback
    must not silently disable the tightening scan."""
    import time

    state = SimpleNamespace(service_ceiling_ft=14000.0,
                            design_cruise_alt_ft=0.0,
                            barber_pole_kt=0.0, design_vc_kt=0.0,
                            on_ground=False, heading_true=100.0,
                            track_true=100.0, has_position=True,
                            latitude=45.0, longitude=5.0,
                            altitude_ft=3000.0)
    owner = _owner(state)
    session = _session()
    owner.session = session
    owner._weather_reactions = True
    owner._weather_rejoin_clear = lambda s, flight: (False, False)
    owner._weather_route_scan_course = lambda s, flight: (90.0, 20.0)
    owner._enroute_weather_cells = lambda s: []
    owner._fo_say = lambda kind: False
    heli = RotorcraftFlight(owner)
    heli.session = session
    heli.state.stage = "cruise"
    session.assigned_heading = None
    session.weather_deviation_at = time.monotonic() - 61.0
    session.weather_deviation_side = "left"
    session.weather_deviation_degrees = 40
    session.weather_deviation_course = 100.0

    assert heli._weather_deviation_track(state) == pytest.approx(80.0)
