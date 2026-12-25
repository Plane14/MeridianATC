"""Regression tests for rotorcraft/aircraft classification, fuel and
powered-lift conversion/shutdown behaviour."""

from __future__ import annotations

import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc import aircraft_catalog
from meridianatc.atc import aircraft_class as ac
from meridianatc.atc.autonomous import AutonomousState
from meridianatc.atc.autonomous.fuel import FuelMixin
from meridianatc.atc.autonomous.powered_lift import PoweredLiftFlight
from meridianatc.atc.powerplant import limits_for
from meridianatc.integrations.aimodels import (
    Catalogue,
    is_helicopter_type,
    type_of_title,
)
from meridianatc.sim.source import type_from_title
from meridianatc.sim.state import AircraftState


def _grass(length_ft=2000):
    return SimpleNamespace(length_ft=length_ft, surface="GRS", is_hard=False)


# -- 1. Piper Archer must not be powered lift -------------------------------


def test_piper_archer_is_piston_single_not_powered_lift():
    assert ac.powered_lift_type("P28A", "Piper Archer III") is False
    found = ac.classify("P28A", title="Piper Archer III")
    assert found.name == ac.PISTON_SINGLE
    prof = aircraft_catalog.profile_for("P28A", "Piper Archer III")
    assert prof.flight_mode == "fixed_wing"
    assert prof.aircraft_class == ac.PISTON_SINGLE


def test_real_powered_lift_titles_and_types_still_work():
    assert ac.powered_lift_type("", "Archer Midnight") is True
    assert ac.classify(title="Archer Midnight").name == ac.POWERED_LIFT
    assert ac.classify("A250", title="Archer A250").name == ac.POWERED_LIFT
    assert ac.classify("ALIA", title="BETA ALIA-250").name == ac.POWERED_LIFT
    assert ac.classify("V22", title="Bell Boeing V-22 Osprey").name == ac.POWERED_LIFT
    assert ac.classify("F35", title="F-35B Lightning II").name == ac.POWERED_LIFT
    # A known fixed-wing designator outranks a loose title word.
    assert ac.powered_lift_type("P28A", "Piper Osprey") is False


# -- 2. Rotorcraft titles, SR22 false positive, Cabri aliases ---------------


def test_cirrus_sr22_is_not_a_helicopter_in_the_catalogue():
    title = "Asobo PassiveAircraft Cirrus SR22"
    assert type_of_title(title) == "SR22"
    cat = Catalogue.from_pairs([
        (title, ""),
        ("Bell 407 Helicopter", ""),
        ("Guimbal Cabri G2", ""),
    ])
    info = cat.info(title)
    assert info is not None
    assert info.type_code == "SR22"
    assert info.heli is False
    helis = cat.heli_titles()
    assert title not in helis
    assert "Bell 407 Helicopter" in helis


def test_cabri_g2_alias_profile_and_limits():
    assert ac.canonical_type("G2CA") == "CBRI"
    assert ac.canonical_type("CBRI") == "CBRI"
    assert is_helicopter_type("G2CA")
    assert is_helicopter_type("CBRI")
    assert type_of_title("Guimbal Cabri G2") == "CBRI"
    assert type_from_title("Guimbal Cabri G2") == "CBRI"
    assert type_from_title("G2CA") == "CBRI"

    cat = Catalogue.from_pairs([("Guimbal Cabri G2", "")])
    assert cat.has_type("CBRI")
    assert cat.has_type("G2CA")
    assert cat.titles_for("G2CA") == ["Guimbal Cabri G2"]
    assert cat.titles_for("CBRI") == ["Guimbal Cabri G2"]

    assert ac.classify("G2CA").name == ac.HELICOPTER
    assert ac.classify("CBRI").name == ac.HELICOPTER
    assert ac.classify(title="Guimbal Cabri G2").name == ac.HELICOPTER
    # Even an answered piston engine must not turn a Cabri into a fixed wing.
    assert ac.classify("", engine_type=ac.SIM_PISTON, engines=1,
                       title="Guimbal Cabri G2").name == ac.HELICOPTER

    prof = aircraft_catalog.profile_for("G2CA", "Guimbal Cabri G2")
    assert prof.flight_mode == "rotorcraft"
    assert prof.aircraft_class == ac.HELICOPTER
    assert prof.propulsion == "piston"
    assert prof.gear_kind == "skid"

    cabri_limits = limits_for(ac.canonical_type("G2CA"), ac.HELICOPTER)
    assert cabri_limits == limits_for("CBRI", ac.HELICOPTER)
    assert "Cabri" in cabri_limits.source


# -- 3. Powered-lift conversion corridor ------------------------------------


def _pl_owner(state, icao="ALIA", title="BETA ALIA-250"):
    director = Mock()
    sim = Mock()
    sim.connected = True
    sim.release_overrides = Mock(return_value=True)
    crew = SimpleNamespace(checklists=Mock(waiting=False, done=set()))
    session = SimpleNamespace(
        aircraft=SimpleNamespace(type_code=icao, title=title),
        destination=SimpleNamespace(lat=44.5, lon=-73.1, elev_ft=330.0,
                                    ident="KBTV"),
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


def test_powered_lift_corridor_allows_partial_conversion_and_progresses():
    state = AircraftState(
        connected=True, type_code="ALIA", title="BETA ALIA-250",
        is_electric=True, is_vtol=True, on_ground=False,
        altitude_ft=500.0, altitude_agl_ft=80.0,
        indicated_airspeed_kt=20.0, engines_running=True,
    )
    owner = _pl_owner(state)
    pl = PoweredLiftFlight(owner)
    pl.begin(owner.session)
    pl._envelope = None
    pl.state.vector_ratio = 1.0
    pl.state.vtol_kind = "lift_cruise"
    pl.state.transition_kt = 95.0

    low = pl._corridor_clamp(0.0, ias_kt=20.0, agl_ft=80.0)
    mid = pl._corridor_clamp(0.0, ias_kt=50.0, agl_ft=80.0)
    fast = pl._corridor_clamp(0.0, ias_kt=95.0, agl_ft=80.0)
    assert 0.0 < low < 1.0
    assert 0.0 <= mid < low
    assert fast == pytest.approx(0.0)

    # The transition controller actually commands a partial vector tilt
    # and keeps thrust on, so airspeed can build out of the hover.
    pl.state.vector_ratio = 1.0
    pl._vector_at = 0.0
    state.indicated_airspeed_kt = 20.0
    pl._transition_outbound(state)
    assert 0.0 < pl.state.vector_ratio < 1.0
    assert pl.state.vector_ratio == pytest.approx(0.9625)
    assert owner.director.thrust_vector.call_args.args[0] == pytest.approx(
        pl.state.vector_ratio)
    assert owner.director.throttle.call_args.args[0] > 0.9

    # As speed increases the corridor lowers the allowed tilt further.
    pl.state.vector_ratio = 0.6
    pl._vector_at = time.monotonic() - 2.0
    state.indicated_airspeed_kt = 60.0
    pl._transition_outbound(state)
    assert pl.state.vector_ratio < 0.6

    # Inbound corridor still refuses full hover tilt at wingborne speed.
    pl.state.vector_ratio = 0.0
    assert pl._corridor_clamp(1.0, ias_kt=200.0, agl_ft=500.0) < 1.0


# -- 4. Powered-lift start and shutdown engine handling ---------------------


def test_powered_lift_start_waits_for_the_twin_second_engine():
    state = AircraftState(
        connected=True, type_code="V22", title="Bell Boeing V-22 Osprey",
        is_vtol=True, on_ground=True, engines_running=True,
        engine_count=2, eng2_combustion=False,
    )
    owner = _pl_owner(state, "V22", "Bell Boeing V-22 Osprey")
    pl = PoweredLiftFlight(owner)
    pl.state.stage = "start"
    pl.state.stage_entered_at = time.monotonic()
    pl.state.is_electric = False
    pl.state.vtol_kind = "tiltrotor"

    pl._start(state)
    assert pl.state.stage == "start"
    assert pl.state.start_sent is True

    state.eng2_combustion = True
    pl._start(state)
    assert pl.state.stage == "hover"


def test_powered_lift_shutdown_holds_electrics_while_turbine_runs():
    state = AircraftState(
        connected=True, type_code="V22", title="Bell Boeing V-22 Osprey",
        is_vtol=True, on_ground=True, engines_running=True,
        engine_count=2, eng2_combustion=True,
    )
    owner = _pl_owner(state, "V22", "Bell Boeing V-22 Osprey")
    owner._checklists_settled = lambda: True
    pl = PoweredLiftFlight(owner)
    pl.state.stage = "shutdown"
    pl.state.stage_entered_at = time.monotonic()
    pl.state.is_electric = False

    pl._shutdown(state)
    assert owner._send_event.called
    assert owner.director.avionics.called is False
    assert owner.director.battery.called is False
    assert pl.state.stage == "shutdown"

    # Well past the old 5 s timeout the turbine is still running: hold,
    # keep electrics alive, and report it once.
    pl.state.shutdown_at -= 10.0
    pl._shutdown(state)
    assert pl.state.stage == "shutdown"
    assert owner.director.avionics.called is False
    assert owner.director.battery.called is False
    assert any(call.kwargs.get("key") == "autonomous.powered_lift.shutdown"
               for call in owner._emit.call_args_list)

    # Engine one out but engine two still lit is still not 'engines out'.
    state.engines_running = False
    state.eng2_combustion = True
    pl._shutdown(state)
    assert pl.state.stage == "shutdown"
    assert owner.director.avionics.called is False

    # Both out and checklist settled: now secure electrics and finish.
    state.eng2_combustion = False
    pl._shutdown(state)
    owner.director.avionics.assert_called_with(False)
    owner.director.battery.assert_called_with(False)
    assert pl.state.stage == "done"


# -- 5. Rotorcraft fuel flow and fuel density -------------------------------


def _fuel_flight(code, title="", *, is_helicopter=False):
    flight = FuelMixin()
    flight.session = SimpleNamespace(
        aircraft=SimpleNamespace(type_code=code, title=title),
        ifr=True, destination=None, cruise_altitude_ft=3000.0,
    )
    flight.performance = SimpleNamespace(cruise_fuel_pph=0.0)
    flight._is_helicopter = is_helicopter
    flight._aircraft_class = ac.HELICOPTER if is_helicopter else ""
    flight._reserve_min = 30.0
    flight._emit = Mock()
    return flight


@pytest.mark.parametrize("code,title", [
    ("R22", "Robinson R22 Beta II"),
    ("R44", "Robinson R44 Raven II"),
    ("CBRI", "Guimbal Cabri G2"),
    ("G2CA", "Guimbal Cabri G2"),
])
def test_piston_helicopters_use_avgas_and_light_fuel_flows(code, title):
    flight = _fuel_flight(code, title, is_helicopter=True)
    state = AircraftState(type_code=code, title=title, engine_count=1,
                          engine_type=-1, on_ground=True,
                          est_fuel_flow_pph=0.0)
    assert flight._is_turbine(state) is False
    assert flight._lb_per_gal(state) == pytest.approx(6.0)
    flow = flight._fuel_flow_pph(state, estimate=True)
    assert 40.0 <= flow <= 100.0


@pytest.mark.parametrize("code", ["R66", "B407", "S76"])
def test_known_turbine_helicopters_use_jet_a_and_turbine_flows(code):
    flight = _fuel_flight(code, "Turbine helicopter", is_helicopter=True)
    state = AircraftState(type_code=code, title="Turbine helicopter",
                          engine_count=1, engine_type=-1, on_ground=True,
                          est_fuel_flow_pph=0.0)
    assert flight._is_turbine(state) is True
    assert flight._lb_per_gal(state) == pytest.approx(6.7)
    flow = flight._fuel_flow_pph(state, estimate=True)
    assert flow >= 100.0


def test_unknown_small_helicopter_defaults_to_piston_avgas():
    flight = _fuel_flight("ZZZZ", "Homebuilt Helicopter", is_helicopter=True)
    state = AircraftState(type_code="ZZZZ", title="Homebuilt Helicopter",
                          engine_count=1, engine_type=-1, on_ground=True,
                          est_fuel_flow_pph=0.0)
    assert flight._is_turbine(state) is False
    assert flight._lb_per_gal(state) == pytest.approx(6.0)
    assert 40.0 <= flight._fuel_flow_pph(state, estimate=True) <= 100.0


# -- 6. Light tailwheel runway minima ---------------------------------------


@pytest.mark.parametrize("code", ["C120", "C140", "C170", "C180", "C185",
                                  "C188", "AT8T", "PA18"])
def test_light_tailwheel_types_plan_from_short_strips(code):
    assert ac.min_runway_ft(code) <= 2000
    assert ac.runway_usable(_grass(2000), code) is True
    airport = SimpleNamespace(type="small_airport")
    assert ac.airport_usable(airport, [_grass(2000)], code) is True


def test_widebody_runway_defaults_remain_long():
    assert ac.min_runway_ft("A310") == 9000
    assert ac.min_runway_ft("A225") == 9000
    assert ac.min_runway_ft("B77W") == 9000


# -- 7. Unpublished rotor sensors are distinguishable ------------------------


def test_rotor_brake_and_clutch_are_tri_state():
    blank = AircraftState()
    assert blank.rotor_clutch_active is None
    assert blank.rotor_brake_active is None
    assert blank.rotor_brake_available is None
    answered = AircraftState(rotor_clutch_active=False,
                             rotor_brake_active=False,
                             rotor_brake_available=False)
    assert answered.rotor_clutch_active is False
    assert answered.rotor_brake_active is False
    assert answered.rotor_brake_available is False

    from meridianatc.sim.source import SimConnectSource
    source = SimConnectSource.__new__(SimConnectSource)
    source._values = {}
    source._aircraft_config = None
    unavailable = source._unavailable_fields(AircraftState())
    assert "rotor_clutch_active" in unavailable
    assert "rotor_brake_active" in unavailable
    assert "rotor_brake_available" in unavailable


# -- 8. Powered-lift shutdown/landing edge cases -----------------------------


def test_powered_lift_shutdown_holds_when_engine_state_is_unpublished():
    from meridianatc.atc.autonomous.powered_lift import (
        SHUTDOWN_SECURE_TIMEOUT_S,
    )
    state = AircraftState(
        connected=True, type_code="V22", title="Bell Boeing V-22 Osprey",
        is_vtol=True, on_ground=True, engine_count=2,
        unavailable=("rotor_rpm_pct",),
    )
    owner = _pl_owner(state, "V22", "Bell Boeing V-22 Osprey")
    owner._checklists_settled = lambda: True
    pl = PoweredLiftFlight(owner)
    pl.state.stage = "shutdown"
    pl.state.stage_entered_at = time.monotonic()
    pl.state.is_electric = False

    # No combustion flag and no rotor rpm: absence is not "engines out".
    pl._shutdown(state)
    assert pl.state.stage == "shutdown"
    assert owner.director.avionics.called is False
    pl.state.shutdown_at -= 10.0
    pl._shutdown(state)
    assert pl.state.stage == "shutdown"
    assert owner.director.avionics.called is False

    # Only the last-resort timeout lets a completely mute model finish.
    pl.state.shutdown_at -= SHUTDOWN_SECURE_TIMEOUT_S
    pl._shutdown(state)
    assert pl.state.stage == "done"
    owner.director.avionics.assert_called_with(False)


def test_powered_lift_shutdown_trusts_a_published_stationary_rotor():
    state = AircraftState(
        connected=True, type_code="V22", title="Bell Boeing V-22 Osprey",
        is_vtol=True, on_ground=True, engine_count=2,
        rotor_rpm_pct=0.0,
    )
    owner = _pl_owner(state, "V22", "Bell Boeing V-22 Osprey")
    owner._checklists_settled = lambda: True
    pl = PoweredLiftFlight(owner)
    pl.state.stage = "shutdown"
    pl.state.stage_entered_at = time.monotonic()
    pl.state.is_electric = False
    pl._shutdown(state)
    pl.state.shutdown_at -= 3.0
    pl._shutdown(state)
    assert pl.state.stage == "done"


def test_powered_lift_collective_landing_returns_throttle_to_idle():
    state = AircraftState(
        connected=True, type_code="V22", title="Bell Boeing V-22 Osprey",
        is_vtol=True, on_ground=True, num_main_rotors=2,
        collective_position=0.0,
    )
    owner = _pl_owner(state, "V22", "Bell Boeing V-22 Osprey")
    pl = PoweredLiftFlight(owner)
    pl.state.stage = "landing"
    pl.state.stage_entered_at = time.monotonic()
    pl.state.vtol_kind = "tiltrotor"
    pl.state.is_electric = False

    pl._landing(state)

    owner.director.throttle_idle.assert_called()
    assert pl.state.stage == "shutdown"
