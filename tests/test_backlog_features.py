"""Regression tests covering taxi routing, water ops, specialty laws, tuning, and add-ons."""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock

from meridianatc.atc import (
    aircraft_catalog,
    aircraft_class,
    control_gains,
    perftable,
    powerplant,
    vspeeds,
)
from meridianatc.atc.autonomous import AutonomousPhase, AutonomousState
from meridianatc.atc.autonomous.envelope import EnvelopeMixin
from meridianatc.atc.autonomous.phases_ground import PhasesGroundMixin
from meridianatc.atc.autonomous.specialty import (
    AirshipFlight,
    GliderFlight,
    GyroplaneFlight,
)
from meridianatc.atc.ground import GroundLayout
from meridianatc.atc.taxi import (
    RunwayLine,
    _arrival_exits,
    _vacate_leg,
    crossings,
    spoken_route,
)
from meridianatc.sim.adapters.airbus import AirbusAdapter
from meridianatc.sim.adapters.boeing import BoeingAdapter
from meridianatc.sim.capabilities import autofly_limit
from meridianatc.sim.source import type_from_title
from meridianatc.sim.state import AircraftState


def test_dijkstra_turn_penalty_prefers_straight_route():
    layout = GroundLayout("TEST", 0.0, 0.0, [], [], [], [])
    layout.xy = {
        ("p", 0): (0.0, 0.0),
        ("p", 1): (100.0, 0.0),
        ("p", 2): (200.0, 0.0),
        ("p", 3): (100.0, 10.0),
        ("p", 4): (200.0, 10.0),
    }
    layout.edges = {
        ("p", 0): [(("p", 1), 100.0, False, "A")],
        ("p", 1): [(("p", 2), 100.0, False, "A"), (("p", 3), 90.0, False, "B")],
        ("p", 2): [(("p", 4), 10.0, False, "A")],
        ("p", 3): [(("p", 4), 15.0, False, "B")],
        ("p", 4): [],
    }
    # 0->1->2->4 has length 210 (1 turn); 0->1->3->4 has length 205 (2 sharp turns = +16 > +5).
    path = layout.route(("p", 0), ("p", 4))
    assert path == [("p", 0), ("p", 1), ("p", 2), ("p", 4)]


def test_crossings_reports_multiple_passes_over_same_runway():
    line = RunwayLine(ends=("09", "27"), a=(0.0, 0.0), b=(1000.0, 0.0), half_width_m=22.5)
    pts = [
        (200.0, -80.0),
        (200.0, 0.0),
        (200.0, 80.0),
        (500.0, 80.0),
        (500.0, 0.0),
        (500.0, -80.0),
    ]
    assert crossings(pts, [line]) == ["09", "09"]


def test_spoken_route_keeps_revisited_taxiway_and_hold_point():
    layout = GroundLayout("TEST", 0.0, 0.0, [], [], [], [])
    layout.edges = {
        0: [(1, 100.0, False, "A1")],
        1: [(2, 100.0, False, "B1")],
        2: [(3, 100.0, False, "A3")],
    }
    assert [name for name, _ in spoken_route(layout, [0, 1, 2, 3], inbound=False)] == ["A", "B", "A3"]


def test_arrival_exits_ranked_and_vacate_leg_uses_exit_xy():
    layout = GroundLayout("TEST", 0.0, 0.0, [], [], [], [])
    line = RunwayLine(ends=("09", "27"), a=(0.0, 0.0), b=(1000.0, 0.0), half_width_m=22.5)
    layout.xy = {
        ("r", 0): (200.0, 0.0),
        ("r", 1): (500.0, 0.0),
        ("r", 2): (800.0, 0.0),
        ("t", 0): (200.0, 50.0),
        ("t", 1): (650.0, 120.0),
        ("t", 2): (800.0, 50.0),
    }
    layout.runway_nodes = {("r", 0), ("r", 1), ("r", 2)}
    layout.edges = {
        ("r", 0): [(("t", 0), 50.0, False, "A")],
        ("r", 1): [(("t", 1), 192.0, False, "R1")],
        ("r", 2): [(("t", 2), 50.0, False, "B")],
    }
    exits = _arrival_exits(layout, [line], "09", (400.0, 0.0))
    assert exits == [("t", 1), ("t", 2), ("t", 0)]
    # Rapid exit R1 turns off at (500, 0), NOT perpendicular projection of (650, 120).
    assert _vacate_leg([line], "09", (400.0, 0.0), [(400.0, 0.0), (650.0, 120.0)],
                       exit_xy=(500.0, 0.0)) == [(500.0, 0.0)]


def test_xp12_on_water_fallback_does_not_mutate_surface_type():
    class DummyEnv(EnvelopeMixin):
        def __init__(self):
            self.navdb = SimpleNamespace(
                runways=lambda _ident: [SimpleNamespace(le_ident="18W", he_ident="36W", surface="WATER")],
                runway_at=lambda *_a, **_k: "18W",
            )
            self.session = SimpleNamespace(
                departure=SimpleNamespace(ident="Z99", type="seaplane_base"),
                departure_runway="18W",
                destination=None,
                arrival_runway="",
            )
            self.state = SimpleNamespace(phase=AutonomousPhase.TAXI_OUT)

    env = DummyEnv()
    state = AircraftState(surface_type=-1, on_ground=True, latitude=47.0, longitude=-122.0)
    assert env._on_water(state) is True
    assert state.surface_type == -1
    assert env._gear_allowed(state) is False


def test_ctaf_self_clearance_waits_for_blocked_or_inbound_runway():
    class DummyGround(PhasesGroundMixin):
        pass

    g = DummyGround()
    g.session = SimpleNamespace(
        lined_up=False,
        cleared_takeoff=False,
        cleared_takeoff_at=0.0,
        phase=SimpleNamespace(value="holding_short"),
        current_station=SimpleNamespace(position="CTAF"),
    )
    g.state = AutonomousState(phase=AutonomousPhase.HOLDING_SHORT, phase_entered_at=0.0, last_radio_at=1.0)
    g._runway_crossing_ahead = lambda: False
    g._clearance_strobes = Mock()
    g._departure_engines_ready = lambda *_a: True
    g._run_checklist_for_phase = Mock()
    g._departure_possible = lambda _s: True
    g._runway_blocked = lambda: True
    g._runway_inbound = lambda: False
    g._emit = Mock()
    g._transition = Mock()
    g._phase_holding_short(AircraftState(on_ground=True), now=100.0)
    assert g.session.cleared_takeoff is False

    g._runway_blocked = lambda: False
    g._runway_inbound = lambda: True
    g._phase_holding_short(AircraftState(on_ground=True), now=100.0)
    assert g.session.cleared_takeoff is False


def test_specialty_classification_limits_and_controllers():
    assert type_from_title("Atreides Ornithopter") == "ORNI"
    assert type_from_title("Hot Air Balloon") == "BALL"
    assert type_from_title("Skyship 600") == "SHIP"
    assert type_from_title("Magni M24 Orion") == "M24"
    assert aircraft_catalog.profile_for("AS21", "ASK 21").flight_mode == "glider"
    assert aircraft_catalog.profile_for("ROTO", "Fairey Rotodyne").vtol_kind == "gyrodyne"
    assert "hot air balloons" in autofly_limit(AircraftState(source="simconnect", type_code="BALL")).lower()
    assert "ornithopters" in autofly_limit(AircraftState(source="simconnect", type_code="ORNI")).lower()
    assert "rocket-powered" in autofly_limit(
        AircraftState(source="xplane", type_code="X15", engine_type=4, on_ground=True)
    ).lower()

    owner = SimpleNamespace(
        config=SimpleNamespace(),
        session=SimpleNamespace(
            aircraft=SimpleNamespace(type_code="AS21"),
            destination=None,
            assigned_heading=None,
            cruise_altitude_ft=2000.0,
        ),
        sim=SimpleNamespace(release_overrides=Mock(return_value=True)),
        get_state=lambda: AircraftState(connected=True, on_ground=True),
        crew=None,
        on_event=Mock(),
        director=Mock(),
        state=AutonomousState(),
        _transition=lambda p: setattr(owner.state, "phase", p),
        _set_error=Mock(),
    )
    gl = GliderFlight(owner)
    gl.begin(owner.session)
    gl._last_tick = 0.0
    gl.tick(AircraftState(connected=True, on_ground=False, altitude_agl_ft=200.0, indicated_airspeed_kt=55.0))
    assert gl.stage == "airborne"
    owner.director.throttle.assert_not_called()
    # Motor glider with engine still running gets throttle cut to zero.
    gl._last_tick = 0.0
    gl.tick(AircraftState(connected=True, on_ground=False, altitude_agl_ft=200.0,
                          indicated_airspeed_kt=55.0, engines_running=True))
    owner.director.throttle.assert_called_with(0.0)

    ship = AirshipFlight(owner)
    ship.begin(owner.session)
    ship._last_tick = 0.0
    ship.tick(AircraftState(connected=True, on_ground=False, altitude_agl_ft=1500.0, indicated_airspeed_kt=40.0))
    assert ship.stage == "airborne"

    gyro = GyroplaneFlight(owner)
    gyro.begin(owner.session)
    gyro._last_tick = 0.0
    gyro.tick(AircraftState(connected=True, on_ground=True, indicated_airspeed_kt=20.0))
    owner.director.throttle.assert_called_with(0.95)


def test_tuning_table_fixes():
    assert perftable.TABLE["B77L"].v2_kt >= vspeeds.TABLE["B77L"].vr
    assert perftable.TABLE["E195"].takeoff_m > perftable.TABLE["E190"].takeoff_m
    assert perftable.TABLE["A388"].cruise_tas_kt == 488
    assert perftable.TABLE["AS32"].wtc == "M"
    assert perftable.TABLE["TB20"].db == "TB20"
    assert perftable.TABLE["DA40"].climb_ias_kt == 75
    assert perftable.TABLE["C172"].climb_roc_fpm == 700
    assert perftable.TABLE["AS50"].db == "B430"
    assert powerplant.limits_for("AS50", aircraft_class.HELICOPTER).tq_takeoff_pct == 90.0
    assert control_gains.rotor_gains("AS50") is not control_gains.rotor_gains("S76")
    assert "AS21" in vspeeds.TABLE
    assert "B273" in vspeeds.TABLE


def test_zibo_and_fbw_a380x_verified_adapter_hooks():
    zsim = SimpleNamespace(
        _command=Mock(return_value=True),
        _dref=Mock(return_value=True),
        _state=SimpleNamespace(flight_director=False),
    )
    boeing = BoeingAdapter(SimpleNamespace(sim=zsim), model="zibo_738")
    assert boeing.flight_director(True) is True
    zsim._command.assert_called_with("laminar/B738/autopilot/flight_director_toggle")
    assert boeing.engine_start_switch(1, "grd") is True
    zsim._command.assert_called_with("laminar/B738/rotary/eng1_start_grd")
    assert boeing.fuel_cutoff(2, True) is True
    zsim._command.assert_called_with("laminar/B738/engine/mixture2_cutoff")

    ad = SimpleNamespace(
        sim=SimpleNamespace(_state=SimpleNamespace(autopilot=True, flight_director=False)),
        write=Mock(return_value=True),
        send=Mock(return_value=True),
    )
    airbus = AirbusAdapter(ad, model="fbw_a380x")
    assert airbus.kccu_key("L", "DIR") is True
    ad.write.assert_called_with("H:A32NX_KCCU_L_DIR", 1.0)
    assert airbus.fcu_mode("heading", "pull") is True
    ad.write.assert_called_with("H:A320_Neo_FCU_HDG_PULL", 1.0)
    assert airbus.engine_start(3, True) is True
    ad.send.assert_any_call(b"TURBINE_IGNITION_SWITCH_SET3", 2)
    ad.send.assert_any_call(b"FUELSYSTEM_VALVE_OPEN", 3)
