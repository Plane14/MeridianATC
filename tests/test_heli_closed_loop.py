"""The rotorcraft controller flown closed-loop against a small helicopter.

Asserted on where the helicopter ends up -- on the spot, stopped, at a
sink the skids survive -- not on which events left.
"""
from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from heli_plant import HeliPlant

from meridianatc.navdata.build import project

SPOT_LAT, SPOT_LON = 45.0, 5.0


class _Session:
    """A flight nobody has cleared for anything: every ask is None."""

    ifr = False

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        return


def _heli(plant, stage, monkeypatch, pids=False):
    pytest.importorskip("scipy")
    from meridianatc.atc import autonomous_heli as mod
    from meridianatc.atc.autonomous import AutonomousState

    clock = [1000.0]
    monkeypatch.setattr(mod.time, "monotonic", lambda: clock[0])
    owner = SimpleNamespace(
        config=SimpleNamespace(
            immersion=SimpleNamespace(autonomous_pid=pids)),
        session=_Session(),
        sim=None, get_state=plant.state, crew=Mock(), on_event=Mock(),
        state=AutonomousState(), _send_event=plant.send, _emit=Mock(),
        _engines_out=lambda state: (
            (0, 1) if state.engines_running else (1, 1)),
        _use_pids=pids, _envelope_protection=True,
        _declare_emergency=Mock(), _set_error=Mock(), _transition=Mock())
    heli = mod.RotorcraftFlight(owner)
    heli._checklist = lambda *a, **k: None
    heli.state = mod.HeliState(
        stage=stage, stage_entered_at=clock[0], dest_lat=SPOT_LAT,
        dest_lon=SPOT_LON, dest_elev_ft=0.0, dest_ident="LFXX",
        cruise_alt_ft=1500.0, pattern_alt_ft=mod.PATTERN_AGL_FT)
    made = heli._pid

    def on_the_plants_clock(channel):
        pid = made(channel)
        pid._clock = lambda: clock[0]
        return pid

    heli._pid = on_the_plants_clock
    return heli, owner, clock


def _run(plant, heli, clock, seconds, until=lambda: False, dt=0.05):
    for i in range(int(seconds / dt)):
        if i % 5 == 0:
            heli.tick(plant.state())
        plant.step(dt)
        clock[0] += dt
        if until():
            break


def _spot_m(plant):
    return plant.state().distance_to(SPOT_LAT, SPOT_LON) * 1852.0


def _inbound(distance_nm, agl_ft, speed_kt, bearing_from=270.0):
    lat, lon = project(SPOT_LAT, SPOT_LON, bearing_from, distance_nm)
    return HeliPlant(lat, lon, agl_ft, (bearing_from + 180.0) % 360.0,
                     speed_kt)


@pytest.mark.parametrize("pids", [False, True])
def test_the_approach_ends_on_the_spot_not_short_of_it(monkeypatch, pids):
    from meridianatc.atc.autonomous_heli import PATTERN_AGL_FT
    plant = _inbound(2.5, PATTERN_AGL_FT, 60.0)
    heli, owner, clock = _heli(plant, "approach", monkeypatch, pids)
    _run(plant, heli, clock, 900.0, until=lambda: plant.on_ground)
    assert plant.touchdown is not None, heli.state.stage
    owner._set_error.assert_not_called()
    assert _spot_m(plant) < 120.0
    # Put down from a hover: no run-on, no drop.
    assert plant.touchdown["vs"] > -400.0
    assert abs(plant.touchdown["u"]) < 12.0
    assert abs(plant.touchdown["v"]) < 6.0


def test_the_approach_holds_its_height_until_the_spot_is_in_reach(
        monkeypatch):
    from meridianatc.atc.autonomous_heli import PATTERN_AGL_FT
    plant = _inbound(2.5, PATTERN_AGL_FT, 60.0)
    heli, owner, clock = _heli(plant, "approach", monkeypatch)
    _run(plant, heli, clock, 40.0)
    # Two miles out the old approach was already on its way down.
    assert _spot_m(plant) > 2500.0
    assert plant.alt > PATTERN_AGL_FT - 120.0


def test_a_landing_from_the_hover_keeps_its_heading_and_its_place(
        monkeypatch):
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 30.0, 135.0, 4.0)
    heli, owner, clock = _heli(plant, "landing", monkeypatch)
    _run(plant, heli, clock, 240.0, until=lambda: plant.on_ground)
    assert plant.touchdown is not None
    assert plant.touchdown["vs"] > -300.0
    assert _spot_m(plant) < 40.0
    assert abs(((plant.hdg - 135.0 + 180.0) % 360.0) - 180.0) < 25.0


def test_a_lift_off_is_not_dropped_through_fifteen_feet(monkeypatch):
    from meridianatc.atc.autonomous_heli import HOVER_AGL_FT
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, owner, clock = _heli(plant, "hover", monkeypatch)
    heli.state.dest_lat, heli.state.dest_lon = project(
        SPOT_LAT, SPOT_LON, 90.0, 20.0)
    _run(plant, heli, clock, 60.0,
         until=lambda: plant.alt > HOVER_AGL_FT * 0.6)
    assert plant.alt > HOVER_AGL_FT * 0.6


def test_too_slow_is_answered_with_forward_cyclic(monkeypatch):
    plant = HeliPlant(SPOT_LAT + 1.0, SPOT_LON, 1500.0, 180.0, 50.0)
    heli, owner, clock = _heli(plant, "cruise", monkeypatch)
    heli.state.ias_cruise_kt = 90.0
    _run(plant, heli, clock, 120.0)
    assert plant.u > 75.0, plant.u
    owner._set_error.assert_not_called()


def test_an_overdue_stage_in_the_air_keeps_flying(monkeypatch):
    plant = HeliPlant(SPOT_LAT + 1.0, SPOT_LON, 1500.0, 180.0, 80.0)
    heli, owner, clock = _heli(plant, "climb", monkeypatch)
    heli.state.cruise_alt_ft = 30000.0        # never reached
    heli.state.stage_entered_at = clock[0] - 901.0
    _run(plant, heli, clock, 2.0)
    owner._set_error.assert_not_called()
    assert heli.state.stage == "cruise"


def test_an_engine_failure_is_flown_to_the_ground_not_abandoned(monkeypatch):
    from meridianatc.atc.autonomous_heli import COLLECTIVE_SET
    plant = HeliPlant(SPOT_LAT + 0.1, SPOT_LON, 1200.0, 180.0, 80.0)
    heli, owner, clock = _heli(plant, "cruise", monkeypatch)
    _run(plant, heli, clock, 2.0)
    plant.engine = False
    _run(plant, heli, clock, 3.0)
    assert heli.state.stage == "autorotate"
    owner._declare_emergency.assert_called_once()
    # The lever goes down at once: the rotor is kept turning.
    assert plant.coll < 20.0
    steady = []
    _run(plant, heli, clock, 300.0,
         until=lambda: steady.append(plant.vs) or plant.on_ground)
    assert plant.touchdown is not None
    owner._set_error.assert_not_called()
    # The flare and the pull took most of the descent rate off, and the
    # rotor was still turning when they were asked for.
    assert plant.touchdown["vs"] > 0.4 * min(steady)
    assert any(name == COLLECTIVE_SET and value > 8000
               for name, value in plant.sent[-40:])


def test_an_ifr_rotorcraft_session_is_not_downgraded(monkeypatch):
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, owner, clock = _heli(plant, "preflight", monkeypatch)
    owner.session.ifr = True
    heli._preflight(plant.state())
    assert owner.session.ifr is True
    assert not getattr(owner.state, "ifr_downgraded", False)


def test_a_controlled_departure_waits_for_takeoff_clearance(monkeypatch):
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, owner, clock = _heli(plant, "hover", monkeypatch)
    owner.brain = SimpleNamespace(issues_clearances=lambda station: True)
    owner.session.current_station = SimpleNamespace(position="TWR")
    owner.session.cleared_takeoff = False
    owner.state.phase_entered_at = clock[0]
    owner.state.last_radio_at = clock[0]
    _run(plant, heli, clock, 40.0)
    assert heli.state.stage == "hover"
    assert plant.on_ground


def test_a_controlled_departure_lifts_after_takeoff_clearance(monkeypatch):
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, owner, clock = _heli(plant, "hover", monkeypatch)
    owner.brain = SimpleNamespace(issues_clearances=lambda station: True)
    owner.session.current_station = SimpleNamespace(position="TWR")
    owner.session.cleared_takeoff = True
    _run(plant, heli, clock, 35.0,
         until=lambda: heli.state.stage == "departure")
    assert heli.state.stage == "departure"


def test_assigned_altitude_and_speed_are_flown_in_climb_and_descent(
        monkeypatch):
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 1200.0, 90.0, 80.0)
    heli, owner, clock = _heli(plant, "climb", monkeypatch)
    owner.session.assigned_altitude_ft = 2500.0
    owner.session.assigned_speed_kt = 70.0
    calls = []
    heli._fly = lambda *a, **kw: calls.append(kw)
    heli._climb(plant.state())
    heli.state.stage = "descent"
    heli._descent(plant.state())
    assert calls[0]["alt_target"] == 2500.0
    assert calls[0]["ias_target"] == 70.0
    assert calls[1]["alt_target"] == 2500.0
    assert calls[1]["ias_target"] == 70.0


def test_an_ifr_rotorcraft_collects_its_clearance_before_start(monkeypatch):
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, owner, clock = _heli(plant, "clearance", monkeypatch)
    owner.session.destination = object()
    owner.session.ifr = True
    owner.session.clearance_read_back = False
    owner._ifr_required = lambda state: True
    owner._clearance_position = lambda: object()
    owner._clearance_done = lambda: bool(owner.session.clearance_read_back)
    owner._ensure_systems_on = lambda state: None
    owner._radio_quiet = lambda: True
    asked = []
    owner._request_clearance_via_fo = lambda: asked.append(1) or True
    owner.CLEARANCE_TIMEOUT = 240.0
    owner._transition = lambda phase: setattr(owner.state, "phase", phase)

    heli._clearance(plant.state())
    assert asked
    assert heli.state.stage == "clearance"
    owner.session.clearance_read_back = True
    heli._clearance(plant.state())
    assert heli.state.stage == "start"


def test_a_broadcast_rotorcraft_departs_after_its_announcement(monkeypatch):
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, owner, clock = _heli(plant, "clearance", monkeypatch)
    owner.session.destination = object()
    owner.session.ifr = True
    owner._ifr_required = lambda state: True
    owner._clearance_position = lambda: None
    owner._clearance_done = lambda: False
    owner._ensure_systems_on = lambda state: None
    owner._radio_quiet = lambda: True
    owner._request_clearance_via_fo = lambda: True
    owner.CLEARANCE_TIMEOUT = 240.0
    owner._transition = lambda phase: setattr(owner.state, "phase", phase)
    owner.state.phase_entered_at = clock[0]
    owner.state.last_radio_at = clock[0]
    clock[0] += 13.0
    heli._clearance(plant.state())
    assert heli.state.stage == "start"

def test_a_high_destination_does_not_get_an_underground_circuit(monkeypatch):
    from meridianatc.atc import autonomous_heli as mod
    from meridianatc.atc.autonomous import AutonomousState

    owner = SimpleNamespace(
        config=SimpleNamespace(
            immersion=SimpleNamespace(autonomous_pid=False)),
        session=None, sim=None,
        get_state=lambda: SimpleNamespace(), crew=Mock(), on_event=Mock(),
        state=AutonomousState(), _send_event=Mock(), _emit=Mock(),
        _use_pids=False, _transition=Mock())
    session = SimpleNamespace(
        aircraft=SimpleNamespace(type_code="R44"),
        cruise_altitude_ft=3000.0,
        destination=SimpleNamespace(lat=45.0, lon=5.0, elev_ft=4500.0,
                                    ident="LFLJ"))
    owner.session = session
    heli = mod.RotorcraftFlight(owner)

    heli.begin(session)

    assert heli.state.pattern_alt_ft == 4500.0 + mod.PATTERN_AGL_FT
    assert heli.state.cruise_alt_ft >= heli.state.pattern_alt_ft
