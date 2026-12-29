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
    # These are control-law plants, not ATC integration tests: the radio
    # worker that would resolve a station and earn a release does not
    # exist here, so the harness grants what the flight being airborne
    # already implies. The tests that exercise the release paths set
    # their own clearance state explicitly.
    owner.session.cleared_takeoff = True
    owner.session.cleared_landing = True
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


def test_a_gentle_approach_contact_commits_instead_of_bouncing(monkeypatch):
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 135.0, 4.0)
    plant.on_ground = True
    heli, owner, clock = _heli(plant, "approach", monkeypatch)
    _run(plant, heli, clock, 2.0)
    assert heli.state.stage in ("landing", "shutdown", "done")
    assert plant.on_ground
    assert plant.coll <= 6.0
    owner._set_error.assert_not_called()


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
    heli._departure_release = True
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
    plant.rpm = 80.0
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


def test_heli_spoolup_midair_engage_and_handoff_release(monkeypatch):
    from meridianatc.atc import autonomous_heli as mod
    from meridianatc.atc.autonomous import AutonomousState

    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    plant.rpm = 35.0
    heli, owner, clock = _heli(plant, "hover", monkeypatch)
    owner.sim = SimpleNamespace(release_overrides=Mock(return_value=True))
    heli._checklist_seen_running = False
    heli.tick(plant.state())
    # Flat-pitch collective (~5%) while rotor is still spooling below ROTOR_MIN_PCT
    assert plant.coll < 10.0

    # Handoff calls sim.release_overrides
    heli.handoff()
    owner.sim.release_overrides.assert_called_once()

    # Mid-air engage enters cruise directly rather than preflight
    air = HeliPlant(SPOT_LAT, SPOT_LON, 1500.0, 90.0, 95.0)
    owner2 = SimpleNamespace(
        config=SimpleNamespace(immersion=SimpleNamespace(autonomous_pid=False)),
        session=SimpleNamespace(
            aircraft=SimpleNamespace(type_code="S76", title="Sikorsky S-76C"),
            destination=SimpleNamespace(lat=SPOT_LAT, lon=SPOT_LON, elev_ft=0.0, ident="LFXX"),
            cruise_altitude_ft=1500.0,
            assigned_altitude_ft=None,
            assigned_heading=None,
            assigned_speed_kt=None,
            phase=SimpleNamespace(value="enroute"),
            ifr=True,
        ),
        sim=None,
        get_state=air.state,
        crew=Mock(),
        on_event=Mock(),
        state=AutonomousState(),
        _send_event=air.send,
        _emit=Mock(),
        _engines_out=lambda s: (0, 1),
        _use_pids=False,
        _envelope_protection=True,
        _declare_emergency=Mock(),
        _set_error=Mock(),
        _transition=Mock(),
    )
    s76 = mod.RotorcraftFlight(owner2)
    s76.begin(owner2.session)
    assert s76.state.stage == "cruise"
    assert s76._cat_profile.ifr_capable is True
    assert owner2.session.ifr is True


@pytest.mark.parametrize("pids", [False, True])
def test_pedal_turns_toward_heading_target(monkeypatch, pids):
    """Non-zero heading error drives pedals toward the target, not away."""
    from meridianatc.atc.autonomous_heli import PATTERN_AGL_FT
    plant = _inbound(5.0, PATTERN_AGL_FT, 80.0, bearing_from=270.0)
    # Point north (0 deg) when destination spot is due east (90 deg).
    plant.hdg = 0.0
    heli, owner, clock = _heli(plant, "cruise", monkeypatch, pids)
    heli.state.cruise_alt_ft = PATTERN_AGL_FT
    _run(plant, heli, clock, 70.0)
    want = plant.state().bearing_to(SPOT_LAT, SPOT_LON)
    err = abs(((plant.hdg - want + 180.0) % 360.0) - 180.0)
    assert err < 25.0, f"expected convergence toward {want:.1f} deg, got {plant.hdg:.1f}"


@pytest.mark.parametrize("pids", [False, True])
def test_a_fast_approach_turns_with_bank_not_a_pedal_spin(monkeypatch, pids):
    """Fifty knots on the inbound leg is still forward flight.

    The exact R22 hospital approach otherwise yawed round and round on the
    tail rotor while trying to acquire the final course.
    """
    from meridianatc.atc.autonomous_heli import PATTERN_AGL_FT
    plant = _inbound(2.5, PATTERN_AGL_FT, 55.0, bearing_from=270.0)
    plant.hdg = 0.0
    heli, owner, clock = _heli(plant, "approach", monkeypatch, pids)
    _run(plant, heli, clock, 70.0)
    want = plant.state().bearing_to(SPOT_LAT, SPOT_LON)
    err = abs(((plant.hdg - want + 180.0) % 360.0) - 180.0)
    assert err < 35.0, f"expected convergence toward {want:.1f}, got {plant.hdg:.1f}"
    assert abs(float(getattr(plant, "yaw_rate", 0.0) or 0.0)) < 20.0


def test_an_ifr_rotorcraft_session_is_not_downgraded(monkeypatch):
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, owner, clock = _heli(plant, "preflight", monkeypatch)
    owner.session.ifr = True
    heli._preflight(plant.state())
    assert owner.session.ifr is True
    assert not getattr(owner.state, "ifr_downgraded", False)


def test_preflight_does_not_leave_the_checklists_behind(monkeypatch):
    """LOWS live/S76: the stage machine reached engine start with the
    preflight checklists incomplete and then sat there for five minutes."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, owner, _clock = _heli(plant, "preflight", monkeypatch)
    owner._checklist_ready = lambda name: False
    heli._preflight(plant.state())
    assert heli.state.stage == "preflight"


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
    owner.session.departure = SimpleNamespace(ident="IN-0276")
    owner.session.current_station = SimpleNamespace(position="CTAF")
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
    assert owner.session.squawk == "7000"
    assert owner.session.clearance_broadcast_departure


def test_an_unresolved_station_is_not_a_broadcast_departure_release(monkeypatch):
    """LOWS live/S76: before Salzburg Tower had been resolved into the
    session, None read as an empty-position broadcast station. The timer
    expired during the before-takeoff card and the helicopter self-cleared
    at a staffed tower before its ready call."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, owner, clock = _heli(plant, "hover", monkeypatch)
    owner.session = SimpleNamespace(
        current_station=None, cleared_takeoff=False, phase=None)
    heli.session = owner.session
    owner.state.phase_entered_at = clock[0]
    owner.state.last_radio_at = clock[0]
    clock[0] += 25.0
    assert not heli._departure_authorized(plant.state())
    assert not owner.session.cleared_takeoff


def test_the_start_opens_the_override_throttle_as_well_as_the_cockpit_lever(monkeypatch):
    """LOWS live/S76: both turbines lit, but X-Plane's effective throttle
    stayed zero under the latched override and Nr stalled below the start gate.
    The deck-governed value must open the metered throttle without the full-
    use write that made the real S76 overspeed to 189% Nr."""
    from meridianatc.atc.autonomous_heli import ENGINE_START, HELI_THROTTLE_SET
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, _owner, _clock = _heli(plant, "start", monkeypatch)
    heli._start(plant.state())
    asks = [value for name, value in plant.sent if name == HELI_THROTTLE_SET]
    assert asks and max(asks) < 0
    assert 16383 not in asks
    assert not any(name == ENGINE_START for name, _value in plant.sent)


def test_a_cold_start_still_opens_the_throttle(monkeypatch):
    """No combustion and no rotor speed is the start that needs fuel opened."""
    from meridianatc.atc.autonomous_heli import ENGINE_START, HELI_THROTTLE_SET
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0, engine=False)
    plant.rpm = 0.0
    heli, _owner, _clock = _heli(plant, "start", monkeypatch)
    heli._start(plant.state())
    assert (HELI_THROTTLE_SET, 16383) in plant.sent
    assert (ENGINE_START, 1) in plant.sent


def test_the_spool_gate_keeps_the_rotor_governor_alive(monkeypatch):
    """The live R22 sat at 99% Nr forever: entering the low-rpm gate
    returned before the only code that could correct the low rpm."""
    from meridianatc.atc.autonomous_heli import HELI_THROTTLE_SET
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    plant.rpm = 99.0
    heli, _owner, _clock = _heli(plant, "hover", monkeypatch)
    heli._hover(plant.state())
    assert any(name == HELI_THROTTLE_SET for name, _value in plant.sent)


def test_hover_readiness_gates_do_not_silence_deck_antitorque(monkeypatch):
    """LOWS live/S76: the eight-second hover readiness wait let torque yaw
    build before the first pedal write; the wait is for lifting, not yaw."""
    from meridianatc.atc.autonomous_heli import PEDAL_SET
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, _owner, _clock = _heli(plant, "hover", monkeypatch)
    heli._hover(plant.state())
    assert any(name == PEDAL_SET for name, _value in plant.sent)
    assert getattr(heli, "_deck_hdg", None) is not None


def test_the_metered_throttle_slews_open_but_closes_immediately(monkeypatch):
    """LOWS live/S76: liftoff jumped the use throttle 43->100% in one frame
    and torque tripled before the rotor governor could answer."""
    from meridianatc.atc.autonomous_heli import AXIS_MAX, HELI_THROTTLE_SET
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._throttle(int(AXIS_MAX * 0.45))
    clock[0] += 1.0
    heli._throttle(AXIS_MAX)
    opening = [value for name, value in plant.sent if name == HELI_THROTTLE_SET]
    assert opening[-1] < int(-16383.0 + 0.70 * 32766.0)
    clock[0] += 0.1
    heli._throttle(0)
    closing = [value for name, value in plant.sent if name == HELI_THROTTLE_SET]
    assert closing[-1] == -16383


def test_the_deck_heading_target_waits_for_real_rotor_speed(monkeypatch):
    """LOWS live/S76: an engines-running flag can survive flight-init while
    Nr is still zero. Freezing that stale pre-teleport heading made the deck
    hold steer back to the previous scenario's heading."""
    from meridianatc.atc.autonomous_heli import PEDAL_SET
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    plant.rpm = 0.0
    heli, _owner, _clock = _heli(plant, "preflight", monkeypatch)
    heli._hold_deck_heading(plant.state())
    assert getattr(heli, "_deck_hdg", None) is None
    assert (PEDAL_SET, 0) in plant.sent
    plant.rpm = 100.0
    plant.hdg = 67.0
    heli._hold_deck_heading(plant.state())
    assert heli._deck_hdg == pytest.approx(67.0)


def test_the_deck_spool_holds_heading_with_antitorque_pedals(monkeypatch):
    """LOWS live/S76: spooling with the tail rotor explicitly centred let
    torque yaw the helicopter across the pad before hover."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._deck_hdg = 90.0
    plant.hdg = 80.0
    plant.coll = 5.0
    heli._hold_deck_heading(plant.state())
    assert plant.pedal > 500


def test_deck_antitorque_trim_learns_before_weight_off(monkeypatch):
    """The S76's continuous low-rate pad rotation was real torque evidence,
    but the trim integrator was gated off until the gear unloaded."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._deck_hdg = plant.hdg
    plant.rpm = 100.0
    plant.coll = 35.0
    heli._lift_coll = 35.0
    first = second = 0
    for _ in range(12):
        plant.hdg = (plant.hdg + 0.2) % 360.0
        heli._hold_deck_heading(plant.state())
        second = abs(plant.pedal)
        first = max(first, second)
        clock[0] += 0.2
    assert first > 500


def test_deck_pedal_authority_is_not_poisoned_by_a_torque_spin(monkeypatch):
    """LOWS live/S76: yaw rates learned during an uncontrolled torque spin
    flattered pedal authority so much that the hold metered out a third of
    pedal while the helicopter kept winding around the pad."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._deck_hdg = 90.0
    heli._pedal_authority_b = {0: 300.0}
    plant.hdg = 80.0
    plant.coll = 5.0
    heli._hold_deck_heading(plant.state())
    # Even with poisoned authority the answer is a real pedal correction,
    # not the near-zero metering that let the deck wind around. The gain is
    # deliberately below the apparent full-authority number because those
    # live rates are measured inside a delayed, oscillating loop.
    assert plant.pedal > 500


def test_opposing_torque_yaw_is_not_a_pedal_authority_sample(monkeypatch):
    """A positive torque rotation under a sustained negative pedal demand
    is not evidence that the pedal itself bought that rotation. Treating
    it as one inflated the learned authority and made every later anti-
    torque correction too small."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    from meridianatc.atc import autonomous_heli as mod

    heading = 90.0
    for _ in range(4):
        mod._pedal_check(heli, -5000, heading, 0.0)
        heading += 8.0
        clock[0] += 0.6

    assert not getattr(heli, "_pedal_authority_b", {})
    assert getattr(heli, "_weak_streak", 0) == 0


def test_the_lift_collective_slews_open_after_a_flat_pitch_reset(monkeypatch):
    """LOWS live/S76: after a bounce the elapsed-time ramp reapplied 83%
    blade pitch in one frame. The lever must come up smoothly again."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    plant.coll = 5.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._lift_at = clock[0] - 100.0
    heli._lift_coll = 5.0
    heli._hold_hover(plant.state())
    assert plant.coll < 5.01
    clock[0] += 1.0
    heli._hold_hover(plant.state())
    assert plant.coll < 20.0
    clock[0] += 1.0
    heli._hold_hover(plant.state())
    assert plant.coll < 32.0


def test_going_light_does_not_dump_collective_below_hover_trim(monkeypatch):
    """LOWS live/S76: the first weight-off-wheels vertical rate made the
    height loop cut collective to flat, unloading Nr into overspeed and
    dropping the helicopter back onto the skids. The protection is the
    inch above the deck: in real air a +1000 fpm zoom is exactly when
    the lever must come back, and holding trim there is the porpoise's
    pump -- but nowhere may the correction fall to flat pitch."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.8, 90.0)
    plant.coll = 42.0
    plant.vs = 1000.0
    heli, _owner, _clock = _heli(plant, "hover", monkeypatch)
    heli._fly(plant.state(), agl_target=30.0, ias_target=0.0,
              vs_target=0.0, throttle=10000)
    assert plant.coll >= 54.9
    plant2 = HeliPlant(SPOT_LAT, SPOT_LON, 8.0, 90.0)
    plant2.coll = 42.0
    plant2.vs = 1000.0
    heli2, _owner2, _clock2 = _heli(plant2, "hover", monkeypatch)
    heli2._fly(plant2.state(), agl_target=30.0, ias_target=0.0,
               vs_target=0.0, throttle=10000)
    assert plant2.coll > 25.0


def test_weightoff_capture_slews_the_collective_not_steps_it(monkeypatch):
    """LOWS live/S76: the skids unloaded while the smooth ground ramp was
    still in the twenties; snapping that lever straight to the 60% capture
    target was a torque/pitch impulse and the nose went through +35 degrees
    in three seconds. The capture continues the same lever travel."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 2.0, 90.0)
    plant.coll = 22.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._lift_coll = 22.0
    heli._lift_coll_at = clock[0] - 0.1
    heli._hold_hover(plant.state())
    assert plant.coll < 24.5
    clock[0] += 1.0
    heli._hold_hover(plant.state())
    # Rate-limited travel, never a step: even with the learned hover
    # figure flooring the commit, twenty per cent per second from the
    # low twenties cannot legitimately be near the capture figure yet.
    assert plant.coll < 45.0


def test_departure_release_latches_after_the_readback(monkeypatch):
    """A takeoff clearance is not a one-tick permission: the live S76's
    first lever motion was cut when the phase/readback bookkeeping flapped
    back through the flat-pitch wait."""
    from meridianatc.atc.autonomous import Phase
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, owner, _clock = _heli(plant, "hover", monkeypatch)
    owner.session = SimpleNamespace(phase=Phase.TAKEOFF, cleared_takeoff=False)
    heli.session = owner.session
    heli._readback_pending = lambda: False
    assert heli._departure_authorized(plant.state())
    owner.session = SimpleNamespace(phase=Phase.LINED_UP, cleared_takeoff=False)
    heli.session = owner.session
    heli._departure_release = False
    assert not heli._departure_authorized(plant.state())
    owner.session = SimpleNamespace(phase=None, cleared_takeoff=False)
    heli.session = owner.session
    heli._departure_release = True
    assert heli._departure_authorized(plant.state())


def test_the_lift_collective_waits_for_rotor_speed(monkeypatch):
    """LOWS live/S76: a smooth but slow power increase still let collective
    drive Nr into the mid-80s, where tail-rotor authority collapsed."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    plant.coll = 40.0
    plant.rpm = 97.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._lift_at = clock[0] - 100.0
    heli._lift_coll = 40.0
    heli._lift_coll_at = clock[0] - 1.0
    heli._hold_hover(plant.state())
    assert plant.coll == pytest.approx(40.0, abs=0.05)
    plant.rpm = 90.0
    heli._lift_coll_at = clock[0] - 1.0
    heli._hold_hover(plant.state())
    assert plant.coll < 30.0


def test_the_liftoff_commit_waits_for_yaw_quiet(monkeypatch):
    """The clean R22 commit came while the nose was still swinging at seven
    degrees a second: pitch and roll were inside the gate, but yaw was not
    part of it. A liftoff handed to the air mid-rotation is already behind."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    plant.coll = 45.0
    plant.rpm = 100.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli.state.coll_trim = 20.0
    heli._lift_at = clock[0] - 100.0
    heli._lift_coll = 45.0
    heli._lift_coll_at = clock[0] - 1.0
    state = plant.state()
    state.yaw_rate_degs = 10.0

    heli._hold_hover(state)
    assert plant.coll == pytest.approx(45.0, abs=0.05)

    state.yaw_rate_degs = 0.0
    heli._lift_coll_at = clock[0] - 1.0
    heli._hold_hover(state)
    assert plant.coll > 45.0


def test_xplane_rotorcraft_flies_on_the_native_governor(monkeypatch):
    """X-Plane meters turbine fuel behind the condition lever; Meridian
    must not reimplement that governor through the override channel."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, owner, _clock = _heli(plant, "hover", monkeypatch)
    from meridianatc.atc import autonomous_heli as mod

    class NativeXPlane:
        pass

    monkeypatch.setattr(mod, "XPlaneSource", NativeXPlane)
    owner.sim = NativeXPlane()
    assert heli._governed_throttle(plant.state(), 6000, 50.0) == mod.AXIS_MAX


def test_light_skids_write_effective_lateral_cyclic(monkeypatch):
    """LOWS live/S76: tail-rotor thrust put the helicopter fifteen degrees
    onto one wheel before weight-off. Longitudinal cyclic still stays out
    of the skids, but the lateral correction must be large enough to matter."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    plant.coll = 30.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._lift_at = clock[0]
    heli._lift_coll = 30.0
    heli._lift_coll_at = clock[0]
    state = plant.state()
    state.bank_deg = 8.0
    heli._hold_hover(state)
    assert -6000 <= plant.cyc_lat < -2500
    assert -600 <= plant.cyc_long < 0


def test_the_low_collective_attitude_governor_still_uses_lateral_cyclic(monkeypatch):
    """LOWS live/7b05783b: the governor held the lever low because the S76
    was already banked fifteen degrees; the old coll>20 gate then removed
    the only correction that could level it before the next pull."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    plant.coll = 12.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._lift_at = clock[0]
    heli._lift_coll = 12.0
    heli._lift_coll_at = clock[0]
    state = plant.state()
    state.bank_deg = 15.0
    heli._hold_hover(state)
    assert plant.coll <= 12.1
    assert -6000 <= plant.cyc_lat < -3500


def test_a_banked_light_gear_opens_slowly_then_lowers_the_lift_ramp(monkeypatch):
    """A few degrees of pad attitude must not deadlock the liftoff: moderate
    bank opens the lever slowly while cyclic unloads the skids; beyond ten
    degrees the lever closes gently until the helicopter is level."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    plant.coll = 40.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._lift_at = clock[0] - 3.0
    heli._lift_coll = 40.0
    heli._lift_coll_at = clock[0] - 1.0
    state = plant.state()
    state.bank_deg = 8.0
    heli._hold_hover(state)
    assert 40.0 < plant.coll < 44.0

    plant.coll = 40.0
    state = plant.state()
    state.bank_deg = 15.0
    heli._lift_coll = 40.0
    heli._lift_coll_at = clock[0] - 1.0
    heli._hold_hover(state)
    assert 30.0 < plant.coll < 40.0


def test_hover_lateral_cyclic_opposes_sideways_drift(monkeypatch):
    """The low-speed lateral drift law applied to approach and landing but
    not to the hover stage itself."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 8.0, 90.0)
    plant.u, plant.v = 0.0, 3.0
    heli, _owner, _clock = _heli(plant, "hover", monkeypatch)
    heli._fly(plant.state(), agl_target=30.0, ias_target=0.0,
              vs_target=0.0, throttle=10000)
    assert plant.cyc_lat < 0


def test_the_lift_ramp_continues_through_the_first_weight_off(monkeypatch):
    """LOWS live/S76: switching to the height loop at the first airborne
    sample froze the ramp at 43%; the helicopter bounced and skidded."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 2.0, 90.0)
    plant.coll = 43.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._lift_at = clock[0] - 100.0
    heli._lift_coll = 43.0
    heli._lift_coll_at = clock[0] - 1.0
    heli._hold_hover(plant.state())
    assert plant.coll > 43.0


def test_collective_holds_climb_power_after_weight_off(monkeypatch):
    """LOWS live/S76: capture needs climb collective for a fixed airborne
    window; hover-trim power wallowed in ground effect."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 2.0, 90.0)
    plant.coll = 60.0
    plant.vs = 150.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._hold_hover(plant.state())
    # The capture's climb target is an honest arrival now, not a hundred
    # plus: already climbing at +150 against a +55 target, the correct
    # answer is power eased back -- never collapsed, never still rising.
    assert 40.0 < plant.coll < 60.0
    first = plant.coll
    clock[0] += 1.0
    plant.coll = 50.0
    heli._hold_hover(plant.state())
    # In the synthetic plant the climb rate never answers the lever, so
    # the capture keeps easing the lever back against the persistent
    # excess -- the correct answer to a climb that will not stop, bounded
    # away from flat pitch and never rising.
    assert 35.0 < plant.coll < first
    clock[0] += 12.0
    heli._hold_hover(plant.state())
    assert plant.coll != pytest.approx(first, abs=3.0)


def test_capture_caps_the_zoom(monkeypatch):
    """XP12 R22 crash series: every weight-off crash showed +200 to +850
    fpm in the first airborne seconds — the violent vertical acceleration
    yanks the mast while the pendulum mass lags, a direct pitch-up
    injection no attitude law can out-vote. The capture hold must yield
    to a vertical-acceleration cap."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 2.0, 90.0)
    plant.coll = 60.0
    plant.vs = 700.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._hold_hover(plant.state())
    held = plant.coll
    clock[0] += 1.0
    heli._hold_hover(plant.state())
    assert plant.coll < held - 5.0

def test_the_deck_corrects_a_nose_down_drop_but_not_the_nose_up_hang(monkeypatch):
    """The live R22's forward flapback preload won on the skids: the nose
    was sixteen degrees down before the first capture sample, buying the
    forward speed whose later flare became the zoom. Nose-up pendulum hang
    is equilibrium; nose-down below the deck reference is not."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    plant.coll = 50.0
    heli, _owner, _clock = _heli(plant, "hover", monkeypatch)
    heli._deck_pitch = 0.0
    state = plant.state()
    state.pitch_deg = -5.0
    state.pitch_rate_degs = 0.0
    state.on_ground = True

    heli._hold_hover(state)
    nose_down_axis = plant.cyc_long
    assert nose_down_axis > 0

    plant.cyc_long = 0
    state.pitch_deg = 8.0
    heli._hold_hover(state)
    assert plant.cyc_long < nose_down_axis


def test_hover_does_not_cut_the_power_once_the_sink_is_answering(monkeypatch):
    """Live R22: at -147 fpm against a -60 fpm target, the positive
    acceleration bought by the pull subtracted fifteen per cent of collective.
    That reversed the recovery before the rate reached target."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 66.0, 90.0)
    plant.coll = 51.6
    plant.vs = -147.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli.state.coll_trim = 51.6
    heli._collective_last_pct = 51.6
    heli._hover_vs_prev = -310.0
    heli._hover_vs_prev_at = clock[0] - 0.2

    heli._fly(plant.state(), agl_target=10.0, ias_target=0.0,
              vs_target=0.0, throttle=10000)

    assert plant.coll > 51.6


def test_capture_trim_does_not_collapse_under_one_zoom_overshoot(monkeypatch):
    """The live R22's saturated climb-rate error held the fast integrator
    against it for the whole capture and turned the learned 51% hover figure
    into 30% before handoff. Trim is the slow DC estimate; proportional
    collective owns the immediate energy error."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 2.0, 90.0)
    plant.coll = 60.0
    plant.vs = 700.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._liftoff_coll = 51.5
    heli.state.coll_trim = 51.5

    heli._hold_hover(plant.state())
    clock[0] += 10.0
    heli._hold_hover(plant.state())

    assert heli._capture_vs_trim >= 49.5
    assert plant.coll < 60.0


def test_weightoff_capture_keeps_heading_and_attitude_control(monkeypatch):
    """LOWS live/S76: the collective-only capture window stopped writing
    pedals and cyclic while the AFCS waited for a level attitude, letting
    yaw/pitch momentum build exactly when the skids unloaded."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 2.0, 95.0)
    plant.coll = 60.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._deck_hdg = 90.0
    state = plant.state()
    state.pitch_deg = 10.0
    state.bank_deg = 0.0
    state.yaw_rate_degs = -5.0
    # Anti-torque trim is part of what the capture flies: the airframe has
    # been on the deck learning its torque reaction before the skids leave.
    heli._yaw_trim_err = 20.0
    heli._hold_hover(state)
    clock[0] += 1.0
    heli._hold_hover(state)
    # Anti-torque direction is not a fixed assumption: left yaw rate is met
    # with right/positive pedal while the adaptive trim learns the airframe.
    assert plant.pedal > 0
    assert plant.cyc_long < 0
    # Positive anti-torque trim also creates tail-rotor side force; the
    # lateral correction follows that trim rather than a fixed rotor-
    # direction assumption. The trim, not the instantaneous pedal, is the
    # feedforward: in a yaw limit cycle the pedal swings rail to rail and
    # would inject the oscillation straight into the roll axis.
    assert plant.cyc_lat > 0


def test_weightoff_capture_arrests_forward_translation(monkeypatch):
    """LOWS live/31eaf026: the S76 lifted already translating at six knots.
    Attitude damping alone cannot remove that momentum; the capture needs
    cyclic against forward motion in the direction the live S76 answers
    before the AFCS may take the axes."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 2.0, 90.0)
    plant.coll = 60.0
    heli, _owner, _clock = _heli(plant, "hover", monkeypatch)
    state = plant.state()
    state.pitch_deg = 0.0
    state.bank_deg = 0.0
    state.ground_speed_kt = 5.0
    state.track_true = 90.0
    state.heading_true = 90.0
    heli._hold_hover(state)
    assert plant.cyc_long > 100


def test_the_deck_pivot_pose_is_not_adopted_as_the_hover_pose(monkeypatch):
    """The live R22 pivoted to sixteen degrees on its skids, then accelerated
    backwards once airborne. Contact physics is not the free hover posture."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 2.0, 90.0)
    plant.coll = 60.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    state = plant.state()
    state.pitch_deg = 16.0
    state.bank_deg = 0.0
    heli._weightoff_at = clock[0] - 2.0
    heli._liftoff_coll = 60.0
    heli._hang_quiet_since = clock[0] - 1.0
    heli._hold_hover(state)
    assert heli._hang_pitch is not None
    assert heli._hang_pitch <= 8.0
    assert plant.cyc_long < 0


def test_spin_unload_releases_on_rotational_quiet_not_a_level_fuselage(monkeypatch):
    """Once the spin has stopped, the lever must reopen so cyclic has the
    rotor thrust needed to fix the bank. Waiting for bank first is a catch-22."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 2.0, 90.0)
    plant.coll = 40.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    state = plant.state()
    state.pitch_deg = 16.0
    state.bank_deg = 20.0
    state.yaw_rate_degs = 0.0
    state.pitch_rate_degs = 0.0
    state.roll_rate_degs = 0.0
    heli._weightoff_at = clock[0] - 2.0
    heli._liftoff_coll = 40.0
    heli._lift_coll = 15.0
    heli._lift_coll_at = clock[0]
    heli._spin_unload = True
    heli._spin_quiet_since = clock[0] - 1.1
    heli._hold_hover(state)
    assert not heli._spin_unload


def test_low_hover_lateral_cyclic_corrects_a_steady_bank(monkeypatch):
    """LOWS live/31eaf026: after the skid touch the helicopter sat trapped
    at fifteen degrees. Drift and roll-rate damping are zero there; bank
    itself must be a position term or the machine never gets level."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 8.0, 90.0)
    heli, _owner, _clock = _heli(plant, "hover", monkeypatch)
    state = plant.state()
    state.bank_deg = 12.0
    heli._fly(state, agl_target=30.0, ias_target=0.0,
              vs_target=0.0, throttle=10000)
    assert plant.cyc_lat < -500


def test_robinson_collective_arrives_with_left_pedal(monkeypatch):
    """A Robinson liftoff does not wait for the nose to swing before the
    first anti-torque pedal: left pedal is feedforward with blade pitch,
    while the loop's trim/damping owns the residual."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    plant.coll = 40.0
    plant.rpm = 100.0
    heli, owner, _clock = _heli(plant, "hover", monkeypatch)
    owner.session.aircraft = SimpleNamespace(type_code="")
    heli.config.flight = SimpleNamespace(aircraft_type="R22")
    heli._lift_coll = 40.0
    state = plant.state()

    assert heli._type_code_now(state) == "R22"
    heli._hold_deck_heading(state, damp_only=True)

    assert plant.pedal < -4500


def test_a_mild_deck_skate_does_not_trap_the_pull(monkeypatch):
    """Partial pitch is the frictionless band: stopping the pull there
    leaves enough rotor thrust to keep the skid sliding and not enough lift
    to fly out of it. Cyclic answers a small skid while the lever keeps
    coming; only runaway motion costs power."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    plant.coll = 30.0
    plant.rpm = 100.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli.state.coll_trim = 20.0
    heli._lift_at = clock[0] - 100.0
    heli._lift_coll = 30.0
    heli._lift_coll_at = clock[0] - 0.5
    state = plant.state()
    state.ground_speed_kt = 0.8

    heli._hold_hover(state)
    opened = plant.coll
    assert opened > 30.0

    state.ground_speed_kt = 6.5
    heli._lift_coll_at = clock[0] - 0.5
    heli._hold_hover(state)
    assert plant.coll < opened


def test_the_commit_crosses_a_controlled_skid_instead_of_dwelling(monkeypatch):
    """Past the hover-figure commit, a couple of knots under cyclic
    correction is safer than pulsing torque in the frictionless band. The
    liftoff continues; only rollover/runaway-slide evidence costs power."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    plant.coll = 38.0
    plant.rpm = 100.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli.state.coll_trim = 45.0
    heli._lift_at = clock[0] - 100.0
    heli._lift_coll = 38.0
    heli._lift_coll_at = clock[0] - 1.0
    state = plant.state()
    state.ground_speed_kt = 2.5
    state.bank_deg = 5.0

    heli._hold_hover(state)

    assert plant.coll > 38.0


def test_a_contact_flicker_at_one_inch_is_not_weight_off(monkeypatch):
    """The live R22 lost its contact flag at about one inch while sliding
    sideways on a skid. A machine sliding sideways has no weight on its
    skids by physics -- it IS light, and the deck ramp that keeps opening
    the lever through the skate is the zoom's power supply. The capture
    must latch here, but it must not freeze the overpower: the lever it
    inherits is evidence the machine has too much, so the power band's
    floor stays far below the inherited figure for the loop to pull the
    lever down into."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    plant.coll = 40.0
    plant.rpm = 100.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._lift_at = 0.0
    state = plant.state()
    state.altitude_agl_ft = 0.2
    state.radio_altitude_ft = 0.2
    state.vertical_speed_fpm = 5.0
    state.on_ground = False

    heli._hold_hover(state)
    # Weight-off is earned by sustained airtime, not the flicker itself.
    clock[0] += 1.0
    heli._hold_hover(state)

    assert getattr(heli, "_weightoff_at", 0.0)
    # The inherited lever is overpower evidence, never a floor: the band
    # must reach far enough down for the capture to pull power out of the
    # machine it just caught sliding.
    assert heli._liftoff_coll <= 42.0


def test_radio_antenna_offset_is_not_weight_off(monkeypatch):
    """A radio-altimeter sample is an antenna/attitude measurement, not a
    second truth to maximise against y_agl. A positive radio artifact while
    the airframe is still on the deck must not latch the airborne capture."""
    from meridianatc.atc import autonomous_heli as mod

    class NativeXPlane:
        pass

    monkeypatch.setattr(mod, "XPlaneSource", NativeXPlane)
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, owner, _clock = _heli(plant, "hover", monkeypatch)
    owner.sim = NativeXPlane()
    state = plant.state()
    state.altitude_agl_ft = 0.0
    state.radio_altitude_ft = 2.35
    state.on_ground = True
    state.rotor_rpm_pct = 100.0

    heli._hold_hover(state)

    assert not getattr(heli, "_weightoff_at", 0.0)


def test_xplane_without_a_radio_altimeter_still_sees_height(monkeypatch):
    """The live R22 publishes no useful radio altitude: the channel stays
    zero forever. Treating that as a measurement hid every foot of y_agl
    from the liftoff logic, so the capture never latched while the deck
    ramp fed a 300-foot zoom."""
    from meridianatc.atc import autonomous_heli as mod

    class NativeXPlane:
        pass

    monkeypatch.setattr(mod, "XPlaneSource", NativeXPlane)
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 8.0, 90.0)
    heli, owner, _clock = _heli(plant, "hover", monkeypatch)
    owner.sim = NativeXPlane()
    state = plant.state()
    state.altitude_agl_ft = 8.0
    state.radio_altitude_ft = 0.0

    assert heli._height_agl(state) == pytest.approx(8.0)

    state.radio_altitude_ft = 5.0
    assert heli._height_agl(state) == pytest.approx(5.0)


def test_xplane_hover_afcs_is_not_used_for_the_capture(monkeypatch):
    """LOWS live/31eaf026: engaging merely airborne at one foot handed a
    moving, rotating airframe to the stock AFCS and froze the raw cyclic."""
    from meridianatc.atc import autonomous_heli as mod

    class NativeXPlane:
        def __init__(self):
            self.commands = []
            self.drefs = []

        def _command(self, name):
            self.commands.append(name)

        def _dref(self, name, value):
            self.drefs.append((name, value))
            return True

    monkeypatch.setattr(mod, "XPlaneSource", NativeXPlane)
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 4.0, 90.0)
    heli, owner, clock = _heli(plant, "hover", monkeypatch)
    sim = NativeXPlane()
    owner.sim = sim
    heli._cat_profile = SimpleNamespace(afcs_capable=True)
    state = plant.state()
    state.pitch_deg = 0.0
    state.bank_deg = 0.0
    state.vertical_speed_fpm = 0.0
    state.ground_speed_kt = 5.0
    state.altitude_agl_ft = 4.0
    state.radio_altitude_ft = 4.0
    heli._hold_hover(state)
    assert not sim.commands

    state.ground_speed_kt = 0.2
    for _ in range(4):
        clock[0] += 0.4
        heli._hold_hover(state)
    # Even a genuine level slow capture stays on Meridian's loops: live
    # validation showed the stock mode's first servo stage disturbing the
    # collective/cyclic path at the ten-foot capture before it could help.
    assert "sim/autopilot/hover" not in sim.commands
    assert "sim/autopilot/servos_on" not in sim.commands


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


def test_preflight_does_not_abandon_itself_by_starting_before_start(monkeypatch):
    """LOWS live: both cards were requested in one tick; the asynchronous
    before_start start abandoned preflight before its first challenge and
    the rotorcraft waited in preflight forever."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, owner, _clock = _heli(plant, "preflight", monkeypatch)
    owner.session.destination = SimpleNamespace(ident="LOSU")
    asked = []
    heli._checklist = asked.append
    heli._checklist_ready = lambda name: False

    heli._preflight(plant.state())

    assert asked == ["preflight"]


def test_the_pedal_is_slewed_like_a_physical_control(monkeypatch):
    """The live R22's capture reversed most of the pedal travel inside one
    tick. That bang-bang input excited the yaw axis it was meant to damp."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)

    heli._send_tail_rotor(10000)
    first = plant.pedal
    clock[0] += 0.05
    heli._send_tail_rotor(-10000)

    assert first == 10000
    assert plant.pedal > 8000
    assert plant.pedal < 9200


def test_the_hover_keeps_the_capture_antitorque_trim(monkeypatch):
    """The live R22's capture found the pedal, then the hover handoff
    dropped the feedforward to zero and the aircraft yawed through sixty
    degrees in five seconds."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 8.0, 90.0)
    heli, _owner, _clock = _heli(plant, "hover", monkeypatch)
    heli._yaw_trim_err = -15.0
    heli._deck_hdg = 90.0
    heli.state.dest_lat, heli.state.dest_lon = project(
        SPOT_LAT, SPOT_LON, 90.0, 20.0)
    state = plant.state()
    state.on_ground = False

    heli._fly(state, agl_target=10.0, ias_target=0.0, vs_target=0.0,
              throttle=10000)

    assert plant.pedal < -3000
    assert plant.cyc_lat < -500


def test_the_r22_waits_for_a_sustained_green_rotor_before_lifting(monkeypatch):
    """The live R22 left at 100.3% Nr with a 101% power-on floor. The
    first pull drooped the rotor, the protection cut the lever back out,
    and the aircraft fell in while still trying to hover."""
    from meridianatc.atc.aircraft_class import HELICOPTER
    from meridianatc.atc.powerplant import limits_for
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    plant.rpm = 101.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._limits = limits_for("R22", HELICOPTER)
    heli._checklist_ready = lambda _name: True
    heli.state.stage_entered_at = clock[0] - 10.0
    called = []
    heli._hold_hover = lambda _state: called.append(clock[0])

    heli._hover(plant.state())
    clock[0] += 0.6
    heli._hover(plant.state())
    assert not called

    clock[0] += 0.5
    heli._hover(plant.state())
    assert called


def test_the_liftoff_pull_learns_antitorque_before_weightoff(monkeypatch):
    """The live R22 reached 40% collective with almost no pedal because the
    slow trim had only a second of torque onset to work with. A pilot's feet
    come up with the lever; the pull's early yaw rate must charge the trim
    decisively before the skids unload."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    plant.coll = 40.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._deck_hdg = 90.0
    heli._lift_coll = 40.0
    heli._yaw_trim_at = clock[0] - 0.1
    state = plant.state()
    state.yaw_rate_degs = 5.0

    heli._hold_deck_heading(state, damp_only=True)

    assert heli._yaw_trim_err < -0.4
    assert plant.pedal < 0


def test_a_low_speed_departure_keeps_the_precision_yaw_damper(monkeypatch):
    """The live R22 passed the hover handoff while still yawing, entered
    departure at fifteen knots, and the cruise pedal proportional law let
    the rotation become a full spin. Below translational speed a departure
    is still precision flight."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 18.0, 120.0, 15.0)
    heli, owner, _clock = _heli(plant, "departure", monkeypatch)
    heli._deck_hdg = 90.0
    owner.session.assigned_heading = 90.0
    state = plant.state()
    state.yaw_rate_degs = 20.0

    heli._fly(state, agl_target=18.0, ias_target=38.0,
              vs_target=0.0, throttle=10000)

    assert plant.pedal < -5000


def test_a_low_speed_departure_does_not_shove_the_nose_over(monkeypatch):
    """The same live departure swapped directly to the cruise airspeed
    loop at fifteen knots and drove more than twenty degrees nose-down
    into the ground. Low-speed acceleration is a bounded attitude capture."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 18.0, 90.0, 15.0)
    heli, _owner, _clock = _heli(plant, "departure", monkeypatch)
    heli._hang_pitch = 2.0
    state = plant.state()
    state.pitch_deg = 12.0

    heli._fly(state, agl_target=18.0, ias_target=38.0,
              vs_target=0.0, throttle=10000)

    assert -5000 < plant.cyc_long < 0


def test_the_hover_handoff_waits_for_yaw_to_be_captured(monkeypatch):
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 18.0, 120.0, 10.0)
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._deck_hdg = 90.0
    heli._departure_release = True
    heli._hover_stable_at = clock[0] - 3.0
    state = plant.state()
    state.yaw_rate_degs = 20.0

    heli._hover(state)

    assert heli.state.stage == "hover"


def test_precision_roll_capture_still_owns_a_fast_hover_transient(monkeypatch):
    """The hover can transiently be faster than fifteen knots precisely
    because the capture is failing. The moderate-speed drift branch has no
    bank-position feedback; it must not take over merely because the
    divergence being corrected is fast."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 8.0, 90.0, 18.0)
    heli, _owner, _clock = _heli(plant, "hover", monkeypatch)
    state = plant.state()
    state.bank_deg = 12.0

    heli._fly(state, agl_target=10.0, ias_target=0.0,
              vs_target=0.0, throttle=10000)

    assert plant.cyc_lat < -500


def test_capture_handoff_waits_for_translation_to_be_captured(monkeypatch):
    """Fifteen seconds after weight-off is not evidence of a capture. The
    live R22 hit that timeout at twenty-three knots and eighteen degrees of
    bank; the handoff must be earned by a quiet machine."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 3.0, 90.0, 12.0)
    plant.coll = 60.0
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._weightoff_at = clock[0] - 16.0
    heli._liftoff_coll = 60.0
    heli._lift_coll = 60.0
    heli._lift_coll_at = clock[0]
    state = plant.state()
    state.pitch_deg = 0.0
    state.bank_deg = 0.0
    state.yaw_rate_degs = 0.0

    heli._hold_hover(state)
    assert not getattr(heli, "_capture_done", False)

    plant.u = 0.0
    clock[0] += 0.1
    heli._hold_hover(plant.state())
    assert not getattr(heli, "_capture_done", False)
    clock[0] += 1.1
    heli._hold_hover(plant.state())
    assert heli._capture_done


def test_capture_yaw_trim_does_not_chase_a_spin(monkeypatch):
    """A transient capture spin is not steady torque. The live R22's trim
    integrated the oscillation itself while the rate demand used most of
    the pedal, pumping the yaw axis it was meant to damp."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 3.0, 90.0)
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._weightoff_at = clock[0] - 1.0
    heli._yaw_trim_err = -15.0
    heli._yaw_trim_at = clock[0] - 0.05
    state = plant.state()
    state.on_ground = False
    state.yaw_rate_degs = 44.0

    heli._hold_deck_heading(state, damp_only=True)

    assert heli._yaw_trim_err == pytest.approx(-15.0)
    # Forty-four degrees per second is a developed spin, not a small
    # capture error: the answer is a decisive opposing pedal, bounded by
    # actuator slew rather than banging straight rail to rail.
    assert plant.pedal < -6000


def test_capture_opening_trim_travel_preserves_learned_pedal(monkeypatch):
    """Opening the capture's trim travel from the deck's 60% to full
    pedal must not multiply the learned trim by that same ratio in the
    instant and spin the airframe right as the skids unload."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 3.0, 90.0)
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._weightoff_at = clock[0] - 1.0
    heli._yaw_trim_err = -15.0
    heli._yaw_trim_travel = 0.60
    heli._yaw_trim_at = clock[0] - 0.05
    state = plant.state()
    state.on_ground = False

    heli._hold_deck_heading(state, damp_only=True)

    assert heli._yaw_trim_travel == pytest.approx(1.0)
    assert heli._yaw_trim_err == pytest.approx(-9.0)
    assert plant.pedal < -2500


def test_capture_yaw_trim_learns_a_persistent_torque_spin(monkeypatch):
    """The clean R22 liftoff kept the same torque rotation for seconds.
    That is not a transient oscillation: after the persistence gate the
    trim must carry the anti-torque instead of leaving it all to the
    proportional damper."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 3.0, 90.0)
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli._weightoff_at = clock[0] - 1.0
    state = plant.state()
    state.on_ground = False
    state.yaw_rate_degs = 20.0

    for _ in range(8):
        heli._hold_deck_heading(state, damp_only=True)
        clock[0] += 0.2

    assert heli._yaw_trim_err < -1.0
    assert plant.pedal < 0


def test_the_learned_hover_collective_floors_the_weightoff_capture(monkeypatch):
    """The lever at the physical weight-off height is lower evidence, not a
    torque measurement. A machine that comes free while the ramp is still at
    thirty per cent keeps a prior honest hover figure a few points higher --
    the ground-effect difference -- rather than lowering toward the ramp."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 1.0, 90.0)
    plant.coll = 30.0
    plant.on_ground = False
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    # An honest prior figure a few points above the liftoff lever is the
    # ground-effect difference and is kept.
    heli.state.coll_trim = 37.0

    heli._hold_hover(plant.state())
    clock[0] += 1.0
    heli._hold_hover(plant.state())

    # Thirty-seven claims the hover costs seven points above the lever the
    # machine just went light at; ground effect is worth two or three. The
    # physically honest reading is the liftoff lever plus the cushion.
    assert heli._liftoff_coll == pytest.approx(32.0, abs=0.1)


def test_a_porpoise_poisoned_hover_collective_does_not_zoom_the_capture(monkeypatch):
    """The store's R22 figure was learned inside the porpoise, where the
    lever's up-ratchet biased every mean high. Reflooring the weight-off
    capture at forty-two while the machine had just left the skids at
    sixteen zoomed the live flight through its hover target at nine
    hundred feet a minute. Ground effect is worth a handful of points,
    never twenty-five: the learned figure is trusted only inside that
    physically honest band."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 1.0, 90.0)
    plant.coll = 16.0
    plant.on_ground = False
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    heli.state.coll_trim = 41.67

    heli._hold_hover(plant.state())
    # The honest lever is read at sustained weight-off, not the first
    # airborne flicker of a semi-contact bounce.
    clock[0] += 1.0
    heli._hold_hover(plant.state())

    assert heli._liftoff_coll == pytest.approx(18.0, abs=0.1)
    assert heli.state.coll_trim == pytest.approx(18.0, abs=0.1)


def test_a_brief_capture_yaw_excursion_does_not_unload_the_rotor(monkeypatch):
    """Twenty degrees a second for one sample is a capture transient the
    rate damper is already answering, not a developed spin. The live R22
    was descending safely from it when the instantaneous eighteen-degree
    trigger starved the hover into a firm touchdown."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 2.0, 90.0)
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    state = plant.state()
    state.yaw_rate_degs = 20.0
    heli._weightoff_at = clock[0] - 2.0
    heli._liftoff_coll = 50.0

    heli._hold_hover(state)
    assert not getattr(heli, "_spin_unload", False)

    state.yaw_rate_degs = 50.0
    heli._hold_hover(state)
    assert not getattr(heli, "_spin_unload", False)

    clock[0] += 0.4
    heli._hold_hover(state)
    assert not getattr(heli, "_spin_unload", False)

    clock[0] += 0.7
    heli._hold_hover(state)
    assert heli._spin_unload


def test_yaw_trim_saturation_rolls_back_the_exact_charge(monkeypatch):
    """When the deck pedal is on its stop, the integrator must undo the
    charge it just made -- not walk further into the rail because the
    rollback rate differed from the integration rate."""
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, _owner, clock = _heli(plant, "hover", monkeypatch)
    state = plant.state()
    state.type_code = "R22"
    state.on_ground = True
    state.collective_position = 50.0
    state.ground_speed_kt = 0.0
    state.heading_true = 90.0
    state.yaw_rate_degs = -100.0     # persistent left yaw -> positive demand
    heli._deck_hdg = 90.0
    heli._yaw_trim_travel = 0.60
    heli._yaw_trim_err = 48.0
    heli._yaw_trim_at = clock[0] - 0.2
    heli._large_yaw_sign = 1
    heli._large_yaw_since = 1.0

    heli._hold_deck_heading(state)

    # The pedal is pinned at +full stop and the +charge was rolled back
    # exactly: the old rate-mismatched rollback left the trim at ~46.
    assert heli._yaw_trim_err == pytest.approx(48.0, abs=1e-6)


def test_start_runs_the_envelope_guard_once_per_tick(monkeypatch):
    plant = HeliPlant(SPOT_LAT, SPOT_LON, 0.0, 90.0)
    heli, _owner, _clock = _heli(plant, "start", monkeypatch)
    heli._deck_hdg = 90.0
    calls = []
    original = heli._apply_envelope_guard

    def counting(state):
        calls.append(state)
        return original(state)

    heli._apply_envelope_guard = counting
    heli._start(plant.state())
    # The deck heading loop guards the controls and stamps the tick; the
    # start path must not guard a second time in the same tick.
    assert len(calls) == 1
