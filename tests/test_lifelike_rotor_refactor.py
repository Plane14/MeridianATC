"""Regression tests for the autonomous rotorcraft realism fixes.

These exercise the controller methods directly with small stubs (the
closed-loop plant tests need scipy, which is optional in this tree).
"""
from __future__ import annotations

import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc import autonomous_heli as hm
from meridianatc.atc.aircraft_class import HELICOPTER
from meridianatc.atc.autonomous import AutonomousState
from meridianatc.atc.autonomous_heli import (
    COLLECTIVE_SET,
    CYCLIC_LONG_SET,
    DEFAULT_HELI_PROFILE,
    ENGINE_STOP,
    HELI_THROTTLE_SET,
    PEDAL_SET,
    HeliState,
    RotorcraftFlight,
)
from meridianatc.atc.powerplant import limits_for


def _default_engines_out(state):
    flags = hm.combustion(state)
    count = int(getattr(state, "engine_count", 0) or 0)
    if count > 0:
        flags = flags[:count]
    published = [flag for flag in flags if flag is not None]
    return sum(1 for flag in published if not flag), len(published)


class _Owner:
    def __init__(self, state=None, session=None, sim=None):
        self.config = SimpleNamespace(
            immersion=SimpleNamespace(autonomous_pid=False))
        self.session = session or SimpleNamespace(
            aircraft=SimpleNamespace(type_code="R22"),
            destination=None)
        self.sim = sim
        self.get_state = lambda: state
        self.crew = Mock()
        self.on_event = Mock()
        self.state = AutonomousState()
        self.sent = []
        self._send_event = self._send
        self._emit = Mock()
        self._engines_out = _default_engines_out
        self._use_pids = False
        self._envelope_protection = True
        self._set_error = Mock()
        self._declare_emergency = Mock()
        self._transition = Mock()

    def _send(self, name, value=0):
        self.sent.append((name, value))
        return True


def _heli(stage="cruise", type_code="R22", state=None, session=None, sim=None):
    owner = _Owner(state=state, session=session, sim=sim)
    heli = RotorcraftFlight(owner)
    heli.state = HeliState(
        stage=stage, stage_entered_at=time.monotonic(), coll_trim=50.0,
        ias_approach_kt=60.0)
    heli._profile = DEFAULT_HELI_PROFILE
    heli._limits = limits_for(type_code, HELICOPTER)
    heli._checklist = lambda *args, **kwargs: None
    return heli, owner


def _names(owner):
    return [name for name, _value in owner.sent]


def _values(owner, name):
    return [value for event, value in owner.sent if event == name]


# -- 1. engine failure detection -------------------------------------------


def test_twin_all_out_is_detected_with_a_missing_combustion_slot_at_flight_nr():
    state = SimpleNamespace(
        on_ground=False, rotor_rpm_pct=99.0, engine_count=2,
        engines_running=False, eng2_combustion=None)
    heli, _owner = _heli()

    # The reported formation is persistent, not a one-frame flicker.
    assert not heli._engine_lost(state)          # starts the debounce
    assert not heli._engine_lost(state)          # still inside the 2s window
    heli._engine_lost_since = time.monotonic() - 2.1
    assert heli._engine_lost(state)


def test_engine_loss_triggers_autorotation_while_rotor_is_still_at_flight_nr():
    state = SimpleNamespace(
        connected=True, on_ground=False, rotor_rpm_pct=99.0,
        altitude_agl_ft=500.0, altitude_ft=500.0,
        indicated_airspeed_kt=65.0, ground_speed_kt=65.0,
        vertical_speed_fpm=-500.0, heading_true=90.0, track_true=90.0,
        has_position=False, rotor_lateral_trim_pct=0.0,
        engine_count=2, engines_running=False, eng2_combustion=None)
    heli, owner = _heli(stage="cruise", state=state)
    heli._engine_lost_since = time.monotonic() - 3.0
    heli._last_tick = 0.0

    heli.tick(state)

    assert heli.state.stage == "autorotate"
    owner._declare_emergency.assert_called_once()


def test_one_lit_engine_is_not_an_all_engines_out_failure():
    state = SimpleNamespace(
        on_ground=False, rotor_rpm_pct=99.0, engine_count=2,
        engines_running=False, eng2_combustion=True)
    heli, _owner = _heli()
    heli._engine_lost_since = time.monotonic() - 3.0
    assert not heli._engine_lost(state)
    assert heli._engine_lost_since == 0.0


# -- 2. heading 000 is a real heading --------------------------------------


def test_assigned_heading_zero_is_not_treated_as_unassigned():
    state = SimpleNamespace(heading_true=90.0, has_position=False)
    session = SimpleNamespace(assigned_heading=0.0)
    heli, _owner = _heli(session=session)
    heli.session = session

    assert heli._desired_track(state) == pytest.approx(0.0)
    heli.state.stage = "landing"
    heli._land_hdg = 0.0
    assert heli._desired_track(state) == pytest.approx(0.0)


def test_fly_holds_a_north_heading_with_pedals():
    state = SimpleNamespace(
        on_ground=False, altitude_ft=500.0, altitude_agl_ft=500.0,
        vertical_speed_fpm=0.0, indicated_airspeed_kt=60.0,
        ground_speed_kt=60.0, heading_true=90.0, track_true=90.0,
        has_position=False, rotor_lateral_trim_pct=0.0,
        rotor_rpm_pct=100.0, engines_running=True, engine_count=1)
    session = SimpleNamespace(assigned_heading=0.0)
    heli, owner = _heli(stage="cruise", state=state, session=session)
    heli.session = session

    heli._fly(state, alt_target=1000.0, ias_target=60.0, vs_target=0.0,
              throttle=hm.THROTTLE_CRUISE)

    pedals = _values(owner, PEDAL_SET)
    assert pedals and any(value != 0 for value in pedals)


def test_autorotation_steers_toward_a_north_heading():
    state = SimpleNamespace(
        on_ground=False, altitude_agl_ft=500.0, altitude_ft=500.0,
        vertical_speed_fpm=-1000.0, indicated_airspeed_kt=65.0,
        ground_speed_kt=65.0, heading_true=90.0, track_true=90.0,
        has_position=False, rotor_lateral_trim_pct=0.0,
        rotor_rpm_pct=95.0, engines_running=False, engine_count=1)
    session = SimpleNamespace(assigned_heading=0.0)
    heli, owner = _heli(stage="autorotate", state=state, session=session)
    heli.session = session

    heli._autorotate(state)

    pedals = _values(owner, PEDAL_SET)
    assert pedals and any(value != 0 for value in pedals)


def test_sync_afcs_accepts_heading_zero():
    state = SimpleNamespace(autopilot=True, latitude=45.0, longitude=5.0)
    heli, owner = _heli(state=state)
    heli._cat_profile = SimpleNamespace(afcs_capable=True)
    owner._dir = Mock()

    heli._sync_afcs(state, alt_ft=2000.0, hdg_true=0.0, ias_kt=80.0)

    owner._dir.heading.assert_called_once_with(0.0)
    owner._dir.altitude.assert_called_once_with(2000.0)
    owner._dir.speed.assert_called_once_with(80.0)


# -- 3. envelope protection survives the fast inner loop --------------------


def test_protection_latch_is_kept_by_the_fast_inner_loop():
    sim = SimpleNamespace(
        _values={
            "pitch_deg": 0.0, "bank_deg": 0.0,
            "pitch_rate_degs": 0.0, "roll_rate_degs": 0.0,
            "vertical_speed_fpm": 0.0, "yaw_rate_degs": 0.0,
        },
        _lock=None)
    state = SimpleNamespace(
        on_ground=False, eng_torque_pct=105.0, rotor_rpm_pct=100.0,
        g_force=1.0, unavailable=())
    heli, owner = _heli(state=state, sim=sim)
    heli._limits = SimpleNamespace(
        tq_takeoff_pct=100.0, nr_min_pct=95.0, nr_max_pct=104.0,
        itt_idle_c=0.0)
    heli._fast_active = True
    heli._fast_until = time.monotonic() + 5.0
    heli._fast_coll = 55.0
    heli._fast_trim_long = -1500.0
    heli._fast_att_long = False
    heli._fast_att_lat = False
    heli._fast_pedal_live = False
    heli._fast_bias_lat = 0.0

    heli._protect(state, vs=0.0, ias=150.0, agl=1000.0)
    # Torque protection eases collective to 42%, overspeed protection
    # commands full aft cyclic (6000 axis units).
    assert heli._fast_coll == pytest.approx(42.0)
    assert heli._fast_trim_long == pytest.approx(float(hm.CYCLIC_MAX))

    owner.sent.clear()
    heli._fast_tick()

    # MSFS collective axis is the documented unipolar 0..16384 mapping.
    assert _values(owner, COLLECTIVE_SET)[-1] == int(
        round(42.0 / 100.0 * 16384.0))
    assert _values(owner, CYCLIC_LONG_SET)[-1] == hm.CYCLIC_MAX


# -- 4. shutdown secures electrics in the realistic order -------------------


def _shutdown_state(*, running, rpm):
    return SimpleNamespace(
        on_ground=True, ground_speed_kt=0.0, rotor_rpm_pct=rpm,
        engines_running=running, engine_count=1, eng_itt_c=0.0,
        rotor_brake_available=False)


def test_engine_out_landing_secures_avionics_and_battery_without_engine_stop():
    heli, owner = _heli(stage="shutdown")
    owner._checklists_settled = lambda: True
    state = _shutdown_state(running=False, rpm=0.0)

    heli._shutdown(state)

    names = _names(owner)
    assert b"AVIONICS_MASTER_SET" in names
    assert b"MASTER_BATTERY_SET" in names
    assert ENGINE_STOP not in names
    assert heli.state.stage == "done"


def test_shutdown_waits_for_engine_rotor_and_checklist_before_electrics():
    settled = {"ok": True}
    heli, owner = _heli(stage="shutdown")
    owner._checklists_settled = lambda: settled["ok"]
    heli.state.shutdown_at = time.monotonic() - 130.0  # cooled

    running = _shutdown_state(running=True, rpm=60.0)
    heli._shutdown(running)
    names = _names(owner)
    assert ENGINE_STOP in names
    assert b"AVIONICS_MASTER_SET" not in names
    assert b"MASTER_BATTERY_SET" not in names
    assert heli.state.stage == "shutdown"

    # The engine has stopped but the rotor is still spinning down.
    spinning = _shutdown_state(running=False, rpm=45.0)
    heli._shutdown(spinning)
    names = _names(owner)
    assert b"AVIONICS_MASTER_SET" not in names
    assert b"MASTER_BATTERY_SET" not in names
    assert heli.state.stage == "shutdown"

    # Rotor stopped, but the shutdown checklist is still running.
    settled["ok"] = False
    stopped = _shutdown_state(running=False, rpm=0.0)
    heli._shutdown(stopped)
    names = _names(owner)
    assert b"AVIONICS_MASTER_SET" not in names
    assert b"MASTER_BATTERY_SET" not in names
    assert heli.state.stage == "shutdown"

    # Checklist settled: electrics off and the leg is finished promptly.
    settled["ok"] = True
    heli._shutdown(stopped)
    names = _names(owner)
    assert names.count(ENGINE_STOP) == 1
    assert b"AVIONICS_MASTER_SET" in names
    assert b"MASTER_BATTERY_SET" in names
    assert heli.state.stage == "done"


# -- 5. chained legs reset rotor scratch ------------------------------------


def _session(type_code="R22", dest_lat=45.0, dest_lon=5.0):
    return SimpleNamespace(
        aircraft=SimpleNamespace(type_code=type_code, title="Robinson R22"),
        destination=SimpleNamespace(
            lat=dest_lat, lon=dest_lon, elev_ft=0.0, ident="DEST"),
        cruise_altitude_ft=3000.0, phase=None, ifr=False)


def test_chained_leg_resets_waypoint_and_rotor_scratch():
    state_now = SimpleNamespace(
        service_ceiling_ft=14000.0, design_cruise_alt_ft=0.0,
        barber_pole_kt=0.0, design_vc_kt=0.0, connected=False,
        on_ground=True, altitude_agl_ft=0.0, indicated_airspeed_kt=0.0,
        altitude_ft=0.0)
    owner = _Owner(state=state_now, session=_session())
    heli = RotorcraftFlight(owner)
    heli.begin(_session())

    heli._heli_wp_index = 4
    heli._hover_stable_at = time.monotonic()
    heli._rotor_green_since = time.monotonic()
    heli._spin_unload = True
    heli._capture_pitch_trim = -500.0
    heli._capture_vs_trim = 40.0
    heli._engine_lost_since = time.monotonic()
    heli._departure_release = True
    heli._fast_protect_coll = 42.0

    waypoints = [
        SimpleNamespace(lat=46.0, lon=5.0),
        SimpleNamespace(lat=47.0, lon=5.0),
    ]
    owner.brain = SimpleNamespace(
        route=SimpleNamespace(fixes=waypoints))
    second = _session(dest_lat=40.0, dest_lon=10.0)
    heli.begin(second)

    assert heli._heli_wp_index == 0
    assert heli._hover_stable_at == 0.0
    assert heli._rotor_green_since == 0.0
    assert heli._spin_unload is False
    assert heli._capture_pitch_trim == 0.0
    assert heli._capture_vs_trim == 0.0
    assert heli._engine_lost_since == 0.0
    assert heli._departure_release is False
    assert heli._fast_protect_coll is None

    # The second route has fewer fixes than the first leg's advanced
    # index: the bearing must come from waypoint zero, not the arrival.
    heli.state.stage = "cruise"

    class _Positioned:
        has_position = True
        latitude, longitude = 45.0, 5.0
        heading_true = 90.0

        @staticmethod
        def distance_to(lat, lon):
            return 10.0

        @staticmethod
        def bearing_to(lat, lon):
            if lat == pytest.approx(46.0):
                return 45.0
            return 100.0

    track_state = _Positioned()
    assert heli._desired_track(track_state) == pytest.approx(45.0)
    assert heli._heli_wp_index == 0
