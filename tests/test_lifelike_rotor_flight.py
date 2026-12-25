"""Regression tests for rotorcraft flight-handling realism fixes.

Covers envelope protection outside ``_fly``, H-V-aware departure, the
type-scheduled autorotation with relight recovery, the fast-loop
collective ceiling, learned/per-type pedal handling, TOD/helipad/wind
consistency, and the castoring-wheel catalog flag.
"""
from __future__ import annotations

import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc import aircraft_catalog
from meridianatc.atc import autonomous_heli as hm
from meridianatc.atc.aircraft_class import HELICOPTER
from meridianatc.atc.autonomous import AutonomousState
from meridianatc.atc.autonomous_heli import (
    AXIS_MAX,
    COLLECTIVE_SET,
    HELI_THROTTLE_SET,
    PEDAL_SET,
    THROTTLE_CLIMB,
    THROTTLE_CRUISE,
    HeliState,
    RotorcraftFlight,
    collective_unipolar_value,
    heli_profile_for,
)
from meridianatc.atc.powerplant import limits_for
from meridianatc.sim.source import SimConnectSource
from meridianatc.sim.state import AircraftState

APPROACH_PHASE = None


class _Owner:
    def __init__(self, session=None, sim=None, adapt=None, state=None):
        self.config = SimpleNamespace(
            immersion=SimpleNamespace(autonomous_pid=False),
            flight=SimpleNamespace(aircraft_type=""))
        self.session = session or SimpleNamespace(
            aircraft=SimpleNamespace(type_code="B407", title="Bell 407"),
            destination=None, taxi_path=None, phase=None,
            cleared_takeoff=True, cleared_landing=True,
            assigned_altitude_ft=None, assigned_heading=None,
            assigned_speed_kt=None, current_station=None, pending=None,
            ifr=False)
        self.sim = sim
        self._adapt = adapt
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

    def _send(self, name, value=0):
        self.sent.append((name, value))
        return True

    @staticmethod
    def _engines_out(state):
        count = int(getattr(state, "engine_count", 0) or 0)
        flags = hm.combustion(state)
        if count > 0:
            flags = flags[:count]
        published = [flag for flag in flags if flag is not None]
        return sum(1 for flag in published if not flag), len(published)


def _heli(stage="cruise", type_code="B407", state=None, session=None,
          sim=None, adapt=None, profile=None):
    owner = _Owner(session=session, sim=sim, adapt=adapt, state=state)
    heli = RotorcraftFlight(owner)
    heli.state = HeliState(
        stage=stage, stage_entered_at=time.monotonic(), coll_trim=50.0,
        ias_approach_kt=60.0)
    heli._profile = profile or heli_profile_for(type_code)
    heli._limits = limits_for(type_code, HELICOPTER)
    heli._checklist = lambda *args, **kwargs: None
    heli._last_state = state
    return heli, owner


def _values(owner, name):
    return [value for event, value in owner.sent if event == name]


def _keys(owner):
    return [call.kwargs.get("key") for call in owner._emit.call_args_list]


# -- 1. envelope protection outside _fly -----------------------------------


def test_hover_deck_runs_torque_protection_even_on_the_ground():
    state = AircraftState(
        connected=True, on_ground=True, rotor_rpm_pct=100.0,
        engines_running=True, engine_count=1, collective_position=50.0,
        eng_torque_pct=105.0, heading_true=90.0, ground_speed_kt=0.0,
        vertical_speed_fpm=0.0)
    heli, owner = _heli(stage="hover", type_code="B407", state=state)
    heli.state.coll_trim = 50.0
    heli._last_state = state
    heli._hover(state)
    coll = _values(owner, COLLECTIVE_SET)
    assert coll, "hover path must write a protected collective"
    assert coll[-1] < collective_unipolar_value(50.0)
    assert "autonomous.rotorcraft.torque" in _keys(owner)


def test_weightoff_capture_branch_runs_envelope_protection():
    state = AircraftState(
        connected=True, on_ground=False, rotor_rpm_pct=100.0,
        engines_running=True, engine_count=1, collective_position=60.0,
        eng_torque_pct=105.0, altitude_agl_ft=4.0,
        vertical_speed_fpm=20.0, heading_true=90.0,
        ground_speed_kt=1.0)
    heli, owner = _heli(stage="hover", type_code="B407", state=state)
    heli.state.coll_trim = 50.0
    heli._last_state = state
    heli._weightoff_at = time.monotonic() - 2.0
    heli._liftoff_coll = 60.0
    heli._lift_coll = 60.0
    heli._lift_coll_at = time.monotonic()
    heli._hold_hover(state)
    coll = _values(owner, COLLECTIVE_SET)
    assert coll and coll[-1] < collective_unipolar_value(50.0)
    assert "autonomous.rotorcraft.torque" in _keys(owner)


def test_hover_capture_protects_max_vertical_speed_and_ias():
    state = AircraftState(
        connected=True, on_ground=False, rotor_rpm_pct=100.0,
        engines_running=True, engine_count=1, collective_position=55.0,
        altitude_agl_ft=8.0, vertical_speed_fpm=4000.0,
        indicated_airspeed_kt=30.0, heading_true=90.0,
        ground_speed_kt=0.0)
    heli, owner = _heli(stage="hover", type_code="B407", state=state)
    heli._apply_envelope_guard(state)
    coll = _values(owner, COLLECTIVE_SET)
    assert coll and coll[-1] < collective_unipolar_value(50.0)


def test_climb_enforces_takeoff_power_airspeed_ceiling():
    heli, _owner = _heli(stage="climb", type_code="H125")
    heli._fly = Mock()
    state = AircraftState(
        connected=True, on_ground=False, altitude_ft=1000.0,
        altitude_agl_ft=500.0, indicated_airspeed_kt=20.0,
        ground_speed_kt=20.0, vertical_speed_fpm=300.0,
        heading_true=90.0, track_true=90.0)
    heli.state.cruise_alt_ft = 3000.0
    heli.state.ias_cruise_kt = 130.0
    heli._climb(state)
    kw = heli._fly.call_args.kwargs
    assert kw["ias_target"] == pytest.approx(40.0)
    assert kw["throttle"] <= THROTTLE_CLIMB

    # Once at the ceiling the takeoff rating is relinquished for
    # max-continuous power so the cruise target is legal.
    state.indicated_airspeed_kt = 45.0
    heli._climb(state)
    kw2 = heli._fly.call_args.kwargs
    assert kw2["throttle"] <= THROTTLE_CRUISE


# -- 2. H-V-aware departure ------------------------------------------------


def test_departure_climbs_vertically_before_transition_acceleration():
    heli, _owner = _heli(stage="departure", type_code="R22",
                         profile=heli_profile_for("R22"))
    heli._fly = Mock()
    low = AircraftState(
        connected=True, on_ground=False, altitude_agl_ft=10.0,
        indicated_airspeed_kt=5.0, vertical_speed_fpm=0.0)
    heli._departure(low)
    kw = heli._fly.call_args.kwargs
    assert kw["vs_target"] > 0.0
    assert kw["ias_target"] <= 1.0
    assert kw["agl_target"] >= heli._departure_safe_agl_ft() - 20.0

    at_knee = AircraftState(
        connected=True, on_ground=False, altitude_agl_ft=320.0,
        indicated_airspeed_kt=5.0, vertical_speed_fpm=300.0)
    heli._departure(at_knee)
    kw2 = heli._fly.call_args.kwargs
    assert kw2["ias_target"] > 1.0
    assert kw2["vs_target"] > 0.0
    assert kw2["agl_target"] >= 320.0


def test_medium_twin_uses_a_higher_hv_knee_than_a_light_single():
    light = _heli(stage="departure", type_code="R22",
                  profile=heli_profile_for("R22"))[0]
    twin = _heli(stage="departure", type_code="S76",
                 profile=heli_profile_for("S76"))[0]
    assert twin._departure_safe_agl_ft() > light._departure_safe_agl_ft()
    assert light._departure_safe_agl_ft() >= 300.0
    assert twin._departure_safe_agl_ft() >= 400.0


# -- 3. type-scheduled autorotation and relight recovery -------------------


def _autorotate_pct(heli, state):
    recorded = []
    heli._collective = lambda pct: recorded.append(float(pct)) or True
    heli._autorotate(state)
    return recorded[-1]


def test_autorotation_flare_collective_matches_type_profile():
    state = AircraftState(
        connected=True, on_ground=False, altitude_agl_ft=5.0,
        indicated_airspeed_kt=45.0, vertical_speed_fpm=-500.0,
        rotor_rpm_pct=100.0, engines_running=False, engine_count=1,
        heading_true=90.0)
    r22, _ = _heli(stage="autorotate", type_code="R22",
                   profile=heli_profile_for("R22"), state=state)
    s76, _ = _heli(stage="autorotate", type_code="S76",
                   profile=heli_profile_for("S76"), state=state)
    light_pull = _autorotate_pct(r22, state)
    twin_pull = _autorotate_pct(s76, state)
    assert light_pull < 35.0
    assert twin_pull > 60.0
    assert twin_pull - light_pull > 25.0
    assert twin_pull < 95.0


def test_autorotation_pull_is_limited_by_low_nr_and_raised_by_sink():
    heli, _ = _heli(stage="autorotate", type_code="R22",
                    profile=heli_profile_for("R22"))
    low_nr = AircraftState(
        connected=True, on_ground=False, altitude_agl_ft=5.0,
        indicated_airspeed_kt=45.0, vertical_speed_fpm=-600.0,
        rotor_rpm_pct=75.0, engines_running=False, engine_count=1,
        heading_true=90.0)
    healthy_nr = AircraftState(
        connected=True, on_ground=False, altitude_agl_ft=5.0,
        indicated_airspeed_kt=45.0, vertical_speed_fpm=-600.0,
        rotor_rpm_pct=100.0, engines_running=False, engine_count=1,
        heading_true=90.0)
    low_pull = _autorotate_pct(heli, low_nr)
    healthy_pull = _autorotate_pct(heli, healthy_nr)
    assert low_pull < healthy_pull - 3.0

    high_sink = AircraftState(
        connected=True, on_ground=False, altitude_agl_ft=5.0,
        indicated_airspeed_kt=45.0, vertical_speed_fpm=-2400.0,
        rotor_rpm_pct=100.0, engines_running=False, engine_count=1,
        heading_true=90.0)
    assert _autorotate_pct(heli, high_sink) > healthy_pull


def test_autorotation_relight_restores_flight_idle_and_exits():
    heli, owner = _heli(stage="autorotate", type_code="R22",
                        profile=heli_profile_for("R22"))
    heli._autorotate_from = "cruise"
    state = AircraftState(
        connected=True, on_ground=False, altitude_agl_ft=500.0,
        indicated_airspeed_kt=65.0, vertical_speed_fpm=-800.0,
        rotor_rpm_pct=100.0, engines_running=True, engine_count=1,
        heading_true=90.0)
    heli._autorotate(state)
    assert heli.state.stage != "autorotate"
    assert heli.state.stage in ("climb", "approach")
    throttle = _values(owner, HELI_THROTTLE_SET)
    assert throttle and throttle[-1] > -16383


def test_autorotation_does_not_cut_throttle_when_engine_still_burns():
    heli, owner = _heli(stage="autorotate", type_code="R22",
                        profile=heli_profile_for("R22"))
    state = AircraftState(
        connected=True, on_ground=False, altitude_agl_ft=50.0,
        indicated_airspeed_kt=40.0, vertical_speed_fpm=-600.0,
        rotor_rpm_pct=95.0, engines_running=True, engine_count=1,
        heading_true=90.0)
    heli._autorotate(state)
    assert heli.state.stage == "autorotate"
    throttle = _values(owner, HELI_THROTTLE_SET)
    assert throttle and throttle[-1] > -16383


# -- 4. fast loop collective ceiling ---------------------------------------


def test_fast_attitude_loop_does_not_clip_high_collective_to_65():
    sim = SimpleNamespace(
        _values={
            "pitch_deg": 0.0, "bank_deg": 0.0,
            "pitch_rate_degs": 0.0, "roll_rate_degs": 0.0,
            "vertical_speed_fpm": 0.0, "yaw_rate_degs": 0.0,
        },
        _lock=None)
    heli, owner = _heli(stage="hover", type_code="B412", sim=sim)
    heli._fast_active = True
    heli._fast_until = time.monotonic() + 5.0
    heli._fast_coll = 88.0
    heli._fast_trim_long = -1000.0
    heli._fast_att_long = False
    heli._fast_att_lat = False
    heli._fast_pedal_live = False
    heli._fast_bias_lat = 0.0
    heli._fast_protect_coll = None
    heli._fast_tick()
    coll = _values(owner, COLLECTIVE_SET)
    assert coll[-1] == collective_unipolar_value(88.0)
    assert coll[-1] > collective_unipolar_value(65.0)

    owner.sent.clear()
    heli._fast_coll = 100.0
    heli._fast_tick()
    assert _values(owner, COLLECTIVE_SET)[-1] == collective_unipolar_value(100.0)


def test_fast_attitude_loop_keeps_low_ground_idle_floor():
    sim = SimpleNamespace(
        _values={
            "pitch_deg": 0.0, "bank_deg": 0.0,
            "pitch_rate_degs": 0.0, "roll_rate_degs": 0.0,
            "vertical_speed_fpm": 0.0, "yaw_rate_degs": 0.0,
        },
        _lock=None)
    heli, owner = _heli(stage="hover", type_code="B412", sim=sim)
    heli._fast_active = True
    heli._fast_until = time.monotonic() + 5.0
    heli._fast_coll = 6.0
    heli._fast_trim_long = 0.0
    heli._fast_att_long = False
    heli._fast_att_lat = False
    heli._fast_pedal_live = False
    heli._fast_bias_lat = 0.0
    heli._fast_protect_coll = None
    heli._fast_tick()
    assert _values(owner, COLLECTIVE_SET)[-1] == collective_unipolar_value(10.0)


# -- 5. learned deck authority, torque feedforward, pedal fallback/flip -----


def _deck_state(**kw):
    base = AircraftState(
        connected=True, on_ground=True, rotor_rpm_pct=100.0,
        engines_running=True, engine_count=1, collective_position=5.0,
        heading_true=80.0, ground_speed_kt=0.0, yaw_rate_degs=0.0,
        pitch_deg=0.0, bank_deg=0.0, pitch_rate_degs=0.0,
        roll_rate_degs=0.0, eng_torque_pct=0.0, unavailable=())
    for key, value in kw.items():
        setattr(base, key, value)
    return base


def test_deck_heading_uses_learned_authority_not_hardcoded_s76():
    state = _deck_state(collective_position=5.0)
    heli_low, owner_low = _heli(stage="hover", type_code="R22", state=state)
    heli_high, owner_high = _heli(stage="hover", type_code="R22", state=state)
    heli_low._deck_hdg = 90.0
    heli_high._deck_hdg = 90.0
    heli_low._pedal_authority_b = {0: 20.0}
    heli_high._pedal_authority_b = {0: 80.0}
    heli_low._hold_deck_heading(state)
    heli_high._hold_deck_heading(state)
    low_pedal = abs(_values(owner_low, PEDAL_SET)[-1])
    high_pedal = abs(_values(owner_high, PEDAL_SET)[-1])
    assert low_pedal > high_pedal
    assert low_pedal > 0


def test_turbine_type_gets_conservative_torque_feedforward():
    state = _deck_state(collective_position=45.0)
    heli, owner = _heli(stage="hover", type_code="B407", state=state)
    heli._deck_hdg = 80.0
    heli._lift_coll = 45.0
    heli._yaw_trim_err = 0.0
    heli._hold_deck_heading(state)
    pedal = _values(owner, PEDAL_SET)[-1]
    assert pedal != 0
    # Clockwise rotor direction published by the sim flips the pedal sense.
    state.prop_rotation_dirs = (1.0,)
    heli2, owner2 = _heli(stage="hover", type_code="B407", state=state)
    heli2._deck_hdg = 80.0
    heli2._lift_coll = 45.0
    heli2._yaw_trim_err = 0.0
    heli2._hold_deck_heading(state)
    assert _values(owner2, PEDAL_SET)[-1] * pedal < 0


def test_manual_pedal_flip_survives_begin_on_simconnect():
    class _Adapt:
        enabled = True
        signs = {"pedals": 0}

        def __init__(self):
            self.vals = {"pedals.flip": 1.0}

        def value(self, name, default=0.0):
            return self.vals.get(name, default)

        def set(self, name, value):
            self.vals[name] = value

        def learn(self, *args, **kwargs):
            pass

        def learn_votes(self, *args, **kwargs):
            pass

    session = SimpleNamespace(
        aircraft=SimpleNamespace(type_code="S76", title="Sikorsky S-76C"),
        destination=None, cruise_altitude_ft=3000.0, phase=None, ifr=False)
    sim = SimConnectSource.__new__(SimConnectSource)
    adapt = _Adapt()
    owner = _Owner(session=session, sim=sim, adapt=adapt)
    heli = RotorcraftFlight(owner)
    heli.begin(session)
    assert heli._pedal_flip is True
    assert adapt.vals["pedals.flip"] == 1.0
    assert hm._pedal_dir(heli) == -1


def test_tail_rotor_fallback_carries_full_signed_travel():
    sim = SimConnectSource.__new__(SimConnectSource)
    heli, owner = _heli(sim=sim)

    def only_rudder(name, value=0):
        owner.sent.append((name, value))
        return name == b"AXIS_RUDDER_SET"

    owner._send_event = only_rudder
    heli._pedal_output = None
    heli._send_tail_rotor(-12000, immediate=True)
    heli._pedal_output = None
    heli._send_tail_rotor(12000, immediate=True)
    rudder = _values(owner, b"AXIS_RUDDER_SET")
    assert rudder == [-12000, 12000]

    # Last resort unipolar tail-rotor axis spans its full range.
    heli2, owner2 = _heli(sim=sim)

    def only_tail(name, value=0):
        owner2.sent.append((name, value))
        return name == hm.TAIL_ROTOR_SET

    owner2._send_event = only_tail
    heli2._pedal_output = None
    heli2._send_tail_rotor(-AXIS_MAX, immediate=True)
    heli2._pedal_output = None
    heli2._send_tail_rotor(AXIS_MAX, immediate=True)
    tail = _values(owner2, hm.TAIL_ROTOR_SET)
    assert tail[0] == 0
    assert tail[1] == AXIS_MAX


# -- 6. TOD, destination coordinates, helipad, and into-wind landing --------


def _nav_session(**kw):
    base = SimpleNamespace(
        aircraft=SimpleNamespace(type_code="B407", title="Bell 407"),
        destination=SimpleNamespace(lat=45.0, lon=5.0, elev_ft=0.0,
                                    ident="DEST"),
        cruise_altitude_ft=3000.0, phase=None, ifr=False,
        assigned_altitude_ft=None, assigned_heading=0.0,
        assigned_speed_kt=None, cleared_takeoff=True, cleared_landing=True,
        current_station=None, pending=None)
    for key, value in kw.items():
        setattr(base, key, value)
    return base


def test_cruise_tod_is_computed_from_altitude_speed_and_descent():
    session = _nav_session()
    state = SimpleNamespace(
        connected=True, has_position=True, latitude=45.0, longitude=5.0,
        altitude_ft=6000.0, altitude_agl_ft=6000.0,
        heading_true=0.0, track_true=0.0, ground_speed_kt=100.0,
        indicated_airspeed_kt=100.0, vertical_speed_fpm=0.0,
        rotor_rpm_pct=100.0, engines_running=True, engine_count=1,
        unavailable=())
    distance = {"nm": 10.0}
    state.distance_to = lambda lat, lon: distance["nm"]
    state.bearing_to = lambda lat, lon: 0.0
    heli, owner = _heli(stage="cruise", type_code="B407", session=session,
                        state=state)
    heli._fly = Mock()
    heli.state.pattern_alt_ft = 800.0
    heli.state.cruise_alt_ft = 6000.0
    heli.state.ias_cruise_kt = 100.0
    heli._cruise(state)
    assert heli.state.stage == "cruise"
    distance["nm"] = 8.0
    heli._cruise(state)
    assert heli.state.stage == "descent"


def test_destination_at_zero_latitude_is_not_treated_as_missing():
    state = SimpleNamespace(
        has_position=True, latitude=0.95, longitude=10.0,
        heading_true=180.0,
        distance_to=lambda lat, lon: 4.2 if (lat, lon) == (0.0, 10.0) else -1,
        bearing_to=lambda lat, lon: 180.0 if (lat, lon) == (0.0, 10.0) else 0.0)
    heli, _owner = _heli(stage="cruise")
    heli.state.dest_lat = 0.0
    heli.state.dest_lon = 10.0
    assert heli._distance_nm(state) == pytest.approx(4.2)
    assert heli._destination_point() == (0.0, 10.0)


def test_helipad_coordinate_is_used_consistently_by_begin_and_track():
    session = _nav_session(destination=SimpleNamespace(
        lat=45.0, lon=5.0, helipad_lat=45.25, helipad_lon=5.75,
        elev_ft=100.0, ident="PAD"))
    owner = _Owner(session=session, state=None)
    heli = RotorcraftFlight(owner)
    heli.begin(session)
    assert heli.state.dest_lat == pytest.approx(45.25)
    assert heli.state.dest_lon == pytest.approx(5.75)

    state = SimpleNamespace(
        has_position=True, latitude=45.0, longitude=5.0,
        heading_true=90.0, track_true=90.0, altitude_ft=3000.0,
        altitude_agl_ft=2900.0, ground_speed_kt=80.0,
        indicated_airspeed_kt=80.0, vertical_speed_fpm=0.0,
        rotor_rpm_pct=100.0, engines_running=True, engine_count=1,
        unavailable=(),
        distance_to=lambda lat, lon: 2.5 if (lat, lon) == (45.25, 5.75) else 99.0,
        bearing_to=lambda lat, lon: 77.0 if (lat, lon) == (45.25, 5.75) else 10.0)
    heli.state.stage = "cruise"
    session.assigned_heading = None
    assert heli._distance_nm(state) == pytest.approx(2.5)
    assert heli._desired_track(state) == pytest.approx(77.0)


def test_landing_turns_into_wind_and_warns_past_type_limit():
    state = AircraftState(
        connected=True, on_ground=False, altitude_agl_ft=15.0,
        vertical_speed_fpm=-100.0, ground_speed_kt=0.0,
        indicated_airspeed_kt=0.0, heading_true=135.0, track_true=135.0,
        ambient_wind_direction=270.0,
        ambient_wind_velocity=45.0, rotor_rpm_pct=100.0,
        engines_running=True, engine_count=1)
    heli, owner = _heli(stage="landing", type_code="R22",
                        profile=heli_profile_for("R22"), state=state)
    heli._fly = Mock()
    heli._landing(state)
    assert heli._land_hdg == pytest.approx(270.0)
    assert heli._desired_track(state) == pytest.approx(270.0)
    assert "autonomous.rotorcraft.wind_limit" in _keys(owner)


# -- 7. catalog castoring flag ---------------------------------------------


def test_catalog_exposes_castoring_flag_for_wheeled_rotorcraft():
    wheeled = aircraft_catalog.profile_for(
        "S76", "Sikorsky S-76C",
        state=AircraftState(type_code="S76", castoring_wheel=True))
    assert wheeled.gear_kind == "wheeled_retract"
    assert wheeled.castoring is True
    not_castor = aircraft_catalog.profile_for(
        "S76", "Sikorsky S-76C",
        state=AircraftState(type_code="S76", castoring_wheel=False))
    assert not_castor.gear_kind == "wheeled_retract"
    assert not_castor.castoring is False
    skid = aircraft_catalog.profile_for(
        "R22", "Robinson R22 Beta II",
        state=AircraftState(type_code="R22", castoring_wheel=True))
    assert skid.gear_kind == "skid"
    assert skid.castoring is False


def test_rotor_direction_table_matches_the_real_airframe_sense():
    """Clockwise-from-above Airbuses/Guimbal need right pedal; American,
    Sikorsky, EC135/EC145, AW109/AW139 and Westland counter-clockwise
    rotors need left pedal."""
    expected = {
        "R22": -1.0, "R44": -1.0, "R66": -1.0, "B407": -1.0,
        "H125": 1.0, "AS50": 1.0, "EC30": 1.0, "H160": 1.0,
        "CBRI": 1.0,
        "EC35": -1.0, "EC45": -1.0, "H145": -1.0,
        "A109": -1.0, "A139": -1.0,
        "S76": -1.0, "S61": -1.0, "CH53": -1.0,
        "AS32": 1.0, "EC25": 1.0, "H225": 1.0,
    }
    for code, sign in expected.items():
        heli, _owner = _heli(type_code=code)
        state = AircraftState(type_code=code)
        assert hm._torque_pedal_sign(heli, state) == sign, code
    # A supplied rotor direction still answers first (existing sim
    # convention): +1 clockwise flips the Bell 407 from left to right.
    heli, _owner = _heli(type_code="B407")
    flipped = AircraftState(type_code="B407", prop_rotation_dirs=(1.0,))
    assert hm._torque_pedal_sign(heli, flipped) == 1.0
