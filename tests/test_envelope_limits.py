"""Commanded speeds respect configuration limits as well as the red line."""

from types import SimpleNamespace

import pytest

from meridianatc.atc import flying
from meridianatc.atc.autonomous import AutonomousFlight


def _fo(cls):
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo._perf = flying.AIRLINER
    fo._aircraft_class = cls
    return fo


def _state(**kw):
    base = dict(
        pressurization_capable=True, pressure_altitude_ft=20000.0,
        altitude_ft=20000.0, cabin_altitude_ft=5000.0,
        oxygen_capacity_liters=0.0, oxygen_remaining_liters=0.0,
        oxygen_on=False, unavailable=(), type_code="", engine_type=5,
        barber_pole_kt=350.0, design_vc_kt=350.0, design_vs1_kt=120.0,
        design_vs0_kt=105.0, flaps_detents=5, flaps_index=0,
        mach_max_operate=0.82, barber_pole_mach=0.82,
        service_ceiling_ft=39000.0, design_cruise_alt_ft=39000.0,
        gear_down=False)
    base.update(kw)
    return SimpleNamespace(**base)


def test_extended_flaps_cap_a_commanded_speed():
    fo = _fo("airliner")
    clean = fo._safe_speed(_state(), 300.0)
    flapped = fo._safe_speed(_state(flaps_index=2), 300.0)
    assert clean == pytest.approx(300.0)
    assert flapped == pytest.approx(250.0)


def test_retractable_gear_down_caps_a_commanded_speed_but_fixed_gear_does_not():
    airliner = _fo("airliner")
    light = _fo("piston_single")
    assert airliner._safe_speed(_state(gear_down=True), 300.0) == pytest.approx(265.0)
    assert light._safe_speed(_state(gear_down=True), 180.0) == pytest.approx(180.0)


def test_the_airframes_own_flap_and_gear_speeds_beat_the_class_fallbacks():
    fo = _fo("airliner")
    state = _state(flaps_index=2, gear_down=True,
                   flap_max_kt=230.0, gear_max_kt=270.0)
    lim = fo._limits(state)
    assert lim["flap_max_kt"] == pytest.approx(230.0)
    assert lim["gear_max_kt"] == pytest.approx(270.0)
    assert fo._safe_speed(state, 280.0) == pytest.approx(230.0)


def test_the_reference_speed_red_line_caps_the_command_below_the_barber_pole():
    fo = _fo("airliner")
    state = _state(max_indicated_kt=320.0)
    assert fo._limits(state)["max_ias_kt"] == pytest.approx(320.0)
    assert fo._safe_speed(state, 340.0) == pytest.approx(320.0)


def test_the_king_air_type_stall_figures_beat_incorrect_sim_design_labels():
    """X-Plane's C90B reports design stalls of 100/90 kt while Laminar's
    own manual publishes 89/76. The wrong labels raised the flap-down
    speed floor above the real 100-kt approach speed in live LECO validation."""
    from meridianatc.atc.envelope_model import resolve_envelope
    state = SimpleNamespace(design_vs0_kt=90.0, design_vs1_kt=100.0,
                            total_weight_lb=0.0, max_gross_weight_lb=0.0)
    env = resolve_envelope(icao="BE9L", state=state)
    assert env.vs1_kt == pytest.approx(89.0)
    assert env.vs0_kt == pytest.approx(76.0)


def test_msfs_cruise_alt_is_the_operational_ceiling_under_the_certified_one():
    fo = _fo("airliner")
    state = _state(service_ceiling_ft=43000.0, design_cruise_alt_ft=37000.0)
    assert fo._limits(state)["ceiling_ft"] == pytest.approx(37000.0)
    assert fo._safe_altitude(state, 39000.0) == pytest.approx(37000.0)


def test_gear_extension_gate_uses_vlo_not_vle():
    from unittest.mock import Mock
    fo = _fo("airliner")
    fo.state = SimpleNamespace(gear_gate_warned=False)
    fo._emit = Mock()
    fo._limits = lambda state: {"gear_operate_kt": 200.0,
                                "gear_max_kt": 270.0}

    # 210 kt is below Vle but above Vlo: the gear may remain down at that
    # speed, not be lowered into it.
    assert fo._gear_allowed(_state(indicated_airspeed_kt=210.0)) is False
    assert fo.state.gear_gate_warned is True
    assert fo._gear_allowed(_state(indicated_airspeed_kt=190.0)) is True


def test_safe_speed_floor_uses_the_airframe_published_minimum():
    fo = _fo("piston_single")
    env = SimpleNamespace(min_ias_floor_kt=28.0)
    fo._limits = lambda state: {
        "max_ias_kt": 80.0, "stall_kt": 20.0, "flap_max_kt": 70.0,
        "gear_max_kt": 70.0, "envelope": env,
    }
    # The 45-kt class-wide fallback would raise 25 kt to 45; a slow
    # ultralight/glider's own published floor is the honest minimum.
    assert fo._safe_speed(_state(), 25.0) == pytest.approx(28.0)
    # A larger stall margin still wins over the floor.
    fo._limits = lambda state: {
        "max_ias_kt": 80.0, "stall_kt": 30.0, "flap_max_kt": 70.0,
        "gear_max_kt": 70.0, "envelope": env,
    }
    assert fo._safe_speed(_state(), 25.0) == pytest.approx(39.0)

