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
        oxygen_on=False, unavailable=(), type_code="A320", engine_type=5,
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
