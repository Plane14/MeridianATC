"""Contracts for dual-sim capabilities, angle normalization, and model matching."""

from __future__ import annotations

import math

import pytest

from meridianatc.sim.backend import backend_key
from meridianatc.sim.capabilities import capabilities
from meridianatc.sim.models import msfs_model_key, xp_model_key
from meridianatc.sim.state import AircraftState, normalize_angle


def test_capabilities_expose_semantic_descriptors():
    msfs = capabilities("simconnect")
    assert msfs.supports_gsx and msfs.airport_data_source == "simconnect_facilities"
    xp = capabilities("xplane")
    assert not xp.supports_gsx
    assert xp.airport_data_source == "apt_dat"
    assert xp.supports_follow_me and xp.supports_route_overlay and xp.supports_fms_load
    none_caps = capabilities("none")
    assert not none_caps.live and none_caps.traffic_backend == "none"


def test_normalize_angle_uses_explicit_units():
    # Small degrees (e.g. 2.5 deg) must not be misread as radians.
    assert normalize_angle(2.5) == pytest.approx(2.5)
    assert normalize_angle(-2.5) == pytest.approx(357.5)
    assert normalize_angle(math.pi / 2.0, source_is_radians=True) == pytest.approx(90.0)
    assert normalize_angle(370.0) == pytest.approx(10.0)


def test_state_defaults_and_backend_key():
    state = AircraftState()
    assert state.surface_type == -1
    assert state.autothrottle_enabled == -1.0
    assert backend_key("xplane") == "xplane"
    assert backend_key("simconnect") == "simconnect"


def test_model_matching_avoids_substring_false_positives():
    assert xp_model_key("Aircraft/Laminar Research/Cessna 172SP/Cessna_172SP.acf", "C172") != "concorde"
    assert xp_model_key("Aircraft/Custom/N2707X_C172.acf", "C172") != "concorde"
    assert xp_model_key("Aircraft/Custom/RotateTest_C172.acf", "C172") == ""
    assert msfs_model_key("My A2A_Comanche", "PA24") == "a2a"
    assert msfs_model_key("Generic 1-sim_helper", "C172") == ""
