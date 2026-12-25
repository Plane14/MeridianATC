"""Tests for unified AircraftCatalog profiles and multi-family AircraftAdapter dispatch."""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock

from meridianatc.atc import aircraft_catalog, aircraft_class
from meridianatc.sim.adapters import adapter_for
from meridianatc.sim.adapters.airbus import AirbusAdapter
from meridianatc.sim.adapters.boeing import BoeingAdapter
from meridianatc.sim.adapters.concorde import ColimataConcordeAdapter
from meridianatc.sim.adapters.rotorcraft import RotorcraftAdapter
from meridianatc.sim.state import AircraftState


def test_catalog_resolves_fixed_wing_rotorcraft_and_powered_lift():
    be58 = aircraft_catalog.profile_for("BE58", "Beechcraft Baron 58")
    assert be58.flight_mode == "fixed_wing"
    assert be58.propulsion == "piston"
    assert be58.gear_kind == "tricycle"
    assert be58.retractable_gear is True

    r22 = aircraft_catalog.profile_for("R22", "Robinson R22 Beta II")
    assert r22.flight_mode == "rotorcraft"
    assert r22.propulsion == "piston"
    assert r22.gear_kind == "skid"
    assert r22.ifr_capable is False

    s76 = aircraft_catalog.profile_for("S76", "Sikorsky S-76C")
    assert s76.flight_mode == "rotorcraft"
    assert s76.gear_kind == "wheeled_retract"
    assert s76.retractable_gear is True
    assert s76.ifr_capable is True
    assert s76.afcs_capable is True

    alia = aircraft_catalog.profile_for("ALIA", "BETA Technologies ALIA-250")
    assert alia.flight_mode == "powered_lift"
    assert alia.vtol_kind == "lift_cruise"
    assert alia.propulsion == "electric"

    v22 = aircraft_catalog.profile_for("V22", "Bell Boeing V-22 Osprey")
    assert v22.flight_mode == "powered_lift"
    assert v22.vtol_kind == "tiltrotor"
    assert v22.retractable_gear is True

    f35b = aircraft_catalog.profile_for("F35", "Lockheed F-35B STOVL")
    assert f35b.flight_mode == "powered_lift"
    assert f35b.vtol_kind == "stovl"

    ask21 = aircraft_catalog.profile_for("ASK21", "Schleicher ASK 21")
    assert ask21.propulsion == "glider"
    assert ask21.ifr_capable is False


def test_rotorcraft_titles_classify_without_a_designator():
    from meridianatc.sim.source import type_from_title

    for title in ("Robinson R22 Beta II", "Sikorsky S-76C", "Airbus H135",
                  "Bell 206B JetRanger", "Bell UH-1H Huey"):
        assert aircraft_class.classify(title=title).name \
            == aircraft_class.HELICOPTER
    assert aircraft_class.classify(title="Cirrus SR22").name \
        != aircraft_class.HELICOPTER
    assert type_from_title("Robinson R22 Beta II") == "R22"
    assert type_from_title("Robinson R44 Raven II") == "R44"
    assert type_from_title("Sikorsky S-76C") == "S76"
    assert type_from_title("Airbus H135") == "EC35"
    assert type_from_title("Bell 206B JetRanger") == "B06"
    assert type_from_title("Cirrus SR22") == "SR22"


def test_catalog_honors_electric_state_flag():
    evtol = AircraftState(type_code="A250", is_electric=True, is_vtol=True, connected=True)
    prof = aircraft_catalog.profile_for("A250", state=evtol)
    assert prof.propulsion == "electric"
    assert prof.flight_mode == "powered_lift"


def test_baron_b58_alias_resolves_to_the_canonical_profile():
    b58 = aircraft_catalog.profile_for("B58", "Beechcraft Baron 58")
    be58 = aircraft_catalog.profile_for("BE58", "Beechcraft Baron 58")
    assert b58 == be58
    assert b58.icao == "BE58"
    assert b58.propulsion == "piston"
    assert b58.gear_kind == "tricycle"
    assert b58.retractable_gear is True


def test_catalog_uses_title_for_propulsion_without_state():
    alia = aircraft_catalog.profile_for("", "BETA Technologies ALIA-250")
    assert alia.propulsion == "electric"
    glider = aircraft_catalog.profile_for("", "Schleicher ASK 21")
    assert glider.propulsion == "glider"


def test_boeing_reset_clears_the_autopilot_debounce():
    sim = SimpleNamespace(_command=Mock(return_value=True),
                          _state=SimpleNamespace(autopilot=None))
    adapter = BoeingAdapter(SimpleNamespace(sim=sim), model="zibo_738")
    assert adapter.autopilot(True) is True
    assert adapter._last_ap is not None
    adapter.reset()
    assert adapter._last_ap is None


def test_adapter_factory_dispatches_all_families():
    director = Mock()
    assert isinstance(adapter_for("fenix", director), AirbusAdapter)
    assert isinstance(adapter_for("pmdg_737", director), BoeingAdapter)
    assert isinstance(adapter_for("taog", director), RotorcraftAdapter)
    assert isinstance(adapter_for("colimata_concorde", director), ColimataConcordeAdapter)
