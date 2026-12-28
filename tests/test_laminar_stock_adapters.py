"""Tests for stock Laminar aircraft adapters beyond the King Air."""

from __future__ import annotations

import pytest

from meridianatc.atc.ap import FlightDirector
from meridianatc.sim import models
from meridianatc.sim.adapters import (
    CitationXAdapter,
    LaminarB738Adapter,
    SikorskyS76Adapter,
    adapter_for,
)


class _FakeXPlaneSim:
    def __init__(self, model: str) -> None:
        self.source = "xplane"
        self.connected = True
        self._model = model
        self._values: dict[str, float] = {}
        self.drefs: list[tuple[str, float]] = []
        self.writes: list[tuple[str, float]] = []
        self.web_commands: list[tuple[str, float]] = []
        self.events: list[tuple[bytes, int]] = []

    def _web_command(self, command: str, duration: float = 0.0) -> bool:
        self.web_commands.append((command, duration))
        return True

    def _command(self, command: str, duration: float = 0.0) -> bool:
        return self._web_command(command, duration)

    def _send(self, name: bytes, value: int = 0) -> bool:
        self.events.append((name, value))
        return True

    def _dref(self, path: str, value: float) -> bool:
        self.drefs.append((path, value))
        return True

    def set_variable(self, name: str, value: float, unit: str | None = None) -> bool:
        self.writes.append((name, value))
        return True


def test_xp_model_key_matches_laminar_s76_with_windows_and_posix_paths():
    assert models.xp_model_key(
        "Aircraft/Laminar Research/Sikorsky S-76/S-76C.acf",
        "Sikorsky S-76C",
    ) == "laminar_s76"
    assert models.xp_model_key(
        r"Aircraft\Laminar Research\Sikorsky S-76\S-76C.acf",
        "S-76C",
    ) == "laminar_s76"
    assert models.xp_model_key(
        "Aircraft/Extra Aircraft/Sikorsky S-76/S-76C.acf",
        "Sikorsky S-76C",
    ) == ""


def test_adapter_for_registers_laminar_s76():
    director = FlightDirector(_FakeXPlaneSim("laminar_s76"))
    assert isinstance(adapter_for("laminar_s76", director), SikorskyS76Adapter)


@pytest.mark.parametrize("engine,position,path,lever", [
    (1, 1, "laminar/s76/controls/fuel_lever_L", 1.0),   # ALL -> direct left
    (1, 2, "laminar/s76/controls/fuel_lever_L", 1.0),   # left -> direct left
    (1, 3, "laminar/s76/controls/fuel_lever_L", 3.0),   # right -> crossfeed
    (1, 0, "laminar/s76/controls/fuel_lever_L", 0.0),
    (2, 1, "laminar/s76/controls/fuel_lever_R", 1.0),   # ALL -> direct right
    (2, 3, "laminar/s76/controls/fuel_lever_R", 1.0),   # right -> direct right
    (2, 2, "laminar/s76/controls/fuel_lever_R", 3.0),   # left -> crossfeed
    (2, 0, "laminar/s76/controls/fuel_lever_R", 0.0),
])
def test_s76_fuel_selector_writes_move_the_custom_physical_levers(
        engine, position, path, lever):
    sim = _FakeXPlaneSim("laminar_s76")
    director = FlightDirector(sim)

    assert director.write(f"FUEL TANK SELECTOR:{engine}", float(position)) is True

    assert sim.drefs == [(path, lever)]
    assert sim.writes == []


def test_xp_model_key_matches_laminar_citation_x():
    assert models.xp_model_key(
        "Aircraft/Laminar Research/Cessna Citation X/CitationX.acf",
        "Cessna Citation X",
    ) == "laminar_citx"
    assert models.xp_model_key(
        r"Aircraft\Laminar Research\Cessna Citation X\CitationX.acf",
        "Citation X",
    ) == "laminar_citx"
    assert models.xp_model_key(
        "Aircraft/Extra Aircraft/Cessna Citation X/CitationX.acf",
        "Cessna Citation X",
    ) == ""


def test_adapter_for_registers_laminar_citation_x():
    director = FlightDirector(_FakeXPlaneSim("laminar_citx"))
    assert isinstance(adapter_for("laminar_citx", director), CitationXAdapter)


def test_citation_x_starter_is_a_held_custom_button_not_a_one_shot():
    sim = _FakeXPlaneSim("laminar_citx")
    director = FlightDirector(sim)

    assert director.starter(True, 1) is True
    assert sim.web_commands == [
        ("laminar/CitX/engine/cmd_starter_left", 0.3)]
    assert not sim.events

    assert director.starter(False, 1) is True
    assert sim.web_commands[-1] == (
        "laminar/CitX/engine/cmd_starter_stop", 0.2)
    assert not sim.events


def test_xp_model_key_matches_laminar_b738_without_catching_zibo():
    assert models.xp_model_key(
        "Aircraft/Laminar Research/Boeing 737-800/B738.acf",
        "Boeing 737-800",
    ) == "laminar_b738"
    assert models.xp_model_key(
        r"Aircraft\Laminar Research\Boeing 737-800\B738.acf",
        "737-800",
    ) == "laminar_b738"
    assert models.xp_model_key(
        "Aircraft/Extra Aircraft/B737-800X/B738.acf",
        "Boeing 737-800X",
    ) == "zibo_738"


def test_adapter_for_registers_laminar_b738():
    director = FlightDirector(_FakeXPlaneSim("laminar_b738"))
    assert isinstance(adapter_for("laminar_b738", director), LaminarB738Adapter)


def test_b738_repeated_starter_calls_do_not_toggle_grd_back_off():
    sim = _FakeXPlaneSim("laminar_b738")
    sim._values["alias:b738_starter1"] = 0.0
    director = FlightDirector(sim)

    assert director.starter(True, 1) is True
    assert sim.web_commands == [("sim/starters/engage_starter_1", 0.0)]

    sim._values["alias:b738_starter1"] = -1.0
    assert director.starter(True, 1) is True
    assert sim.web_commands == [("sim/starters/engage_starter_1", 0.0)]


def test_b738_starter_cut_moves_the_physical_knob_out_of_grd():
    sim = _FakeXPlaneSim("laminar_b738")
    sim._values["alias:b738_starter2"] = -1.0
    director = FlightDirector(sim)

    assert director.starter(False, 2) is True
    assert sim.web_commands == [("laminar/B738/knob/starter2_up", 0.0)]

    sim.web_commands.clear()
    sim._values["alias:b738_starter2"] = 0.0
    assert director.starter(False, 2) is True
    assert sim.web_commands == []
