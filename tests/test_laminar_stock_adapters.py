"""Tests for stock Laminar aircraft adapters beyond the King Air."""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from meridianatc.atc.ap import FlightDirector
from meridianatc.sim import models
from meridianatc.sim.adapters import (
    CH53EAdapter,
    CitationXAdapter,
    LaminarB738Adapter,
    LaminarB747Adapter,
    LaminarMD82Adapter,
    SikorskyS76Adapter,
    VisionSF50Adapter,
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


def test_xp_model_key_matches_laminar_sf50():
    assert models.xp_model_key(
        "Aircraft/Laminar Research/Cirrus Vision SF50/SF50.acf",
        "Cirrus Vision SF50",
    ) == "laminar_sf50"
    assert models.xp_model_key(
        r"Aircraft\Laminar Research\Cirrus Vision SF50\SF50.acf",
        "SF50",
    ) == "laminar_sf50"


def test_adapter_for_registers_laminar_sf50():
    director = FlightDirector(_FakeXPlaneSim("laminar_sf50"))
    assert isinstance(adapter_for("laminar_sf50", director), VisionSF50Adapter)


def test_sf50_start_uses_ignition_knob_then_physical_start_button():
    sim = _FakeXPlaneSim("laminar_sf50")
    director = FlightDirector(sim)

    assert director.write("TURB ENG IGNITION SWITCH:1", 1.0) is True
    assert sim.web_commands == [("laminar/SF50/ignition_up", 0.0)]

    sim.web_commands.clear()
    assert director.starter(True, 1) is True
    assert sim.web_commands == [
        ("laminar/SF50/ignition_up", 0.0),
        ("laminar/SF50/eng_start_stop_toggle", 0.0),
    ]
    assert not sim.events

    assert director.starter(True, 1) is True
    assert len(sim.web_commands) == 2


def test_sf50_starter_cut_does_not_turn_the_run_knob_off():
    sim = _FakeXPlaneSim("laminar_sf50")
    sim._state = SimpleNamespace(eng_n2_pct=58.0, starter_active=True)
    director = FlightDirector(sim)

    assert director.write("TURB ENG IGNITION SWITCH:1", 0.0) is True
    assert director.starter(False, 1) is True
    assert sim.web_commands == []


def test_sf50_aborted_crank_uses_the_ignition_selector():
    sim = _FakeXPlaneSim("laminar_sf50")
    sim._state = SimpleNamespace(eng_n2_pct=18.0, starter_active=True)
    director = FlightDirector(sim)

    assert director.starter(False, 1) is True
    assert sim.web_commands == [("laminar/SF50/ignition_down", 0.0)]


def test_xp_model_key_matches_laminar_md82():
    assert models.xp_model_key(
        "Aircraft/Laminar Research/McDonnell Douglas MD-82/MD82.acf",
        "McDonnell Douglas MD-82",
    ) == "laminar_md82"
    assert models.xp_model_key(
        r"Aircraft\Laminar Research\McDonnell Douglas MD-82\MD82.acf",
        "MD-82",
    ) == "laminar_md82"


def test_adapter_for_registers_laminar_md82():
    director = FlightDirector(_FakeXPlaneSim("laminar_md82"))
    assert isinstance(adapter_for("laminar_md82", director), LaminarMD82Adapter)


def test_md82_starter_is_a_short_overlapping_hold_not_a_one_shot():
    sim = _FakeXPlaneSim("laminar_md82")
    director = FlightDirector(sim)

    assert director.starter(True, 1) is True
    assert sim.web_commands == [("sim/starters/engage_starter_1", 2.4)]
    assert director.starter(True, 1) is True
    assert sim.web_commands == [("sim/starters/engage_starter_1", 2.4)]

    assert director.starter(False, 1) is True
    assert sim.web_commands == [("sim/starters/engage_starter_1", 2.4)]
    assert not sim.events


def test_xp_model_key_matches_ch53e():
    assert models.xp_model_key(
        "Aircraft/Extra Aircraft/CH-53E-XP12/CH-53E.acf",
        "CH-53E",
    ) == "ch53e"
    assert models.xp_model_key(
        r"Aircraft\Extra Aircraft\CH-53E-XP12\CH-53E.acf",
        "CH-53E Sea Stallion",
    ) == "ch53e"


def test_adapter_for_registers_ch53e():
    director = FlightDirector(_FakeXPlaneSim("ch53e"))
    assert isinstance(adapter_for("ch53e", director), CH53EAdapter)


def test_ch53_starter_holds_the_physical_spring_loaded_selector():
    sim = _FakeXPlaneSim("ch53e")
    director = FlightDirector(sim)

    assert director.starter(True, 2) is True
    assert sim.web_commands == [("CH53/CMND/Engine2_up", 2.4)]
    assert director.starter(True, 2) is True
    assert sim.web_commands == [("CH53/CMND/Engine2_up", 2.4)]

    assert director.starter(False, 2) is True
    assert sim.web_commands == [("CH53/CMND/Engine2_up", 2.4)]
    assert not sim.events


def test_xp_model_key_matches_laminar_b747():
    assert models.xp_model_key(
        "Aircraft/Extra Aircraft/Boeing B747-400/B747-400.acf",
        "Boeing 747-400",
    ) == "laminar_b747"
    assert models.xp_model_key(
        r"Aircraft\Extra Aircraft\Boeing B747-400\B747-400.acf",
        "747-400",
    ) == "laminar_b747"


def test_adapter_for_registers_laminar_b747():
    director = FlightDirector(_FakeXPlaneSim("laminar_b747"))
    assert isinstance(adapter_for("laminar_b747", director), LaminarB747Adapter)


def test_b747_repeated_starter_calls_do_not_toggle_the_switch_back_off():
    sim = _FakeXPlaneSim("laminar_b747")
    sim._values["alias:b747_start1"] = 0.0
    director = FlightDirector(sim)

    assert director.starter(True, 1) is True
    assert sim.web_commands == [
        ("laminar/B747/toggle_switch/engine_start1", 0.0)]

    sim._values["alias:b747_start1"] = 1.0
    assert director.starter(True, 1) is True
    assert sim.web_commands == [
        ("laminar/B747/toggle_switch/engine_start1", 0.0)]


def test_b747_starter_cut_uses_the_idempotent_switch_off_command():
    sim = _FakeXPlaneSim("laminar_b747")
    sim._values["alias:b747_start4"] = 1.0
    director = FlightDirector(sim)

    assert director.starter(False, 4) is True
    assert sim.web_commands == [
        ("laminar/B747/toggle_switch/engine_start4_off", 0.0)]

    sim.web_commands.clear()
    sim._values["alias:b747_start4"] = 0.0
    assert director.starter(False, 4) is True
    assert sim.web_commands == []
