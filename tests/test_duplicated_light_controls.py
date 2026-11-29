"""Duplicated exterior-light systems are all commanded, not just circuit one."""

from meridianatc.atc.ap import FlightDirector
from meridianatc.sim.xplane import XPlaneSource


class _Sim:
    connected = True

    def __init__(self):
        self.variables = []
        self.events = []

    def set_variable(self, name, value, unit=None):
        self.variables.append((name, value, unit))
        return True

    def _send(self, name, value):
        self.events.append((name, value))
        return True


def test_msfs_landing_light_write_reaches_every_indexed_circuit():
    sim = _Sim()
    assert FlightDirector(sim).landing_light(True)

    names = {name for name, _value, _unit in sim.variables}
    assert "LIGHT LANDING" in names
    assert "LIGHT LANDING:0" in names
    for index in range(1, 17):
        assert f"LIGHT LANDING:{index}" in names
    assert all(value == 1.0 for _name, value, _unit in sim.variables)
    assert (b"LANDING_LIGHTS_ON", 0) in sim.events


def test_xplane_landing_light_write_reaches_all_sixteen_system_slots():
    source = XPlaneSource()
    written = []
    source._dref = lambda path, value: written.append((path, value)) or True

    assert source.set_variable("LIGHT LANDING", 1.0)

    assert ("sim/cockpit2/switches/landing_lights_on", 1.0) in written
    for index in range(16):
        assert (
            f"sim/cockpit2/switches/landing_lights_switch[{index}]", 1.0
        ) in written


def test_msfs_pitot_heat_write_reaches_indexed_switches():
    sim = _Sim()
    assert FlightDirector(sim).pitot_heat(True)

    names = {name for name, _value, _unit in sim.variables}
    assert "PITOT HEAT SWITCH" in names
    assert "PITOT HEAT SWITCH:0" in names
    for index in range(1, 5):
        assert f"PITOT HEAT SWITCH:{index}" in names
    assert (b"PITOT_HEAT_ON", 0) in sim.events


def test_xplane_exit_map_covers_all_ten_door_slots():
    from meridianatc.sim.xplane import WRITABLE

    for index in range(1, 11):
        assert WRITABLE[f"EXIT OPEN:{index}"][0] == f"door{index - 1}"
