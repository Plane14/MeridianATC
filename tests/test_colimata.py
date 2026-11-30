"""Colimata Concorde FXP model automation.

The command paths are verified against the plugin's published surface in
docs/colimata-concorde-reverse-engineering.md: every one carries the
doubled namespace segment the plugin actually registers.
"""

from __future__ import annotations

from meridianatc.atc import colimata


class _Sim:
    def __init__(self, fail: bool = False):
        self.commands: list[str] = []
        self.fail = fail

    def _command(self, command: str):
        if self.fail:
            return False
        self.commands.append(command)
        return True


class _Director:
    def __init__(self, fail: bool = False, aliases: dict | None = None):
        self.sim = _Sim(fail)
        self._model = "colimata_concorde"
        self._aliases = aliases or {}
        self._colimata_sent: dict = {}

    def _xp_alias(self, attr: str):
        return self._aliases.get(attr)


def test_is_colimata():
    assert colimata.is_colimata(_Director())
    other = _Director()
    other._model = "zibo_738"
    assert not colimata.is_colimata(other)


def test_vfe_startup_uses_doubled_namespace():
    d = _Director()
    assert colimata.startup(d)
    assert d.sim.commands == ["Colimata/Concorde_FXP/VFE/VFE/ACF_startup"]


def test_vfe_shutdown_uses_doubled_namespace():
    d = _Director()
    assert colimata.shutdown(d)
    assert d.sim.commands == ["Colimata/Concorde_FXP/VFE/VFE/ACF_shutdown"]


def test_trim_modes_follow_the_phase():
    d = _Director()
    assert colimata.trim_for_phase(d, "takeoff")
    assert colimata.trim_for_phase(d, "cruise")
    assert colimata.trim_for_phase(d, "landing")
    assert d.sim.commands == [
        "Colimata/Concorde_FXP/VFE/VFE/Trim_to_TAKEOFF",
        "Colimata/Concorde_FXP/VFE/VFE/Trim_to_FLIGHT",
        "Colimata/Concorde_FXP/VFE/VFE/Trim_to_LANDING",
    ]


def test_trim_unknown_phase_sends_nothing():
    d = _Director()
    assert not colimata.trim_for_phase(d, "error")
    assert d.sim.commands == []


def test_align_ins_commands_all_three_units():
    d = _Director()
    assert colimata.align_ins(d)
    assert d.sim.commands == [
        "Colimata/Concorde_FXP/EGNER/EGNER/INS1_quickalign",
        "Colimata/Concorde_FXP/EGNER/EGNER/INS2_quickalign",
        "Colimata/Concorde_FXP/EGNER/EGNER/INS3_quickalign",
    ]


def test_nose_drives_down_toward_the_takeoff_position():
    d = _Director(aliases={"con_nose_deg": 0.0})
    assert colimata.nose_for_flap_position(d, 0.25)
    assert all(c == "Colimata/Concorde_FXP/SW/SW/nose_visor_1_DOWN"
               for c in d.sim.commands)


def test_nose_drives_up_toward_retracted():
    d = _Director(aliases={"con_nose_deg": 12.5})
    assert colimata.nose_for_flap_position(d, 0.0)
    assert all(c == "Colimata/Concorde_FXP/SW/SW/nose_visor_1_UP"
               for c in d.sim.commands)


def test_nose_at_target_presses_nothing():
    d = _Director(aliases={"con_nose_deg": 12.3})
    assert colimata.nose_for_flap_position(d, 1.0)
    assert d.sim.commands == []


def test_reheat_toggle_is_not_pressed_when_already_lit():
    d = _Director(aliases={"con_reheat1": 1})
    assert colimata.reheat(d, True)
    assert d.sim.commands == []


def test_reheat_toggle_pressed_once_when_cold():
    d = _Director(aliases={"con_reheat1": 0})
    assert colimata.reheat(d, True)
    assert d.sim.commands == ["Colimata/Concorde_FXP/ENG/ENG/reheat_toggle"]
    # The remembered state answers the repeat: a toggle pulsed every
    # tick would flicker the reheat for the whole roll.
    assert colimata.reheat(d, True)
    assert d.sim.commands == ["Colimata/Concorde_FXP/ENG/ENG/reheat_toggle"]


def test_reversers_are_explicit_commands():
    d = _Director()
    assert colimata.reversers(d, True)
    assert colimata.reversers(d, False)
    assert d.sim.commands == [
        "Colimata/Concorde_FXP/ENG/ENG/reverser_open",
        "Colimata/Concorde_FXP/ENG/ENG/reverser_close",
    ]


def test_wheelbrakes_rejects_unknown_settings():
    d = _Director()
    assert not colimata.wheelbrakes(d, "MEDIUM")
    assert colimata.wheelbrakes(d, "FULL")
    assert d.sim.commands == ["Colimata/Concorde_FXP/SW/SW/Wheelbrakes_FULL"]


def test_gear_uses_explicit_commands():
    d = _Director()
    assert colimata.gear(d, True)
    assert colimata.gear(d, False)
    assert d.sim.commands == [
        "Colimata/Concorde_FXP/SW/SW/Landing_gear_down",
        "Colimata/Concorde_FXP/SW/SW/Landing_gear_up",
    ]


def test_start_engines_follows_the_documented_order():
    d = _Director()
    assert colimata.start_engines(d)
    first_engine = [c for c in d.sim.commands if "ENG_1" in c or "Eng_1" in c]
    pumps = first_engine.index(
        "Colimata/Concorde_FXP/EGNER/EGNER/ENG_1_fuel_pumps_to")
    crank = first_engine.index(
        "Colimata/Concorde_FXP/ENG/ENG/Eng_1_starter_TOGGLE")
    hp = first_engine.index(
        "Colimata/Concorde_FXP/ENG/ENG/Eng_1_HP_TOGGLE")
    ignition = first_engine.index(
        "Colimata/Concorde_FXP/ENG/ENG/Eng_1_CTY_TOGGLE")
    assert pumps < crank < hp < ignition


def test_a_refused_command_reports_failure():
    d = _Director(fail=True)
    assert not colimata.startup(d)
    assert not colimata.gear(d, True)
