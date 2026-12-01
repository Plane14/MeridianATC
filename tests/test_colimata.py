"""Colimata Concorde FXP model automation.

The command paths are verified against the plugin's live published command
catalogue: the family name appears once, not as the doubled ``VFE/VFE``
shape older notes guessed.
"""

from __future__ import annotations

from meridianatc.atc import colimata


class _Sim:
    def __init__(self, fail: bool = False):
        self.commands: list[str] = []
        self.writes: list[tuple[str, float]] = []
        self.fail = fail

    def _command(self, command: str):
        if self.fail:
            return False
        self.commands.append(command)
        return True

    def _dref(self, path: str, value: float):
        if self.fail:
            return False
        self.writes.append((path, float(value)))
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


def test_vfe_startup_uses_the_published_namespace():
    d = _Director()
    assert colimata.startup(d)
    assert d.sim.commands == ["Colimata/Concorde_FXP/VFE/ACF_startup"]


def test_vfe_shutdown_uses_the_published_namespace():
    d = _Director()
    assert colimata.shutdown(d)
    assert d.sim.commands == ["Colimata/Concorde_FXP/VFE/ACF_shutdown"]


def test_trim_modes_follow_the_phase():
    d = _Director()
    assert colimata.trim_for_phase(d, "takeoff")
    assert colimata.trim_for_phase(d, "cruise")
    assert colimata.trim_for_phase(d, "landing")
    assert d.sim.commands == [
        "Colimata/Concorde_FXP/VFE/Trim_to_TAKEOFF",
        "Colimata/Concorde_FXP/VFE/Trim_to_FLIGHT",
        "Colimata/Concorde_FXP/VFE/Trim_to_LANDING",
    ]


def test_trim_unknown_phase_sends_nothing():
    d = _Director()
    assert not colimata.trim_for_phase(d, "error")
    assert d.sim.commands == []


def test_align_ins_selects_align_once_without_command_spam():
    d = _Director()
    assert colimata.align_ins(d)
    assert d.sim.commands == []
    assert d.sim.writes == [
        ("Colimata/CON_CC_INS1_sw_MAIN_mode_i", 2.0),
        ("Colimata/CON_CC_INS2_sw_MAIN_mode_i", 2.0),
        ("Colimata/CON_CC_INS3_sw_MAIN_mode_i", 2.0),
    ]
    before = list(d.sim.writes)
    assert colimata.align_ins(d)
    assert d.sim.writes == before


def test_align_ins_does_not_rewrite_units_already_in_align_or_nav():
    d = _Director(aliases={
        "con_ins1_mode": 2, "con_ins2_mode": 3, "con_ins3_mode": 0})
    assert colimata.align_ins(d)
    assert d.sim.writes == [
        ("Colimata/CON_CC_INS3_sw_MAIN_mode_i", 2.0)]


def test_nose_drives_down_toward_the_takeoff_position():
    d = _Director(aliases={"con_nose_deg": 0.0})
    assert colimata.nose_for_flap_position(d, 0.25)
    assert all(c == "Colimata/Concorde_FXP/SW/nose_visor_1_DOWN"
               for c in d.sim.commands)


def test_nose_drives_up_toward_retracted():
    d = _Director(aliases={"con_nose_deg": 12.5})
    assert colimata.nose_for_flap_position(d, 0.0)
    assert all(c == "Colimata/Concorde_FXP/SW/nose_visor_1_UP"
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
    assert d.sim.commands == ["Colimata/Concorde_FXP/ENG/reheat_toggle"]
    # The remembered state answers the repeat: a toggle pulsed every
    # tick would flicker the reheat for the whole roll.
    assert colimata.reheat(d, True)
    assert d.sim.commands == ["Colimata/Concorde_FXP/ENG/reheat_toggle"]


def test_reheat_live_switch_position_wins_over_the_remembered_press():
    # Regression: a pilot who manually extinguished the reheat after the
    # FO's remembered press was previously overridden by that memory. A
    # toggle command cannot be repeated blind against the live lamp.
    d = _Director(aliases={"con_reheat1": 0})
    assert colimata.reheat(d, True)
    assert d.sim.commands == ["Colimata/Concorde_FXP/ENG/reheat_toggle"]
    # The lamp confirms the commanded state first; only after that is a
    # contradictory lamp evidence of an external hand rather than lag.
    d._aliases["con_reheat1"] = 1
    assert colimata.reheat(d, True)
    assert len(d.sim.commands) == 1
    d._aliases["con_reheat1"] = 0
    assert colimata.reheat(d, True)
    assert d.sim.commands == [
        "Colimata/Concorde_FXP/ENG/reheat_toggle",
        "Colimata/Concorde_FXP/ENG/reheat_toggle",
    ]


def test_reversers_are_explicit_commands():
    d = _Director()
    assert colimata.reversers(d, True)
    assert colimata.reversers(d, False)
    assert d.sim.commands == [
        "Colimata/Concorde_FXP/ENG/reverser_open",
        "Colimata/Concorde_FXP/ENG/reverser_close",
    ]


def test_wheelbrakes_rejects_unknown_settings():
    d = _Director()
    assert not colimata.wheelbrakes(d, "MEDIUM")
    assert colimata.wheelbrakes(d, "FULL")
    assert d.sim.commands == ["Colimata/Concorde_FXP/SW/Wheelbrakes_FULL"]


def test_gear_uses_explicit_commands():
    d = _Director()
    assert colimata.gear(d, True)
    assert colimata.gear(d, False)
    assert d.sim.commands == [
        "Colimata/Concorde_FXP/SW/Landing_gear_down",
        "Colimata/Concorde_FXP/SW/Landing_gear_up",
    ]


def test_start_engines_writes_latched_positions_and_never_toggles_cty():
    d = _Director()
    assert colimata.start_engines(d)
    assert d.sim.commands == []
    paths = [path for path, _ in d.sim.writes]
    assert ("Colimata/CON_VEH_sw_load_gpu_i", 1.0) in d.sim.writes
    assert ("Colimata/CON_EG_ELEC_sw_ground_power_i", 1.0) in d.sim.writes
    for n in (1, 2, 3, 4):
        # Live detents verified on the installed model: crossbleed 1 is
        # OPEN, while feed pumps and engine bleed valves are ON/OPEN at 0.
        assert (f"Colimata/CON_EG_TANK_sw_eng{n}_pump_1_i", 0.0) in d.sim.writes
        assert (f"Colimata/CON_EG_TANK_sw_eng{n}_pump_2_i", 0.0) in d.sim.writes
        assert (f"Colimata/CON_EG_BLEED_sw_cross_bleed_{n}_i", 1.0) in d.sim.writes
        assert (f"Colimata/CON_EG_BLEED_sw_bleed_valve_{n}_i", 0.0) in d.sim.writes
    assert not any("CTY" in path for path in paths)
    # The start is sequential in the documented 2-3-1-4 order rather than
    # dividing the ground unit's bleed air across all four engines. N2 is
    # unreadable in this fake, so the fallback opens HP on the first engine;
    # every position is nevertheless an explicit write rather than a blind
    # toggle that could turn an already-open pump or bleed back off.
    assert ("Colimata/CON_EG_LL_sw_eng2_start_valve_i", 2.0) in d.sim.writes
    assert ("Colimata/CON_RP_ENG_sw_hp_eng_2_i", 1.0) in d.sim.writes
    for n in (1, 3, 4):
        assert (f"Colimata/CON_EG_LL_sw_eng{n}_start_valve_i", 0.0) in d.sim.writes
        assert (f"Colimata/CON_EG_LL_sw_eng{n}_start_valve_i", 2.0) not in d.sim.writes


def test_start_engines_waits_for_twelve_percent_n2_before_hp():
    class State:
        eng_n2_pct = 8.0
        eng2_n2_pct = 8.0
        eng3_n2_pct = 8.0
        eng4_n2_pct = 8.0
        eng_combustion = False
        eng2_combustion = False
        eng3_combustion = False
        eng4_combustion = False

    d = _Director()
    assert colimata.start_engines(d, State())
    assert ("Colimata/CON_RP_ENG_sw_hp_eng_2_i", 1.0) not in d.sim.writes
    State.eng2_n2_pct = 13.0
    d = _Director()
    assert colimata.start_engines(d, State())
    assert ("Colimata/CON_RP_ENG_sw_hp_eng_2_i", 1.0) in d.sim.writes
    assert ("Colimata/CON_RP_ENG_sw_hp_eng_1_i", 1.0) not in d.sim.writes


def test_start_engines_prefers_the_colimata_n2_percent_alias():
    # The stock fallback is ratio-like on this model (0.08 at 8%). The
    # plugin gauge alias is already a per-cent and is the authoritative
    # value for the vendor's 12% HP-cock threshold.
    d = _Director(aliases={"con_n2_2": 8.0})
    assert colimata.start_engines(d)
    assert ("Colimata/CON_RP_ENG_sw_hp_eng_2_i", 1.0) not in d.sim.writes

    d = _Director(aliases={"con_n2_2": 13.0})
    assert colimata.start_engines(d)
    assert ("Colimata/CON_RP_ENG_sw_hp_eng_2_i", 1.0) in d.sim.writes


def test_start_engines_shuts_crossbleeds_once_all_four_run():
    d = _Director(aliases={
        "con_n2_1": 67.0, "con_n2_2": 67.0,
        "con_n2_3": 67.0, "con_n2_4": 67.0,
    })
    assert colimata.start_engines(d)
    for n in (1, 2, 3, 4):
        assert (f"Colimata/CON_EG_BLEED_sw_cross_bleed_{n}_i", 0.0) in d.sim.writes
        assert (f"Colimata/CON_EG_LL_sw_eng{n}_start_valve_i", 0.0) in d.sim.writes
    assert ("Colimata/CON_VEH_sw_load_gpu_i", 0.0) in d.sim.writes
    assert ("Colimata/CON_EG_ELEC_sw_ground_power_i", 0.0) in d.sim.writes


def test_a_refused_command_reports_failure():
    d = _Director(fail=True)
    assert not colimata.startup(d)
    assert not colimata.gear(d, True)
