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


def test_parking_brake_writes_the_panel_detents_once():
    d = _Director()
    path = "Colimata/CON_CC_BRAKES_lever_i"
    assert colimata.parking_brake(d, True)
    assert colimata.parking_brake(d, True)
    assert colimata.parking_brake(d, False)
    assert d.sim.writes == [(path, 2.0), (path, 0.0)]


def test_parking_brake_readback_prevents_a_redundant_write():
    d = _Director(aliases={"parking_brake": 2})
    assert colimata.parking_brake(d, True)
    assert d.sim.writes == []
    assert colimata.parking_brake(d, False)
    assert d.sim.writes == [("Colimata/CON_CC_BRAKES_lever_i", 0.0)]


def test_throttles_write_all_panel_levers_in_percent_once():
    d = _Director()
    assert colimata.throttles(d, 0.5)
    assert colimata.throttles(d, 0.5)
    expected = [
        (f"Colimata/CON_CC_THRO_position_eng{n}_pct_f", 50.0)
        for n in (1, 2, 3, 4)
    ] + [("Colimata/CON_CC_THRO_position_pct_f", 50.0)]
    assert d.sim.writes == expected


def test_throttle_readback_prevents_redundant_writes():
    d = _Director(aliases={
        "con_throttle": 25.0,
        "con_throttle1": 25.0,
        "con_throttle2": 25.0,
        "con_throttle3": 25.0,
        "con_throttle4": 25.0,
    })
    assert colimata.throttles(d, 0.25)
    assert d.sim.writes == []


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


def test_start_engines_reads_engine_one_combustion_from_engines_running():
    class State:
        engines_running = True
        eng_n2_pct = 0.0
        eng2_n2_pct = 0.0
        eng3_n2_pct = 0.0
        eng4_n2_pct = 0.0
        eng2_combustion = False
        eng3_combustion = False
        eng4_combustion = False

    d = _Director()
    assert colimata.start_engines(d, State())
    writes = set(d.sim.writes)
    # Engine one is already burning: it is not re-cranked, and its HP cock
    # is open, while engine two is the next engine in the start order.
    assert ("Colimata/CON_RP_ENG_sw_hp_eng_1_i", 1.0) in writes
    assert ("Colimata/CON_EG_LL_sw_eng1_start_valve_i", 0.0) in writes
    assert ("Colimata/CON_EG_LL_sw_eng1_start_valve_i", 2.0) not in writes
    assert ("Colimata/CON_EG_LL_sw_eng2_start_valve_i", 2.0) in writes
    assert ("Colimata/CON_RP_ENG_sw_hp_eng_2_i", 1.0) not in writes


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


def test_start_engines_restores_systems_behind_each_running_engine():
    d = _Director(aliases={
        "con_n2_1": 67.0, "con_n2_2": 67.0,
        "con_n2_3": 67.0, "con_n2_4": 67.0,
    })
    assert colimata.start_engines(d)
    for n in (1, 2, 3, 4):
        assert (f"Colimata/CON_EG_ELEC_sw_gen_sel_{n}_i", 1.0) in d.sim.writes
        assert (f"Colimata/CON_EG_ELEC2_sw_tru_{n}_i", 0.0) in d.sim.writes
        assert (f"Colimata/CON_EG_BLEED_sw_cond_valve_{n}_i", 1.0) in d.sim.writes
    for hyd in ("pump_1_green", "pump_2_green", "pump_2_yellow",
                "pump_4_yellow", "pump_3_blue", "pump_4_blue"):
        assert (f"Colimata/CON_EG_HYD_sw_{hyd}_i", 2.0) in d.sim.writes


def test_direct_normal_systems_write_the_physical_panel_positions():
    d = _Director()
    assert colimata.batteries(d, True)
    assert colimata.generators(d, True)
    assert colimata.hydraulic_pumps(d, True)
    assert colimata.engine_anti_ice(d, True)
    assert colimata.probe_heat(d, True)
    assert colimata.window_heat(d, True)
    assert colimata.signs(d, True)
    writes = set(d.sim.writes)
    assert ("Colimata/CON_EG_ELEC2_sw_BATTERY_1_i", 0.0) in writes
    assert ("Colimata/CON_EG_ELEC2_sw_BATTERY_2_i", 0.0) in writes
    for n in (1, 2, 3, 4):
        assert (f"Colimata/CON_EG_ELEC_sw_gen_sel_{n}_i", 1.0) in writes
        assert (f"Colimata/CON_EG_ELEC2_sw_tru_{n}_i", 0.0) in writes
        assert (f"Colimata/CON_RP_ICE_sw_eng{n}_IGV_i", 1.0) in writes
    for hyd in ("pump_1_green", "pump_2_green", "pump_2_yellow",
                "pump_4_yellow", "pump_3_blue", "pump_4_blue"):
        assert (f"Colimata/CON_EG_HYD_sw_{hyd}_i", 2.0) in writes
    for side in ("L", "R"):
        assert (f"Colimata/CON_RF_LIGHTS_sw_wshield_deice_{side}_i", 1.0) in writes
        assert (f"Colimata/CON_RF_LIGHTS_sw_visor_deice_{side}_i", 1.0) in writes
        assert (f"Colimata/CON_RF_LIGHTS_sw_demist_{side}_i", 1.0) in writes
    assert ("Colimata/CON_RP_ROOF_sw_press_heat_1_i", 1.0) in writes
    assert ("Colimata/CON_RP_LIGHT_sw_fasten_seatblts_i", 1.0) in writes
    assert ("Colimata/CON_RP_LIGHT_sw_no_smoking_i", 1.0) in writes


def test_exterior_lights_drive_the_extend_and_on_switches():
    d = _Director()
    assert colimata.exterior_light(d, "landing", True)
    assert colimata.exterior_light(d, "taxi", True)
    assert colimata.exterior_light(d, "turn", True)
    assert colimata.exterior_light(d, "nav", True)
    for n in (1, 2):
        assert (f"Colimata/CON_RF_LIGHTS_sw_main_land_{n}_ext_i", 1.0) in d.sim.writes
        assert (f"Colimata/CON_RF_LIGHTS_sw_main_land_{n}_on_i", 1.0) in d.sim.writes
        assert (f"Colimata/CON_RF_LIGHTS_sw_land_taxi_{n}_ext_i", 1.0) in d.sim.writes
        assert (f"Colimata/CON_RF_LIGHTS_sw_land_taxi_{n}_on_i", 1.0) in d.sim.writes
        assert (f"Colimata/CON_RF_LIGHTS_sw_taxi_turn_{n}_i", 1.0) in d.sim.writes
    assert ("Colimata/CON_RP_LIGHT_sw_acf_nav_i", 1.0) in d.sim.writes
    assert not colimata.exterior_light(d, "cabin", True)


def test_transponder_mode_follows_the_simulator_enum():
    d = _Director()
    assert colimata.transponder(d, mode=5)
    writes = dict(d.sim.writes)
    # Ground mode: transponder on, but not asserting Mode C altitude.
    assert writes["Colimata/CON_CC_TRANS_sw_on_stby_i"] == 1.0
    assert writes["Colimata/CON_CC_TRANS_sw_alt_on_off_i"] == 0.0

    d = _Director()
    assert colimata.transponder(d, mode=1)
    writes = dict(d.sim.writes)
    assert writes["Colimata/CON_CC_TRANS_sw_on_stby_i"] == 0.0
    assert writes["Colimata/CON_CC_TRANS_sw_alt_on_off_i"] == 0.0

    d = _Director()
    assert colimata.transponder(d, mode=4)
    writes = dict(d.sim.writes)
    assert writes["Colimata/CON_CC_TRANS_sw_on_stby_i"] == 1.0
    assert writes["Colimata/CON_CC_TRANS_sw_alt_on_off_i"] == 1.0


def test_exterior_light_names_are_case_insensitive():
    d = _Director()
    assert colimata.exterior_light(d, " Landing ", True)
    assert ("Colimata/CON_RF_LIGHTS_sw_main_land_1_on_i", 1.0) in d.sim.writes
    assert not colimata.exterior_light(d, " Wing ", True)


def test_transponder_wipers_and_emergency_controls_are_explicit():
    d = _Director()
    assert colimata.transponder(d, mode=4, code="1207")
    assert colimata.wipers(d, 2)
    assert colimata.oxygen(d, True)
    assert colimata.brake_fans(d, True)
    assert colimata.fire_handle(d, 2, True)
    assert colimata.fire_extinguisher(d, 2, 1, True)
    assert colimata.ground_service(d, "stairs", True)
    writes = set(d.sim.writes)
    assert ("Colimata/CON_CC_TRANS_sw_on_stby_i", 1.0) in writes
    assert ("Colimata/CON_CC_TRANS_sw_alt_on_off_i", 1.0) in writes
    for wheel, digit in zip(("1000", "0100", "0010", "0001"), "1207", strict=False):
        assert (f"Colimata/CON_CC_TRANS_code_{wheel}_i", float(digit)) in writes
    assert ("Colimata/CON_CC_WIPERS_mode_L_i", 2.0) in writes
    assert ("Colimata/CON_CC_WIPERS_mode_R_i", 2.0) in writes
    assert ("Colimata/CON_EG_LL_sw_oxygen_i", 1.0) in writes
    assert ("Colimata/CON_EG_CPR_sw_brake_fans_i", 1.0) in writes
    assert ("Colimata/CON_RF_FIRE_handle_2_i", 1.0) in writes
    assert ("Colimata/CON_RF_FIRE_handle_2_shot_1_i", 1.0) in writes
    assert ("Colimata/CON_VEH_sw_load_stairs_i", 1.0) in writes
    assert not colimata.transponder(d, code="1299")
    assert not colimata.wipers(d, 3)
    assert not colimata.fire_handle(d, 5, True)
    assert not colimata.ground_service(d, "catering-cart", True)


def test_a_refused_command_reports_failure():
    d = _Director(fail=True)
    assert not colimata.startup(d)
    assert not colimata.gear(d, True)


def test_surface_catalogue_contains_the_complete_live_dataref_set():
    from meridianatc.atc.colimata_surface import BY_PATH, coverage

    census = coverage()
    assert census["total"] == 2269
    assert len(BY_PATH) == 2269
    assert census["operable_controls"] > 800
    assert census["indicator"] > 600
    assert "Colimata/CON_CC_BRAKES_lever_i" in BY_PATH
    assert "Colimata/CON_EG_LL_sw_aics_4_i" in BY_PATH
    assert "Colimata/CON_GS_CKPT_sw_wxr_L_mode_i" in BY_PATH


def test_surface_resolver_accepts_full_paths_and_stable_keys():
    from meridianatc.atc.colimata_surface import resolve

    by_path = resolve("Colimata/CON_CC_BRAKES_lever_i")
    by_key = resolve("cc_brakes_lever_i")
    assert by_path is by_key
    assert by_path.kind == "control"
    assert by_path.value_type == "int"


def test_panel_control_writes_a_catalogued_scalar_control():
    d = _Director()
    assert colimata.panel_control(d, "cc_brakes_lever_i", 2)
    assert colimata.panel_control(
        d, "Colimata/CON_GS_CKPT_sw_wxr_L_mode_i", 3)
    assert d.sim.writes == [
        ("Colimata/CON_CC_BRAKES_lever_i", 2.0),
        ("Colimata/CON_GS_CKPT_sw_wxr_L_mode_i", 3.0),
    ]


def test_panel_control_refuses_unknown_indicators_and_arrays():
    d = _Director()
    assert not colimata.panel_control(d, "not_a_real_switch", 1)
    assert not colimata.panel_control(
        d, "Colimata/CON_IP_AIRSPEED_FLAG_OFF_i", 1)
    assert not colimata.panel_control(
        d, "Colimata/CON_A_ENG_fan_deg_vf", 1)
    assert d.sim.writes == []


def test_every_source_colimata_dataref_is_in_the_surface_catalogue():
    import re
    from pathlib import Path

    from meridianatc.atc.colimata_surface import BY_PATH

    root = Path(__file__).parents[1]
    source = "\n".join(
        path.read_text(encoding="utf-8")
        for path in (root / "meridianatc").rglob("*.py")
    )
    referenced = set(re.findall(r"[\"'](Colimata/CON_[A-Za-z0-9_]+)[\"']", source))
    missing = sorted(path for path in referenced if path not in BY_PATH)
    assert missing == []
