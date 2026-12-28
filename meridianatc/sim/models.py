"""Which add-on flies, and what its systems are actually called.

Study-level aircraft do not always answer the simulator's stock
variables: FlyByWire's Airbuses keep their overhead pushbuttons in
``L:`` variables, the devinci Concorde and Zibo's 737 keep theirs in
custom datarefs. The state reader's "nothing heard is nothing broken"
rule would then wave every checklist item through, so each known
add-on gets a table that points the same field at the name the model
really publishes. An add-on not in the tables reads the stock names,
exactly as before.

Detection needs no new sim channel: MSFS already reads ``TITLE`` into
``state.title`` and X-Plane reads ``acf_ui_name`` plus
``acf_relative_path`` (``STRINGS``), so a fragment match on those
picks the table -- "flybywire a380x" keys the A380X, the acf path's
``B737-800X`` keys Zibo.

MSFS aliases are keyed by the SimConnect wire name the readers and the
first officer already use ("GENERAL ENG FUEL PUMP SWITCH:1"); the
value is the ``L:`` variable the add-on answers instead. X-Plane read
aliases are keyed by the ``AircraftState`` attribute, write aliases by
the same wire name MSFS uses -- ``XPlaneSource.set_variable`` accepts
those names today. Aliases only ever change where a value comes from:
an add-on that leaves the stock variable live keeps using it, and a
name an add-on does not publish is left out of its table rather than
guessed.
"""

from __future__ import annotations

import re

# Fragments of the sim's own aircraft identity that name the add-on,
# not just the type: the title's "FlyByWire A380X" and the acf path's
# "Devinci_B2707_300/b2707_300.acf". Longest-phrase first where one
# name contains another (fenix a321 before fenix).
MSFS_MODELS: tuple[tuple[str, str], ...] = (
    ("flybywire a380", "fbw_a380x"), ("a380x", "fbw_a380x"),
    ("flybywire", "fbw_a32nx"), ("a32nx", "fbw_a32nx"),
    ("headwind", "fbw_a32nx"),          # A330-900 on the A32NX codebase
    ("fenix a321", "fenix"), ("fenix", "fenix"),
    ("pmdg 737", "pmdg_737"), ("pmdg 747", "pmdg_747"),
    ("pmdg 777", "pmdg_777"),
    ("ifly 737", "ifly_737"), ("ifly_737", "ifly_737"),
    ("inibuilds a310", "ini_a310"), ("inibuilds a350", "ini_a350"),
    ("inibuilds a380", "ini_a380"), ("inibuilds", "inibuilds"),
    ("aerosoft crj", "aerosoft_crj"),
    ("maddog", "leonardo_md82"),
    ("a2a simulations", "a2a"), ("a2a_", "a2a"), ("blacksquare", "blacksquare"),
    ("devinci", "devinci_b2707"), ("b2707", "devinci_b2707"),
    # DC Designs' titles are "DCDesigns_Concorde" and
    # "DCDesigns Concorde <livery>".
    ("dcdesigns concorde", "dcd_concorde"),
    ("dcdesigns_concorde", "dcd_concorde"),
    ("dc designs concorde", "dcd_concorde"),
)

XP_MODELS: tuple[tuple[str, str], ...] = (
    # Colimata's package and acf are both named CONCORDE_FXP.
    ("concorde_fxp", "colimata_concorde"), ("colimata", "colimata_concorde"),
    ("devinci_b2707", "devinci_b2707"), ("b2707", "devinci_b2707"),
    ("mad_a320", "mad_a320"),
    ("737-800x", "zibo_738"), ("zibo", "zibo_738"),
    ("toliss", "toliss"), ("airbusfbw", "toliss"),
    ("flightfactor", "flightfactor"), ("1-sim_", "flightfactor"),
    ("ixeg", "ixeg_733"),
    ("rotate_md80", "rotate_md80"), ("rotate md-80", "rotate_md80"),
    ("rotate-md-80", "rotate_md80"), ("rotate md80", "rotate_md80"),
    ("cl650", "hotstart_cl650"), ("hotstart", "hotstart"),
    ("taog", "taog"), ("nemeth", "nemeth"), ("cowansim", "cowansim"),
    ("ch-53e", "ch53e"),
    ("bell 47g-2", "bell47g2"),
    ("s-97 raider", "s97_raider"),
    ("boeing b747-400", "laminar_b747"),
    ("laminar research/sikorsky s-76", "laminar_s76"),
    ("laminar research/cessna citation x", "laminar_citx"),
    ("laminar research/boeing 737-800", "laminar_b738"),
    ("laminar research/cirrus vision sf50", "laminar_sf50"),
    ("laminar research/mcdonnell douglas md-82", "laminar_md82"),
    ("laminar research/beechcraft king air c90b", "laminar_c90b"),
    # The B1900D package carries a derivative of the same C90 XLua system,
    # down to the laminar/c90 trim-control, inverter and FD dataref names.
    ("b1900d", "laminar_c90b"),
)


def _fragment_matches(fragment: str, text: str) -> bool:
    """Match an add-on fragment on token boundaries so bare words/numbers
    (like ``rotate`` or ``2707``) cannot misclassify unrelated aircraft."""
    if "_" in fragment or "-" in fragment:
        return fragment in text
    pattern = r"(?<![a-z0-9])" + re.escape(fragment) + r"(?![a-z0-9])"
    return re.search(pattern, text) is not None


def msfs_model_key(title: str, model: str = "") -> str:
    """The add-on the title names, or "" for a stock-aircraft model."""
    text = f"{title} {model}".lower()
    for fragment, key in MSFS_MODELS:
        if _fragment_matches(fragment, text):
            return key
    return ""


def xp_model_key(acf_path: str, title: str = "") -> str:
    """The add-on the loaded .acf names, or "" for a stock model.

    The relative path ("Aircraft/Extra Aircraft/Devinci_B2707_300/
    b2707_300.acf") identifies an add-on whose title does not -- the
    MAD A320 calls itself "Airbus A320 Neo" like a stock model would.
    """
    text = f"{acf_path} {title}".replace("\\", "/").lower()
    for fragment, key in XP_MODELS:
        if _fragment_matches(fragment, text):
            return key
    return ""


# ---------------------------------------------------------------------
# MSFS: SimConnect wire name -> the L: variable the add-on answers.
# ---------------------------------------------------------------------

# FlyByWire A32NX/A380X -- the Flight Deck API's pushbutton variables,
# confirmed against the installed A380X package's own var list. FBW
# still drives the stock simvars for generators, starters, ignition,
# lights, gear and flaps, so only the overhead pushbuttons and signs
# need remapping.
# Wire names as the request table and the first officer's write calls
# spell them: the battery is asked without an index, the signs by
# their CABIN ... ALERT names. A32NX_APU_N is an ARINC 429 word, not a
# number -- the RAW variant is the plain percent. The transponder is
# deliberately not aliased: the FBW mode knob's enum (0 STBY, 1 AUTO,
# 2 ON, 3 ALT RPTG, 4 TA, 5 TA/RA) does not line up with the
# SimConnect one a check compares against, and a translated read
# would still leave the FO's writes wrong.
_FBW: dict[str, str] = {
    "ELECTRICAL MASTER BATTERY": "L:A32NX_OVHD_ELEC_BAT_1_PB_IS_AUTO",
    # Note: XMLVAR_SWITCH_OVHD_INTLT_SEATBELT_Position / NOSMOKING_POSITION
    # use an inverted 3-pos enum (0=ON, 1=AUTO, 2=OFF); AirbusAdapter handles
    # writes while stock A:CABIN SEATBELTS ALERT SWITCH stays synced for reads.
    "BLEED AIR APU": "L:A32NX_OVHD_PNEU_APU_BLEED_PB_IS_ON",
    "BLEED AIR ENGINE:1": "L:A32NX_OVHD_PNEU_ENG_1_BLEED_PB_IS_AUTO",
    "BLEED AIR ENGINE:2": "L:A32NX_OVHD_PNEU_ENG_2_BLEED_PB_IS_AUTO",
    "APU SWITCH": "L:A32NX_OVHD_APU_MASTER_SW_PB_IS_ON",
    "APU PCT RPM": "L:A32NX_APU_N_RAW",
}

_FBW_A380X: dict[str, str] = {
    **_FBW,
    # Four engines + verified A380X systems from aircraft_preset_procedures.xml / A380_COCKPIT.xml.
    "BLEED AIR ENGINE:3": "L:A32NX_OVHD_PNEU_ENG_3_BLEED_PB_IS_AUTO",
    "BLEED AIR ENGINE:4": "L:A32NX_OVHD_PNEU_ENG_4_BLEED_PB_IS_AUTO",
    "SPOILERS ARMED": "L:A32NX_SPOILERS_ARMED",
    "FLAPS HANDLE INDEX": "L:A32NX_FLAPS_HANDLE_INDEX",
}

# DC Designs Concorde -- names confirmed in the installed package's
# model XML. BLEED AIR ENGINE:1..4 use stock MSFS SimVars (L:AIR_BLEED_ENGn
# are derived gauge outputs, not switches).
_DCD_CONCORDE: dict[str, str] = {
    "CABIN SEATBELTS ALERT SWITCH": "L:XMLVAR_SeatBelts",
    "CABIN NO SMOKING ALERT SWITCH": "L:XMLVAR_NoSmoking",
}

MSFS_ALIASES: dict[str, dict[str, str]] = {
    "fbw_a32nx": _FBW,
    "fbw_a380x": _FBW_A380X,
    "dcd_concorde": _DCD_CONCORDE,
}


# ---------------------------------------------------------------------
# X-Plane: AircraftState attribute -> (custom dataref, factor), and the
# SimConnect-style write name -> the same dataref.
# ---------------------------------------------------------------------

# MAD_A320 -- merspieler/FG-port A320 running the Laminar A333 xlua
# system code. Ref names verified in the installed package's
# plugins/xlua sources (create_dataref calls).
_MAD_A320_READ: dict[str, tuple[str, float]] = {
    "battery_master": ("laminar/A333/buttons/battery1_pos", 1),
    "generator_on": ("laminar/A333/buttons/gen1_pos", 1),
    "eng2_generator_on": ("laminar/A333/buttons/gen2_pos", 1),
    "apu_gen_on": ("laminar/A333/buttons/gen_apu_pos", 1),
    "apu_on": ("laminar/A333/buttons/APU_master", 1),
    "apu_pct": ("laminar/A333/annun/apu_avail", 100),
    "apu_bleed_on": ("laminar/A333/buttons/apu_bleed_pos", 1),
    "bleed_air_on": ("laminar/A333/buttons/eng_bleed_1_pos", 1),
    "eng2_bleed_air_on": ("laminar/A333/buttons/eng_bleed_2_pos", 1),
    "pack_left_on": ("laminar/A333/buttons/pack_1_pos", 1),
    "pack_right_on": ("laminar/A333/buttons/pack_2_pos", 1),
    "fuel_pump_on": ("laminar/A333/fuel/buttons/left1_pump_pos", 1),
    "eng2_fuel_pump_on": ("laminar/A333/fuel/buttons/right1_pump_pos", 1),
    "hydraulic_pump_on":
        ("laminar/A330/buttons/hyd/eng1_pump_green_pos", 1),
    "eng2_hydraulic_pump_on":
        ("laminar/A330/buttons/hyd/eng2_pump_yellow_pos", 1),
    "engine_anti_ice_on": ("laminar/A333/buttons/engine_anti_ice1", 1),
    "eng2_engine_anti_ice_on": ("laminar/A333/buttons/engine_anti_ice2", 1),
    "window_heat_on": ("laminar/A333/buttons/window_probe_ice", 1),
    "pitot_heat": ("laminar/A333/buttons/window_probe_ice", 1),
    "aoa_heat_on": ("laminar/A333/buttons/window_probe_ice", 1),
    "seatbelt_sign": ("laminar/A333/switches/fasten_seatbelts", 1),
    "no_smoking_sign": ("laminar/A333/switches/no_smoking", 1),
    "parking_brake": ("laminar/A333/switches/park_brake_pos", 1),
    "oxygen_on": ("laminar/A333/buttons/oxy/crew_valve_pos", 1),
    # The FMA's AP1+2 annunciation, nonzero while either channel flies.
    "autopilot": ("laminar/A333/PFD/FMAs/autopilot_12_status", 1),
}

_MAD_A320_WRITE: dict[str, str] = {
    "GENERAL ENG FUEL PUMP SWITCH:1":
        "laminar/A333/fuel/buttons/left1_pump_pos",
    "GENERAL ENG FUEL PUMP SWITCH:2":
        "laminar/A333/fuel/buttons/right1_pump_pos",
    "GENERAL ENG GENERATOR SWITCH:1": "laminar/A333/buttons/gen1_pos",
    "GENERAL ENG GENERATOR SWITCH:2": "laminar/A333/buttons/gen2_pos",
    "APU GENERATOR SWITCH": "laminar/A333/buttons/gen_apu_pos",
    "BLEED AIR APU": "laminar/A333/buttons/apu_bleed_pos",
    "BLEED AIR ENGINE:1": "laminar/A333/buttons/eng_bleed_1_pos",
    "BLEED AIR ENGINE:2": "laminar/A333/buttons/eng_bleed_2_pos",
    "APU PACKS": "laminar/A333/buttons/pack_1_pos",
    "CABIN SEATBELTS ALERT SWITCH":
        "laminar/A333/switches/fasten_seatbelts",
    "CABIN NO SMOKING ALERT SWITCH": "laminar/A333/switches/no_smoking",
    "BRAKE PARKING POSITION": "laminar/A333/switches/park_brake_pos",
}

# Zibo 737-800X -- names from the package's own B738_Datarefs.txt.
_ZIBO_READ: dict[str, tuple[str, float]] = {
    "apu_on": ("laminar/B738/switches/apu_start", 1),
    "apu_bleed_on": ("laminar/B738/toggle_switch/bleed_air_apu_pos", 1),
    "bleed_air_on": ("laminar/B738/toggle_switch/bleed_air_1_pos", 1),
    "eng2_bleed_air_on": ("laminar/B738/toggle_switch/bleed_air_2_pos", 1),
    "pack_left_on": ("laminar/B738/air/l_pack_pos", 1),
    "pack_right_on": ("laminar/B738/air/r_pack_pos", 1),
    "fuel_pump_on": ("laminar/B738/fuel/fuel_tank_pos_lft1", 1),
    "eng2_fuel_pump_on": ("laminar/B738/fuel/fuel_tank_pos_rgt1", 1),
    "hydraulic_pump_on":
        ("laminar/B738/toggle_switch/hydro_pumps1_pos", 1),
    "eng2_hydraulic_pump_on":
        ("laminar/B738/toggle_switch/hydro_pumps2_pos", 1),
    "engine_anti_ice_on": ("laminar/B738/ice/eng1_heat_pos", 1),
    "eng2_engine_anti_ice_on": ("laminar/B738/ice/eng2_heat_pos", 1),
    "wing_deice_on": ("laminar/B738/ice/wing_heat_pos", 1),
    "window_heat_on": ("laminar/B738/ice/window_heat_l_fwd_pos", 1),
    "pitot_heat": ("laminar/B738/toggle_switch/capt_probes_pos", 1),
    # Zibo has no laminar/B738/electric/battery_pos dataref; its own xlua
    # system code reads the second standard X-Plane battery slot.
    "battery_master": ("sim/cockpit2/electrical/battery_on[1]", 1),
    "spoilers_armed": ("laminar/B738/annunciator/speedbrake_armed", 1),
    "parking_brake": ("laminar/B738/parking_brake_pos", 1),
    "autopilot": ("laminar/B738/autopilot/cmd_a_status", 1),
    # A flight with only CMD B engaged answers autopilot off through
    # the first channel alone; the second is a separate slot the
    # reader ORs in.
    "autopilot2": ("laminar/B738/autopilot/cmd_b_status", 1),
    "flight_director": ("laminar/B738/autopilot/flight_director_pos", 1),
    "autothrottle": ("laminar/B738/autopilot/autothrottle_status", 1),
    "ap_heading_deg": ("laminar/B738/autopilot/mcp_hdg_dial", 1),
    "ap_altitude_ft": ("laminar/B738/autopilot/mcp_alt_dial", 1),
    # Zibo's MCP vertical modes are custom; the stock X-Plane mode buttons
    # do not drive them. The status lamps make the momentary presses safe.
    "zibo_lvl_chg_status": ("laminar/B738/autopilot/lvl_chg_status", 1),
    "zibo_alt_hld_status": ("laminar/B738/autopilot/alt_hld_status", 1),
    "zibo_vs_status": ("laminar/B738/autopilot/vs_status", 1),
    "kohlsman_hpa": ("laminar/B738/EFIS/baro_sel_in_hg_pilot", 33.8639),
    "minimums_ft": ("laminar/B738/pfd/dh_pilot", 1),
    # Deliberately not aliased: the starter-detent, generator, sign and
    # crossfeed enums do not line up with raw boolean SimConnect checks.
}

_ZIBO_WRITE: dict[str, str] = {
    "GENERAL ENG FUEL PUMP SWITCH:1":
        "laminar/B738/fuel/fuel_tank_pos_lft1",
    "GENERAL ENG FUEL PUMP SWITCH:2":
        "laminar/B738/fuel/fuel_tank_pos_rgt1",
    "BLEED AIR APU": "laminar/B738/toggle_switch/bleed_air_apu_pos",
    "BLEED AIR ENGINE:1": "laminar/B738/toggle_switch/bleed_air_1_pos",
    "BLEED AIR ENGINE:2": "laminar/B738/toggle_switch/bleed_air_2_pos",
    "APU PACKS": "laminar/B738/air/l_pack_pos",
}

# Devinci B2707-300 Concorde -- names from the installed plugin's
# dataref table (b2707/*).
_B2707_READ: dict[str, tuple[str, float]] = {
    "battery_master": ("b2707/electrical/panel/battery_master", 1),
    "generator_on": ("b2707/electrical/panel/generator_control_1", 1),
    "eng2_generator_on": ("b2707/electrical/panel/generator_control_2", 1),
    "eng3_generator_on": ("b2707/electrical/panel/generator_control_3", 1),
    "eng4_generator_on": ("b2707/electrical/panel/generator_control_4", 1),
    "parking_brake": ("b2707/brakes/parking_brake_engaged", 1),
    "hydraulic_pressure": ("b2707/brakes/accumulator_pressure_psi", 1),
    "hydraulic_pump_on": ("b2707/hydraulic/all_circuits_pressurised", 1),
    # The AFCS is fully custom. Its panel positions are derived from the
    # active guidance, so they are the safe readback for the non-toggle
    # selector commands the stock X-Plane vertical modes never reach.
    "ap_altitude_ft": ("b2707/afcs/selected_altitude_ft", 1),
    "b2707_altitude_capture_state": ("b2707/afcs/altitude_capture_state", 1),
    "b2707_altitude_switch_position": ("b2707/afcs/altitude_switch_position", 1),
    "b2707_selected_vertical_speed_fpm": ("b2707/afcs/selected_vertical_speed_fpm", 1),
    "b2707_vertical_selector_position": ("b2707/afcs/vertical_selector_position", 1),
    # Concorde feeds its four engines from nineteen boost pumps; the
    # forward four are the ones a "pumps on" call would light up first.
    "fuel_pump_on": ("b2707/fuel/panel/boost_pump_1", 1),
    "eng2_fuel_pump_on": ("b2707/fuel/panel/boost_pump_2", 1),
    "eng3_fuel_pump_on": ("b2707/fuel/panel/boost_pump_3", 1),
    "eng4_fuel_pump_on": ("b2707/fuel/panel/boost_pump_4", 1),
    # doors/position is kept out: what it counts was not verified, and
    # an exits check with the wrong scale fails doors that are shut.
}

_B2707_WRITE: dict[str, str] = {
    "GENERAL ENG GENERATOR SWITCH:1":
        "b2707/electrical/panel/generator_control_1",
    "GENERAL ENG GENERATOR SWITCH:2":
        "b2707/electrical/panel/generator_control_2",
    "GENERAL ENG GENERATOR SWITCH:3":
        "b2707/electrical/panel/generator_control_3",
    "GENERAL ENG GENERATOR SWITCH:4":
        "b2707/electrical/panel/generator_control_4",
    "GENERAL ENG FUEL PUMP SWITCH:1": "b2707/fuel/panel/boost_pump_1",
    "GENERAL ENG FUEL PUMP SWITCH:2": "b2707/fuel/panel/boost_pump_2",
    "GENERAL ENG FUEL PUMP SWITCH:3": "b2707/fuel/panel/boost_pump_3",
    "GENERAL ENG FUEL PUMP SWITCH:4": "b2707/fuel/panel/boost_pump_4",
}

# ToLiss A319/A320/A321/A330/A340 -- names confirmed against the
# published package's own smartcopilot.cfg and the cockpit-builders
# threads on the official forum: the individually named switches are
# safe; the OHP array indices are not, so fuel pumps, bleeds, packs and
# generators stay on the stock names rather than a guessed index (the
# generator pbs are not exposed at all, per the vendor). The engine
# masters (AirbusFBW/ENG1MasterSwitch) deliberately map nothing: an
# ENG MASTER on an Airbus is not the ignition switch a check asks
# about, and a wrong alias fails items that were right.
_TOLISS_READ: dict[str, tuple[str, float]] = {
    # ElecOHPArray[5] is BAT1's switch -- the one battery_master checks.
    "battery_master": ("AirbusFBW/ElecOHPArray[5]", 1),
    "apu_on": ("AirbusFBW/APUMaster", 1),
    "pitot_heat": ("AirbusFBW/ProbeHeatSwitch", 1),
    "aoa_heat_on": ("AirbusFBW/ProbeHeatSwitch", 1),
    "window_heat_on": ("AirbusFBW/ProbeHeatSwitch", 1),
    "oxygen_on": ("AirbusFBW/CrewOxySwitch", 1),
}

_TOLISS_WRITE: dict[str, str] = {
    "APU SWITCH": "AirbusFBW/APUMaster",
}

# Colimata Concorde FXP -- exact names extracted from the installed
# win.xpl. The entries whose attribute starts ``con_`` are not checklist
# fields: they subscribe the autopilot and Concorde-system states the
# model-aware FlightDirector uses, in the same alias cache.
_COLIMATA_READ: dict[str, tuple[str, float]] = {
    "battery_master": ("Colimata/CON_EG_ELEC2_sw_BATTERY_1_i", 1),
    "con_battery2": ("Colimata/CON_EG_ELEC2_sw_BATTERY_2_i", 1),
    "seatbelt_sign": ("Colimata/CON_RP_LIGHT_sw_fasten_seatblts_i", 1),
    "no_smoking_sign": ("Colimata/CON_RP_LIGHT_sw_no_smoking_i", 1),
    "beacon_light": ("Colimata/CON_RP_LIGHT_sw_acf_anti_collis_i", 1),
    # The anti-collision light is the high-intensity flashing light this
    # airframe carries; there is no separate wingtip-strobe switch.
    "strobe_light": ("Colimata/CON_RP_LIGHT_sw_acf_anti_collis_i", 1),
    "nav_light": ("Colimata/CON_RP_LIGHT_sw_acf_nav_i", 1),
    # Landing and taxi lights each have extension and illumination
    # switches. The illumination switch is the logical light state; the
    # operation helpers drive both sides of the pair.
    "landing_light": ("Colimata/CON_RF_LIGHTS_sw_main_land_1_on_i", 1),
    "taxi_light": ("Colimata/CON_RF_LIGHTS_sw_land_taxi_1_on_i", 1),
    "engine_anti_ice_on": ("Colimata/CON_RP_ICE_sw_eng1_IGV_i", 1),
    "window_heat_on": ("Colimata/CON_RF_LIGHTS_sw_wshield_deice_L_i", 1),
    "aoa_heat_on": ("Colimata/CON_RP_ROOF_sw_press_heat_1_i", 1),
    "oxygen_on": ("Colimata/CON_EG_LL_sw_oxygen_i", 1),
    "hydraulic_pump_on": ("Colimata/CON_EG_HYD_sw_pump_1_green_i", 1),
    "parking_brake": ("Colimata/CON_CC_BRAKES_lever_i", 1),
    "bleed_air_on": ("Colimata/CON_EG_BLEED_sw_bleed_valve_1_i", 1),
    "eng2_bleed_air_on": ("Colimata/CON_EG_BLEED_sw_bleed_valve_2_i", 1),
    "eng3_bleed_air_on": ("Colimata/CON_EG_BLEED_sw_bleed_valve_3_i", 1),
    "eng4_bleed_air_on": ("Colimata/CON_EG_BLEED_sw_bleed_valve_4_i", 1),
    "autopilot": ("Colimata/CON_AP_sw_AP1_i", 1),
    "autopilot2": ("Colimata/CON_AP_sw_AP2_i", 1),
    "con_ap_fd1": ("Colimata/CON_AP_sw_FD1_i", 1),
    "con_ap_fd2": ("Colimata/CON_AP_sw_FD2_i", 1),
    "con_ap_at1": ("Colimata/CON_AP_sw_AT1_i", 1),
    "con_ap_at2": ("Colimata/CON_AP_sw_AT2_i", 1),
    "con_ap_trk_hdg": ("Colimata/CON_AP_button_trk_hdg_i", 1),
    "con_ap_hdg": ("Colimata/CON_AP_button_hdg_hold_i", 1),
    "con_ap_ins": ("Colimata/CON_AP_button_ins_i", 1),
    "con_ap_vorloc": ("Colimata/CON_AP_button_vor_loc_i", 1),
    "con_ap_glide": ("Colimata/CON_AP_button_glide_i", 1),
    "con_ap_alt": ("Colimata/CON_AP_button_alt_hold_i", 1),
    "con_ap_alt_acq": ("Colimata/CON_AP_button_alt_acq_i", 1),
    "con_ap_vs": ("Colimata/CON_AP_button_vert_speed_i", 1),
    "con_ap_pitch": ("Colimata/CON_AP_button_pitch_hold_i", 1),
    "con_ap_ias": ("Colimata/CON_AP_button_ias_hold_i", 1),
    "con_ap_ias_acq": ("Colimata/CON_AP_button_ias_acq_i", 1),
    "con_ap_mach": ("Colimata/CON_AP_button_mach_hold_i", 1),
    "con_ap_max_climb": ("Colimata/CON_AP_button_max_climb_i", 1),
    "con_ap_max_cruise": ("Colimata/CON_AP_button_max_cruise_i", 1),
    "con_ap_land": ("Colimata/CON_AP_button_land_i", 1),
    "con_ap_autoland": ("Colimata/CON_AP_button_autoland_i", 1),
    "con_ap_toga": ("Colimata/CON_AP_button_go_around_i", 1),
    # Selectors and target windows. These are inputs as well as state:
    # Colimata documents DISPLAY (0..360) and AT knots as writable.
    "con_ap_hdg_select": ("Colimata/CON_AP_sw_ap1_hdg_trk_DISPLAY_i", 1),
    "con_ap_hdg_pull": ("Colimata/CON_AP_sw_ap1_hdg_trk_to_i", 1),
    "con_ap_speed_select": ("Colimata/CON_AP_sw_AT_knots_i", 1),
    "con_ap_alt_select": ("Colimata/CON_AP_sw_ALT_select_ft_i", 1),
    "con_ap_vsi_bug": ("Colimata/CON_IP_VSI_BUG_1kft_p_min_f", 1000),
    # Concorde's own systems: start valves and HP cocks, reheat lights,
    # nose/visor positions, the virtual engineer, and fuel-trim state.
    "con_start_valve1": ("Colimata/CON_EG_LL_sw_eng1_start_valve_i", 1),
    "con_start_valve2": ("Colimata/CON_EG_LL_sw_eng2_start_valve_i", 1),
    "con_start_valve3": ("Colimata/CON_EG_LL_sw_eng3_start_valve_i", 1),
    "con_start_valve4": ("Colimata/CON_EG_LL_sw_eng4_start_valve_i", 1),
    "con_hp1": ("Colimata/CON_RP_ENG_sw_hp_eng_1_i", 1),
    "con_hp2": ("Colimata/CON_RP_ENG_sw_hp_eng_2_i", 1),
    "con_hp3": ("Colimata/CON_RP_ENG_sw_hp_eng_3_i", 1),
    "con_hp4": ("Colimata/CON_RP_ENG_sw_hp_eng_4_i", 1),
    # Throttle quadrant positions in per-cent. The stock throttle actuator
    # does not move these panel levers on the Colimata aircraft.
    "con_throttle": ("Colimata/CON_CC_THRO_position_pct_f", 1),
    "con_throttle1": ("Colimata/CON_CC_THRO_position_eng1_pct_f", 1),
    "con_throttle2": ("Colimata/CON_CC_THRO_position_eng2_pct_f", 1),
    "con_throttle3": ("Colimata/CON_CC_THRO_position_eng3_pct_f", 1),
    "con_throttle4": ("Colimata/CON_CC_THRO_position_eng4_pct_f", 1),
    "con_ground_power": ("Colimata/CON_EG_ELEC_sw_ground_power_i", 1),
    "con_gpu_loaded": ("Colimata/CON_VEH_sw_load_gpu_i", 1),
    # Normal electrical, hydraulic, bleed-air and ice-protection panel
    # positions. These raw positions let the operation helpers be truly
    # idempotent and correct a switch the pilot moved externally.
    "con_generator1": ("Colimata/CON_EG_ELEC_sw_gen_sel_1_i", 1),
    "con_generator2": ("Colimata/CON_EG_ELEC_sw_gen_sel_2_i", 1),
    "con_generator3": ("Colimata/CON_EG_ELEC_sw_gen_sel_3_i", 1),
    "con_generator4": ("Colimata/CON_EG_ELEC_sw_gen_sel_4_i", 1),
    "con_tru1": ("Colimata/CON_EG_ELEC2_sw_tru_1_i", 1),
    "con_tru2": ("Colimata/CON_EG_ELEC2_sw_tru_2_i", 1),
    "con_tru3": ("Colimata/CON_EG_ELEC2_sw_tru_3_i", 1),
    "con_tru4": ("Colimata/CON_EG_ELEC2_sw_tru_4_i", 1),
    "con_cond_valve1": ("Colimata/CON_EG_BLEED_sw_cond_valve_1_i", 1),
    "con_cond_valve2": ("Colimata/CON_EG_BLEED_sw_cond_valve_2_i", 1),
    "con_cond_valve3": ("Colimata/CON_EG_BLEED_sw_cond_valve_3_i", 1),
    "con_cond_valve4": ("Colimata/CON_EG_BLEED_sw_cond_valve_4_i", 1),
    "con_hyd_pump_1_green": ("Colimata/CON_EG_HYD_sw_pump_1_green_i", 1),
    "con_hyd_pump_2_green": ("Colimata/CON_EG_HYD_sw_pump_2_green_i", 1),
    "con_hyd_pump_2_yellow": ("Colimata/CON_EG_HYD_sw_pump_2_yellow_i", 1),
    "con_hyd_pump_4_yellow": ("Colimata/CON_EG_HYD_sw_pump_4_yellow_i", 1),
    "con_hyd_pump_3_blue": ("Colimata/CON_EG_HYD_sw_pump_3_blue_i", 1),
    "con_hyd_pump_4_blue": ("Colimata/CON_EG_HYD_sw_pump_4_blue_i", 1),
    "con_eng1_anti_ice": ("Colimata/CON_RP_ICE_sw_eng1_IGV_i", 1),
    "con_eng2_anti_ice": ("Colimata/CON_RP_ICE_sw_eng2_IGV_i", 1),
    "con_eng3_anti_ice": ("Colimata/CON_RP_ICE_sw_eng3_IGV_i", 1),
    "con_eng4_anti_ice": ("Colimata/CON_RP_ICE_sw_eng4_IGV_i", 1),
    "con_probe_heat1": ("Colimata/CON_RP_ROOF_sw_press_heat_1_i", 1),
    "con_probe_heat2": ("Colimata/CON_RP_ROOF_sw_press_heat_2_i", 1),
    "con_drain_heat": ("Colimata/CON_RP_ROOF_sw_drain_i", 1),
    "con_mast_heat": ("Colimata/CON_RP_ROOF_sw_mast_i", 1),
    "con_heater_master": ("Colimata/CON_RP_ROOF_sw_htrs_i", 1),
    "con_wshield_deice_L": ("Colimata/CON_RF_LIGHTS_sw_wshield_deice_L_i", 1),
    "con_wshield_deice_R": ("Colimata/CON_RF_LIGHTS_sw_wshield_deice_R_i", 1),
    "con_visor_deice_L": ("Colimata/CON_RF_LIGHTS_sw_visor_deice_L_i", 1),
    "con_visor_deice_R": ("Colimata/CON_RF_LIGHTS_sw_visor_deice_R_i", 1),
    "con_demist_L": ("Colimata/CON_RF_LIGHTS_sw_demist_L_i", 1),
    "con_demist_R": ("Colimata/CON_RF_LIGHTS_sw_demist_R_i", 1),
    "con_nav_light": ("Colimata/CON_RP_LIGHT_sw_acf_nav_i", 1),
    "con_landing1_ext": ("Colimata/CON_RF_LIGHTS_sw_main_land_1_ext_i", 1),
    "con_landing1_on": ("Colimata/CON_RF_LIGHTS_sw_main_land_1_on_i", 1),
    "con_landing2_ext": ("Colimata/CON_RF_LIGHTS_sw_main_land_2_ext_i", 1),
    "con_landing2_on": ("Colimata/CON_RF_LIGHTS_sw_main_land_2_on_i", 1),
    "con_taxi1_ext": ("Colimata/CON_RF_LIGHTS_sw_land_taxi_1_ext_i", 1),
    "con_taxi1_on": ("Colimata/CON_RF_LIGHTS_sw_land_taxi_1_on_i", 1),
    "con_taxi2_ext": ("Colimata/CON_RF_LIGHTS_sw_land_taxi_2_ext_i", 1),
    "con_taxi2_on": ("Colimata/CON_RF_LIGHTS_sw_land_taxi_2_on_i", 1),
    "con_turn1": ("Colimata/CON_RF_LIGHTS_sw_taxi_turn_1_i", 1),
    "con_turn2": ("Colimata/CON_RF_LIGHTS_sw_taxi_turn_2_i", 1),
    "con_wiper_L": ("Colimata/CON_CC_WIPERS_mode_L_i", 1),
    "con_wiper_R": ("Colimata/CON_CC_WIPERS_mode_R_i", 1),
    "con_transponder_on": ("Colimata/CON_CC_TRANS_sw_on_stby_i", 1),
    "con_transponder_alt": ("Colimata/CON_CC_TRANS_sw_alt_on_off_i", 1),
    "con_oxygen": ("Colimata/CON_EG_LL_sw_oxygen_i", 1),
    "con_brake_fans": ("Colimata/CON_EG_CPR_sw_brake_fans_i", 1),
    "con_debow1": ("Colimata/CON_EG_LL_sw_eng1_debow_i", 1),
    "con_debow2": ("Colimata/CON_EG_LL_sw_eng2_debow_i", 1),
    "con_debow3": ("Colimata/CON_EG_LL_sw_eng3_debow_i", 1),
    "con_debow4": ("Colimata/CON_EG_LL_sw_eng4_debow_i", 1),
    "con_nose_select": ("Colimata/CON_IP_CE_nose_sw_i", 1),
    "con_nose_deg": ("Colimata/CON_A_MORE_nose_deg_f", 1),
    "con_nose_visor": ("Colimata/CON_CC_EMERG_sw_nose_visor_i", 1),
    "con_nose_5": ("Colimata/CON_CC_EMERG_sw_nose_5_i", 1),
    "con_nose_125": ("Colimata/CON_CC_EMERG_sw_nose_125_i", 1),
    "con_reheat1": ("Colimata/CON_ENG_lgt_ENG_reheat_1_i", 1),
    "con_reheat2": ("Colimata/CON_ENG_lgt_ENG_reheat_2_i", 1),
    "con_reheat3": ("Colimata/CON_ENG_lgt_ENG_reheat_3_i", 1),
    "con_reheat4": ("Colimata/CON_ENG_lgt_ENG_reheat_4_i", 1),
    "con_cty1": ("Colimata/CON_CC_THRO_sw_CTY1_i", 1),
    "con_cty2": ("Colimata/CON_CC_THRO_sw_CTY2_i", 1),
    "con_cty3": ("Colimata/CON_CC_THRO_sw_CTY3_i", 1),
    "con_cty4": ("Colimata/CON_CC_THRO_sw_CTY4_i", 1),
    "con_crossbleed1": ("Colimata/CON_EG_BLEED_sw_cross_bleed_1_i", 1),
    "con_crossbleed2": ("Colimata/CON_EG_BLEED_sw_cross_bleed_2_i", 1),
    "con_crossbleed3": ("Colimata/CON_EG_BLEED_sw_cross_bleed_3_i", 1),
    "con_crossbleed4": ("Colimata/CON_EG_BLEED_sw_cross_bleed_4_i", 1),
    "con_feed_pump1a": ("Colimata/CON_EG_TANK_sw_eng1_pump_1_i", 1),
    "con_feed_pump1b": ("Colimata/CON_EG_TANK_sw_eng1_pump_2_i", 1),
    "con_feed_pump2a": ("Colimata/CON_EG_TANK_sw_eng2_pump_1_i", 1),
    "con_feed_pump2b": ("Colimata/CON_EG_TANK_sw_eng2_pump_2_i", 1),
    "con_feed_pump3a": ("Colimata/CON_EG_TANK_sw_eng3_pump_1_i", 1),
    "con_feed_pump3b": ("Colimata/CON_EG_TANK_sw_eng3_pump_2_i", 1),
    "con_feed_pump4a": ("Colimata/CON_EG_TANK_sw_eng4_pump_1_i", 1),
    "con_feed_pump4b": ("Colimata/CON_EG_TANK_sw_eng4_pump_2_i", 1),
    "con_ins1_mode": ("Colimata/CON_CC_INS1_sw_MAIN_mode_i", 1),
    "con_ins2_mode": ("Colimata/CON_CC_INS2_sw_MAIN_mode_i", 1),
    "con_ins3_mode": ("Colimata/CON_CC_INS3_sw_MAIN_mode_i", 1),
    "con_ins1_status": ("Colimata/CON_FE_INS1_status_i", 1),
    "con_ins2_status": ("Colimata/CON_FE_INS2_status_i", 1),
    "con_ins3_status": ("Colimata/CON_FE_INS3_status_i", 1),
    "con_ins1_ready": ("Colimata/CON_FE_INS1_MCU_ready_i", 1),
    "con_ins2_ready": ("Colimata/CON_FE_INS2_MCU_ready_i", 1),
    "con_ins3_ready": ("Colimata/CON_FE_INS3_MCU_ready_i", 1),
    "con_vfe_mode": ("Colimata/CON_SYS_MAINMODE_i", 1),
    "con_vfe_init": ("Colimata/CON_SYS_INIT_DONE_i", 1),
    "con_trim_request": ("Colimata/CON_SYS_TRIM_fuel_request_i", 1),
    "con_trim_current": ("Colimata/CON_SYS_TRIM_fuel_current_i", 1),
    "con_trim_active": ("Colimata/CON_SYS_TRIM_fuel_trimming_i", 1),
    # The plugin's own N2 gauge is a true per-cent. X-Plane's stock
    # ENGN_N2_ array is a ratio-like residual on this model and never
    # reaches the vendor checklist's 12% HP-cock threshold when treated
    # as a per-cent.
    "con_n2_1": ("Colimata/CON_IP_ENG_N2_rpm_pct_vf[0]", 1),
    "con_n2_2": ("Colimata/CON_IP_ENG_N2_rpm_pct_vf[1]", 1),
    "con_n2_3": ("Colimata/CON_IP_ENG_N2_rpm_pct_vf[2]", 1),
    "con_n2_4": ("Colimata/CON_IP_ENG_N2_rpm_pct_vf[3]", 1),
    # Feed pumps are checklist state as well as raw start-sequence
    # positions. Their running/on detent is 0, not boolean 1.
    "fuel_pump_on": ("Colimata/CON_EG_TANK_sw_eng1_pump_1_i", 1),
    "eng2_fuel_pump_on": ("Colimata/CON_EG_TANK_sw_eng2_pump_1_i", 1),
    "eng3_fuel_pump_on": ("Colimata/CON_EG_TANK_sw_eng3_pump_1_i", 1),
    "eng4_fuel_pump_on": ("Colimata/CON_EG_TANK_sw_eng4_pump_1_i", 1),
}

# Positions that mean the logical boolean is ON. Most X-Plane switches are
# 0/1; several Colimata cockpit levers instead use panel detents where up
# is 0. Treating every non-zero value as true made a cold aircraft look
# powered (battery 2 is OFF) and an open bleed look closed (open is 0).
XP_READ_ON_VALUES: dict[str, dict[str, frozenset[int]]] = {
    "laminar_c90b": {
        # -1 is OFF; 0 is ON and 1 is the momentary RESET above it.
        "generator_on": frozenset({0, 1}),
        "eng2_generator_on": frozenset({0, 1}),
    },
    "colimata_concorde": {
        "battery_master": frozenset({0}),
        "parking_brake": frozenset({2}),
        "bleed_air_on": frozenset({0}),
        "eng2_bleed_air_on": frozenset({0}),
        "eng3_bleed_air_on": frozenset({0}),
        "eng4_bleed_air_on": frozenset({0}),
        "fuel_pump_on": frozenset({0}),
        "eng2_fuel_pump_on": frozenset({0}),
        "eng3_fuel_pump_on": frozenset({0}),
        "eng4_fuel_pump_on": frozenset({0}),
        # The engine-driven hydraulic pump selectors sit at 2 in the
        # normal engaged position; 0 is the shutdown/off position.
        "hydraulic_pump_on": frozenset({2}),
    },
}

# Boolean writes to non-boolean cockpit detents, as ``wire name ->
# (off position, on position)``. Battery 1 is an intermediate guard/reset
# position, not ON; the bleed and pump switches use 0 for OPEN/ON.
XP_WRITE_POSITIONS: dict[str, dict[str, tuple[float, float]]] = {
    "colimata_concorde": {
        "ELECTRICAL MASTER BATTERY": (2.0, 0.0),
        "BRAKE PARKING POSITION": (0.0, 2.0),
        "BLEED AIR ENGINE:1": (1.0, 0.0),
        "BLEED AIR ENGINE:2": (1.0, 0.0),
        "BLEED AIR ENGINE:3": (1.0, 0.0),
        "BLEED AIR ENGINE:4": (1.0, 0.0),
    },
}


def xp_read_bool(model: str, attr: str, raw) -> bool:
    """Interpret a numeric add-on switch as the logical ON boolean."""
    positions = XP_READ_ON_VALUES.get(model, {}).get(attr)
    if positions is None:
        return bool(raw)
    try:
        return int(round(float(raw))) in positions
    except (TypeError, ValueError):
        return False


def xp_write_position(model: str, name: str, value: float) -> float:
    """Translate a boolean write into a model's physical switch detent."""
    positions = XP_WRITE_POSITIONS.get(model, {}).get(name)
    if positions is None:
        return value
    off, on = positions
    return on if bool(value) else off

_COLIMATA_WRITE: dict[str, str] = {
    "ELECTRICAL MASTER BATTERY": "Colimata/CON_EG_ELEC2_sw_BATTERY_1_i",
    "CABIN SEATBELTS ALERT SWITCH":
        "Colimata/CON_RP_LIGHT_sw_fasten_seatblts_i",
    "CABIN NO SMOKING ALERT SWITCH":
        "Colimata/CON_RP_LIGHT_sw_no_smoking_i",
    "LIGHT BEACON": "Colimata/CON_RP_LIGHT_sw_acf_anti_collis_i",
    "BRAKE PARKING POSITION": "Colimata/CON_CC_BRAKES_lever_i",
    "BLEED AIR ENGINE:1": "Colimata/CON_EG_BLEED_sw_bleed_valve_1_i",
    "BLEED AIR ENGINE:2": "Colimata/CON_EG_BLEED_sw_bleed_valve_2_i",
    "BLEED AIR ENGINE:3": "Colimata/CON_EG_BLEED_sw_bleed_valve_3_i",
    "BLEED AIR ENGINE:4": "Colimata/CON_EG_BLEED_sw_bleed_valve_4_i",
    # The AFCS selectors are writable integer datarefs; Colimata documents
    # the heading window and AT dial as such.
    "AUTOPILOT HEADING LOCK DIR": "Colimata/CON_AP_sw_ap1_hdg_trk_DISPLAY_i",
    "AUTOPILOT ALTITUDE LOCK VAR": "Colimata/CON_AP_sw_ALT_select_ft_i",
    "AUTOPILOT AIRSPEED HOLD VAR": "Colimata/CON_AP_sw_AT_knots_i",
}

_S97_READ: dict[str, tuple[str, float]] = {
    # The physical control is moved by the custom up/down commands; this
    # position readback is what keeps repeated procedure ticks from
    # stepping straight through every detent.
    "s97_engine_control": ("MARC/S97/Engine_Control", 1),
}

_LAMINAR_B747_READ: dict[str, tuple[str, float]] = {
    # Pull-switch positions in the shared toggle array. The on command is a
    # toggle, so the adapter needs the actual cockpit position before it can
    # safely answer repeated procedure ticks.
    "b747_start1": ("laminar/B747/toggle_switch/position[16]", 1),
    "b747_start2": ("laminar/B747/toggle_switch/position[17]", 1),
    "b747_start3": ("laminar/B747/toggle_switch/position[18]", 1),
    "b747_start4": ("laminar/B747/toggle_switch/position[19]", 1),
}

_LAMINAR_B738_READ: dict[str, tuple[str, float]] = {
    # GRD/OFF/CONT/FLT knob positions (-1/0/1/2). The adapter must not
    # pulse the replaced stock engage command again once GRD is already
    # latched: the replacement toggles back out on the second press.
    "b738_starter1": ("laminar/B738/spring_knob/starter_1", 1),
    "b738_starter2": ("laminar/B738/spring_knob/starter_2", 1),
}

_LAMINAR_C90B_READ: dict[str, tuple[str, float]] = {
    # Read-only custom datarefs (no DRhandler in C90_sys.lua); do not add to XP_WRITE_ALIASES.
    "c90_fd_switch": ("laminar/c90/avionics/EFIS/switch_pos/fd", 1),
    "c90_inverter_pos": ("laminar/c90/electrical/switch/inverter_pos", 1),
    "c90_inverter_0": ("sim/cockpit2/electrical/inverter_on[0]", 1),
    "c90_inverter_1": ("sim/cockpit2/electrical/inverter_on[1]", 1),
    # XLua owns these ignition/start switch detents. The stock
    # ignition_on channels can remain in their start positions after the
    # physical C90B switches return to OFF, so checklist verification must
    # read the aircraft's own switch positions.
    "ignition_on": ("laminar/c90/powerplant/switch/ign_start_pos_L", 1),
    "eng2_ignition_on": ("laminar/c90/powerplant/switch/ign_start_pos_R", 1),
    # The generator selectors are three-detent switches: -1 OFF, 0 ON,
    # and the momentary 1 RESET. Stock generator writes do not move them,
    # and XLua can restore the physical switch's requested state.
    "generator_on": ("laminar/c90/electrical/switch/gen1_switch_pos", 1),
    "eng2_generator_on": ("laminar/c90/electrical/switch/gen2_switch_pos", 1),
    # The pedestal electric-trim interlock. Cold-start XLua leaves this
    # down and drives the elevator-trim failure the autopilot cannot trim
    # through; the stock electric_trim_on dataref does not describe it.
    "elev_trim_control": ("laminar/c90/fltctrl/switch_pos/elev_trim_control", 1),
}

XP_READ_ALIASES: dict[str, dict[str, tuple[str, float]]] = {
    "colimata_concorde": _COLIMATA_READ,
    "mad_a320": _MAD_A320_READ,
    "zibo_738": _ZIBO_READ,
    "devinci_b2707": _B2707_READ,
    "toliss": _TOLISS_READ,
    "s97_raider": _S97_READ,
    "laminar_b747": _LAMINAR_B747_READ,
    "laminar_b738": _LAMINAR_B738_READ,
    "laminar_c90b": _LAMINAR_C90B_READ,
}

XP_WRITE_ALIASES: dict[str, dict[str, str]] = {
    "colimata_concorde": _COLIMATA_WRITE,
    "mad_a320": _MAD_A320_WRITE,
    "zibo_738": _ZIBO_WRITE,
    "devinci_b2707": _B2707_WRITE,
    "toliss": _TOLISS_WRITE,
}

# The model keys left to the stock fallback, on purpose: flightfactor,
# hotstart_cl650, rotate_md80, ixeg_733 and the helicopter makers
# (taog, nemeth, cowansim) publish their cockpit datarefs only in
# their own SDKs or not at all, and pmdg_737/fenix/ifly on MSFS expose
# no documented L: names for the switches the checks read. A guessed
# name fails an item the stock value answered correctly, so they stay
# unmapped until a published list confirms one.
