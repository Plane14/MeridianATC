"""The per-add-on variable tables in sim/models.py: detection picks
the right table, and the stock name then resolves to the name the
model really publishes -- the add-on's own L: variable on MSFS, its
custom dataref on X-Plane."""

from types import SimpleNamespace

from meridianatc.sim import models
from meridianatc.sim.models import (
    MSFS_ALIASES,
    msfs_model_key,
    xp_model_key,
)
from meridianatc.sim.source import SimConnectSource
from meridianatc.sim.xplane import XPlaneSource


def test_the_title_names_the_msfs_model():
    assert msfs_model_key("FlyByWire A380X") == "fbw_a380x"
    assert msfs_model_key("FlyByWire A320neo") == "fbw_a32nx"
    assert msfs_model_key("PMDG 737-800") == "pmdg_737"
    assert msfs_model_key("DCDesigns_Concorde") == "dcd_concorde"
    assert msfs_model_key("DCDesigns Concorde Air France") == "dcd_concorde"
    assert msfs_model_key("Cessna Skyhawk") == ""


def test_the_acf_path_names_the_xplane_model():
    assert xp_model_key(
        "Aircraft/Extra Aircraft/Devinci_B2707_300/b2707_300.acf"
    ) == "devinci_b2707"
    # The MAD A320's title is the stock "Airbus A320 Neo" -- only its
    # path tells it apart.
    assert xp_model_key("Aircraft/MAD_A320/mad_a320.acf",
                        "Airbus A320 Neo") == "mad_a320"
    assert xp_model_key("Aircraft/Laminar Research/Boeing 737-800X/"
                        "b738.acf", "Boeing 737-800X") == "zibo_738"
    assert xp_model_key("Aircraft/Extra Aircraft/CONCORDE_FXP/"
                        "CONCORDE_FXP.acf", "Concorde FXP") == "colimata_concorde"
    assert xp_model_key("Aircraft/Extra Aircraft/Concorde_1105v1/"
                        "Concorde.acf", "Concorde") == ""
    assert xp_model_key("Aircraft/Laminar Research/Cessna 172SP/"
                        "c172.acf", "Cessna Skyhawk") == ""


def test_the_msfs_definition_asks_the_lvar():
    helper = SimpleNamespace(list={
        "ELECTRICAL_MASTER_BATTERY": [
            "d", b"ELECTRICAL MASTER BATTERY", b"Bool", "N"],
        "APU_PCT_RPM": ["d", b"APU PCT RPM", b"Percent", "N"],
    })
    source = SimConnectSource.__new__(SimConnectSource)
    source._requests = SimpleNamespace(list=[helper])
    # No model: the stock variable is asked, untouched.
    assert source._definition_for("APU_PCT_RPM") == (b"APU PCT RPM",
                                                     b"Percent")
    source._model = "fbw_a32nx"
    var, unit = source._definition_for("ELECTRICAL_MASTER_BATTERY")
    assert var == b"L:A32NX_OVHD_ELEC_BAT_1_PB_IS_AUTO"
    assert unit == b"Number"
    assert source._definition_for("APU_PCT_RPM") == (b"L:A32NX_APU_N_RAW",
                                                     b"Number")


def test_the_xplane_alias_subscribes_the_addon_datarefs():
    link = XPlaneSource()
    link._subscribe = lambda index, path, frequency: None
    link._model = "zibo_738"
    link._subscribe_model_aliases()
    subscribed = dict(link._subscriptions)
    assert subscribed["alias:apu_on"] == "laminar/B738/switches/apu_start"
    assert (subscribed["alias:parking_brake"]
            == "laminar/B738/parking_brake_pos")
    assert (subscribed["alias:zibo_vs_status"]
            == "laminar/B738/autopilot/vs_status")

    link = XPlaneSource()
    link._subscribe = lambda index, path, frequency: None
    link._model = "devinci_b2707"
    link._subscribe_model_aliases()
    subscribed = dict(link._subscriptions)
    assert (subscribed["alias:b2707_vertical_selector_position"]
            == "b2707/afcs/vertical_selector_position")
    assert (subscribed["alias:b2707_altitude_switch_position"]
            == "b2707/afcs/altitude_switch_position")


def test_the_xplane_read_prefers_the_alias_answer():
    link = XPlaneSource()
    link._model = "zibo_738"
    link._alias_factors["parking_brake"] = 1.0
    # The stock ref still answers 0; the add-on's own ref says set.
    link._values = {"parking_brake": 0.0, "alias:parking_brake": 1.0}
    assert link.read().parking_brake is True
    # With no model the alias values must not leak in.
    link._alias_factors.clear()
    assert link.read().parking_brake is False


def test_the_xplane_alias_wins_over_the_derived_fill():
    link = XPlaneSource()
    link._model = "zibo_738"
    # Stock per-engine refs answer 0; the add-on's own refs say on.
    link._values = {"fuelpump0": 0.0, "bleed0": 0.0, "control:ap_on": 0.0,
                    "alias:fuel_pump_on": 1.0,
                    "alias:bleed_air_on": 1.0,
                    "alias:autopilot": 1.0}
    # acf_relative_path arrives as a byte-per-ref string field; put a
    # zibo path on the wire so the model stays zibo after read().
    path = "B737-800X.acf"
    link._values.update({f"acf_path:{i}": float(ord(path[i]))
                         for i in range(len(path))})
    link._subscribe_model_aliases()
    state = link.read()
    assert state.fuel_pump_on is True
    assert state.bleed_air_on is True
    assert state.autopilot is True
    # CMD B alone must also answer autopilot on.
    link._values["alias:autopilot"] = 0.0
    link._values["alias:autopilot2"] = 1.0
    assert link.read().autopilot is True


def test_the_xplane_write_reaches_the_addon_dataref():
    link = XPlaneSource()
    link._model = "zibo_738"
    link._controls.set_variable = lambda name, value, unit: False
    written = []
    link._dref = lambda path, value: written.append((path, value)) or True
    assert link.set_variable("BLEED AIR ENGINE:1", 1) is True
    assert written == [("laminar/B738/toggle_switch/bleed_air_1_pos", 1.0)]


def test_colimata_nonboolean_detents_are_logical_booleans():
    # Live-verified Colimata positions: battery 0=ON/2=OFF, bleed and
    # feed-pump 0=OPEN/ON, parking brake 2=SET.
    assert models.xp_read_bool("colimata_concorde", "battery_master", 0) is True
    assert models.xp_read_bool("colimata_concorde", "battery_master", 2) is False
    assert models.xp_read_bool("colimata_concorde", "bleed_air_on", 0) is True
    assert models.xp_read_bool("colimata_concorde", "bleed_air_on", 1) is False
    assert models.xp_read_bool("colimata_concorde", "fuel_pump_on", 0) is True
    assert models.xp_read_bool("colimata_concorde", "fuel_pump_on", 1) is False
    assert models.xp_read_bool("colimata_concorde", "parking_brake", 2) is True
    assert models.xp_read_bool("colimata_concorde", "parking_brake", 1) is False


def test_colimata_boolean_writes_use_physical_detents():
    link = XPlaneSource()
    link._model = "colimata_concorde"
    link._controls.set_variable = lambda name, value, unit: False
    written = []
    link._dref = lambda path, value: written.append((path, value)) or True
    assert link.set_variable("ELECTRICAL MASTER BATTERY", 1) is True
    assert link.set_variable("ELECTRICAL MASTER BATTERY", 0) is True
    assert link.set_variable("BLEED AIR ENGINE:1", 1) is True
    assert link.set_variable("BLEED AIR ENGINE:1", 0) is True
    assert written == [
        ("Colimata/CON_EG_ELEC2_sw_BATTERY_1_i", 0.0),
        ("Colimata/CON_EG_ELEC2_sw_BATTERY_1_i", 2.0),
        ("Colimata/CON_EG_BLEED_sw_bleed_valve_1_i", 0.0),
        ("Colimata/CON_EG_BLEED_sw_bleed_valve_1_i", 1.0),
    ]


def test_concorde_model_aliases_use_installed_names():
    assert models.MSFS_ALIASES["dcd_concorde"]["CABIN SEATBELTS ALERT SWITCH"] == "L:XMLVAR_SeatBelts"
    assert "BLEED AIR ENGINE:4" not in models.MSFS_ALIASES["dcd_concorde"]
    assert models.XP_READ_ALIASES["colimata_concorde"]["autopilot"] == (
        "Colimata/CON_AP_sw_AP1_i", 1)
    assert models.XP_WRITE_ALIASES["colimata_concorde"]["BRAKE PARKING POSITION"] == (
        "Colimata/CON_CC_BRAKES_lever_i")


def test_zibo_battery_alias_uses_the_models_standard_battery_slot():
    # The installed Zibo xlua code reads sim/cockpit2/electrical/battery_on[1];
    # laminar/B738/electric/battery_pos is not a published dataref.
    assert models.XP_READ_ALIASES["zibo_738"]["battery_master"] == (
        "sim/cockpit2/electrical/battery_on[1]", 1)


def test_every_alias_table_names_a_model_the_detect_can_find():
    for table in (models.XP_READ_ALIASES, models.XP_WRITE_ALIASES):
        for key in table:
            assert any(key == model for _f, model in models.XP_MODELS)
    for key in MSFS_ALIASES:
        assert any(key == model for _f, model in models.MSFS_MODELS)
    # And every XP write target is a dataref the model was seen
    # publishing -- no invented names.
    for table in models.XP_WRITE_ALIASES.values():
        for name, path in table.items():
            assert path.startswith(("laminar/", "b2707/", "AirbusFBW/", "Colimata/"))
            assert name
