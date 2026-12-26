"""Regression coverage for the two custom-systems Concorde models."""

from __future__ import annotations

from types import SimpleNamespace

import pytest
from test_xplane import FakeXPlane, eventually

from meridianatc.atc.ap import FlightDirector
from meridianatc.atc.autonomous._shared import AutonomousPhase, AutonomousState
from meridianatc.atc.concorde import ConcordeSystems
from meridianatc.sim.models import XP_READ_ALIASES
from meridianatc.sim.state import AircraftState
from meridianatc.sim.xplane import XPlaneSource


@pytest.fixture
def xp():
    peer = FakeXPlane()
    source = XPlaneSource(port=peer.port, discovery_s=0, timeout_s=.2)
    try:
        assert source.connect()
        yield peer, source
    finally:
        source.close()
        peer.close()


def _director(source, model="colimata_concorde"):
    source._model = model
    return FlightDirector(source)


def test_colimata_afcs_targets_use_concordes_selectors(xp):
    peer, source = xp
    director = _director(source)
    assert director.heading(274)
    assert director.altitude(51000)
    assert director.vertical_speed(3200)
    assert director.speed(350)

    expected = (
        "Colimata/CON_AP_sw_ap1_hdg_trk_DISPLAY_i",
        "Colimata/CON_AP_sw_ap2_hdg_trk_DISPLAY_i",
        "Colimata/CON_AP_sw_ap1_hdg_trk_to_i",
        "Colimata/CON_AP_sw_ALT_select_ft_i",
        "Colimata/CON_IP_VSI_BUG_1kft_p_min_f",
        "Colimata/CON_AP_sw_AT_knots_i",
    )
    eventually(lambda: all(path in dict(peer.writes) for path in expected))
    writes = dict(peer.writes)
    assert writes["Colimata/CON_AP_sw_ap1_hdg_trk_DISPLAY_i"] == 274
    assert writes["Colimata/CON_AP_sw_ap2_hdg_trk_DISPLAY_i"] == 274
    assert writes["Colimata/CON_AP_sw_ap1_hdg_trk_to_i"] == 1
    assert writes["Colimata/CON_AP_sw_ALT_select_ft_i"] == 51000
    assert writes["Colimata/CON_IP_VSI_BUG_1kft_p_min_f"] == pytest.approx(3.2)
    assert writes["Colimata/CON_AP_sw_AT_knots_i"] == 350
    # Selected-heading guidance is TRK/HDG, never the present-heading
    # HDG HOLD mode. The pushbuttons are commanded through the plugin's
    # toggle surface; only the selector windows are written directly.
    assert "Colimata/Concorde_FXP/AP/AP_TRK_HDG_TOGGLE" in peer.commands
    assert "Colimata/Concorde_FXP/AP/AP_HDG_hold_TOGGLE" not in peer.commands
    assert "Colimata/CON_AP_button_trk_hdg_i" not in writes


def test_colimata_modes_use_the_plugin_toggle_commands(xp):
    peer, source = xp
    director = _director(source)
    assert director.alt_hold(True)
    assert director.airspeed_hold(True)
    assert director.approach(True)
    eventually(lambda: "Colimata/Concorde_FXP/AP/AP_GLIDE_TOGGLE" in peer.commands)

    assert "Colimata/Concorde_FXP/AP/AP_ALT_ACQ_TOGGLE" in peer.commands
    assert "Colimata/Concorde_FXP/AP/AP_IAS_h_byap_TOGGLE" in peer.commands
    assert "Colimata/Concorde_FXP/AP/AP_VOR_LOC_TOGGLE" in peer.commands
    assert "Colimata/Concorde_FXP/AP/AP_GLIDE_TOGGLE" in peer.commands
    assert not any(path.startswith("Colimata/CON_AP_button_")
                   for path, _ in peer.writes)


def test_colimata_altitude_arm_uses_custom_altitude_acquire(xp):
    peer, source = xp
    director = _director(source)
    assert director.altitude_arm()
    eventually(lambda: "Colimata/Concorde_FXP/AP/AP_ALT_ACQ_TOGGLE" in peer.commands)
    assert "sim/autopilot/altitude_arm" not in peer.commands


def test_colimata_ground_controls_use_explicit_commands(xp):
    peer, source = xp
    director = _director(source)
    assert director.gear(False)
    assert director.gear(True)
    assert director.parking_brake(True)
    assert director.parking_brake(False)
    eventually(lambda: peer.commands == [
        "Colimata/Concorde_FXP/SW/Landing_gear_up",
        "Colimata/Concorde_FXP/SW/Landing_gear_down",
    ])
    lever = "Colimata/CON_CC_BRAKES_lever_i"
    eventually(lambda: (lever, 2.0) in peer.writes
               and (lever, 0.0) in peer.writes)
    assert "sim/flight_controls/park_brake_set" not in peer.commands
    assert "sim/flight_controls/park_brake_release" not in peer.commands


def test_colimata_throttle_moves_the_panel_levers_as_well_as_stock(xp):
    peer, source = xp
    director = _director(source)
    assert director.throttle(0.5)
    expected = [
        (f"Colimata/CON_CC_THRO_position_eng{n}_pct_f", 50.0)
        for n in (1, 2, 3, 4)
    ] + [("Colimata/CON_CC_THRO_position_pct_f", 50.0)]
    eventually(lambda: all(write in peer.writes for write in expected))
    eventually(lambda: any(path == "sim/flightmodel/engine/ENGN_thro_use[0]"
                           for path, _ in peer.writes))


def test_colimata_normal_systems_use_the_panel_not_stock_actuators(xp):
    peer, source = xp
    director = _director(source)
    assert director.battery(True)
    assert director.pitot_heat(True)
    assert director.seatbelts(True)
    assert director.nav_lights(True)
    assert director.taxi_light(True)
    assert director.landing_light(True)
    assert director.anti_ice(True)
    assert director.window_heat(True)
    assert director.wipers(1)
    assert director.oxygen(True)
    assert director.transponder_mode(4)
    assert director.write("HYDRAULIC SWITCH:1", 1.0)

    expected = (
        "Colimata/CON_EG_ELEC2_sw_BATTERY_1_i",
        "Colimata/CON_EG_ELEC2_sw_BATTERY_2_i",
        "Colimata/CON_RP_ROOF_sw_press_heat_1_i",
        "Colimata/CON_RP_LIGHT_sw_fasten_seatblts_i",
        "Colimata/CON_RP_LIGHT_sw_no_smoking_i",
        "Colimata/CON_RP_LIGHT_sw_acf_nav_i",
        "Colimata/CON_RF_LIGHTS_sw_land_taxi_1_ext_i",
        "Colimata/CON_RF_LIGHTS_sw_land_taxi_1_on_i",
        "Colimata/CON_RF_LIGHTS_sw_main_land_1_ext_i",
        "Colimata/CON_RF_LIGHTS_sw_main_land_1_on_i",
        "Colimata/CON_RP_ICE_sw_eng1_IGV_i",
        "Colimata/CON_RF_LIGHTS_sw_wshield_deice_L_i",
        "Colimata/CON_CC_WIPERS_mode_L_i",
        "Colimata/CON_EG_LL_sw_oxygen_i",
        "Colimata/CON_CC_TRANS_sw_on_stby_i",
        "Colimata/CON_CC_TRANS_sw_alt_on_off_i",
        "Colimata/CON_EG_HYD_sw_pump_1_green_i",
    )
    eventually(lambda: all(path in dict(peer.writes) for path in expected))
    writes = dict(peer.writes)
    assert writes["Colimata/CON_EG_ELEC2_sw_BATTERY_1_i"] == 0.0
    assert writes["Colimata/CON_RF_LIGHTS_sw_land_taxi_1_ext_i"] == 1.0
    assert writes["Colimata/CON_CC_TRANS_sw_on_stby_i"] == 1.0
    assert writes["Colimata/CON_CC_TRANS_sw_alt_on_off_i"] == 1.0
    # The corresponding stock light and ice actuators must not be the
    # half-connected state the checklist watches on this add-on.
    assert "sim/cockpit2/switches/taxi_light_on" not in writes
    assert "sim/cockpit2/ice/ice_window_heat_on" not in writes


def test_colimata_alias_table_subscribes_custom_system_state():
    aliases = XP_READ_ALIASES["colimata_concorde"]
    for key in (
        "con_ap_trk_hdg", "con_ap_alt_acq", "con_ap_ias_acq",
        "con_nose_select", "con_cty1", "con_cty4", "con_start_valve1",
        "con_n2_1", "con_n2_4", "con_trim_request", "con_vfe_mode",
        "nav_light", "landing_light", "taxi_light", "engine_anti_ice_on",
        "window_heat_on", "aoa_heat_on", "oxygen_on", "hydraulic_pump_on",
        "con_generator1", "con_tru4", "con_cond_valve1", "con_wiper_L",
        "con_transponder_on", "con_brake_fans"):
        assert key in aliases, key


class _MSFSFake:
    def __init__(self):
        self._model = "dcd_concorde"
        self.writes = []

    def set_variable(self, name, value):
        self.writes.append((name, value))
        return True


def _flight(director, phase):
    return SimpleNamespace(director=director,
                           state=AutonomousState(phase=phase))


def test_concorde_systems_colimata_reheat_follows_the_profile(xp):
    peer, source = xp
    director = _director(source)
    systems = ConcordeSystems()
    toggle = "Colimata/Concorde_FXP/ENG/reheat_toggle"

    state = AircraftState(on_ground=True)
    systems.tick(_flight(director, AutonomousPhase.LINE_UP), state)
    eventually(lambda: peer.commands.count(toggle) == 1)
    systems.tick(_flight(director, AutonomousPhase.LINE_UP), state)
    assert peer.commands.count(toggle) == 1

    # It stays in through the initial acceleration and comes off only
    # once both safe height and 250 kt are behind the aeroplane.
    state = AircraftState(on_ground=False, altitude_agl_ft=3000,
                          indicated_airspeed_kt=300)
    systems.tick(_flight(director, AutonomousPhase.CLIMB), state)
    eventually(lambda: peer.commands.count(toggle) == 2)

    # The transonic acceleration uses it again, then Mach 1.7 ends it.
    state.airspeed_mach = 1.2
    systems.tick(_flight(director, AutonomousPhase.CLIMB), state)
    eventually(lambda: peer.commands.count(toggle) == 3)
    state.airspeed_mach = 1.8
    systems.tick(_flight(director, AutonomousPhase.CLIMB), state)
    eventually(lambda: peer.commands.count(toggle) == 4)


def test_dcd_reheat_and_ratings_are_lvar_writes():
    sim = _MSFSFake()
    director = FlightDirector(sim)
    systems = ConcordeSystems()
    flight = _flight(director, AutonomousPhase.LINE_UP)
    systems.tick(flight, AircraftState(on_ground=True))

    writes = dict(sim.writes)
    for engine in range(1, 5):
        assert writes[f"L:ENG_CTRL{engine}"] == 1.0
        assert writes[f"L:ENG_FLIGHT_RATING_MODE_{engine}"] == 1.0
        assert writes[f"L:ENG_CRUISE_RATING_SWITCH_{engine}"] == 0.0

    sim.writes.clear()
    systems.tick(_flight(director, AutonomousPhase.CRUISE),
                 AircraftState(on_ground=False, altitude_agl_ft=50000,
                               indicated_airspeed_kt=500))
    writes = dict(sim.writes)
    for engine in range(1, 5):
        assert writes[f"L:ENG_CTRL{engine}"] == 0.0
        assert writes[f"L:ENG_FLIGHT_RATING_MODE_{engine}"] == 0.0
        assert writes[f"L:ENG_CRUISE_RATING_SWITCH_{engine}"] == 1.0


def test_dcd_modes_use_the_concorde_fcu_enums():
    sim = _MSFSFake()
    director = FlightDirector(sim)
    director.heading(90)
    director.approach(True)
    director.go_around()
    writes = dict(sim.writes)
    assert writes["L:HDG_AP_VALUE"] == 90.0
    assert writes["L:AP_LAT_MODE"] == 11.0  # go-around, the last lateral write
    assert writes["L:AP_VERT_MODE"] == 13.0
    assert writes["L:AP_LONG_MODE"] == 10.0
    # The approach writes precede the go-around writes but still occurred.
    assert (("L:AP_LAT_MODE", 9.0) in sim.writes
            and ("L:AP_VERT_MODE", 11.0) in sim.writes)
