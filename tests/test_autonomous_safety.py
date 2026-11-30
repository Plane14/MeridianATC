from __future__ import annotations

from queue import SimpleQueue
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc.autonomous import AutonomousFlight
from meridianatc.atc.autonomous._shared import AutonomousPhase, AutonomousState
from meridianatc.atc.autonomous_heli import ENGINE_START, RotorcraftFlight
from meridianatc.atc.callouts import Callouts, Situation
from meridianatc.atc.copilot import readback
from meridianatc.atc.intents import Intent, IntentParser
from meridianatc.atc.phraseology import Aircraft, Phraseology, Weather
from meridianatc.atc.session import Instruction, station_key
from meridianatc.atc.speech import parse_callsign
from meridianatc.atc.trafficinfo import Contact
from meridianatc.sim.state import AircraftState


def _fo():
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState(phase=AutonomousPhase.CRUISE)
    fo._enabled = True
    fo._heli = None
    fo._safety_inbox = SimpleQueue()
    fo.session = SimpleNamespace(
        aircraft=Aircraft(parse_callsign("N123AB")), assigned_heading=270,
        assigned_altitude_ft=5000, ifr=True, tcas_ra_active=False)
    fo.brain = Mock()
    fo.brain.for_station.return_value = Phraseology()
    fo._fly_safety_command = Mock()
    fo._safety_transmit = Mock(return_value=True)
    return fo


@pytest.mark.parametrize("minimum,target", [(0, 6200), (7000, 7000)])
def test_terrain_alert_targets_minimum_or_agl_margin(minimum, target):
    fo = _fo()
    state = AircraftState(altitude_ft=5000, altitude_agl_ft=300, on_ground=False)
    station = SimpleNamespace(ident="KJFK")
    alert = Instruction("low_altitude_alert", "", values={"minimum_ft": minimum},
                        issued_at=100, language="en")
    fo.receive_safety_alert(fo.session, station, alert)
    assert fo._fly_safety_alert(state, 101)
    fo._fly_safety_command.assert_called_with(state, target + 100, rate=2000)
    assert fo._safety_transmit.call_count == 1
    state.altitude_ft = target
    assert fo._fly_safety_alert(state, 110)
    assert fo.state.safety_target is None
    assert fo._safety_transmit.call_count == 2


def test_traffic_alert_flies_and_reads_back_the_heading_until_clear():
    fo = _fo()
    state = AircraftState(altitude_ft=5000, on_ground=False)
    alert = Instruction("traffic_alert", "", values={"heading": 240},
                        issued_at=100, language="en")
    fo.receive_safety_alert(fo.session, object(), alert)
    assert fo._fly_safety_alert(state, 101)
    fo._fly_safety_command.assert_called_with(state, 5000, rate=0, heading=240)
    assert "two four zero" in fo._safety_transmit.call_args.args[0]
    assert not fo._fly_safety_alert(state, 137)


def test_native_ra_reversal_and_both_clearance_reports():
    fo = _fo()
    state = AircraftState(altitude_ft=5000, heading_magnetic=270, on_ground=False,
                          tcas_advisory=2, tcas_message=1)
    assert fo._fly_collision_resolution(state)
    fo._fly_safety_command.assert_called_with(state, 6200, 1500)
    state.tcas_message = 9
    assert fo._fly_collision_resolution(state)
    fo._fly_safety_command.assert_called_with(state, 3800, -1500)
    state.tcas_advisory = 0
    state.altitude_ft = 4500
    assert fo._fly_collision_resolution(state)
    assert fo._fly_collision_resolution(state)
    fo._fly_safety_command.assert_called_with(state, 5000, 1500, 270)
    state.altitude_ft = 4850
    state.indicated_altitude_ft = 5000
    assert not fo._fly_collision_resolution(state)
    messages = [call.args[0] for call in fo._safety_transmit.call_args_list]
    parser = IntentParser(["N123AB"])
    assert [parser.parse(text).intent for text in messages] == [
        Intent.TCAS_RA, Intent.CLEAR_OF_CONFLICT, Intent.CLEAR_OF_CONFLICT]
    assert "returning to" in messages[1] and "resumed" in messages[2]


def test_unavailable_native_ra_uses_a_closing_threat_not_a_passing_contact():
    fo = _fo()
    state = AircraftState(latitude=51, longitude=1, altitude_ft=5000, on_ground=False,
                          altitude_agl_ft=4000, track_true=360, ground_speed_kt=180)
    contact = Contact("TEST2", "B738", 51.025, 1, 5200, 180, 180)
    fo._surface_contacts = Mock(return_value=[contact])
    assert fo._estimated_resolution(state, "") == (-1500, "TEST2")
    state.tcas_advisory = 0
    assert not fo._fly_collision_resolution(state)


def test_estimated_ra_counters_projected_relative_height_and_honors_terrain():
    fo = _fo()
    state = AircraftState(latitude=51, longitude=1, altitude_ft=5000, on_ground=False,
                          altitude_agl_ft=1800, track_true=360, ground_speed_kt=180)
    above = Contact("TEST2", "B738", 51.025, 1, 5200, 180, 180)
    fo._surface_contacts = Mock(return_value=[above])
    assert fo._fly_collision_resolution(state)
    fo._fly_safety_command.assert_called_with(state, 4700, -900)
    state.altitude_ft = 4700
    state.altitude_agl_ft = 1500
    assert fo._fly_collision_resolution(state)
    fo._fly_safety_command.assert_called_with(state, 4700, 0)

    state.altitude_ft = 5000
    state.altitude_agl_ft = 1800
    state.vertical_speed_fpm = 1200
    fo._surface_contacts.return_value = [
        Contact("TEST2", "B738", 51.025, 1, 5140, 180, 180, 200)]
    assert fo._estimated_resolution(state, "") == (1500, "TEST2")


def test_icao_startup_waits_for_a_fresh_approval_not_just_a_delay():
    fo = _fo()
    station = SimpleNamespace(ident="EGLL", position="GND", mhz=121.7)
    fo._startup_station = Mock(return_value=station)
    fo._fo_say = Mock(return_value=True)
    assert not fo._startup_clear(10)
    fo.session.last_instruction = Instruction(
        "start_up", station_key(station), values={"delay_minutes": 1}, issued_at=12)
    assert not fo._startup_clear(70)
    assert fo._fo_say.call_count == 1
    assert not fo._startup_clear(72)
    assert fo._fo_say.call_count == 2
    fo.session.last_instruction = Instruction(
        "start_up", station_key(station), values={"delay_minutes": 0}, issued_at=73)
    assert fo._startup_clear(74)


def test_rotorcraft_powers_radio_before_waiting_for_start_approval():
    owner = Mock()
    rotor = RotorcraftFlight(owner)
    state = AircraftState(battery_master=False, avionics_master=False)

    def startup_clear(_now):
        owner._send_event.assert_any_call(b"MASTER_BATTERY_SET", 1)
        owner._send_event.assert_any_call(b"AVIONICS_MASTER_SET", 1)
        return False

    owner._startup_clear.side_effect = startup_clear
    rotor._start(state)
    assert not rotor.state.start_sent
    assert len(owner._send_event.call_args_list) == 2
    owner._startup_clear.side_effect = None
    owner._startup_clear.return_value = True
    rotor._start(state)
    owner._send_event.assert_any_call(ENGINE_START, 1)


def test_runway_condition_uses_model_distance_and_available_pavement():
    fo = _fo()
    fo.state.runway_length_ft = 5500
    fo._runway_condition_code = Mock(return_value=3)
    fo._emit = Mock()
    light = AircraftState(suggested_runway_landing_ft=1800)
    heavy = AircraftState(suggested_runway_landing_ft=3500)
    assert fo._contaminated_runway_usable(light, arriving=True)
    assert not fo._contaminated_runway_usable(heavy, arriving=True)
    fo._runway_condition_code.return_value = 1
    assert not fo._contaminated_runway_usable(light, arriving=True)


def test_msfs_ice_observed_after_lineup_prevents_starting_the_roll():
    fo = _fo()
    fo.state.sub = "wait_clearance"
    fo.state.aligned = True
    fo.session.cleared_takeoff = True
    fo.session.departure_runway = "09"
    fo._dir = Mock()
    fo.sim = None
    fo._dir.sim = None
    fo._compute_speeds = Mock()
    fo._airborne_confirmed = Mock(return_value=False)
    fo._runway_blocked = Mock(return_value=False)
    fo._stop = Mock()
    fo._goto_sub = Mock()
    fo._emit = Mock()
    fo._field_weather = Mock(return_value=Weather(runway_condition_code=6))
    state = AircraftState(source="simconnect", surface_condition=2,
                          on_any_runway=True, surface_info_valid=True)

    fo._phase_takeoff(state, 100)
    fo._goto_sub.assert_not_called()
    fo.director.parking_brake.assert_called_with(True)
    assert fo.state.unsuitable_runway == (False, "09", 1)

    state.surface_condition = 0
    fo._phase_takeoff(state, 110)
    fo._goto_sub.assert_called_once_with("roll")


def test_runway_autobrake_uses_each_simulators_native_control():
    fo = _fo()
    fo.session.profile = SimpleNamespace(airliner=True)
    fo.sim = None
    fo._dir = Mock(sim=None)
    fo._runway_condition_code = Mock(return_value=3)
    state = AircraftState(source="simconnect", autobrake_pos=1)
    fo._arm_runway_autobrake(state, arriving=True)
    fo.director.once.assert_called_once_with("landing_autobrake_3", b"AUTOBRAKE_HI_SET")

    state.source = "xplane"
    fo._arm_runway_autobrake(state, arriving=True)
    fo._arm_runway_autobrake(state, arriving=False)
    assert [args for args, _ in fo.director.write.call_args_list] == [
        ("AUTO BRAKE SWITCH CB", 5.0), ("AUTO BRAKE SWITCH CB", 0.0)]
    state.autobrake_pos = None
    fo._arm_runway_autobrake(state, arriving=True)
    assert fo.director.write.call_count == 2


@pytest.mark.parametrize("visibility,expected", [(2, 1000), (8, 500)])
def test_fo_selects_the_stabilization_gate_from_weather(visibility, expected):
    fo = _fo()
    fo._field_weather = Mock(return_value=Weather(raw="METAR", visibility_sm=visibility))
    assert fo._stabilized_approach_gate() == expected


def test_ifr_decision_altitude_and_hundred_above_use_indicated_height():
    calls = Callouts()
    situation = Situation("airliner", rules="ifr", minimums=1200,
                          field_elevation_ft=950)
    high = AircraftState(on_ground=False, altitude_ft=1400,
                         indicated_altitude_ft=1350, vertical_speed_fpm=-500)
    above = AircraftState(on_ground=False, altitude_ft=1350,
                          indicated_altitude_ft=1300, vertical_speed_fpm=-500)
    minimum = AircraftState(on_ground=False, altitude_ft=1250,
                            indicated_altitude_ft=1200, vertical_speed_fpm=-500)
    assert [call.cue for call in calls._approach(high, above, situation)] == [
        "approaching_minimums"]
    assert [call.cue for call in calls._approach(above, minimum, situation)] == [
        "minimums"]


def test_fo_visual_and_special_vfr_entry_readbacks():
    ph = Phraseology()
    aircraft = _fo().session.aircraft
    visual = readback(Instruction("visual_approach", "", "", {"runway": "09"}),
                      aircraft, ph)
    assert "visual approach" in visual.lower()
    assert ph.rwy("09") in visual
    svfr = readback(Instruction("svfr_entry", "", "", {
        "vfr_ceiling_ft": 1500, "altimeter": 1007,
    }), aircraft, ph)
    assert ph.alt(1500) in svfr
    assert ph.pressure(1007) in svfr


def test_approach_checklist_is_not_started_during_the_missed_approach():
    fo = _fo()
    fo.state.sub = "go_around"
    fo._run_checklist_for_phase = Mock()
    fo._fly_go_around = Mock()
    state = AircraftState()
    fo._phase_approach(state, 25)
    fo._fly_go_around.assert_called_once_with(state, 25)
    fo._run_checklist_for_phase.assert_not_called()
