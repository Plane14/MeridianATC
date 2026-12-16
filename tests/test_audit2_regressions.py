"""Regressions from the second audit pass: chain-leg state, altimeter
units, checklist toggles and held live traffic."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest


def _flight():
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    flight = AutonomousFlight.__new__(AutonomousFlight)
    flight.state = AutonomousState()
    return flight


def test_an_inches_altimeter_is_dialled_in_hectopascals():
    """A "2992" from the controller is not written as 29.92 hPa."""
    from meridianatc.atc.autonomous import AutonomousFlight
    convert = AutonomousFlight._altimeter_hpa
    assert convert(29.92) == pytest.approx(1013.2, abs=0.2)
    assert convert(30.00) == pytest.approx(1015.9, abs=0.2)
    assert convert(1013) == 1013
    assert convert(0) == 0


def test_the_radio_dial_compares_like_units():
    """The dialled check cannot call 29.92 inHg 'already at 29.92 hPa'."""
    flight = _flight()
    flight._dialled_at = 0.0
    flight.state.squawk_dialled = "1200"
    flight.state.altimeter_dialled = 0.0
    flight.sim = SimpleNamespace(set_squawk=lambda code: True)
    flight._dir = SimpleNamespace(kohlsman=Mock(), sim=flight.sim)
    sim_state = SimpleNamespace(
        kohlsman_hpa=1013.0, transponder_code="1200")
    flight.session = SimpleNamespace(squawk="1200", altimeter=29.92)
    # 1013.25 hPa showing, 29.92 given: the two match within half a
    # hectopascal -- nothing is dialled, the figure is remembered.
    flight._dial_radios(sim_state, 100.0)
    flight._dir.kohlsman.assert_not_called()
    assert flight.state.altimeter_dialled == pytest.approx(1013.2, abs=0.2)


def test_a_chained_leg_forgets_the_last_legs_session():
    """The readback owed on leg one is not owed again on leg two."""
    from meridianatc.atc.phraseology import Aircraft
    from meridianatc.atc.session import FlightSession
    from meridianatc.atc.speech import parse_callsign

    flight = _flight()
    session = FlightSession(Aircraft(parse_callsign("N123")))
    # Leg one's leavings.
    session.squawk = "4567"
    session.altimeter = 29.92
    session.assigned_altitude_ft = 11000.0
    session.assigned_heading = 270.0
    session.cleared_landing = True
    session.going_around = True
    session.emergency = "MAYDAY"
    session.pending = object()
    session.taxi_path = ["A", "B"]
    session.log.append((0.0, "tower", "cleared to land"))
    flight.session = session
    flight.navdb = SimpleNamespace(
        airport=lambda ident: SimpleNamespace(ident=ident))

    flight._reset_session_for_leg({
        "origin": "EGLL", "destination": "LFPG",
        "cruise_altitude_ft": 35000, "ifr": True})

    assert session.squawk == "1200"
    assert session.altimeter == 0.0
    assert session.assigned_altitude_ft == 0.0
    assert session.assigned_heading is None
    assert session.cleared_landing is False
    assert session.going_around is False
    assert session.emergency == ""
    assert session.pending is None
    assert session.taxi_path == []
    # What is kept: the aeroplane, the transcript, the new leg's fields.
    assert session.aircraft.callsign.written == "N123"
    assert session.log == [(0.0, "tower", "cleared to land")]
    assert session.departure.ident == "EGLL"
    assert session.destination.ident == "LFPG"
    assert session.destination_input == "LFPG"
    assert session.cruise_altitude_ft == 35000


def test_a_toggle_switch_is_asked_once_per_checklist_item():
    """A seatbelt toggle re-asked would turn the sign back off."""
    flight = _flight()
    flight._checklist_sent = set()
    flight._switch_for = Mock(return_value=True)
    flight.crew = SimpleNamespace(
        checklists=SimpleNamespace(_expected=lambda c: c.value))
    state = SimpleNamespace(seatbelt_sign=False)
    check = SimpleNamespace(
        var="seatbelt_sign", value=1, op="eq", tolerance=0.0)
    item = SimpleNamespace(checks=(check,))

    assert flight._perform_check_item(state, item) is True
    assert flight._perform_check_item(state, item) is True
    assert flight._switch_for.call_count == 1
    # The next item gets its own ask.
    flight._checklist_sent.clear()
    assert flight._perform_check_item(state, item) is True
    assert flight._switch_for.call_count == 2


def test_a_held_live_aeroplane_is_let_go_when_its_strip_goes():
    """An unreleased hold draws a statue on the feed forever."""
    from meridianatc.atc.traffic.core import TrafficInjector

    injector = TrafficInjector.__new__(TrafficInjector)
    injector.hold_live = Mock()
    held = SimpleNamespace(live_held="runway", hex="abc123")
    injector._release_held(held)
    injector.hold_live.assert_called_once_with("abc123", False)
    assert held.live_held == ""
    # And one never held asks nothing of the feed.
    injector.hold_live.reset_mock()
    injector._release_held(SimpleNamespace(live_held="", hex="def456"))
    injector.hold_live.assert_not_called()


def test_the_turnaround_believes_the_tanks_not_the_write():
    """A tank write the model ignores is nobody bringing the fuel: the
    uplift is checked against the gauges like a real turnaround, and a
    write that changed nothing falls through to the shortfall rules."""
    from meridianatc.atc.autonomous import AutonomousPhase

    flight = _flight()
    flight._turnaround_service = True
    flight._is_helicopter = False
    flight._fuel_capacity_seen = 0.0
    flight.navdb = SimpleNamespace(
        airport=lambda ident: SimpleNamespace(ident=ident))
    flight.session = SimpleNamespace(destination=None)
    flight.brain = SimpleNamespace(ground=None)
    flight._pick_alternate = Mock(return_value=None)
    flight._fuel_needed_gal = Mock(return_value={
        "leg_gal": 50.0, "divert_gal": 10.0, "reserve_gal": 15.0,
        "total_gal": 75.0, "alternate": None})
    flight._write_fuel = Mock(side_effect=lambda gal: (
        setattr(flight.state, "fuel_wrote", True) or True))
    flight.on_event = Mock()
    flight.state.plan_flight = {"destination": "LFPG"}
    state = SimpleNamespace(engines_running=False, rotor_rpm_pct=0.0,
                            fuel_total_gal=10.0, fuel_capacity_gal=100.0)

    # The write is accepted, but the answer comes from the gauges: the
    # stand waits on them a moment.
    assert flight._service_turnaround(state, 100.0) is False
    flight._write_fuel.assert_called_once_with(75.0)
    assert flight._service_turnaround(state, 105.0) is False
    assert flight.state.phase != AutonomousPhase.SHUTDOWN

    # Fuel that never arrives past the grace window is a shortfall like
    # any other: the FO signs the aeroplane off, he does not guess.
    assert flight._service_turnaround(state, 120.0) is False
    assert flight.state.phase == AutonomousPhase.SHUTDOWN


def test_the_turnaround_loads_the_leg_the_tanks_confirm():
    """The write lands where the gauges say so: the leg is loaded on
    the tanks' figure, and a fuller tank still covers a shorter leg."""
    from meridianatc.atc.autonomous import AutonomousPhase  # noqa: F401

    flight = _flight()
    flight._turnaround_service = True
    flight._is_helicopter = False
    flight._fuel_capacity_seen = 0.0
    flight.navdb = SimpleNamespace(
        airport=lambda ident: SimpleNamespace(ident=ident))
    flight.session = SimpleNamespace(destination=None)
    flight.brain = SimpleNamespace(ground=None)
    flight._pick_alternate = Mock(return_value=None)
    flight._fuel_needed_gal = Mock(return_value={
        "leg_gal": 50.0, "divert_gal": 10.0, "reserve_gal": 15.0,
        "total_gal": 75.0, "alternate": None})
    flight._write_fuel = Mock(side_effect=lambda gal: (
        setattr(flight.state, "fuel_wrote", True) or True))
    flight.on_event = Mock()
    flight.state.plan_flight = {"destination": "LFPG"}
    state = SimpleNamespace(engines_running=False, rotor_rpm_pct=0.0,
                            fuel_total_gal=10.0, fuel_capacity_gal=100.0)

    assert flight._service_turnaround(state, 200.0) is False
    # The model takes the write: the next read carries the uplift.
    state.fuel_total_gal = 76.0
    assert flight._service_turnaround(state, 201.0) is True


def test_the_turnaround_shuts_the_engines_at_blocks():
    """A crew that sets the parking brake shuts the engines: the stand
    delay is not spent burning the fuel the next leg was just loaded
    with."""
    from meridianatc.atc.autonomous import AutonomousPhase

    flight = _flight()
    flight.state.phase = AutonomousPhase.CHAIN_NEXT
    flight.state.sub = "delay"
    flight.state.phase_entered_at = 100.0
    flight._chain_delay = 120.0
    flight._shutdown_engines = Mock()
    state = SimpleNamespace(engines_running=True)

    flight._phase_chain_next(state, 110.0)
    flight._shutdown_engines.assert_called_once()

    # Already shut, nothing more is sent.
    state.engines_running = False
    flight._phase_chain_next(state, 111.0)
    flight._shutdown_engines.assert_called_once()


def test_a_leg_change_arms_the_climbs_fms_direct_again():
    """The present-position direct and the vector rewrite are spent on
    the leg's climb: a new leg that inherits 'done' never gets its own
    FMS write."""
    flight = _flight()
    flight._wind_z_hist = []
    flight._adapt = None
    flight._fms_direct_done = True
    flight._vector_fms_hdg = 270.0
    flight._fuel_leg_since = 9.0
    flight._fuel_min_since = 4.0
    flight._depart_fuel_wrote_at = -1.0
    flight._flow_ema = 2400.0
    flight._flow_ema_at = 88.0
    flight._electrical_since = 8.0
    flight._engines_since = 6.0
    flight._nav_off_since = 7.0
    flight._procedure_path_key = ("TEST", "ILS 24", "24", "24", 3)
    flight._procedure_path_index = 2
    flight._circle_seg = 4
    flight._circle_seg_at = 90.0
    flight._circuit_pursue = 91.0
    flight._circuit_pursue_pt = (50.0, 4.0)
    flight._stand_overshot = True
    flight._stranded_rejoin = True
    flight._taxi_rejoin_override = True
    flight._strobe_for_crossing = True
    flight._taxi_engine_restart_at = 92.0
    flight._self_plan_in_at = 93.0
    flight._com_dial_target = 118055
    flight._com_dialled_at = 94.0
    flight._com_retry_at = 95.0
    flight._unstable_since = 96.0
    flight._ga_marked_at = 97.0
    flight._ga_slow_since = 98.0
    flight._recovery_at = 99.0
    flight._weather_reclearance_at = 100.0
    flight._step_climb_asked_at = 101.0
    flight._step_climb_session = object()
    flight._step_climb_level = 6000.0
    flight._step_climb_reference_lb = 160000.0

    flight._reset_scratch()

    assert flight._fms_direct_done is False
    assert flight._vector_fms_hdg is None
    assert flight._fuel_leg_since == 0.0
    assert flight._fuel_min_since == 0.0
    assert flight._depart_fuel_wrote_at == 0.0
    assert flight._flow_ema == 0.0
    assert flight._flow_ema_at == 0.0
    assert flight._electrical_since == 0.0
    assert flight._engines_since == 0.0
    assert flight._nav_off_since == 0.0
    assert flight._procedure_path_key is None
    assert flight._procedure_path_index == 0
    assert flight._circle_seg is None
    assert flight._circle_seg_at == 0.0
    assert flight._circuit_pursue is None
    assert flight._circuit_pursue_pt is None
    assert flight._stand_overshot is False
    assert flight._stranded_rejoin is False
    assert flight._taxi_rejoin_override is False
    assert flight._strobe_for_crossing is False
    assert flight._taxi_engine_restart_at is None
    assert flight._self_plan_in_at == float("-inf")
    assert flight._com_dial_target is None
    assert flight._com_dialled_at == 0.0
    assert flight._com_retry_at == float("-inf")
    assert flight._unstable_since is None
    assert flight._ga_marked_at == 0.0
    assert flight._ga_slow_since is None
    assert flight._recovery_at == 0.0
    assert flight._weather_reclearance_at == 0.0
    assert flight._step_climb_asked_at == 0.0
    assert flight._step_climb_session is None
    assert flight._step_climb_level == 0.0
    assert flight._step_climb_reference_lb == 0.0


def test_a_descent_readback_keeps_the_transition_level_units():
    """EBBR arrival: the controller descended BEL8KA out of the transition
    layer to four thousand seven hundred feet, and the FO answered 'flight
    level zero four seven'. Below the transition level it is an altitude;
    the readback must use the level boundary the clearance was worded with."""
    from meridianatc.atc.copilot import confirmation, readback
    from meridianatc.atc.phraseology import Aircraft, Phraseology
    from meridianatc.atc.session import Instruction
    from meridianatc.atc.speech import Callsign

    aircraft = Aircraft(callsign=Callsign(
        written="BEL8KA", spoken_full="beeline eight kilo alpha",
        spoken_short="beeline eight kilo alpha", telephony="Beeline",
        is_airline=True))
    p = Phraseology("icao", transition=4500)
    text = p.descend_maintain(aircraft, 4700, transition_altitude=4500,
                              transition_level=6000)
    instruction = Instruction(
        "altitude", "EBBR:app", text,
        {"altitude_ft": 4700, "climbing": False, "transition_level": 6000})

    said = readback(instruction, aircraft, p)
    assert "four thousand seven hundred feet" in said
    assert "flight level" not in said.lower()
    confirmed = confirmation(instruction)
    assert confirmed.startswith("4 thousand")
    assert confirmed.endswith("feet set.")
    assert "flight level" not in confirmed.lower()


def test_a_vector_step_never_lands_in_the_transition_layer():
    """Brussels' profile arithmetic produced a 4700-ft step between the
    4500-ft transition altitude and the roughly FL060 transition level.
    Nothing is assigned in that layer: the step goes below it when the
    terrain floor allows, and stays at the first valid level when it does not."""
    from meridianatc.atc.controller import ControllerBrain
    from meridianatc.atc.phraseology import Weather

    brain = ControllerBrain.__new__(ControllerBrain)
    brain._transition_altitude = lambda airport: 4500
    airport = SimpleNamespace(ident="EBBR")
    weather = Weather(qnh_hpa=1013.0)

    assert brain.out_of_the_layer(airport, weather, 4700, floor_ft=3000) == 4000
    assert brain.out_of_the_layer(airport, weather, 4700, floor_ft=4500) == 6000
    assert brain.out_of_the_layer(airport, weather, 7000, floor_ft=3000) == 7000
    assert brain.out_of_the_layer(airport, weather, 4000, floor_ft=3000) == 4000


def test_a_chained_leg_keeps_the_aircrafts_hull():
    """A floatplane's next leg still lands on water: the aircraft
    figures survive the state reset like the aircraft field itself."""
    from meridianatc.atc.phraseology import Aircraft
    from meridianatc.atc.session import FlightSession
    from meridianatc.atc.speech import parse_callsign
    from meridianatc.config import Config

    flight = _flight()
    flight.state.aircraft_floats = True
    flight.state.aircraft_type = "DHC2"
    flight.state.aircraft_range_nm = 400.0
    session = FlightSession(Aircraft(parse_callsign("N123")))
    flight.session = session
    flight.config = Config()
    flight.navdb = SimpleNamespace(airport=lambda ident: SimpleNamespace(
        ident=ident, lat=45.0, lon=-75.0))
    flight._dir = None
    flight._heli = None
    flight._adapt = None
    flight._wind_z_hist = []
    flight.use_route = Mock()
    flight.crew = SimpleNamespace(begin=Mock())
    flight.on_event = Mock()

    flight._load_next_flight({"origin": "CYAA", "destination": "CYZZ",
                              "cruise_altitude_ft": 4000, "ifr": True})

    assert flight.state.aircraft_floats is True
    assert flight.state.aircraft_type == "DHC2"
    flight.use_route.assert_called_once()


def test_a_go_around_drops_the_modes_the_approach_armed():
    """A missed approach flown by hand fights an AP still in the
    descent it was armed for: the modes go off with the TO/GA press."""
    from meridianatc.atc.autonomous import AutonomousPhase

    flight = _flight()
    flight.sim = Mock()
    flight._dir = Mock()
    flight._dir.sim = flight.sim
    flight.state.phase = AutonomousPhase.APPROACH
    flight.state.approach_recipe = SimpleNamespace(missed_alt_ft=4000.0)
    flight.state.ap_master = True
    flight.state.ap_vs_mode = True
    flight.state.ap_speed_mode = True
    flight.state.ap_nav_mode = True
    flight._field_elevation = Mock(return_value=0.0)
    flight.session = SimpleNamespace(assigned_altitude_ft=1800.0,
                                     assigned_heading=182.0)
    flight._prop_levers = Mock()
    flight._g_pull_cap = Mock(return_value=0.3)
    flight._perf = SimpleNamespace(goaround_kt=0.0)
    flight._vapp = Mock(return_value=65.0)
    flight._manage_radio = False
    flight.on_event = Mock()
    state = SimpleNamespace(altitude_ft=500.0, flaps_index=2,
                            source="simconnect")

    flight._start_go_around(state)

    flight._dir.autopilot.assert_called_with(False)
    flight._dir.vs_hold.assert_called_with(False)
    flight._dir.airspeed_hold.assert_called_with(False)
    assert flight.state.ap_master is False
    assert flight.state.ap_vs_mode is False
    assert flight.session.assigned_altitude_ft is None
    assert flight.session.assigned_heading is None


def test_a_go_around_pull_yields_to_the_speed():
    """The 2026-11-22 LECO crash: the go-around's hand-flown pull took
    the aeroplane to +15 degrees at 82 kt and the wing gave way. Near
    the stall the nose does not come up; well into it comes down. But
    the gate is the stall margin, not the climb figure -- the EDME
    missed, held nose-down below the climb figure at five hundred feet
    with ninety knots in hand, never climbed at all."""
    flight = _flight()
    flight._perf = SimpleNamespace(goaround_kt=80.0)
    flight.state.climb_kt = 0.0
    flight._vapp = Mock(return_value=65.0)

    # Room to climb in: the asked pull goes through.
    fast = SimpleNamespace(indicated_airspeed_kt=100.0)
    assert flight._go_around_pull(fast, 0.3) == 0.3
    # Between the approach figure and the climb figure the pull still
    # goes through: pitched for the attitude at full power the aeroplane
    # climbs away from the speed the approach already had -- holding the
    # nose down there is the EDME missed that never climbed.
    climbing = SimpleNamespace(indicated_airspeed_kt=75.0)
    assert flight._go_around_pull(climbing, 0.25) == 0.25
    # Under the approach figure the nose stops rising.
    slowing = SimpleNamespace(indicated_airspeed_kt=64.0)
    assert flight._go_around_pull(slowing, 0.25) == 0.0
    # Badly decayed: the wing is unloaded, not pulled through the stall.
    stalling = SimpleNamespace(indicated_airspeed_kt=54.0)
    assert flight._go_around_pull(stalling, 0.25) == -0.1
    # No speed read at all: no invented bound.
    deaf = SimpleNamespace(indicated_airspeed_kt=0.0)
    assert flight._go_around_pull(deaf, 0.3) == 0.3


def test_a_bus_never_seen_alive_is_not_a_collapse():
    """The 2026-11-20 case: the model whose main-bus index read zero
    from the ramp to the flare is a channel it never wired, not a bus
    that died -- the watch learns a live figure first, and only then
    knows what dead looks like."""
    from meridianatc.atc.autonomous import AutonomousPhase

    flight = _flight()
    flight.state.phase = AutonomousPhase.CRUISE
    flight._declare_emergency = Mock()
    flight._electrical_since = 100.0
    flight._fuel_known = False
    flight._fuel_capacity_seen = 0.0
    flight._fuel_needed_gal = Mock(return_value=None)
    state = SimpleNamespace(on_ground=False, main_bus_volts=0.0,
                            fuel_total_gal=100.0, fuel_capacity_gal=200.0)

    flight._monitor_emergency(state, 120.0)
    assert all(call.args[0] != "electrical"
               for call in flight._declare_emergency.call_args_list)

    # A bus that showed its volts and then lost them is the collapse.
    flight._bus_volts_ref = 14.0
    flight._electrical_since = 100.0
    flight._monitor_emergency(state, 120.0)
    flight._declare_emergency.assert_called_with(
        "electrical", state, mayday=True)

    # A variable the model never publishes is not a collapse.
    flight._declare_emergency.reset_mock()
    flight._electrical_since = 0.0
    quiet = SimpleNamespace(on_ground=False, main_bus_volts=-1.0,
                            fuel_total_gal=100.0, fuel_capacity_gal=200.0)
    flight._monitor_emergency(quiet, 120.0)
    assert all(call.args[0] != "electrical"
               for call in flight._declare_emergency.call_args_list)


def test_a_granted_direct_is_the_one_flown():
    """The direct the controller grants is the direct the FO flies:
    the fix is stored where the direct law watches, not left in the
    transcript."""
    from meridianatc.atc.controller.core import ControllerBrain

    ctl = ControllerBrain.__new__(ControllerBrain)
    fix = SimpleNamespace(ident="ALPHA", name="", lat=0.0, lon=1.0)
    ctl.plan_fixes = [fix]
    session = SimpleNamespace(
        aircraft=SimpleNamespace(), route_direct="",
        route_direct_index=-1, remember=lambda i: i)
    station = SimpleNamespace(callsign="CTR", ident="CTR",
                              position="CTR", mhz=123.45)
    p = Mock()
    p.direct_to = Mock(return_value="direct ALPHA")
    state = SimpleNamespace(latitude=0.0, longitude=0.0,
                            heading_true=90.0)

    reply = ctl._direct_on_the_plan({"fix": "ALPHA"}, session, station,
                                    p, state)

    assert session.route_direct == "ALPHA"
    assert session.route_direct_index == 0
    assert reply.text == "direct ALPHA"


def test_the_first_officer_answers_to_his_first_name():
    """A backspace byte in the pattern where a word boundary was meant
    made the name branch match nothing -- the first officer only ever
    answered to "first officer"."""
    from meridianatc.atc.interphone import FIRST_OFFICER, _addressed, fold

    who, words = _addressed(fold("marie can you check the cabin"), "en",
                            names=["julia"], first_officer=["marie"])
    assert who == FIRST_OFFICER
    assert words == "marie"
    # And a name is a whole word, not the start of a longer one.
    who, _ = _addressed(fold("marie can you check the cabin"), "en",
                        names=[], first_officer=["mar"])
    assert who != FIRST_OFFICER


def test_go_around_stops_commanding_climb_at_the_cleared_altitude():
    """The live LECO scan: the tower's 3,000-ft go-around clearance was
    read back correctly, but the vertical-speed hold stayed commanded at
    climb rate and the Baron climbed through the level. Near or above the
    cleared target the director gets altitude hold, not a continuing VS
    climb, and a clearance received after the go-around started updates
    that target."""
    import time

    flight = _flight()
    flight.sim = Mock()
    flight._dir = Mock()
    flight._dir.sim = flight.sim
    flight._apply_flight_director = Mock()
    flight._flaps_up_one_detent = Mock()
    flight._magnetic = Mock(return_value=32.0)
    flight._perf = SimpleNamespace(climb_fpm=1500.0, goaround_kt=90.0)
    flight.session = SimpleNamespace(assigned_altitude_ft=3000.0,
                                     assigned_heading=32.0)
    flight.state.sub = "go_around"
    flight.state.go_around_at = time.monotonic() - 20.0
    flight.state.missed_alt_ft = 2300.0
    flight.state.missed_nav = None
    flight.state.runway_heading = 210.0
    state = SimpleNamespace(altitude_ft=2900.0, vertical_speed_fpm=1400.0,
                            gear_down=False, has_position=False)

    flight._fly_go_around(state, time.monotonic())

    kwargs = flight._apply_flight_director.call_args.kwargs
    assert kwargs["altitude"] == 3000.0
    assert kwargs["vs_fpm"] == 0.0


def test_lower_atc_altitude_overrides_the_published_missed_altitude():
    """A missed-approach altitude is the procedure's clearance only until
    ATC amends it. A lower assigned level is not climbed through merely
    because the published missed approach says three thousand."""
    import time

    flight = _flight()
    flight.sim = Mock()
    flight._dir = Mock()
    flight._dir.sim = flight.sim
    flight._apply_flight_director = Mock()
    flight._flaps_up_one_detent = Mock()
    flight._magnetic = Mock(return_value=32.0)
    flight._perf = SimpleNamespace(climb_fpm=1500.0, goaround_kt=90.0)
    flight.session = SimpleNamespace(assigned_altitude_ft=2000.0,
                                     assigned_heading=32.0)
    flight.state.sub = "go_around"
    flight.state.go_around_at = time.monotonic() - 20.0
    flight.state.missed_alt_ft = 3000.0
    flight.state.missed_nav = None
    flight.state.runway_heading = 210.0
    state = SimpleNamespace(altitude_ft=1800.0, vertical_speed_fpm=1000.0,
                            gear_down=False, has_position=False)

    flight._fly_go_around(state, time.monotonic())

    kwargs = flight._apply_flight_director.call_args.kwargs
    assert kwargs["altitude"] == 2000.0


def test_powered_lift_chain_planning_uses_vertical_aircraft_rules():
    """BETA's ALIA is not an airliner on the chain planner: it uses small
    fields and a powered-lift level rather than the FL390 ladder."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState

    flight = AutonomousFlight.__new__(AutonomousFlight)
    flight.state = AutonomousState()
    flight.state.aircraft_type = "ALIA"
    flight._is_helicopter = False
    flight._perf = SimpleNamespace(ceiling_ft=0.0)
    flight.get_state = lambda: SimpleNamespace(engine_type=-1, title="BETA Alia-250")
    airport = SimpleNamespace(type="small_airport", lat=43.0, lon=-8.0)
    destination = SimpleNamespace(type="small_airport", lat=44.0, lon=-7.0)

    assert flight._has_ground_services(airport) is True
    level = flight._cruise_altitude(airport, destination, 120.0, True)
    assert level <= 10000


def test_stock_light_types_missing_from_legacy_lists_can_chain_from_small_fields():
    """The Aerolite and Stinson are piston singles even though the old
    hand-maintained light-type list never named them."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState

    flight = AutonomousFlight.__new__(AutonomousFlight)
    flight.state = AutonomousState()
    airport = SimpleNamespace(type="small_airport")
    flight._is_helicopter = False
    for code in ("A103", "L5"):
        flight.state.aircraft_type = code
        assert flight._has_ground_services(airport) is True


def test_an_unpowered_glider_does_not_invent_a_powered_chained_leg():
    """The ASK 21 cannot refuel and taxi out on its own; without a tow
    model chaining it would be fiction, so no destination is selected."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState

    flight = AutonomousFlight.__new__(AutonomousFlight)
    flight.state = AutonomousState()
    flight.state.aircraft_type = "AS21"
    flight.get_state = lambda: SimpleNamespace(
        engine_type=2, title="Schleicher ASK 21")
    flight.session = SimpleNamespace(departure=None)
    flight.navdb = None

    flight._select_next_destination()
    assert flight.state.chain_flights == []


def test_no_sim_chain_ranges_use_the_type_even_without_connected_state():
    """A no-sim chain plan must not give every unlisted type an airliner's
    2,500-mile legs: the stock piston, turboprop, rotor and powered-lift
    types keep their own plausible range."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState

    expected_max = {
        "A103": 100, "PA18": 300, "L5": 250, "RV10": 700,
        "BE9L": 1000, "EVOT": 900, "SF50": 1000,
        "R22": 300, "S76": 410, "ALIA": 250,
    }
    for code, maximum in expected_max.items():
        flight = AutonomousFlight.__new__(AutonomousFlight)
        flight.state = AutonomousState()
        session = SimpleNamespace(
            aircraft=SimpleNamespace(type_code=code, on_floats=False))
        flight.get_state = lambda: (_ for _ in ()).throw(RuntimeError("no sim"))
        flight._compute_aircraft_performance(session)
        assert 0 < flight.state.aircraft_range_nm <= maximum + 1, (
            code, flight.state.aircraft_range_nm)


def test_stock_light_and_turboprop_chain_levels_are_class_based():
    """PA-18/RV-10 and the King Air are absent from the legacy light-type
    list, but their chain leg must still use piston/turboprop altitudes."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState

    flight = AutonomousFlight.__new__(AutonomousFlight)
    flight.state = AutonomousState()
    flight._is_helicopter = False
    flight._perf = SimpleNamespace(ceiling_ft=0.0)
    flight.get_state = lambda: SimpleNamespace()
    origin = SimpleNamespace(lat=43.0, lon=-8.0)
    destination = SimpleNamespace(lat=44.0, lon=-7.0)

    for code in ("PA18", "RV10", "A103", "L5"):
        flight.state.aircraft_type = code
        assert flight._cruise_altitude(origin, destination, 120.0, True) <= 6000
    flight.state.aircraft_type = "BE9L"
    assert flight._cruise_altitude(origin, destination, 450.0, True) <= 25000


def test_a_visual_go_around_levels_at_pattern_height_not_the_instrument_missed():
    """LOWS live: a VFR missed approach climbed toward the instrument-style
    field+2000/published figure and never rejoined the visual circuit."""
    from meridianatc.atc.autonomous import AutonomousPhase

    flight = _flight()
    flight.sim = Mock()
    flight._dir = Mock()
    flight._dir.sim = flight.sim
    flight.state.phase = AutonomousPhase.APPROACH
    flight.state.approach_recipe = SimpleNamespace(missed_alt_ft=4000.0)
    flight._field_elevation = Mock(return_value=1000.0)
    flight.session = SimpleNamespace(assigned_altitude_ft=None,
                                     assigned_heading=None, ifr=False)
    flight._prop_levers = Mock()
    flight._flaps_up_one_detent = Mock()
    flight._g_pull_cap = Mock(return_value=0.3)
    flight._perf = SimpleNamespace(goaround_kt=0.0)
    flight._vapp = Mock(return_value=65.0)
    flight._manage_radio = False
    flight.on_event = Mock()
    state = SimpleNamespace(altitude_ft=1500.0, flaps_index=2,
                            source="simconnect", gear_down=False,
                            vertical_speed_fpm=0.0, has_position=False)

    flight._start_go_around(state)

    assert flight.state.missed_alt_ft == 2000.0


def test_an_overshot_go_around_exits_to_the_rejoin_instead_of_climbing_forever():
    """Once above the cleared/pattern level the next hold can descend back;
    waiting for a near-zero climb rate first left the C172 on upwind for minutes."""
    import time

    flight = _flight()
    flight.sim = Mock()
    flight._dir = Mock()
    flight._dir.sim = flight.sim
    flight._apply_flight_director = Mock()
    flight._flaps_up_one_detent = Mock()
    flight._magnetic = Mock(return_value=32.0)
    flight._goto_sub = Mock()
    flight._divert_after_go_arounds = Mock()
    flight._divert_for_weather = Mock()
    flight._perf = SimpleNamespace(climb_fpm=1500.0, goaround_kt=90.0)
    flight.session = SimpleNamespace(assigned_altitude_ft=2000.0,
                                     assigned_heading=32.0)
    flight.state.sub = "go_around"
    flight.state.go_around_at = time.monotonic() - 20.0
    flight.state.missed_alt_ft = 2000.0
    flight.state.missed_nav = None
    flight.state.runway_heading = 210.0
    flight.state.divert_after_missed = False
    flight.state.weather_gas = 0
    flight._weather_reactions = False
    flight.on_event = Mock()
    state = SimpleNamespace(altitude_ft=2300.0, vertical_speed_fpm=1400.0,
                            gear_down=False, has_position=False)

    flight._fly_go_around(state, time.monotonic())

    flight._goto_sub.assert_called_with("intercept")


def test_the_initial_go_around_actively_levels_a_carried_bank():
    """A centered yoke is not wings-level flight during the hand-flown
    go-around: bank carried out of the flare must be opposed while the
    autopilot is still out of the loop."""
    import time

    flight = _flight()
    flight.sim = Mock()
    director = SimpleNamespace(
        rudder=Mock(), steering=Mock(), aileron=Mock(), elevator=Mock(),
        throttle=Mock(), gear=Mock(), trim_elevator=Mock(), sim=flight.sim)
    flight._dir = director
    flight._prop_levers = Mock()
    flight._g_pull_cap = Mock(return_value=0.25)
    flight._go_around_pull = Mock(return_value=0.25)
    flight._pitch_target_deg = lambda: 20.0
    flight.state.go_around_at = time.monotonic()
    state = SimpleNamespace(
        bank_deg=5.0, pitch_deg=3.0, vertical_speed_fpm=0.0,
        gear_down=False, indicated_airspeed_kt=95.0)

    flight._fly_go_around(state, time.monotonic())

    director.aileron.assert_called_with(pytest.approx(-0.1333, abs=0.001))


def test_a_go_around_records_and_reports_why_it_was_flown():
    """A low final without landing clearance is a real reason, not an
    inexplicable mode change in the crew log."""
    flight = _flight()
    flight.state.go_around_reason = "no landing clearance"
    flight.state.missed_alt_ft = 1000.0
    flight.state.runway_heading = 0.0
    flight.session = SimpleNamespace(ifr=False, going_around=False)
    flight.sim = Mock()
    flight._dir = Mock()
    flight._dir.sim = flight.sim
    flight._published_missed_nav = Mock(return_value=None)
    flight._field_elevation = Mock(return_value=0.0)
    flight._prop_levers = Mock()
    flight._flaps_up_one_detent = Mock()
    flight._perf = SimpleNamespace(goaround_kt=90.0)
    flight._vapp = Mock(return_value=90.0)
    flight.on_event = Mock()
    flight._goto_sub = Mock()
    flight._g_pull_cap = Mock(return_value=0.25)
    flight._go_around_pull = Mock(return_value=0.25)
    flight._fo_say = Mock()
    flight._manage_radio = False
    emitted = []
    flight._emit = lambda *args: emitted.append(args)
    state = SimpleNamespace(
        altitude_ft=100.0, altitude_agl_ft=100.0, indicated_airspeed_kt=90.0,
        pitch_deg=2.0, bank_deg=0.0, source="simconnect", flaps_index=0)

    flight._start_go_around(state)

    assert any("Going around: no landing clearance" in str(args[1])
               for args in emitted)


def test_an_unstable_instrument_final_goes_around_at_the_gate_height():
    """LOWI/C90 live: a porpoising RNAV final must be abandoned while the
    aeroplane still has height above the field, not at radio height over
    rising terrain."""
    flight = _flight()
    flight.session = SimpleNamespace(
        going_around=False, ifr=True, cleared_landing=True,
        arrival_runway="26", destination=SimpleNamespace(elev_ft=2000.0),
        departure=None)
    flight._weather_reactions = False
    flight.state.sub = "final"
    flight.state.stabilized = False
    state = SimpleNamespace(
        altitude_agl_ft=180.0, altitude_ft=2800.0, on_ground=False,
        vertical_speed_fpm=-900.0, indicated_airspeed_kt=125.0,
        bank_deg=2.0, has_position=False, heading_true=260.0,
        track_true=260.0)

    assert flight._should_go_around(state) is True
    assert flight.state.go_around_reason == \
        "approach not stabilized by the gate"


def test_a_circling_manoeuvre_is_not_judged_as_a_straight_in_final():
    """LECO RNAV-A live: the circle to runway 03 is deliberately flown
    off the landing centreline while it manoeuvres. Judging that rectangle
    against the straight-in stabilized gate makes every lawful circling
    approach a mandatory go-around before the final is even joined."""
    flight = _flight()
    flight.session = SimpleNamespace(
        going_around=False, ifr=True, cleared_landing=True,
        arrival_runway="03", destination=SimpleNamespace(elev_ft=300.0),
        departure=None)
    flight._weather_reactions = False
    flight.state.sub = "final"
    flight.state.stabilized = False
    flight.state.circling = True
    state = SimpleNamespace(
        altitude_agl_ft=900.0, altitude_ft=1200.0, on_ground=False,
        vertical_speed_fpm=-250.0, indicated_airspeed_kt=115.0,
        bank_deg=15.0, has_position=False, heading_true=110.0,
        track_true=110.0)

    assert flight._should_go_around(state) is False


def test_rejoin_circuit_positioning_is_not_judged_by_the_gate():
    """Bitburg live: the circuit rejoin descends through the gate's height
    miles out on the downwind and base, unaligned and manoeuvring by design.
    Judging that as an unstable final sent the Baron around six kilometres
    from the field, and the repositioning repeated the same geometry -- the
    loop that burned the whole leg. The gate belongs to the final itself."""
    flight = _flight()
    flight.session = SimpleNamespace(
        going_around=False, ifr=True, cleared_landing=True,
        arrival_runway="23", destination=SimpleNamespace(elev_ft=1227.0),
        departure=None)
    flight._weather_reactions = False
    flight.state.sub = "final"
    flight.state.stabilized = False
    flight._rejoin_path = [(49.93, 6.50), (49.95, 6.57)]
    state = SimpleNamespace(
        altitude_agl_ft=900.0, altitude_ft=2150.0, on_ground=False,
        vertical_speed_fpm=-370.0, indicated_airspeed_kt=95.0,
        bank_deg=10.0, has_position=False, heading_true=80.0,
        track_true=73.0)

    assert flight._should_go_around(state) is False

    # The same numbers with the circuit consumed are an unstable final.
    flight2 = _flight()
    flight2.session = flight.session.__class__(
        going_around=False, ifr=True, cleared_landing=True,
        arrival_runway="23", destination=SimpleNamespace(elev_ft=1227.0),
        departure=None)
    flight2._weather_reactions = False
    flight2.state.sub = "final"
    flight2.state.stabilized = False
    flight2._rejoin_path = []

    assert flight2._should_go_around(state) is True


def test_a_momentary_stable_sample_is_not_a_stabilized_approach():
    """The stabilization verdict requires the numbers to remain inside
    the band; porpoising crosses it momentarily twice per oscillation."""
    flight = _flight()
    flight.session = SimpleNamespace(ifr=True)
    flight._perf = SimpleNamespace(max_bank_deg=25.0)
    flight._find_runway = lambda state: None
    flight._centreline_offset_m = lambda state: 0.0
    flight._field_elevation = lambda state: 2000.0
    flight._vapp = lambda state: 120.0
    flight._emit = lambda *a, **k: None
    state = SimpleNamespace(
        altitude_agl_ft=800.0, altitude_ft=2800.0,
        vertical_speed_fpm=-700.0, indicated_airspeed_kt=120.0,
        bank_deg=2.0, track_true=260.0, heading_true=260.0,
        on_ground=False, has_position=False)
    flight.state.runway_heading = 0.0

    flight._check_stabilized(state)
    assert flight.state.stabilized is False
    flight._check_stabilized(state)
    assert flight.state.stabilized is False
    flight.state.stable_since -= 3.1
    flight._check_stabilized(state)
    assert flight.state.stabilized is True


def test_terrain_closure_far_below_the_final_path_is_a_goaround():
    """LOWI/C90 live: radio height can shrink faster than the descent
    over a ridge while the aeroplane is still high above the airport
    elevation. The terrain-closure gate must catch that before CFIT."""
    from meridianatc.navdata.build import project
    flight = _flight()
    flight.session = SimpleNamespace(
        going_around=False, ifr=True, cleared_landing=True,
        arrival_runway="26", destination=SimpleNamespace(elev_ft=2000.0),
        departure=None)
    flight._weather_reactions = False
    flight.state.sub = "final"
    flight.state.stabilized = True
    flight.state.runway_lat = 47.0
    flight.state.runway_lon = 11.0
    flight.state.runway_heading = 270.0
    lat, lon = project(47.0, 11.0, 90.0, 3.0)
    state = SimpleNamespace(
        latitude=lat, longitude=lon, has_position=True, on_ground=False,
        altitude_agl_ft=900.0, radio_altitude_ft=900.0,
        altitude_ft=5000.0, vertical_speed_fpm=0.0,
        indicated_airspeed_kt=120.0, bank_deg=0.0,
        heading_true=270.0, track_true=270.0, gear_down=True,
        distance_to=lambda a, b: 3.0)

    assert flight._should_go_around(state) is False
    state.latitude, state.longitude = project(
        state.latitude, state.longitude, 270.0, 0.03)
    state.radio_altitude_ft = 750.0
    state.altitude_agl_ft = 750.0
    flight.state.terrain_last_at -= 1.0
    assert flight._should_go_around(state) is False
    state.latitude, state.longitude = project(
        state.latitude, state.longitude, 270.0, 0.03)
    state.radio_altitude_ft = 650.0
    state.altitude_agl_ft = 650.0
    flight.state.terrain_low_since -= 1.1
    flight.state.terrain_last_at -= 1.0
    assert flight._should_go_around(state) is True
    assert flight.state.go_around_reason == \
        "terrain closing on the final"


def test_time_accelerated_flat_final_is_not_read_as_terrain_closure():
    """No-sim/time compression: radio height drops three times faster per
    wall-clock second, but exactly as fast as the descent per simulated
    minute. The terrain gate must compare over distance, not wall time."""
    from meridianatc.navdata.build import project
    flight = _flight()
    flight.session = SimpleNamespace(
        going_around=False, ifr=True, cleared_landing=True,
        arrival_runway="26", destination=SimpleNamespace(elev_ft=2000.0),
        departure=None)
    flight._weather_reactions = False
    flight.state.sub = "final"
    flight.state.stabilized = True
    flight.state.runway_lat = 47.0
    flight.state.runway_lon = 11.0
    flight.state.runway_heading = 270.0
    lat, lon = project(47.0, 11.0, 90.0, 3.0)
    state = SimpleNamespace(
        latitude=lat, longitude=lon, has_position=True, on_ground=False,
        altitude_agl_ft=900.0, radio_altitude_ft=900.0,
        altitude_ft=5000.0, vertical_speed_fpm=-900.0,
        ground_speed_kt=120.0, indicated_airspeed_kt=120.0, bank_deg=0.0,
        heading_true=270.0, track_true=270.0, gear_down=True,
        distance_to=lambda a, b: 3.0)

    assert flight._should_go_around(state) is False
    # Three times time compression: 0.1 nm and 45 ft of descent in one
    # wall-clock second. The old wall-clock trend read this as a 1,800 fpm
    # terrain closure; over the ground it is exactly the aeroplane's 900 fpm.
    state.latitude, state.longitude = project(
        state.latitude, state.longitude, 270.0, 0.1)
    state.radio_altitude_ft = 855.0
    state.altitude_agl_ft = 855.0
    flight.state.terrain_last_at -= 1.0
    assert flight._should_go_around(state) is False


def test_takeoff_roll_directional_control_damps_yaw_rate_directly():
    """LOWI/C90 live: the taxi servo's multi-second prediction let the
    takeoff roll swing thirty degrees either side of runway heading."""
    flight = _flight()
    flight._right_foot = lambda state: 0.0
    state = SimpleNamespace(
        heading_true=152.0, ground_speed_kt=70.0,
        indicated_airspeed_kt=70.0, throttle_pct=100.0,
        engine_type=0, engine_count=2, prop_rotation_dirs=(1.0, 1.0))

    flight._roll_yaw_rate = lambda hdg: 0.0
    pedal = flight._takeoff_directional(state, 157.0, 70.0)
    assert pedal > 0.0

    flight._roll_integral = 0.0
    flight._roll_yaw_rate = lambda hdg: 10.0
    pedal = flight._takeoff_directional(state, 157.0, 70.0)
    assert pedal < 0.0


def test_live_dry_cli_log_path_is_defined(tmp_path, monkeypatch):
    """The traffic dry-run CLI imports the report path helper it uses."""
    import meridianatc.paths as paths
    from meridianatc.integrations.live_dry import default_log_path

    monkeypatch.setattr(paths, "log_dir", lambda: tmp_path)
    path = default_log_path()
    assert path.parent == tmp_path / "live_dry"
    assert path.suffix == ".jsonl"


def test_setup_voice_preview_synth_helper_is_exported():
    """The first-run voice preview reaches the configured synthesiser."""
    import meridianatc.cli as cli

    assert callable(cli._configured_synth)
