"""Regression and behavior tests for weight/OPT/MAX cruise step climbs."""

from __future__ import annotations

from types import SimpleNamespace

from meridianatc.atc.autonomous._shared import AutonomousPhase, AutonomousState
from meridianatc.atc.autonomous.core import AutonomousFlight
from meridianatc.atc.controller import ControllerBrain
from meridianatc.atc.intents import Intent, IntentParser
from meridianatc.atc.phraseology import Aircraft, Phraseology
from meridianatc.atc.pilot import PilotSpeech
from meridianatc.atc.session import FlightSession, Phase
from meridianatc.atc.speech import parse_callsign
from meridianatc.atc.step_climb import (
    compute_envelope,
    effective_ceiling_ft,
    isa_deviation_c,
    min_remaining_nm_for_step,
    next_step_target_ft,
)
from meridianatc.navdata.db import Station


def _make_fo(assigned: float, cruise: float, *, auto_step: bool = True,
             max_cruise: float = 0.0, type_code: str = "B738",
             dist_nm: float = 400.0, navdb=None):
    fo = AutonomousFlight.__new__(AutonomousFlight)
    station = Station("LECM", "CTR", 124.4, "Madrid")
    aircraft = Aircraft(parse_callsign("BAW123"), type_code=type_code)
    session = FlightSession(aircraft)
    session.ifr = True
    session.phase = Phase.ENROUTE
    session.cruise_altitude_ft = cruise
    session.max_cruise_altitude_ft = max_cruise
    session.assigned_altitude_ft = assigned
    session.current_station = station
    session.establish(station)
    session.destination = SimpleNamespace(lat=40.0, lon=-3.0, elevation_ft=0.0)
    session.departure = SimpleNamespace(ident="EGLL")
    fo.session = session
    fo.state = AutonomousState(phase=AutonomousPhase.CRUISE)
    fo._manage_radio = True
    fo._auto_step_climb = auto_step
    fo._aircraft_class = "airliner"
    fo._performance = SimpleNamespace(cruise_kt=450.0, approach_kt=140.0)
    seen_airports = []

    def _valid(feet, state, airport, upward):
        seen_airports.append(airport)
        return feet

    fo.brain = SimpleNamespace(_valid_level=_valid, navdb=navdb)
    calls = []
    fo._fo_say = lambda kind: calls.append(kind) or True
    return fo, calls, seen_airports


def test_request_level_and_cruise_climb_phraseology_no_duplicate_prefix():
    ac = Aircraft(parse_callsign("BAW123"), type_code="B77W")
    ps = PilotSpeech("en", Phraseology(dialect="icao"))
    text = ps.request_level(ac, "London Control", 33000)
    assert "flight level flight level" not in text.lower()
    assert "request flight level three three zero" in text.lower()
    cc = ps.request_cruise_climb(ac, "Shanwick", 53000)
    assert "request cruise climb to flight level five three zero" in cc.lower()
    parser = IntentParser()
    assert parser.parse("request flight level three three zero").intent is Intent.REQUEST_CLIMB
    parsed_cc = parser.parse("request cruise climb to flight level five three zero")
    assert parsed_cc.intent is Intent.REQUEST_CLIMB
    assert parsed_cc.get("altitude_ft") == 53000


def test_isa_deviation_ignores_unpublished_default_at_cruise():
    st_default = SimpleNamespace(
        ambient_temperature_c=15.0, pressure_altitude_ft=35000.0, unavailable=())
    assert isa_deviation_c(st_default, 35000.0) == 0.0
    st_unavail = SimpleNamespace(
        ambient_temperature_c=-30.0, pressure_altitude_ft=35000.0,
        unavailable=("ambient_temperature_c",))
    assert isa_deviation_c(st_unavail, 35000.0) == 0.0
    st_hot = SimpleNamespace(
        ambient_temperature_c=-34.3, pressure_altitude_ft=35000.0, unavailable=())
    assert 19.0 < isa_deviation_c(st_hot, 35000.0) < 21.0


def test_envelope_responds_to_weight_and_hot_isa():
    heavy = compute_envelope(170000, 174000, 41000, aircraft_class="airliner")
    light = compute_envelope(115000, 174000, 41000, aircraft_class="airliner")
    hot = compute_envelope(115000, 174000, 41000, aircraft_class="airliner", isa_dev_c=20.0)
    assert light.opt_alt_ft > heavy.opt_alt_ft + 4000.0
    assert light.max_alt_ft > hot.max_alt_ft + 1000.0


def test_effective_ceiling_prefers_service_ceiling_over_design_cruise():
    assert effective_ceiling_ft(41000, 35000, aircraft_class="airliner") == 41000.0
    assert effective_ceiling_ft(0, 37000, aircraft_class="airliner") == 37000.0
    assert effective_ceiling_ft(0, 0, type_code="CONC", supersonic=True) == 60000.0


def test_next_step_target_guards_off_parity_above_fl410_and_concorde():
    # Simulate an off-parity westbound flight at FL410 where 45000 snaps to 47000.
    def even_above_410(feet, state, airport, upward):
        return 43000.0 if feet <= 43000.0 else 47000.0

    target, cc = next_step_target_ft(
        41000.0, 49000.0, even_above_410, None, None, supersonic=False)
    assert target == 43000.0
    assert cc is False

    target_c, cc_c = next_step_target_ft(
        52000.0, 60000.0, even_above_410, None, None, supersonic=True)
    assert target_c == 54000.0
    assert cc_c is True


def test_min_remaining_nm_scales_with_target_altitude():
    nm_410 = min_remaining_nm_for_step(41000.0, 0.0, 460.0, 140.0, 460.0)
    assert nm_410 > 200.0


def test_auto_step_climb_climbs_above_initial_filed_cruise_and_uses_sector_airport():
    ctr_airport = SimpleNamespace(ident="LECM")
    navdb = SimpleNamespace(airport=lambda ident: ctr_airport if ident == "LECM" else None)
    fo, calls, seen = _make_fo(31000.0, 31000.0, auto_step=True, navdb=navdb)
    state = SimpleNamespace(
        altitude_ft=31000.0, vertical_speed_fpm=0.0, ground_speed_kt=450.0,
        total_weight_lb=150000.0, max_gross_weight_lb=174000.0,
        service_ceiling_ft=41000.0, design_cruise_alt_ft=35000.0,
        type_code="B738", ambient_temperature_c=15.0,
        has_position=True, distance_to=lambda lat, lon: 400.0)
    fo._manage_step_climb(state, 100.0)
    assert calls == []
    assert seen[-1] is ctr_airport
    state.total_weight_lb = 146000.0
    fo._manage_step_climb(state, 400.0)
    assert calls == ["step_climb"]
    assert fo.state.step_climb_target_ft == 33000.0


def test_step_climb_blocked_inside_projected_tod_margin():
    fo, calls, _ = _make_fo(39000.0, 39000.0, auto_step=True)
    state = SimpleNamespace(
        altitude_ft=39000.0, vertical_speed_fpm=0.0, ground_speed_kt=460.0,
        total_weight_lb=105000.0, max_gross_weight_lb=174000.0,
        service_ceiling_ft=41000.0, design_cruise_alt_ft=39000.0,
        type_code="B738", ambient_temperature_c=15.0,
        has_position=True, distance_to=lambda lat, lon: 140.0)
    fo._manage_step_climb(state, 100.0)
    state.total_weight_lb = 100000.0
    fo._manage_step_climb(state, 800.0)
    assert calls == []


def test_step_climb_allows_entry_into_rvsm_from_fl270():
    fo, calls, _ = _make_fo(27000.0, 27000.0, auto_step=True)
    state = SimpleNamespace(
        altitude_ft=27000.0, vertical_speed_fpm=0.0, ground_speed_kt=440.0,
        total_weight_lb=168000.0, max_gross_weight_lb=174000.0,
        service_ceiling_ft=41000.0, design_cruise_alt_ft=35000.0,
        type_code="B738", ambient_temperature_c=15.0,
        has_position=True, distance_to=lambda lat, lon: 400.0)
    fo._manage_step_climb(state, 100.0)
    state.total_weight_lb = 165000.0
    fo._manage_step_climb(state, 400.0)
    assert calls == ["step_climb"]
    assert fo.state.step_climb_target_ft == 29000.0


def test_step_climb_fuel_flow_fallback_when_weight_unpublished():
    fo, calls, _ = _make_fo(33000.0, 33000.0, auto_step=True)
    state = SimpleNamespace(
        altitude_ft=33000.0, vertical_speed_fpm=0.0, ground_speed_kt=450.0,
        total_weight_lb=0.0, max_gross_weight_lb=0.0,
        eng_fuel_flow_pph=2500.0, engine_count=2,
        service_ceiling_ft=41000.0, design_cruise_alt_ft=37000.0,
        type_code="B738",
        has_position=True, distance_to=lambda lat, lon: 400.0)
    fo._manage_step_climb(state, 0.0)
    for t in range(60, 2760, 60):
        fo._manage_step_climb(state, float(t))
    assert calls == ["step_climb"]
    assert fo.state.step_climb_target_ft == 35000.0


def test_climb_blocked_by_catches_head_on_closing_and_vertical_convergence():
    head_on = SimpleNamespace(
        on_ground=False, altitude_ft=33000.0, latitude=41.0, longitude=-5.0,
        ground_speed_kt=450.0, heading=180.0, vertical_rate_fpm=0.0,
        written="IBE2")
    obj = SimpleNamespace(
        STEP_CLIMB_TRAFFIC_NM=10.0, STEP_CLIMB_CLOSING_NM=15.0,
        contacts=lambda: [head_on])
    state = SimpleNamespace(
        has_position=True, altitude_ft=31000.0,
        ground_speed_kt=450.0, track_true=0.0,
        distance_to=lambda lat, lon: 13.0,
        bearing_to=lambda lat, lon: 0.0)
    assert ControllerBrain._climb_blocked_by(obj, state, 33000.0) is head_on

    descending = SimpleNamespace(
        on_ground=False, altitude_ft=35500.0, latitude=41.0, longitude=-5.0,
        ground_speed_kt=420.0, heading=90.0, vertical_rate_fpm=-1500.0,
        written="AFR3")
    obj2 = SimpleNamespace(
        STEP_CLIMB_TRAFFIC_NM=10.0, STEP_CLIMB_CLOSING_NM=15.0,
        contacts=lambda: [descending])
    state2 = SimpleNamespace(
        has_position=True, altitude_ft=31000.0,
        ground_speed_kt=450.0, track_true=0.0,
        distance_to=lambda lat, lon: 7.0,
        bearing_to=lambda lat, lon: 90.0)
    assert ControllerBrain._climb_blocked_by(obj2, state2, 33000.0) is descending


def test_westbound_valid_level_fl410_transition_and_fl420_buffer():
    brain = ControllerBrain.__new__(ControllerBrain)
    brain._transition_altitude = lambda airport: 18000
    st = SimpleNamespace(has_position=False)
    assert brain._valid_level(40500.0, st, None, upward=True) in (41000.0, 43000.0)
    st_west = SimpleNamespace(has_position=False, track_true=270.0)
    assert brain._valid_level(41500.0, st_west, None, upward=False) == 40000.0
    assert brain._valid_level(41000.0, st_west, None, upward=True) == 43000.0
    fl420 = SimpleNamespace(
        on_ground=False, altitude_ft=42000.0, latitude=41.0, longitude=-5.0,
        ground_speed_kt=450.0, heading=270.0, vertical_rate_fpm=0.0,
        written="DLH4")
    obj = SimpleNamespace(STEP_CLIMB_TRAFFIC_NM=10.0, contacts=lambda: [fl420])
    me = SimpleNamespace(has_position=True, altitude_ft=39000.0,
                         distance_to=lambda lat, lon: 5.0)
    assert ControllerBrain._climb_blocked_by(obj, me, 41000.0) is fl420
