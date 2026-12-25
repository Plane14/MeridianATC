"""Regression tests for the fixed-wing autonomous FO realism refactor."""

from __future__ import annotations

import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc import vspeeds
from meridianatc.atc.autonomous import (
    AutonomousFlight,
    AutonomousPhase,
    AutonomousState,
)
from meridianatc.atc.control import Pid, PidTerms
from meridianatc.atc.crew import CrewDirector
from meridianatc.atc.crew.callouts import _crew_runway
from meridianatc.atc.session import Phase

# -- 1. distinct same-severity emergencies ---------------------------------

def _emergency_fo():
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.session = SimpleNamespace(
        aircraft=SimpleNamespace(callsign=SimpleNamespace(written="TEST1")),
        departure=None,
        destination=SimpleNamespace(ident="OLDF", lat=0.0, lon=0.0),
        arrival_runway="09", ifr=True)
    here = SimpleNamespace(ident="HERE", lat=0.0, lon=0.0, elev_ft=0.0)
    dest = SimpleNamespace(ident="DIV", lat=1.0, lon=1.0, elev_ft=0.0)
    fo._get_current_airport = lambda: here
    fo.navdb = SimpleNamespace(
        nearest_airports=lambda *a, **k: [(dest, 5.0)])
    fo._airport_suitable = lambda airport: True
    fo.sim = SimpleNamespace(set_squawk=Mock())
    fo.crew = SimpleNamespace(
        transmit=Mock(),
        checklists=SimpleNamespace(
            titles=lambda: {}, has_work=False, waiting=False))
    fo._emit = Mock()
    fo._execute_diversion = Mock()
    return fo, dest


def test_a_distinct_same_severity_emergency_is_still_handled():
    fo, _dest = _emergency_fo()
    state = SimpleNamespace(altitude_agl_ft=1200.0)

    fo._declare_emergency("fuel", state, mayday=True)
    assert fo.state.emergency == "fuel"
    fo._declare_emergency("engine", state, mayday=True)
    assert fo.state.emergency == "engine"
    assert fo._execute_diversion.call_count == 2
    assert fo._emit.call_count == 2

    # The exact same kind at the same severity is the repeat that is
    # suppressed -- not a different failure at the same severity.
    fo._declare_emergency("engine", state, mayday=True)
    assert fo._execute_diversion.call_count == 2
    assert fo._emit.call_count == 2

    fo._declare_emergency("electrical", state, mayday=True)
    assert fo.state.emergency == "electrical"
    assert fo._emit.call_count == 3


# -- 2. diversion during LANDING -------------------------------------------

def _diversion_fo(phase=AutonomousPhase.LANDING, sub="flare"):
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.state.phase = phase
    fo.state.sub = sub
    fo.state.runway_heading = 90.0
    fo.state.runway_lat = 50.0
    fo.state.runway_lon = 3.0
    fo.state.runway_length_ft = 3000.0
    fo.state.runway_width_ft = 45.0
    fo.state.runway_key = ("OLD", "09", False)
    fo.state.flare_at = 123.0
    fo.state.approach_recipe = object()
    fo.state.circling = True
    fo.state.tod_nm = 12.0
    fo.session = SimpleNamespace(
        destination=SimpleNamespace(ident="NEW", lat=51.0, lon=4.0),
        departure=SimpleNamespace(ident="OLD", lat=50.0, lon=3.0),
        sid="SID", descend_via="VIA", star_join="STAR",
        arrival_runway="09", assigned_heading=90.0,
        assigned_speed_kt=140.0, assigned_altitude_ft=3000.0,
        cleared_landing=False, orbiting="L", orbit_track=90.0,
        orbit_turned=180.0, route_direct="FIX", route_direct_index=2)
    fo.use_route = None
    fo._emit = Mock()
    fo._dir = None
    return fo


def test_a_diversion_in_the_landing_flare_leaves_landing_and_resets_approach():
    fo = _diversion_fo(phase=AutonomousPhase.LANDING, sub="flare")
    state = SimpleNamespace(on_ground=False)

    fo._route_diversion(state)

    assert fo.state.phase is AutonomousPhase.DESCENT
    assert fo.state.sub == ""
    assert fo.state.runway_heading == 0.0
    assert fo.state.runway_lat == 0.0
    assert fo.state.runway_lon == 0.0
    assert fo.state.runway_key == ()
    assert fo.state.flare_at == 0.0
    assert fo.state.approach_recipe is None
    assert fo.state.circling is False
    assert fo.state.tod_nm == 0.0
    assert fo.session.arrival_runway == ""


def test_a_diversion_does_not_tear_up_a_committed_landing_rollout():
    fo = _diversion_fo(phase=AutonomousPhase.LANDING, sub="rollout")
    fo.state.touchdown_at = 500.0
    fo.state.flare_at = 0.0
    state = SimpleNamespace(on_ground=True)

    fo._route_diversion(state)

    assert fo.state.phase is AutonomousPhase.LANDING
    assert fo.state.sub == "rollout"
    assert fo.state.runway_heading == 90.0
    assert fo.state.runway_lat == 50.0
    assert fo.session.arrival_runway == "09"


def test_the_fuel_diversion_passes_the_state_to_the_route_diversion():
    fo = _diversion_fo()
    fo.state.phase = AutonomousPhase.APPROACH
    fo.session.destination = SimpleNamespace(
        ident="OLD", lat=50.0, lon=3.0)
    fo.state.emergency_destination = SimpleNamespace(
        ident="NEW", lat=51.0, lon=4.0, elev_ft=100.0)
    fo._route_diversion = Mock()
    state = SimpleNamespace(on_ground=False)

    fo._execute_diversion(state)

    fo._route_diversion.assert_called_once_with(state)
    assert fo.state.emergency_descent is True


# -- 3. VFR go-around never commands a descent -----------------------------

def _go_around_fo():
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.state.phase = AutonomousPhase.APPROACH
    fo.state.sub = "final"
    fo.session = SimpleNamespace(
        ifr=False, assigned_altitude_ft=None, assigned_heading=None,
        going_around=False, going_around_revision=0,
        going_around_ordered_revision=0,
        destination=SimpleNamespace(ident="FIELD"), arrival_runway="09")
    fo._dir = Mock()
    fo._dir.sim = None
    fo.sim = None
    fo._field_elevation = Mock(return_value=200.0)
    fo._published_missed_nav = Mock(return_value=None)
    fo._reset_approach_checklists = Mock()
    fo._prop_levers = Mock()
    fo._flaps_up_one_detent = Mock()
    fo._go_around_pull = Mock(return_value=0.3)
    fo._g_pull_cap = Mock(side_effect=lambda state, want: want)
    fo._manage_radio = False
    fo._emit = Mock()
    fo._goto_sub = Mock()
    return fo


def _go_around_state(altitude_ft=3000.0):
    return SimpleNamespace(
        source="xplane", on_ground=False,
        altitude_ft=altitude_ft, altitude_agl_ft=altitude_ft - 200.0,
        heading_true=90.0, indicated_airspeed_kt=120.0,
        ground_speed_kt=120.0, vertical_speed_fpm=0.0,
        pitch_deg=5.0, gear_down=False, flaps_index=0,
        autopilot=False, has_position=False)


def test_the_own_nav_trace_is_information_not_a_warning(caplog):
    import logging

    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fix = SimpleNamespace(ident="FIX", lat=1.0, lon=2.0)
    progress = SimpleNamespace(leg=1, to_fix=fix, to_next_nm=5.0)
    fo.brain = SimpleNamespace(route=SimpleNamespace(
        progress=lambda *a, **k: progress))
    fo.session = SimpleNamespace(destination=None, route_direct_index=-1)
    fo._magnetic = lambda want, state: want
    state = SimpleNamespace(
        has_position=True, latitude=0.0, longitude=0.0,
        ground_speed_kt=120.0,
        bearing_to=lambda lat, lon: 90.0)
    with caplog.at_level(logging.INFO):
        assert fo._own_nav_heading(state) == 90.0
    own_nav = [r for r in caplog.records if "own-nav:" in r.getMessage()]
    assert own_nav
    assert all(r.levelno == logging.INFO for r in own_nav)


def test_a_vfr_go_around_from_above_pattern_height_never_descends():
    fo = _go_around_fo()
    state = _go_around_state(altitude_ft=3000.0)

    fo._start_go_around(state)

    assert fo.state.missed_alt_ft >= 3500.0

    now = 100.0
    fo.state.go_around_at = now - 30.0
    fo._apply_flight_director = Mock()
    fo._magnetic = lambda heading, state: heading
    fo._fly_go_around(state, now)

    vs = fo._apply_flight_director.call_args.kwargs["vs_fpm"]
    assert vs >= 0.0


# -- 4. density altitude is a pre-departure briefing -----------------------

def _density_fo(phase):
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.state.phase = phase
    fo.session = SimpleNamespace(
        departure=SimpleNamespace(ident="HIGH", elev_ft=5000.0),
        destination=SimpleNamespace(ident="LOW", elev_ft=0.0),
        aircraft=SimpleNamespace(type_code="C172"),
        profile=SimpleNamespace(kind="piston_single"))
    fo._emit = Mock()
    return fo


def _hot_high_state():
    return SimpleNamespace(
        on_ground=True, pressure_altitude_ft=5000.0,
        ambient_temperature_c=30.0, altitude_ft=5000.0)


def test_density_altitude_uses_the_departure_field_before_departure():
    fo = _density_fo(AutonomousPhase.PREFLIGHT)
    fo._watch_density_altitude(_hot_high_state())

    assert fo.state.density_alt_said is True
    text = fo._emit.call_args.args[1]
    assert "field 5,000 ft" in text
    assert "takeoff" in text


def test_density_altitude_is_silent_after_landing():
    fo = _density_fo(AutonomousPhase.LANDING)
    fo._watch_density_altitude(_hot_high_state())
    assert fo._emit.call_count == 0
    assert fo.state.density_alt_said is False

    fo.state.phase = AutonomousPhase.TAXI_IN
    fo._watch_density_altitude(_hot_high_state())
    assert fo._emit.call_count == 0
    assert fo.state.density_alt_said is False


# -- 5. AP/FD level-off conflicts ------------------------------------------

def test_cruise_level_off_preserves_an_assigned_heading_without_nav():
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.session = SimpleNamespace(assigned_heading=250.0)
    fo.sim = object()
    fo._dir = Mock(sim=fo.sim)
    fo._speed_target = Mock(return_value=180.0)
    fo._route_lateral = Mock(return_value=90.0)

    fo._level_off_at_cruise(
        SimpleNamespace(engine_type=0, autothrottle=False))

    fo.director.heading.assert_called_once_with(250.0)
    fo._route_lateral.assert_not_called()
    fo.director.nav.assert_not_called()
    fo.director.level_change.assert_called_with(False)
    fo.director.vs_hold.assert_called_with(False)
    fo.director.alt_hold.assert_called_with(True)
    assert fo.state.ap_hdg_mode is True
    assert fo.state.ap_nav_mode is False
    assert fo.state.ap_alt_mode is True
    assert fo.state.ap_vs_mode is False


def test_cruise_step_altitude_capture_clears_stale_vertical_modes():
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.state.ap_vs_mode = True
    fo.state.ap_alt_mode = False
    fo.sim = SimpleNamespace(box_nav=False)
    fo._dir = Mock(sim=fo.sim)
    fo.brain = SimpleNamespace(route=None)
    fo._perf = SimpleNamespace(climb_fpm=500.0, descend_fpm=800.0)
    fo.session = SimpleNamespace(
        assigned_heading=None, assigned_altitude_ft=9000.0,
        assigned_speed_kt=None, phase=Phase.ENROUTE,
        route_direct_index=-1, cruise_altitude_ft=0.0,
        initial_altitude_ft=0.0, destination=None, vfr_ceiling_ft=0.0)
    fo._run_checklist_for_phase = Mock()
    fo._sid_nav = Mock(return_value=None)
    fo._fms_departure_direct = Mock()
    fo._route_lateral = Mock(return_value=90.0)
    fo._route_level = Mock(return_value=(0.0, ""))
    fo._speed_target = Mock(return_value=100.0)
    fo._manage_throttle = Mock()
    fo._distance_to_destination_nm = Mock(return_value=200.0)
    fo._plan_tod = Mock()
    fo._transition = Mock()
    fo._apply_flight_director = Mock()
    fo.state.tod_nm = 60.0
    state = SimpleNamespace(
        has_position=True, latitude=42.5, longitude=-8.5,
        altitude_ft=9000.0, indicated_altitude_ft=9000.0,
        altitude_agl_ft=9000.0, ground_speed_kt=100.0,
        heading_true=30.0, track_true=30.0, vertical_speed_fpm=0.0,
        indicated_airspeed_kt=90.0, on_ground=False,
        engines_running=True, autopilot=True,
        bearing_to=lambda lat, lon: 30.0)

    fo._phase_cruise(state, 100.0)

    fo.director.altitude.assert_called_with(9000.0)
    fo.director.level_change.assert_called_with(False)
    fo.director.vs_hold.assert_called_with(False)
    fo.director.alt_hold.assert_called_with(True)
    assert fo.state.ap_alt_mode is True
    assert fo.state.ap_vs_mode is False


# -- 6. Pid rejects non-finite input before mutating state -----------------

class _Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def test_pid_non_finite_inputs_leave_state_untouched():
    clock = _Clock()
    terms = PidTerms(kp=0.8, ki=0.4, kd=0.3, low=-10.0, high=10.0,
                     slew=2.0)
    pid = Pid(terms, clock=clock)
    clock.t = 1.0
    pid.update(4.0, dt=0.5, measurement=3.5)

    def snapshot():
        return (pid._i, pid._prev_error, pid._prev_measure, pid._prev_t,
                pid._d_filt, pid._out, pid._saturated)

    before = snapshot()
    previous = pid.output
    for kwargs in (
        dict(error=math.nan, dt=0.5, measurement=3.0),
        dict(error=1.0, dt=0.5, measurement=math.nan),
        dict(error=1.0, dt=0.5, rate=math.inf),
        dict(error=1.0, dt=math.nan),
        dict(error=1.0, dt=math.inf),
    ):
        clock.t += 4.0
        out = pid.update(**kwargs)
        assert out == previous
        assert snapshot() == before

    # And the next valid control tick is the one the poisoned tick never
    # stole: the integrator and filter behaved as if it had not happened.
    out = pid.update(2.0, dt=0.5, measurement=3.0)
    assert math.isfinite(out)


# -- 12. steep approach paths ----------------------------------------------

def _vertical_fo():
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.config = SimpleNamespace(
        immersion=SimpleNamespace(autonomous_pid=False))
    return fo


def _steep_recipe(angle=5.5):
    from meridianatc.atc import approach_flight
    return approach_flight.ApproachRecipe(
        ident="EGLC", name="RNP 09", family="rnav", approach_runway="09",
        landing_runway="09", line="LNAV/VNAV", minima_ft=400.0,
        circle_minima_ft=0.0, final_course=273.0,
        threshold_lat=51.504894, threshold_lon=0.066026,
        field_elev_ft=19.0, faf_lat=51.51, faf_lon=0.12,
        faf_alt_ft=2500.0, missed_alt_ft=3000.0,
        leg_path=((51.51, 0.12, 2500.0, 0.0),
                  (51.504894, 0.066026, 19.0, 0.0)),
        map_lat=51.504894, map_lon=0.066026, map_course=273.0,
        glide_angle_deg=angle, vpa_lat=51.504894,
        vpa_lon=0.066026, vpa_alt_ft=50.0)


def test_a_steep_approach_commands_more_than_a_thousand_fpm():
    from meridianatc.atc import approach_flight
    from meridianatc.navdata.build import project
    recipe = _steep_recipe(5.5)
    lat, lon = project(recipe.threshold_lat, recipe.threshold_lon,
                       (recipe.final_course + 180.0) % 360.0, 3.0)
    desired = (recipe.field_elev_ft + approach_flight.TCH_FT
               + 3.0 * approach_flight.ft_per_nm(5.5))
    state = SimpleNamespace(
        latitude=lat, longitude=lon, has_position=True,
        altitude_ft=desired, ground_speed_kt=140.0,
        distance_to=lambda a, b: 3.0)
    fo = _vertical_fo()

    vs = fo._three_degree_vs(
        state, recipe.threshold_lat, recipe.threshold_lon,
        recipe.field_elev_ft, recipe.final_course, angle_deg=5.5)

    assert vs < -1000.0
    assert vs == pytest.approx(-1350.0, rel=0.08)


def test_visual_and_rollout_vertical_paths_use_the_published_angle():
    fo = _vertical_fo()
    fo.state.runway_lat = 51.504894
    fo.state.runway_lon = 0.066026
    fo.state.runway_heading = 273.0
    fo.state.approach_recipe = _steep_recipe(5.5)
    fo.session = SimpleNamespace(ifr=True)
    fo._dir = SimpleNamespace(gear=Mock())
    fo._find_runway = Mock()
    fo._centreline_offset_m = Mock(return_value=None)
    fo._field_elevation = Mock(return_value=19.0)
    fo._final_alt_bug = Mock(return_value=0.0)
    fo._three_degree_vs = Mock(return_value=-900.0)
    fo._approach_speed = Mock(return_value=140.0)
    fo._gear_allowed = Mock(return_value=False)
    fo._magnetic = lambda heading, state: heading
    fo._into_wind = lambda state, heading: heading
    fo._apply_flight_director = Mock()
    state = SimpleNamespace(
        latitude=51.51, longitude=0.12, has_position=True,
        track_true=273.0, heading_true=273.0, altitude_ft=2000.0,
        altitude_agl_ft=1900.0, ground_speed_kt=140.0, on_ground=False,
        distance_to=lambda lat, lon: 4.0)

    assert fo._fly_visual_final(state) is True
    assert fo._three_degree_vs.call_args.kwargs["angle_deg"] == \
        pytest.approx(5.5)
    assert fo._apply_flight_director.call_args.kwargs["max_sink_fpm"] > 1000.0

    # The non-precision path's rollout fallback carries the recipe's angle
    # too rather than dropping back to the generic three degrees.
    fo._three_degree_vs.reset_mock()
    recipe = _steep_recipe(5.5)
    assert fo._recipe_vertical(state, recipe, steer={"done": True}) == -900.0
    assert fo._three_degree_vs.call_args.kwargs["angle_deg"] == \
        pytest.approx(5.5)


# -- 13. climb fuel is priced above cruise --------------------------------

def test_climb_fuel_prices_more_than_equivalent_cruise_time():
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo._is_helicopter = False
    fo._reserve_min = 45.0
    fo._perf = SimpleNamespace(
        cruise_fuel_pph=600.0, cruise_kt=120.0, approach_kt=80.0,
        touchdown_kt=0.0, climb_kt=100.0)
    fo.session = SimpleNamespace(
        ifr=False, cruise_altitude_ft=12000.0,
        destination=SimpleNamespace(ident="DEST", lat=41.0, lon=-8.0))
    fo.navdb = SimpleNamespace(nearest_airports=lambda *a, **k: [])
    fo._cruise_speed_kt = Mock(return_value=120.0)
    state = SimpleNamespace(
        is_electric=False, on_ground=True, engine_type=0,
        engine_count=1, est_fuel_flow_pph=0.0, fuel_total_gal=1000.0,
        fuel_total_lb=6700.0, fuel_unusable_gal=0.0,
        has_position=True, latitude=40.0, longitude=-8.0,
        ground_speed_kt=120.0, distance_to=lambda lat, lon: 120.0)

    needed = fo._fuel_needed_gal(state, estimate=True)

    climb_hr = 12000.0 / (1200.0 * 60.0)
    cruise_equivalent = climb_hr * 600.0 / 6.7
    assert needed["climb_gal"] > cruise_equivalent
    assert needed["climb_gal"] == pytest.approx(
        cruise_equivalent * fo.CLIMB_FUEL_FACTOR)


# -- 14. crew runway words follow the phase --------------------------------

def test_crew_uses_the_arrival_runway_inbound_and_departure_outbound():
    session = SimpleNamespace(
        phase=Phase.APPROACH,
        departure_runway="09", arrival_runway="27",
        log=[])
    assert _crew_runway(session) == "27"
    session.phase = Phase.PREFLIGHT
    assert _crew_runway(session) == "09"
    session.phase = Phase.TAXI_IN
    assert _crew_runway(session) == "27"

    crew = CrewDirector.__new__(CrewDirector)
    crew._language = "en"
    crew._class = None
    crew._session = session
    crew._now = SimpleNamespace(on_ground=True)
    crew.advisor = None
    crew._say_now = Mock()
    session.phase = Phase.APPROACH
    crew._answer(
        SimpleNamespace(asked="runway", text="what runway"), "en")
    answered = crew._say_now.call_args.args[0]
    assert "two seven" in answered
    assert "zero nine" not in answered

    session.phase = Phase.PREFLIGHT
    crew._say_now.reset_mock()
    crew._answer(
        SimpleNamespace(asked="runway", text="what runway"), "en")
    answered = crew._say_now.call_args.args[0]
    assert "zero nine" in answered
    assert "two seven" not in answered

    # The same choice fills the crew's own template words.
    crew.config = SimpleNamespace(immersion=SimpleNamespace(
        airline="", captain_name="", cabin_gender="", cabin_voice="",
        copilot_gender="", copilot_voice=""))
    crew.weather_for = None
    crew.here = None
    crew._seed = 0
    crew.state = SimpleNamespace(named=False)
    session.phase = Phase.APPROACH
    session.aircraft = SimpleNamespace(
        callsign=SimpleNamespace(spoken_full="", is_airline=False))
    session.departure = SimpleNamespace(ident="AAAA")
    session.destination = SimpleNamespace(ident="BBBB")
    words = crew._words(session, SimpleNamespace(
        altitude_ft=3000.0, has_position=False), "en")
    assert words["runway"] == "27"


# -- 15. pilot-stated V-speeds feed the autonomous FO ----------------------

def test_pilot_stated_speeds_override_and_refresh_the_ao_speeds():
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = SimpleNamespace(
        v1_kt=0.0, vr_kt=0.0, v2_kt=0.0, vapp_kt=0.0, climb_kt=0.0)
    fo.session = SimpleNamespace(
        aircraft=SimpleNamespace(type_code="C172", title=""),
        profile=SimpleNamespace(kind="piston_single"))
    fo._perf = SimpleNamespace(
        climb_kt=80.0, approach_kt=65.0, touchdown_kt=0.0)
    fo._perf_code = "C172"
    fo._aircraft_class = "piston_single"
    fo.crew = SimpleNamespace(_stated=vspeeds.Stated())
    state = SimpleNamespace(
        min_rotation_kt=0.0, design_takeoff_kt=0.0,
        design_vs0_kt=0.0, design_vs1_kt=0.0)
    fo.get_state = lambda: state
    fo._weather_reactions = False

    base = fo._compute_speeds(state)
    assert base.vr == pytest.approx(55.0)
    assert fo.state.vapp_kt == pytest.approx(65.0)

    fo.crew._stated = vspeeds.Stated(
        v1=62.0, vr=60.0, v2=70.0, vapp=75.0)
    updated = fo._compute_speeds(state)
    assert updated.v1 == pytest.approx(62.0)
    assert updated.vr == pytest.approx(60.0)
    assert updated.v2 == pytest.approx(70.0)
    assert updated.vapp == pytest.approx(75.0)
    assert fo.state.v1_kt == pytest.approx(62.0)
    assert fo.state.vr_kt == pytest.approx(60.0)
    assert fo.state.v2_kt == pytest.approx(70.0)
    assert fo.state.vapp_kt == pytest.approx(75.0)

    # A mid-leg change is picked up by the approach speed read.
    fo.crew._stated = vspeeds.Stated(
        v1=62.0, vr=60.0, v2=70.0, vapp=82.0)
    assert fo._vapp(state) == pytest.approx(82.0)
    assert fo.state.vapp_kt == pytest.approx(82.0)
