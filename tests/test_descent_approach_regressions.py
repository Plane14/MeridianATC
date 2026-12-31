"""Regressions for the descent/approach defects read off a live log:

- the check-in named the *cleared* level, not the one flown;
- the throttle servo never brought the power back in the descent, so a
  Cessna rode ninety-odd percent the whole way down and dove at the end;
- a level held on the altimeter was judged against true MSL -- a
  hundred-plus feet apart on a QNH-1018 day;
- a vector into the cone was abandoned for the intercept while the
  watch still expected it flown;
- the approach flap and the gear went down three thousand feet up and
  ten miles out, far ahead of need.
"""
from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc.controller.radar_arrival import RadarArrivalMixin


def _engine_for_check_in():
    from meridianatc.atc.phraseology import Phraseology
    from meridianatc.engine.core import Engine
    eng = Engine.__new__(Engine)
    eng.session = SimpleNamespace(
        assigned_altitude_ft=9000.0, pending=None, handoff_pending=None,
        aircraft=SimpleNamespace(
            spoken=lambda abbreviated=False: "x-ray golf sierra"),
        phase=None)
    eng.station = SimpleNamespace(
        ident="LEST", callsign_in=lambda spoken: "Santiago")
    eng._current_station = lambda: eng.station
    eng._language_for = lambda ident, last: "en"
    eng.brain = SimpleNamespace(
        for_station=lambda station, spoken: Phraseology())
    eng.last_language = "en"
    return eng


def test_check_in_reports_the_level_flown_not_the_cleared_one():
    """Through one thousand for nine, the call is "climbing one
    thousand" -- not "flight level niner zero", which invited four
    verify-altitude calls for a level never claimed."""
    eng = _engine_for_check_in()
    eng.state = SimpleNamespace(
        vertical_speed_fpm=1200.0, indicated_altitude_ft=1100.0,
        altitude_ft=970.0)
    text, why = eng.first_officer_call("check_in")
    assert why == ""
    assert "one thousand" in text
    assert "niner" not in text


def test_check_in_level_says_the_altimeters_level():
    """Nearly level, the report is the level the altimeter shows."""
    eng = _engine_for_check_in()
    eng.session.assigned_altitude_ft = 6000.0
    eng.state = SimpleNamespace(
        vertical_speed_fpm=80.0, indicated_altitude_ft=6020.0,
        altitude_ft=5890.0)
    text, why = eng.first_officer_call("check_in")
    assert why == ""
    assert "six thousand" in text


def _fo_descent():
    from meridianatc.atc.autonomous import (
        AutonomousFlight,
        AutonomousPhase,
        AutonomousState,
    )
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.state.phase = AutonomousPhase.DESCENT
    fo.session = SimpleNamespace(assigned_altitude_ft=6000.0)
    fo.throttle_writes = []
    fo.sim = None
    fo._dir = SimpleNamespace(
        sim=None,
        throttle=lambda lever: fo.throttle_writes.append(lever),
        autothrottle_disconnect=Mock(), airspeed_hold=Mock())
    fo._last_lever = 0.92
    fo.config = SimpleNamespace(
        immersion=SimpleNamespace(autonomous_pid=False))
    fo._altitude_target = lambda state: 6000.0
    fo._engine_limit_cap = lambda state: 1.0
    return fo


def _airspeed_state(**kw):
    base = dict(
        on_ground=False, engines_running=True, autothrottle=False,
        indicated_airspeed_kt=105.0, throttle_pct=92.0,
        altitude_ft=7900.0, indicated_altitude_ft=7900.0,
        barber_pole_kt=0.0, mach_max_operate=0.0, barber_pole_mach=0.0,
        airspeed_mach=0.0)
    base.update(kw)
    return SimpleNamespace(**base)


def test_a_descent_above_its_level_brings_the_lever_back():
    """Ninety-two percent all the way down was the sawtooth: above the
    cleared level with the speed on target, descent power is idle-ish,
    and the pitch-vs owns the rate. The lever walks back at a hand's
    speed rather than jumping the travel -- each pass moves it at most
    the down rate, so the pull is measured over the ramp."""
    import time as _time
    fo = _fo_descent()
    for _ in range(4):
        fo._lever_at = _time.monotonic() - 1.0
        # The sim's lever follows the last write the way it does live.
        fo._manage_throttle(_airspeed_state(
            throttle_pct=(fo.throttle_writes[-1] * 100.0
                          if fo.throttle_writes else 92.0)), 105.0)
    assert fo.throttle_writes and fo.throttle_writes[-1] <= 0.20 + 1e-9
    # And the walk was monotonic down, never an up-swing on the way.
    writes = fo.throttle_writes
    assert all(b <= a for a, b in zip(writes, writes[1:], strict=False))


def test_a_level_leg_in_the_descent_keeps_normal_power():
    """The cap is for losing height, not holding a step: at the cleared
    level the servo behaves as before -- a fast leg gets a normal trim,
    not descent power."""
    fo = _fo_descent()
    fo._manage_throttle(
        _airspeed_state(indicated_airspeed_kt=115.0, altitude_ft=6000.0,
                        indicated_altitude_ft=6000.0), 105.0)
    assert fo.throttle_writes[-1] > 0.50


def test_a_descent_running_slow_lifts_the_idle_power_cap():
    """Speed sinking under the target lifts the idle cap -- not back to
    climb power, but far enough that the lever is again the speed control
    while the pitch holds the rate."""
    import time as _time
    fo = _fo_descent()
    for _ in range(4):
        fo._lever_at = _time.monotonic() - 1.0
        fo._manage_throttle(_airspeed_state(
            indicated_airspeed_kt=88.0,
            throttle_pct=(fo.throttle_writes[-1] * 100.0
                          if fo.throttle_writes else 92.0)), 105.0)
    assert fo.throttle_writes[-1] > 0.20
    assert fo.throttle_writes[-1] < 0.85


def test_the_flown_level_is_the_altimeters_not_true_msl():
    """indicated over true: on a QNH-1018 day they sit a hundred feet
    apart, and the bug's level is the one the needle reads."""
    from meridianatc.atc.autonomous import AutonomousFlight
    state = SimpleNamespace(indicated_altitude_ft=6030.0,
                            altitude_ft=5900.0)
    assert AutonomousFlight._flown_altitude_ft(state) == 6030.0
    state.indicated_altitude_ft = 0.0
    assert AutonomousFlight._flown_altitude_ft(state) == 5900.0


def test_the_watch_judges_what_the_scope_shows():
    """True 5,900 with QNH 1018 reads six thousand on the scope -- level
    as cleared, no verify call earned."""
    from meridianatc.atc.watch import DeviationAssistWatch
    watch = DeviationAssistWatch.__new__(DeviationAssistWatch)
    watch._vs_avg = 0.0
    watch._vs_at = 0.0
    session = SimpleNamespace(
        assigned_altitude_ft=6000.0, assigned_heading=None,
        assigned_speed_kt=None)
    state = SimpleNamespace(
        indicated_altitude_ft=6030.0, altitude_ft=5900.0,
        vertical_speed_fpm=0.0)
    assert "altitude" not in watch._off_now(session, state)
    state.indicated_altitude_ft = 5500.0
    assert "altitude" in watch._off_now(session, state)


def _fo_for_join(assigned, out_nm, course, track, side_nm=0.1,
                 threshold=None):
    """An approach's flight, parked out_nm up the final's course."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    from meridianatc.navdata.build import project
    t_lat, t_lon = threshold or (43.295, -8.377)          # LECO 03
    lat, lon = project(t_lat, t_lon, course + 180.0, out_nm)
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.state.runway_length_ft = 7900.0
    fo._rejoin_path = None
    fo.session = SimpleNamespace(
        assigned_heading=assigned, assigned_altitude_ft=3000.0,
        assigned_speed_kt=None, ifr=True, pattern_direction="left")
    fo._perf = SimpleNamespace(cruise_kt=110.0)
    fo._final_frame = Mock(
        return_value=(t_lat, t_lon, course, 310.0))
    fo._approach_speed = Mock(return_value=70.0)
    fo._hold_level = Mock()
    fo._emit = Mock()
    # Shift abeam the centreline where a nonzero side is wanted.
    if side_nm:
        lat, lon = project(lat, lon, course + 90.0, side_nm)
    state = SimpleNamespace(
        latitude=lat, longitude=lon, has_position=True,
        track_true=track, heading_true=track,
        altitude_ft=3200.0, indicated_altitude_ft=3200.0,
        altitude_agl_ft=2900.0)
    from meridianatc.navdata.build import haversine_nm
    state.distance_to = lambda other_lat, other_lon: haversine_nm(
        state.latitude, state.longitude, other_lat, other_lon)
    return fo, state


def test_a_vector_inside_the_cone_is_still_flown():
    """Inside the final's cone but not yet joined, "right heading zero
    zero two" is still the heading -- the intercept is not jumped
    early while the controller owns the vector."""
    fo, state = _fo_for_join(assigned=2.0, out_nm=8.0, course=29.0,
                             track=2.0, side_nm=1.5)
    assert fo._join_final(state, None) is True
    fo._hold_level.assert_called_once()
    assert fo._hold_level.call_args.args[2] == 2.0


def test_the_vector_is_spent_once_the_final_is_joined():
    """On the centreline and roughly on course the vector has done its
    job -- it is released so the approach, and the watch, both move on.
    """
    fo, state = _fo_for_join(assigned=2.0, out_nm=8.0, course=29.0,
                             track=29.0, side_nm=0.0)
    assert fo._join_final(state, None) is False
    assert fo.session.assigned_heading is None


def test_a_vector_that_cannot_intercept_is_released():
    """An assigned heading pointed away from the centreline never joins --
    the final is flown instead of a vector flown forever."""
    fo, state = _fo_for_join(assigned=150.0, out_nm=8.0, course=29.0,
                             track=90.0, side_nm=1.5)
    assert fo._join_final(state, None) is False
    assert fo.session.assigned_heading is None


def test_a_steep_vector_that_is_closing_the_line_is_still_flown():
    """The KBOS no-sim failure released a 76-degree intercept merely for
    being over sixty degrees. It was converging on the localizer exactly as
    instructed; abandoning it early put the aeroplane on 'final' miles off
    the centreline and kept the maintain-until-established floor locked."""
    fo, state = _fo_for_join(assigned=124.0, out_nm=8.0, course=200.0,
                             track=124.0, side_nm=4.0)
    assert fo._join_final(state, None) is True
    fo._hold_level.assert_called_once()
    assert fo._hold_level.call_args.args[2] == 124.0
    assert fo.session.assigned_heading == 124.0


def test_the_intercept_cut_is_judged_in_one_compass_frame():
    """The KBOS no-sim overshoot: ``assigned_heading`` is magnetic (the
    heading bug's frame) while the recipe's final course is true. Boston's
    fourteen degrees of westerly variation pushed a lawful steep vector's
    cut over the ninety-degree closing gate, the vector was retired as
    'diverging' in the middle of the turn onto it, and the aeroplane
    stopped where the turn froze -- forty degrees off the assigned
    heading, earning the verify-heading calls that followed."""
    kbos = (42.3629, -71.0064)     # BOS 04R's end, variation 14W
    fo, state = _fo_for_join(assigned=124.0, out_nm=8.0, course=21.0,
                             track=110.0, side_nm=-4.0, threshold=kbos)
    assert fo._join_final(state, None) is True
    fo._hold_level.assert_called_once()
    assert fo._hold_level.call_args.args[2] == 124.0
    assert fo.session.assigned_heading == 124.0


def test_a_broadcast_arrival_retires_the_last_radar_vector():
    """Bitburg live: the last vector was a lawful downwind while radar
    owned it, but after the crew moved to the CTAF nobody remained to turn
    base or clear the approach. The vector is spent there; the crew's own
    circuit positioning, not a straight line away from the field, owns the
    arrival."""
    fo, state = _fo_for_join(assigned=52.0, out_nm=-4.0, course=230.0,
                             track=52.0, side_nm=-4.0)
    fo.session.vector_leg = "downwind"
    fo.session.vector_side = -1.0
    fo._destination_broadcast = Mock(
        return_value=SimpleNamespace(position="CTAF", mhz=118.7))
    fo._into_wind = lambda state, heading: heading
    assert fo._join_final(state, None) is True
    assert fo.session.assigned_heading is None
    assert fo.session.assigned_altitude_ft is None
    assert fo.session.assigned_speed_kt is None
    assert fo.session.vector_leg == ""
    assert fo.session.vector_side is None
    fo._hold_level.assert_called_once()
    assert fo._hold_level.call_args.args[2] != 52.0


def test_positioning_for_final_does_not_chase_a_sinking_altitude():
    """The live EDJG visual circuit steadily descended because the level
    target was recomputed from the aeroplane's own sinking altitude. The
    circuit's level is the pattern or missed altitude, fixed."""
    fo, state = _fo_for_join(assigned=None, out_nm=8.0, course=29.0,
                             track=180.0, side_nm=1.5)
    state.altitude_ft = 1200.0
    state.distance_to = lambda lat, lon: 999.0
    fo._into_wind = lambda state, heading: heading
    fo._magnetic = lambda heading, state: heading
    assert fo._join_final(state, None) is True
    assert fo._hold_level.call_args.args[1] == 1310.0


def _visual_final_fixture(*, height_above_field=1000.0, course_err=30.0):
    """A visual final four miles out, ready for its vertical command."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.state.runway_lat = 50.0
    fo.state.runway_lon = 6.0
    fo.state.runway_heading = 228.0
    fo.session = SimpleNamespace(ifr=True)
    fo._dir = SimpleNamespace(gear=Mock())
    fo._find_runway = Mock()
    fo._centreline_offset_m = Mock(return_value=100.0)
    fo._field_elevation = Mock(return_value=1500.0)
    fo._final_alt_bug = Mock(return_value=1500.0)
    fo._three_degree_vs = Mock(return_value=-600.0)
    fo._approach_speed = Mock(return_value=65.0)
    fo._gear_allowed = Mock(return_value=False)
    fo._magnetic = lambda heading, state: heading
    fo._into_wind = lambda state, heading: heading
    fo._apply_flight_director = Mock()
    state = SimpleNamespace(
        latitude=50.02, longitude=6.02, has_position=True,
        track_true=(228.0 + course_err) % 360.0,
        heading_true=(228.0 + course_err) % 360.0,
        altitude_ft=1500.0 + height_above_field,
        altitude_agl_ft=height_above_field,
        ground_speed_kt=65.0, on_ground=False,
        distance_to=lambda lat, lon: 4.0)
    return fo, state


def test_a_visual_final_holds_circuit_height_until_the_line_is_made():
    """The uncontrolled EBSP join descended through the IFR stabilization
    gate while still thirty degrees off the runway track. The intercept is
    finished level first; the descent resumes once the final is made."""
    fo, state = _visual_final_fixture(course_err=30.0)
    assert fo._fly_visual_final(state) is True
    assert fo._apply_flight_director.call_args.kwargs["vs_fpm"] == 0.0


def test_a_visual_final_waits_out_the_last_intercept_degrees():
    """Twenty degrees is close enough to be joining, but not close enough
    to satisfy the fifteen-degree stabilized-approach alignment check."""
    fo, state = _visual_final_fixture(course_err=12.0)
    assert fo._fly_visual_final(state) is True
    assert fo._apply_flight_director.call_args.kwargs["vs_fpm"] == 0.0


def test_a_visual_final_descends_once_established():
    fo, state = _visual_final_fixture(course_err=8.0)
    assert fo._fly_visual_final(state) is True
    assert fo._apply_flight_director.call_args.kwargs["vs_fpm"] == -600.0


def test_a_high_visual_intercept_still_comes_down_before_the_gate():
    fo, state = _visual_final_fixture(height_above_field=1800.0,
                                      course_err=30.0)
    assert fo._fly_visual_final(state) is True
    assert fo._apply_flight_director.call_args.kwargs["vs_fpm"] == -600.0


def _engine_for_reports():
    """An engine answered the tower's verify calls: same bones as the
    check-in fixture, with the session carrying the flags "say your
    intentions" and "verify ..." read off."""
    from meridianatc.atc.phraseology import Phraseology
    from meridianatc.engine.core import Engine
    eng = Engine.__new__(Engine)
    eng.session = SimpleNamespace(
        assigned_altitude_ft=4000.0, assigned_heading=2.0,
        assigned_speed_kt=90.0, pending=None, handoff_pending=None,
        going_around=False, cleared_landing=False, arrival_runway="03",
        aircraft=SimpleNamespace(
            spoken=lambda abbreviated=False: "x-ray golf sierra",
            kept_short=False),
        phase=None)
    eng.station = SimpleNamespace(
        ident="LECO", callsign_in=lambda spoken: "Tower")
    eng._current_station = lambda: eng.station
    eng._language_for = lambda ident, last: "en"
    eng.brain = SimpleNamespace(
        for_station=lambda station, spoken: Phraseology())
    eng.last_language = "en"
    return eng


def test_verify_altitude_reports_the_level_flown_and_the_fix():
    """1000 low and still coming down, the answer is not "four thousand"
    -- it is what the needle shows plus the descent toward the cleared
    level."""
    eng = _engine_for_reports()
    eng.state = SimpleNamespace(
        vertical_speed_fpm=-800.0, indicated_altitude_ft=3200.0,
        altitude_ft=3100.0)
    text, why = eng.first_officer_call("verify_altitude")
    assert why == ""
    assert "three thousand" in text and "four thousand" in text


def test_verify_altitude_uses_the_clearances_direction_not_the_gusts():
    """The live LEVX-LECO scan: momentarily descending while still
    cleared up to FL170 produced the impossible answer "descend FL170".
    The report names the clearance's direction from the present level."""
    eng = _engine_for_reports()
    eng.session.assigned_altitude_ft = 17000.0
    eng.state = SimpleNamespace(
        vertical_speed_fpm=-800.0, indicated_altitude_ft=13500.0,
        altitude_ft=13400.0)
    text, why = eng.first_officer_call("verify_altitude")
    assert why == ""
    assert "one three thousand five hundred" in text
    assert "climb" in text and "one seven" in text
    assert "descend" not in text


def test_verify_altitude_level_reports_the_level():
    eng = _engine_for_reports()
    eng.state = SimpleNamespace(
        vertical_speed_fpm=0.0, indicated_altitude_ft=2900.0,
        altitude_ft=2800.0)
    text, why = eng.first_officer_call("verify_altitude")
    assert why == ""
    assert "two thousand nine hundred" in text.replace("niner", "nine")


def test_verify_heading_and_speed_report_the_values_flown():
    """"Verify speed" is asked because the radar shows something off:
    answering with the assignment instead of the aeroplane's own numbers
    confirms a figure nobody is flying and the deviation is never
    caught. The report is what the needle shows."""
    eng = _engine_for_reports()
    eng.state = SimpleNamespace(heading_magnetic=40.0,
                                indicated_airspeed_kt=110.0)
    text, _ = eng.first_officer_call("verify_heading")
    assert "zero four zero" in text
    text, _ = eng.first_officer_call("verify_speed")
    assert "one one zero" in text


def test_intentions_on_a_cleared_landing_names_the_runway():
    eng = _engine_for_reports()
    eng.session.cleared_landing = True
    eng.state = SimpleNamespace(vertical_speed_fpm=-500.0)
    text, why = eng.first_officer_call("intentions")
    assert why == ""
    assert "land" in text.lower() and "three" in text


def test_intentions_mid_vector_names_the_vector():
    eng = _engine_for_reports()
    eng.state = SimpleNamespace(vertical_speed_fpm=-600.0)
    text, why = eng.first_officer_call("intentions")
    assert why == ""
    assert "zero zero two" in text
    assert "four thousand" in text


def test_the_deviation_watch_stamps_the_query_for_the_crew():
    """A "verify altitude" that nobody heard was a tree falling in the
    forest: the call is stamped on the session so the crew's ear --
    _answer_the_queries -- has something to answer."""
    from meridianatc.atc.controller import ControllerBrain
    from meridianatc.atc.phraseology import Aircraft, Phraseology
    from meridianatc.atc.session import FlightSession
    from meridianatc.atc.speech import parse_callsign
    from meridianatc.atc.watch import DeviationAssistWatch
    from meridianatc.navdata.db import Station
    from meridianatc.sim.state import AircraftState

    brain = ControllerBrain(Mock(), Phraseology())
    brain.staffed = lambda station: True
    watch = DeviationAssistWatch(Mock(), brain)
    session = FlightSession(Aircraft(parse_callsign("N123")))
    session.assigned_altitude_ft = 5000.0
    station = Station("TEST", "APP", 124.5, "Approach")
    session.establish(station)
    state = AircraftState(altitude_ft=4000.0, on_ground=False,
                          latitude=40.0, longitude=-75.0)
    watch.look(session, station, state)
    watch._seen["altitude"][0] -= watch.SETTLE_S + 1.0
    reply = watch.look(session, station, state)
    assert reply is not None and "verify" in reply.text.lower()
    assert session.deviation_query == "altitude"
    assert session.deviation_query_at > 0.0


def test_a_fresh_vector_restarts_the_deviation_settle_clock():
    """The KBOS no-sim verify-heading calls: the first deviation episode
    matured under one vector, the controller re-vectored, and the next
    "verify heading" fired seconds behind the new instruction -- a pilot
    cannot be deviation-stale on a vector he has only just been given.
    A changed assignment is a new episode with a new settle window."""
    from meridianatc.atc.controller import ControllerBrain
    from meridianatc.atc.phraseology import Aircraft, Phraseology
    from meridianatc.atc.session import FlightSession
    from meridianatc.atc.speech import parse_callsign
    from meridianatc.atc.watch import DeviationAssistWatch
    from meridianatc.navdata.db import Station
    from meridianatc.sim.state import AircraftState

    brain = ControllerBrain(Mock(), Phraseology())
    brain.staffed = lambda station: True
    watch = DeviationAssistWatch(Mock(), brain)
    session = FlightSession(Aircraft(parse_callsign("N123")))
    session.assigned_heading = 90.0
    station = Station("TEST", "APP", 124.5, "Approach")
    session.establish(station)
    # Forty degrees off the vector, wings level: a genuine deviation
    # episode, matured past the settle window.
    state = AircraftState(heading_magnetic=50.0, heading_true=50.0,
                          altitude_ft=4000.0, on_ground=False,
                          latitude=40.0, longitude=-75.0)
    watch.look(session, station, state)
    watch._seen["heading"][0] -= watch.SETTLE_S + 1.0
    assert watch.look(session, station, state) is not None
    # Age the reminder too, so a surviving episode would call again at
    # once: the only thing that protects the new vector is the episode
    # itself being spent with the old one.
    watch._seen["heading"][1] -= watch.REMIND_S + 1.0
    # The controller re-vectors: the episode the old vector earned is
    # spent, and the new one is inside its own settle window even while
    # the aeroplane is still well off the new heading.
    session.assigned_heading = 200.0
    state.heading_magnetic = state.heading_true = 50.0
    for _ in range(3):
        assert watch.look(session, station, state) is None


def _fo_for_answers():
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.state.last_radio_at = 0.0
    fo._fo_say = Mock(return_value=True)
    return fo


def test_the_crew_answers_the_deviation_query():
    """The stamp the watch left is heard, answered once, and spent -- a
    second call of the same kind is a new stamp, not a repeat."""
    import time as _t
    fo = _fo_for_answers()
    now = _t.monotonic()
    session = SimpleNamespace(
        deviation_query="altitude", deviation_query_at=now,
        assist_offered_at=0.0,
        assistance_offered=lambda what="": False)
    state = SimpleNamespace(on_ground=False)
    fo._answer_the_queries(state, session, now)
    fo._fo_say.assert_called_once_with("verify_altitude")
    assert session.deviation_query == ""
    # The same stamp back on the session is the call already answered,
    # not a new question.
    session.deviation_query = "altitude"
    fo._fo_say.reset_mock()
    fo._answer_the_queries(state, session, now + 5.0)
    fo._fo_say.assert_not_called()
    # A fresh stamp -- the watch called it again -- is a new question.
    session.deviation_query_at = now + 5.0
    fo._answer_the_queries(state, session, now + 6.0)
    fo._fo_say.assert_called_once_with("verify_altitude")


def test_the_crew_answers_say_your_intentions():
    import time as _t
    fo = _fo_for_answers()
    now = _t.monotonic()
    session = SimpleNamespace(
        deviation_query="", deviation_query_at=0.0,
        assist_offered="flight", assist_offered_at=now,
        assistance_offered=lambda what="": what == "flight",
        answer_assistance=Mock(return_value="flight"))
    state = SimpleNamespace(on_ground=False)
    fo._answer_the_queries(state, session, now)
    fo._fo_say.assert_called_once_with("intentions")
    session.answer_assistance.assert_called_once()


def _runway_watch_fixture():
    """A tower mid-change 03 -> 21, and a flight cleared to land 03."""
    from meridianatc.atc.controller import Reply
    from meridianatc.atc.phraseology import Aircraft, Phraseology
    from meridianatc.atc.session import FlightSession
    from meridianatc.atc.speech import parse_callsign
    from meridianatc.atc.watch import RunwayWatch
    from meridianatc.navdata.db import Station

    def go_around(session, station, weather, p, airport, told=False):
        session.cleared_landing = False
        session.going_around = True
        return Reply("go around, fly runway heading, climb to "
                     "four thousand", station)

    brain = SimpleNamespace(
        realism=SimpleNamespace(runway_change=True),
        staffed=lambda station: True,
        arrival_runway=lambda airport, weather: "21",
        departure_runway=lambda airport, weather: "21",
        runway_changes={"TEST": ("03", "21")},
        for_station=lambda station, language: Phraseology(),
        station_name=lambda station, p: "Tower",
        go_around=go_around)
    airport = SimpleNamespace(ident="TEST")
    navdb = SimpleNamespace(airport=lambda ident: airport)
    weather = SimpleNamespace(qnh_hpa=1013.0, altimeter_inhg=29.92,
                              wind_dir=210.0, wind_kt=12.0, gust_kt=0.0,
                              variable=False, variation=0.0)
    watch = RunwayWatch(navdb, brain,
                        weather_for=lambda ident: weather)
    station = Station("TEST", "TWR", 118.1, "Tower")
    session = FlightSession(Aircraft(parse_callsign("N123")))
    session.establish(station)
    return watch, session, station


def test_a_cleared_landing_is_recleared_to_the_changed_runway():
    """Cleared to land 03 when the tower changes the runway to 21: FAA JO
    7110.65BB 3-10-5 requires "change to runway 21, runway 21 cleared to
    land" -- a fresh landing clearance with the runway stated twice -- not
    an automatic go-around merely because the preferred direction changed."""
    watch, session, station = _runway_watch_fixture()
    from meridianatc.atc.session import Instruction, station_key
    session.arrival_runway = "03"
    session.cleared_landing = True
    session.remember(Instruction(
        "landing_clearance", station_key(station),
        "runway zero three cleared to land", {"runway": "03"}))
    state = SimpleNamespace(on_ground=False)
    reply = watch.look(session, station, state)
    assert reply is not None
    lowered = reply.text.lower()
    assert "change to runway two one" in lowered
    assert "runway two one, cleared to land" in lowered
    assert "go around" not in lowered
    assert session.cleared_landing
    assert not session.going_around
    assert session.arrival_runway == "21"
    assert reply.instruction is not None
    assert reply.instruction.kind == "landing_clearance"
    assert reply.instruction.values["runway"] == "21"


def test_a_runway_change_on_short_final_is_a_go_around_not_a_reclearance():
    """Inside the flare floor, even a parallel-runway sidestep is a missed
    approach in practice: the tower must say go around rather than writing a
    new landing runway underneath the aircraft."""
    watch, session, station = _runway_watch_fixture()
    session.arrival_runway = "03"
    session.cleared_landing = True
    state = SimpleNamespace(on_ground=False, altitude_agl_ft=250.0)
    reply = watch.look(session, station, state)
    assert reply is not None
    lowered = reply.text.lower()
    assert "go around" in lowered
    assert "cleared to land" not in lowered
    assert not session.cleared_landing
    assert session.going_around
    assert session.going_around_revision == 1
    assert session.arrival_runway == "21"
    # The short-final order is a full missed-approach instruction owed a
    # readback, not a bare "go around".
    assert reply.instruction is not None
    assert reply.instruction.kind == "go_around"
    assert reply.instruction.values["altitude_ft"] > 0
    assert session.assigned_altitude_ft > 0
    assert "runway heading" in lowered
    assert "climb" in lowered




class _RunwayEnds:
    def __init__(self, ends):
        self._ends = ends

    def ends(self):
        return self._ends


def _wrong_surface_fixture():
    """A tower, a crossing runway, and the final geometry both ways."""
    from meridianatc.atc.controller import Reply
    from meridianatc.atc.phraseology import Aircraft, Phraseology
    from meridianatc.atc.session import FlightSession
    from meridianatc.atc.speech import parse_callsign
    from meridianatc.atc.watch import SurfaceWatch
    from meridianatc.navdata.build import project
    from meridianatc.navdata.db import Station

    threshold = (40.0, -75.0)
    end03 = project(*threshold, 210.0, 1.5)
    end12 = project(*threshold, 300.0, 1.5)
    runways = (
        _RunwayEnds((("21", 210.0, *threshold), ("03", 30.0, *end03))),
        _RunwayEnds((("30", 300.0, *threshold), ("12", 120.0, *end12))),
    )
    airport = SimpleNamespace(ident="TEST", lat=threshold[0], lon=threshold[1])
    navdb = SimpleNamespace(
        airport=lambda ident: airport,
        runways=lambda ident: runways,
        runway_at=lambda *a, **k: "",
        runway_strip=lambda _ident, runway: runway,
        station_for=lambda *a, **k: None)
    station = Station("TEST", "TWR", 118.1, "Tower")
    reply = Reply("go around", station)
    brain = SimpleNamespace(
        issues_clearances=lambda station: True,
        rest_of_taxi=lambda *a, **k: None,
        for_station=lambda station, language: Phraseology(),
        go_around=Mock(return_value=reply))
    session = FlightSession(Aircraft(parse_callsign("N123")))
    session.cleared_landing = True
    session.arrival_runway = "21"
    return SurfaceWatch(navdb, brain), session, station, brain, threshold


def test_the_tower_sends_round_an_arrival_aligned_with_the_wrong_runway():
    """FAA JO 7110.65 3-10-5: "go-around, you appear to be aligned with
    the wrong runway" -- a positive instruction, not silence while the
    aeroplane lands on pavement its clearance does not cover."""
    from meridianatc.navdata.build import project
    from meridianatc.sim.state import AircraftState

    watch, session, station, brain, threshold = _wrong_surface_fixture()
    lat, lon = project(*threshold, 120.0, 2.0)  # two miles out for runway 30
    state = AircraftState(latitude=lat, longitude=lon, on_ground=False,
                          ground_speed_kt=140.0, track_true=300.0,
                          heading_true=300.0)
    reply = watch.look(session, station, state, state)
    assert reply is not None
    kwargs = brain.go_around.call_args.kwargs
    assert kwargs["told"] is True
    assert kwargs["reason"] == "you appear to be aligned with the wrong runway"

    from meridianatc.atc.phraseology import Phraseology
    said = Phraseology().go_around_standard(
        session.aircraft, 3000, reason=kwargs["reason"])
    assert "go around" in said
    assert "you appear to be aligned with the wrong runway" in said
    assert "runway heading" in said


def test_the_tower_does_not_call_the_cleared_final_wrong():
    from meridianatc.navdata.build import project
    from meridianatc.sim.state import AircraftState

    watch, session, station, brain, threshold = _wrong_surface_fixture()
    lat, lon = project(*threshold, 30.0, 2.0)  # two miles out for cleared 21
    state = AircraftState(latitude=lat, longitude=lon, on_ground=False,
                          ground_speed_kt=140.0, track_true=210.0,
                          heading_true=210.0)
    assert watch.look(session, station, state, state) is None
    brain.go_around.assert_not_called()


def test_a_mid_final_runway_change_does_not_accuse_the_reposition():
    """The live LECO sequence: cleared 03, the tower swapped to 21 six
    miles out, and the aeroplane was still nearer the 03 centreline for
    the whole of the trip around to the new final. Geometry alone calls
    that a wrong-surface lineup -- the change's own reposition."""
    import time

    from meridianatc.navdata.build import project
    from meridianatc.sim.state import AircraftState

    watch, session, station, brain, threshold = _wrong_surface_fixture()
    end03 = project(*threshold, 210.0, 1.5)
    session.arrival_runway = "03"
    lat, lon = project(*end03, 210.0, 2.0)  # two miles out for runway 03
    state = AircraftState(latitude=lat, longitude=lon, on_ground=False,
                          ground_speed_kt=140.0, track_true=30.0,
                          heading_true=30.0,
                          altitude_agl_ft=1200.0)
    assert watch.look(session, station, state, state) is None
    # The tower swaps the landing runway; the reposition has the aircraft
    # still on the vacated final's side.
    session.arrival_runway = "21"
    assert session._arrival_runway_seen == "03"
    assert watch.look(session, station, state, state) is None
    brain.go_around.assert_not_called()
    assert session.arrival_runway_prev == "03"
    assert 0.0 < session.arrival_runway_at <= time.monotonic()


def test_the_runway_change_grace_ends_over_the_vacated_threshold():
    """The grace is for repositioning, not for landing there anyway:
    inside the last mile and low on the vacated final, the call stands."""
    from meridianatc.navdata.build import project
    from meridianatc.sim.state import AircraftState

    watch, session, station, brain, threshold = _wrong_surface_fixture()
    end03 = project(*threshold, 210.0, 1.5)
    session.arrival_runway = "03"
    assert watch.look(session, station, AircraftState(
        latitude=end03[0], longitude=end03[1], on_ground=False,
        ground_speed_kt=140.0, track_true=30.0, heading_true=30.0,
        altitude_agl_ft=1200.0), AircraftState(
        latitude=end03[0], longitude=end03[1], on_ground=False,
        ground_speed_kt=140.0, track_true=30.0, heading_true=30.0)) is None
    session.arrival_runway = "21"
    lat, lon = project(*end03, 210.0, 0.6)  # short final for runway 03
    state = AircraftState(latitude=lat, longitude=lon, on_ground=False,
                          ground_speed_kt=140.0, track_true=30.0,
                          heading_true=30.0,
                          altitude_agl_ft=300.0)
    reply = watch.look(session, station, state, state)
    assert reply is not None
    assert brain.go_around.call_args.kwargs["told"] is True


def test_a_third_runway_during_the_grace_still_accuses():
    """Only the end the flight was cleared from gets the grace: lined up
    with a runway it was never given, the answer is the call."""
    from meridianatc.navdata.build import project
    from meridianatc.sim.state import AircraftState

    watch, session, station, brain, threshold = _wrong_surface_fixture()
    session.arrival_runway = "03"
    assert watch.look(session, station, AircraftState(
        latitude=threshold[0], longitude=threshold[1], on_ground=False,
        ground_speed_kt=140.0, track_true=30.0, heading_true=30.0),
        AircraftState(
        latitude=threshold[0], longitude=threshold[1], on_ground=False,
        ground_speed_kt=140.0, track_true=30.0, heading_true=30.0)) is None
    session.arrival_runway = "21"
    lat, lon = project(*threshold, 120.0, 2.0)  # two miles out for runway 30
    state = AircraftState(latitude=lat, longitude=lon, on_ground=False,
                          ground_speed_kt=140.0, track_true=300.0,
                          heading_true=300.0)
    reply = watch.look(session, station, state, state)
    assert reply is not None
    assert brain.go_around.call_args.kwargs["told"] is True


def test_a_close_parallel_is_not_wrong_when_the_correct_final_is_ambiguous():
    """The KBOS no-sim case: close parallels share a course, and a few
    hundred feet of threshold displacement can put the wrong centreline
    inside the five-mile scan while the correct one is still just outside
    it. Lateral ambiguity -- not that boundary -- decides whether the tower
    may accuse the arrival."""
    from meridianatc.atc.watch import SurfaceWatch
    from meridianatc.navdata.build import project
    from meridianatc.sim.state import AircraftState

    threshold = (40.0, -75.0)
    shifted = project(*threshold, 30.0, 0.2)      # towards the arrival
    parallel = project(*shifted, 120.0, 0.2)      # and one side
    end_correct = project(*threshold, 30.0, 1.5)
    end_parallel = project(*parallel, 30.0, 1.5)
    runways = (
        _RunwayEnds((("21L", 210.0, *threshold), ("03R", 30.0, *end_correct))),
        _RunwayEnds((("21R", 210.0, *parallel), ("03L", 30.0, *end_parallel))),
    )
    navdb = SimpleNamespace(runways=lambda ident: runways)
    watch = SurfaceWatch(navdb, SimpleNamespace())
    lat, lon = project(*threshold, 30.0, 5.1)  # correct centreline, just outside
    state = AircraftState(latitude=lat, longitude=lon, on_ground=False,
                          ground_speed_kt=140.0, track_true=210.0,
                          heading_true=210.0)
    assert watch._wrong_surface_runway("TEST", "21L", state) == ""


def test_a_lined_up_departure_keeps_the_runway_it_was_given():
    watch, session, station = _runway_watch_fixture()
    session.departure_runway = "03"
    session.lined_up = True
    state = SimpleNamespace(on_ground=True)
    reply = watch.look(session, station, state)
    assert reply is not None
    assert "go around" not in reply.text.lower()
    assert session.departure_runway == "03"


def _close_parallel_fixture():
    """The KBOS 04L/04R geometry: close parallels 457 m apart on the same
    course, the arrival cleared for the right-hand one."""
    from meridianatc.atc.controller import Reply
    from meridianatc.atc.phraseology import Aircraft, Phraseology
    from meridianatc.atc.session import FlightSession
    from meridianatc.atc.speech import parse_callsign
    from meridianatc.atc.watch import SurfaceWatch
    from meridianatc.navdata.build import project
    from meridianatc.navdata.db import Station

    thr_r = (40.0, -75.0)
    end_r = project(*thr_r, 30.0, 1.5)
    thr_l = project(*thr_r, 300.0, 457.0 / 1852.0)
    end_l = project(*thr_l, 30.0, 1.5)
    runways = (
        _RunwayEnds((("04R", 30.0, *thr_r), ("22L", 210.0, *end_r))),
        _RunwayEnds((("04L", 30.0, *thr_l), ("22R", 210.0, *end_l))),
    )
    airport = SimpleNamespace(ident="TEST", lat=thr_r[0], lon=thr_r[1])
    navdb = SimpleNamespace(
        airport=lambda ident: airport,
        runways=lambda ident: runways,
        runway_at=lambda *a, **k: "",
        runway_strip=lambda _ident, runway: runway,
        station_for=lambda *a, **k: None)
    station = Station("TEST", "TWR", 118.1, "Tower")
    reply = Reply("go around", station)
    brain = SimpleNamespace(
        issues_clearances=lambda station: True,
        rest_of_taxi=lambda *a, **k: None,
        for_station=lambda station, language: Phraseology(),
        go_around=Mock(return_value=reply))
    session = FlightSession(Aircraft(parse_callsign("N123")))
    session.cleared_landing = True
    session.arrival_runway = "04R"
    return SurfaceWatch(navdb, brain), session, station, brain, thr_r


def _capture_positions(threshold, offset_now_m, offset_was_m):
    """A capture mid-intercept three and a half miles out: offset toward
    the parallel's side of the cleared final, a little less so now than
    one poll ago."""
    from meridianatc.navdata.build import project
    on_final = project(*threshold, 210.0, 3.5)
    now = project(*on_final, 300.0, offset_now_m / 1852.0)
    before = project(*on_final, 300.0, offset_was_m / 1852.0)
    return now, before


def test_a_capture_converging_on_its_own_final_is_not_a_wrong_surface():
    """The KBOS no-sim false go-around: vectored onto the 04R localizer
    from the 04L side, the capture crosses the strip of sky closer to the
    wrong parallel's centreline than to its own. Instant geometry alone
    accuses it -- but an arrival converging on its cleared final is
    capturing it, not lining up on the wrong one."""
    from meridianatc.sim.state import AircraftState

    watch, session, station, brain, thr_r = _close_parallel_fixture()
    now_xy, was_xy = _capture_positions(thr_r, 300.0, 301.25)
    state = AircraftState(latitude=now_xy[0], longitude=now_xy[1],
                          on_ground=False, ground_speed_kt=110.0,
                          track_true=30.0, heading_true=30.0,
                          timestamp=1000.25)
    previous = AircraftState(latitude=was_xy[0], longitude=was_xy[1],
                             on_ground=False, ground_speed_kt=110.0,
                             track_true=30.0, heading_true=30.0,
                             timestamp=1000.0)
    # A quarter-second poll, as configured: the metre-and-a-bit closer to
    # the cleared centreline since the last sweep is a capture in progress.
    assert watch.look(session, station, state, previous) is None
    brain.go_around.assert_not_called()


def test_the_same_strip_of_sky_is_a_wrong_surface_without_the_capture():
    """The control for the same geometry: flown parallel down that line --
    no closer to the cleared final this sweep than the last -- it is the
    wrong-runway lineup the tower is bound to call."""
    from meridianatc.sim.state import AircraftState

    watch, session, station, brain, thr_r = _close_parallel_fixture()
    now_xy, _was = _capture_positions(thr_r, 300.0, 300.0)
    state = AircraftState(latitude=now_xy[0], longitude=now_xy[1],
                          on_ground=False, ground_speed_kt=110.0,
                          track_true=30.0, heading_true=30.0,
                          timestamp=1000.25)
    previous = AircraftState(latitude=now_xy[0], longitude=now_xy[1],
                             on_ground=False, ground_speed_kt=110.0,
                             track_true=30.0, heading_true=30.0,
                             timestamp=1000.0)
    reply = watch.look(session, station, state, previous)
    assert reply is not None
    brain.go_around.assert_called_once()


def _legpath_recipe(offset_course=114.0, runway_course=34.0):
    """An RNP-style recipe: published legs ending at a MAPt off the
    runway's axis, the way LECO's RNP 03 is drawn."""
    from meridianatc.atc import approach_flight
    from meridianatc.navdata.build import project
    t_lat, t_lon = 43.295, -8.377                    # LECO 03
    map_lat, map_lon = project(t_lat, t_lon, offset_course + 180.0, 2.0)
    mid_lat, mid_lon = project(map_lat, map_lon, offset_course + 180.0, 4.0)
    leg_path = ((mid_lat, mid_lon, 2000.0, 0.0),
                (map_lat, map_lon, 1500.0, 0.0))
    return approach_flight.ApproachRecipe(
        ident="LECO", name="RNP 03", family="rnav",
        approach_runway="03", landing_runway="03", line="LNAV",
        minima_ft=450.0, circle_minima_ft=450.0,
        final_course=runway_course,
        threshold_lat=t_lat, threshold_lon=t_lon, field_elev_ft=310.0,
        faf_lat=mid_lat, faf_lon=mid_lon, faf_alt_ft=2000.0,
        missed_alt_ft=2800.0, leg_path=leg_path,
        map_lat=map_lat, map_lon=map_lon, map_course=offset_course,
        offset_final=abs((offset_course - runway_course + 540.0) % 360.0
                         - 180.0) > 25.0)


def test_the_published_legs_are_the_flown_path():
    """Where the feed carries the legs, the path the FO steers is the
    chart's -- not a synthetic gate-to-threshold straight-in. The legs
    end at the missed-approach point; the runway is appended so the
    steering keeps going forward instead of pulling back to the fix."""
    from meridianatc.atc import approach_flight
    recipe = _legpath_recipe()
    path = approach_flight.legs(recipe)
    assert path[0] == (recipe.leg_path[0][0], recipe.leg_path[0][1])
    assert (recipe.map_lat, recipe.map_lon) in path
    assert (recipe.threshold_lat, recipe.threshold_lon) in path
    assert path[-1] != (recipe.map_lat, recipe.map_lon)


def test_an_offset_final_says_it_is_one():
    """The eighty degrees between LECO's final and its runway is what
    marks the approach as ending in a visual manoeuvre."""
    recipe = _legpath_recipe()
    assert recipe.offset_final is True
    aligned = _legpath_recipe(offset_course=40.0, runway_course=34.0)
    assert aligned.offset_final is False


def test_the_final_frame_is_the_missed_approach_point():
    """Established on a published final means established on its own
    course -- the runway's extended centreline is never flown."""
    from meridianatc.atc.autonomous import AutonomousFlight
    fo = AutonomousFlight.__new__(AutonomousFlight)
    recipe = _legpath_recipe()
    frame = fo._final_frame(SimpleNamespace(has_position=False), recipe)
    assert frame == (recipe.map_lat, recipe.map_lon,
                     recipe.map_course, recipe.field_elev_ft)


def test_the_leg_profile_descends_to_the_next_constraint():
    """Above the fix ahead's constraint the profile sinks; level with it,
    it holds -- the chart's steps, not a three-degree guess."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    recipe = _legpath_recipe()
    from meridianatc.navdata.build import project
    lat, lon = project(recipe.leg_path[0][0], recipe.leg_path[0][1],
                       recipe.map_course + 180.0, 0.5)
    high = SimpleNamespace(latitude=lat, longitude=lon, altitude_ft=2200.0,
                           ground_speed_kt=90.0)
    on_it = SimpleNamespace(latitude=lat, longitude=lon, altitude_ft=1510.0,
                            ground_speed_kt=90.0)
    assert fo._recipe_vertical(high, recipe) < -200.0
    assert abs(fo._recipe_vertical(on_it, recipe)) < 100.0


def test_an_offset_final_circles_from_the_map():
    """The instrument segment ends at the MAPt: the visual manoeuvre
    begins there even though the aeroplane is still above the MDA."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.session = SimpleNamespace(aircraft=SimpleNamespace(type="C172"))
    fo.navdb = None
    fo._emit = Mock()
    recipe = _legpath_recipe()
    # At the MAPt, still at the OCA -- the threshold triggers cannot see
    # it (eighty degrees off and past the point) but the MAPt can.
    state = SimpleNamespace(
        latitude=recipe.map_lat, longitude=recipe.map_lon,
        altitude_agl_ft=1200.0, has_position=True,
        ground_speed_kt=90.0, heading_true=recipe.map_course,
        track_true=recipe.map_course,
        distance_to=lambda a, b: 0.1 if (a, b) == (
            recipe.map_lat, recipe.map_lon) else 2.5)
    from unittest.mock import patch

    from meridianatc.atc import approach_flight
    with patch.object(approach_flight, "circle_legs",
                      return_value=[(1.0, 2.0)]):
        assert fo._circling(state, recipe) is True
    assert fo.state.circling is True


def test_past_the_map_the_profile_descends_to_the_runway():
    """Once the published legs run out the profile is the runway's
    three degrees again -- the missed-approach point's level is not
    flown all the way over the threshold."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    recipe = _legpath_recipe()
    # A step past the MAPt on the stretch to the threshold, still high.
    from meridianatc.navdata.build import bearing_deg, project
    toward = bearing_deg(recipe.map_lat, recipe.map_lon,
                         recipe.threshold_lat, recipe.threshold_lon)
    lat, lon = project(recipe.map_lat, recipe.map_lon, toward, 0.2)
    from meridianatc.navdata.build import haversine_nm
    state = SimpleNamespace(
        latitude=lat, longitude=lon,
        altitude_ft=1500.0, ground_speed_kt=90.0, has_position=True,
        distance_to=lambda a, b: haversine_nm(lat, lon, a, b))
    vs = fo._recipe_vertical(state, recipe)
    assert vs < -100.0


def test_the_circle_steering_can_only_move_on():
    """Nearest-segment steering flips between the downwind and base
    legs on the teardrop; the kept index makes the pattern's progress
    one-way, so the orbit the report caught cannot repeat."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.sim = None
    fo._dir = SimpleNamespace(localizer=Mock(), approach=Mock(), sim=None)
    fo.state.ap_apr_mode = False
    fo._apply_flight_director = Mock()
    fo._magnetic = Mock(side_effect=lambda h, s: h)
    fo._vapp = Mock(return_value=70.0)
    fo._emit = Mock()
    fo.state.circle_path = [(42.0, -8.0), (42.0, -7.9), (42.05, -7.9),
                            (42.05, -8.0)]
    fo.state.circle_index = 2      # on the base leg already
    recipe = _legpath_recipe()
    # Physically back near the downwind start -- without the index the
    # nearest segment is behind and the pattern would re-fly itself.
    state = SimpleNamespace(latitude=42.0, longitude=-8.0,
                            altitude_ft=900.0, has_position=True)
    assert fo._fly_circle(state, recipe) is True
    assert fo.state.circle_index >= 2


def test_a_circling_only_procedure_supplies_its_published_missed():
    """LECO RNAV-A is coded without a runway because it is circling-only,
    but an aeroplane circling from it to runway 03 still owns that
    procedure's published missed approach -- not an invented runway-
    heading missed."""
    from meridianatc.atc.approaches import Approach, FieldApproaches
    leg = object()
    circling = Approach("RNAV", "", "A", missed_legs=(leg,))
    exact = Approach("ILS", "03", "Z", missed_legs=(object(),))
    field = FieldApproaches("LECO")
    field.add_procedure(circling)
    assert field.missed_for("03", "RNAV-A") is circling
    field = FieldApproaches("LECO")
    field.add_procedure(circling)
    field.add_procedure(exact)
    assert field.missed_for("03", "ILS Z") is exact


def test_a_circle_finds_the_approach_runways_missed():
    """ILS Z is charted on runway 21 but the aeroplane circles to 03:
    the missed lookup keyed on the landing runway must still name the
    procedure actually being flown, not the landing strip's own."""
    from meridianatc.atc.approaches import Approach, FieldApproaches
    ils_z = Approach("ILS", "21", "Z", missed_ft=4000.0,
                     missed_legs=(object(),))
    rnav_03 = Approach("RNAV", "03", missed_ft=5000.0,
                       missed_legs=(object(),))
    field = FieldApproaches("LECO")
    field.add_procedure(ils_z)
    field.add_procedure(rnav_03)
    assert field.missed_for("03", "ILS Z") is ils_z
    assert field.missed_altitude("03", "ILS Z") == pytest.approx(4000.0)
    # And the unnamed lookup still answers the landing runway's own.
    assert field.missed_for("03", "") is rnav_03
    assert field.missed_altitude("03", "") == pytest.approx(5000.0)


def test_missed_altitude_needs_no_decoded_legs():
    """A procedure whose missed is only an altitude still has a level to
    climb to: the name picks it even where no legs were decoded."""
    from meridianatc.atc.approaches import Approach, FieldApproaches
    field = FieldApproaches("LPPR")
    field.add_procedure(Approach("ILS", "17", "Z", missed_ft=3200.0))
    field.add_procedure(Approach("ILS", "17", "Y", missed_ft=2800.0))
    assert field.missed_altitude("17", "ILS Z") == pytest.approx(3200.0)
    assert field.missed_altitude("17", "ILS Y") == pytest.approx(2800.0)
    assert field.missed_altitude("17", "") > 0.0
    assert field.missed_altitude("18", "ILS Z") == 0.0


def test_a_high_circle_descends_at_a_normal_rate_not_a_perpetual_float():
    """LECO RNAV-A live: the circle began near the procedure altitude
    with hundreds of feet still to lose, but the 250 fpm cap stretched
    that descent around the whole visual pattern. A normal correction
    is needed low down."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.sim = None
    fo._dir = SimpleNamespace(localizer=Mock(), approach=Mock(), sim=None)
    fo.state.ap_apr_mode = False
    fo._apply_flight_director = Mock()
    fo._magnetic = Mock(side_effect=lambda h, s: h)
    fo._vapp = Mock(return_value=100.0)
    fo._emit = Mock()
    fo.state.circle_path = [(42.0, -8.0), (42.0, -7.99), (42.0, -7.98), (42.0, -7.97), (42.0, -7.96)]
    fo.state.circle_index = 0
    recipe = _legpath_recipe()  # circling target 310 + 450 = 760 ft
    state = SimpleNamespace(latitude=42.0, longitude=-8.0,
                            altitude_ft=1300.0, has_position=True)
    assert fo._fly_circle(state, recipe) is True
    assert fo._apply_flight_director.call_args.kwargs["vs_fpm"] <= -400.0


def test_the_circle_configures_gear_and_approach_flap_before_final():
    """LECO RNAV-A live: the King Air circled clean. The clean stall floor
    pushed its commanded speed toward 130 kt, so the pattern stayed fast
    and high-powered and the straight-in stabilization gate could never
    be met."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.sim = None
    fo._dir = SimpleNamespace(localizer=Mock(), approach=Mock(), sim=None,
                              gear=Mock(), flaps=Mock())
    fo.state.ap_apr_mode = False
    fo._apply_flight_director = Mock()
    fo._magnetic = Mock(side_effect=lambda h, s: h)
    fo._vapp = Mock(return_value=100.0)
    fo._emit = Mock()
    fo._perf = SimpleNamespace(landing_flaps=1.0)
    fo._gear_allowed = Mock(return_value=True)
    fo._set_flaps = Mock()
    fo.state.circle_path = [(42.0, -8.0), (42.0, -7.99), (42.0, -7.98), (42.0, -7.97), (42.0, -7.96)]
    fo.state.circle_index = 0
    recipe = _legpath_recipe()
    state = SimpleNamespace(latitude=42.0, longitude=-8.0,
                            altitude_ft=900.0, has_position=True,
                            gear_down=False,
                            distance_to=lambda a, b: 4.0)
    assert fo._fly_circle(state, recipe) is True
    fo._dir.gear.assert_called_with(True)
    fo._set_flaps.assert_called_with(state, 0.5)

    fo._set_flaps.reset_mock()
    state.distance_to = lambda a, b: 2.0
    assert fo._fly_circle(state, recipe) is True
    fo._set_flaps.assert_called_with(state, 0.5)
    fo._set_flaps.reset_mock()
    fo.state.circle_index = 2
    assert fo._fly_circle(state, recipe) is True
    fo._set_flaps.assert_called_with(state, 1.0)


def test_ifr_final_gear_waits_for_the_joined_final():
    """On IFR the FO must not land the handle on a positioning or
    intercepting aeroplane. The gate is the joined final, not AGL or
    distance; VFR keeps the older conservative distance/height rule."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState

    def _fo(ifr):
        fo = AutonomousFlight.__new__(AutonomousFlight)
        fo.state = AutonomousState()
        fo.state.sub = "final"
        fo.state.runway_heading = 90.0
        fo.state.runway_lat = 42.0
        fo.state.runway_lon = -8.0
        fo.session = SimpleNamespace(ifr=ifr)
        fo._dir = SimpleNamespace(gear=Mock(), spoilers_arm=Mock(),
                                 speed=Mock(), flaps=Mock(), sim=None)
        fo._perf = SimpleNamespace(landing_flaps=1.0)
        fo._gear_allowed = Mock(return_value=True)
        fo._set_flaps = Mock()
        fo._vapp = Mock(return_value=100.0)
        fo._distance_to_landing_threshold_nm = Mock(return_value=20.0)
        fo._field_elevation = Mock(return_value=0.0)
        return fo

    def _state(lat, lon):
        return SimpleNamespace(
            latitude=lat, longitude=lon, altitude_ft=2000.0,
            altitude_agl_ft=2000.0, has_position=True, gear_down=False,
            flaps_index=0, runway_heading=90.0, runway_lat=42.0,
            runway_lon=-8.0, distance_to=lambda a, b: 20.0)

    fo = _fo(True)
    fo._configure_final(_state(42.02, -8.05))
    fo._dir.gear.assert_not_called()

    fo = _fo(True)
    fo._configure_final(_state(42.0, -8.05))
    fo._dir.gear.assert_called_once_with(True)

    fo = _fo(False)
    fo._distance_to_landing_threshold_nm = Mock(return_value=4.0)
    fo._configure_final(_state(42.02, -8.05))
    fo._dir.gear.assert_called_once_with(True)


def test_full_landing_flap_waits_for_the_committed_final_not_raw_distance():
    """LECO RNAV-A live: vectoring inside three miles of the threshold put
    full flap out while the aeroplane was still positioning/circling. The
    normal schedule may use approach flap there, but full landing flap is
    for the committed final."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.state.sub = "intercept"
    fo._dir = SimpleNamespace(gear=Mock(), spoilers_arm=Mock(), speed=Mock(), sim=None)
    fo._perf = SimpleNamespace(landing_flaps=1.0)
    fo._find_runway = Mock()
    fo._field_elevation = Mock(return_value=300.0)
    fo._gear_allowed = Mock(return_value=False)
    fo._set_flaps = Mock()
    fo._vapp = Mock(return_value=100.0)
    fo._distance_to_landing_threshold_nm = Mock(return_value=2.0)
    state = SimpleNamespace(altitude_ft=1000.0, altitude_agl_ft=700.0,
                            gear_down=True, flaps_index=0,
                            distance_to=lambda a, b: 2.0)
    fo._configure_final(state)
    assert all(call.args[1] != 1.0 for call in fo._set_flaps.call_args_list)
    fo._set_flaps.reset_mock()
    fo.state.sub = "final"
    fo._configure_final(state)
    assert any(call.args[1] == 1.0 for call in fo._set_flaps.call_args_list)


def test_reaching_the_landing_final_completes_the_circle():
    """Once the circle rolls out on the landing runway, the published
    offset procedure is finished: the circle flag clears and the visual
    final owns the remainder."""
    from dataclasses import replace

    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.state.circling = True
    fo.state.circle_path = [(42.0, -8.0)]
    fo.state.circle_index = 1
    fo._on_landing_final = lambda state, recipe: True
    recipe = replace(_legpath_recipe(), circling=True)
    state = SimpleNamespace()
    assert fo._circling(state, recipe) is False
    assert fo.state.circling is False
    assert fo.state.circle_done is True
    assert fo.state.circle_path == []
    assert fo.state.circle_index == 0


def test_a_completed_circle_is_not_reentered_at_the_map():
    """LECO RNAV-A live: still low near the MAP after rolling out, the
    completed circle re-entered on the next tick. The altitude preselect
    alternated between the circling MDA and the runway elevation, and the
    aeroplane porpoised violently instead of flying the final."""
    from dataclasses import replace
    from unittest.mock import patch

    from meridianatc.atc import approach_flight
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.state.circle_done = True
    fo.session = SimpleNamespace(aircraft=SimpleNamespace(type="C172"))
    fo.navdb = None
    fo._emit = Mock()
    recipe = replace(_legpath_recipe(), circling=True)
    state = SimpleNamespace(
        latitude=recipe.map_lat, longitude=recipe.map_lon,
        altitude_agl_ft=500.0, has_position=True,
        ground_speed_kt=90.0, heading_true=recipe.map_course,
        track_true=recipe.map_course,
        distance_to=lambda a, b: 0.1)
    with patch.object(approach_flight, "circle_legs",
                      return_value=[(1.0, 2.0)]):
        assert fo._circling(state, recipe) is False
    assert fo.state.circling is False
    assert fo.state.circle_done is True


def test_a_completed_circle_flies_the_runway_final_not_the_offset_procedure():
    """LECO RNAV-A: the CIFP legs end at the MAPt off runway 03. After
    circling onto runway 03, steering those legs again would drag the
    aeroplane off the final it had just joined."""
    from dataclasses import replace

    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.state.circle_done = True
    fo._fly_visual_final = Mock(return_value=True)
    fo._fly_computed = Mock()
    fo._nav1_matches = Mock(return_value=False)
    fo.session = SimpleNamespace(ifr=True)
    recipe = replace(_legpath_recipe(), circling=True)
    state = SimpleNamespace(has_position=False, altitude_agl_ft=2000.0)
    assert fo._fly_recipe(state, recipe, 100.0) is True
    fo._fly_visual_final.assert_called_once_with(state)
    fo._fly_computed.assert_not_called()


def test_a_thirty_degree_cut_inside_the_gate_is_not_an_intercept():
    """The live LECO runway-21 scan: base at 3.0 nm out and 2.8 nm
    beside the centreline was cleared straight onto the ILS. That cut
    joined well inside the slow pattern's 5 nm gate, left the Baron high
    on final, and caused the second go-around. Geometry that cannot
    reach the gate is re-sequenced instead."""
    from meridianatc.atc import vectors as vec
    from meridianatc.atc.final import Final
    from meridianatc.navdata.build import project

    final = Final("21", 43.308586, -8.3719, 211.0)
    lat, lon = project(final.lat, final.lon, (final.course + 180.0) % 360.0, 3.0)
    lat, lon = project(lat, lon, (final.course + 90.0) % 360.0, 2.8)
    leg = vec.vector(final, lat, lon, speed_kt=126.0,
                     heading_true=122.0, after="base", side=1.0)
    assert leg.leg == "downwind"
    assert leg.heading_true == (final.course + 180.0) % 360.0

    lat, lon = project(final.lat, final.lon, (final.course + 180.0) % 360.0, 7.0)
    lat, lon = project(lat, lon, (final.course + 90.0) % 360.0, 1.0)
    leg = vec.vector(final, lat, lon, speed_kt=126.0,
                     heading_true=122.0, after="base", side=1.0)
    assert leg.leg == "intercept"
    assert leg.join_nm >= vec.SLOW.gate_nm - 0.5


def test_the_height_check_counts_only_the_final_left_after_capture():
    """The no-sim Brussels scan: the intercept's total track included the
    turn onto the centreline, but the 3,000-ft "until established" level
    could not be descended there. Counting those miles let a five-mile
    final begin thousands of feet high."""
    from meridianatc.atc import vectors as vec

    leg = vec.Vector(250.0, "intercept", 7.5, 1.0, 5.0)
    assert vec.too_high(leg, 3000.0, 175.0, slow=True)

    long_enough = vec.Vector(250.0, "intercept", 11.0, 1.0, 9.0)
    assert not vec.too_high(long_enough, 3000.0, 175.0, slow=True)


def test_a_too_high_arrival_is_not_sawed_between_base_and_downwind():
    """The TBM at Salzburg was still at FL140, so each base vector was
    cancelled back into a downwind before a descent step could be issued.
    Once established outbound, the height-recovery vector stays outbound."""
    from meridianatc.atc import vectors as vec
    from meridianatc.atc.arrival import _height_recovery_vector
    from meridianatc.atc.final import Final

    final = Final("15", 47.8056297, 12.9961891, 157.0)
    session = SimpleNamespace(vector_leg="downwind", vector_side=1.0)
    proposed = vec.Vector(62.0, "base", 24.0, 1.0)
    leg = _height_recovery_vector(
        final, 48.0080, 12.5033, 332.0, session, proposed)
    assert leg.leg == "downwind"
    assert leg.heading_true == 337.0

    # Not yet outbound: the first correction still turns the aeroplane
    # onto the downwind rather than freezing the base vector.
    session.vector_leg = "base"
    leg = _height_recovery_vector(
        final, 48.0080, 12.5033, 62.0, session, proposed)
    assert leg.leg == "downwind"
    assert leg.heading_true == 337.0


def _fo_for_computed_floor(out_nm=7.0, side_nm=1.0, altitude=3150.0):
    """An FO on a straight final, with the moving parts spied."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    from meridianatc.navdata.build import project
    from meridianatc.sim.state import AircraftState
    recipe = _legpath_recipe(offset_course=34.0, runway_course=34.0)
    lat, lon = project(recipe.threshold_lat, recipe.threshold_lon,
                       recipe.final_course + 180.0, out_nm)
    if side_nm:
        lat, lon = project(lat, lon, recipe.final_course + 90.0, side_nm)
    state = AircraftState(
        latitude=lat, longitude=lon, altitude_ft=altitude,
        indicated_altitude_ft=altitude, track_true=recipe.final_course,
        heading_true=recipe.final_course, ground_speed_kt=110.0,
        connected=True, source="test")
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.session = SimpleNamespace(assigned_altitude_ft=3000.0)
    sim = object()
    fo.sim = sim
    fo._dir = Mock()
    fo._dir.sim = sim
    fo._apply_flight_director = Mock()
    fo._recipe_vertical = Mock(return_value=-800.0)
    fo._approach_speed = Mock(return_value=90.0)
    fo._into_wind = lambda _state, heading: heading
    fo._magnetic = lambda heading, _state: heading
    fo._final_alt_bug = lambda elev: elev
    fo._flown_altitude_ft = lambda _state: altitude
    return fo, state, recipe


def test_maintain_until_established_is_not_descended_through_off_final():
    """"Maintain three thousand until established" still binds after the
    vector itself is spent: the computed final may be joined laterally,
    but it may not take the aeroplane below the platform level early."""
    fo, state, recipe = _fo_for_computed_floor(side_nm=1.0)
    assert not fo._established_on_final(state, recipe)
    fo._fly_computed(state, recipe)
    kwargs = fo._apply_flight_director.call_args.kwargs
    assert kwargs["altitude"] == 3000.0
    # 150 ft above the floor: no more than about 300 fpm down, so the
    # level is captured rather than swept through at the profile's rate.
    assert kwargs["vs_fpm"] == pytest.approx(-300.0)
    assert fo.session.assigned_altitude_ft == 3000.0


def test_the_until_established_level_is_spent_once_established():
    fo, state, recipe = _fo_for_computed_floor(side_nm=0.0, altitude=3000.0)
    assert fo._established_on_final(state, recipe)
    fo._fly_computed(state, recipe)
    kwargs = fo._apply_flight_director.call_args.kwargs
    assert kwargs["altitude"] == recipe.field_elev_ft
    assert kwargs["vs_fpm"] == -800.0
    assert fo.session.assigned_altitude_ft is None


def test_the_until_established_level_is_reached_when_the_path_waits():
    """KBOS live: far outside the glideslope intercept the computed final
    correctly asked for level flight below the three-degree path, but that
    answer overrode the unfinished descent to "maintain one thousand seven
    hundred until established". The aeroplane parked at 2,100 and earned
    repeated verify-altitude calls. A waiting path is not permission to
    stop above the assigned platform."""
    fo, state, recipe = _fo_for_computed_floor(side_nm=1.0, altitude=3150.0)
    fo._recipe_vertical = Mock(return_value=0.0)
    fo._fly_computed(state, recipe)
    kwargs = fo._apply_flight_director.call_args.kwargs
    assert kwargs["altitude"] == 3000.0
    assert kwargs["vs_fpm"] == pytest.approx(-300.0)
    assert fo.session.assigned_altitude_ft == 3000.0


def test_the_recipe_cache_follows_the_controller_selected_procedure():
    """The KBOS approach was first resolved as VISUAL in visual weather;
    the later clearance was for the ILS on the same runway. A cache key
    without the controller's choice kept flying the visual recipe, so the
    ILS was never tuned or followed."""
    from meridianatc.atc.autonomous import AutonomousFlight

    fo = AutonomousFlight.__new__(AutonomousFlight)
    visual = SimpleNamespace(
        approach=SimpleNamespace(name="VISUAL", kind="VISUAL", runway="04R"),
        circle_to="", line="")
    ils = SimpleNamespace(
        approach=SimpleNamespace(name="ILS", kind="ILS", runway="04R"),
        circle_to="", line="ILS")
    fo.session = SimpleNamespace(
        destination=SimpleNamespace(ident="KBOS"), arrival_runway="04R",
        requested_approach="", approach_choice=visual)
    first = fo._recipe_key(SimpleNamespace())
    fo.session.approach_choice = ils
    assert fo._recipe_key(SimpleNamespace()) != first


def test_procedure_path_progress_never_jumps_back_to_a_parallel_feeder():
    """LEST live: established on the ILS final, nearest-segment steering
    jumped back beside a parallel/feeder leg five miles out and swung the
    heading bug from the inbound course toward the northwest. A procedure
    may sequence forward, never backward within the same approach."""
    from meridianatc.atc import approach_flight
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    a = (43.0000, -8.0000)
    b = (43.0100, -8.0000)
    c = (43.0000, -7.9990)
    d = (43.0100, -7.9990)
    recipe = approach_flight.ApproachRecipe(
        ident="LEST", name="ILS Z", family="ils", approach_runway="17",
        landing_runway="17", line="ILS", minima_ft=200.0,
        final_course=0.0, threshold_lat=d[0], threshold_lon=d[1],
        field_elev_ft=1208.0, faf_lat=a[0], faf_lon=a[1],
        faf_alt_ft=3100.0, missed_alt_ft=4000.0,
        leg_path=((*a, 3100.0, 0.0), (*b, 3100.0, 0.0),
                  (*c, 2500.0, 0.0), (*d, 1258.0, 0.0)),
        map_lat=d[0], map_lon=d[1], map_course=0.0)
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    state = SimpleNamespace(latitude=43.005, longitude=-7.99895)
    first = fo._procedure_steer(state, recipe, lookahead_m=500.0)
    assert first["nearest"] >= 2
    state.longitude = -8.00005       # now geometrically closer to segment 0
    second = fo._procedure_steer(state, recipe, lookahead_m=500.0)
    assert second["nearest"] >= 2


def _complex_recipe(name, threshold, course, elev, faf_alt, vpa_alt,
                    angle, offset=False):
    """A two-fix published final with the charted VPA carried forward."""
    from meridianatc.atc import approach_flight
    from meridianatc.navdata.build import project
    t_lat, t_lon = threshold
    back = (course + 180.0) % 360.0
    faf_lat, faf_lon = project(t_lat, t_lon, back, 5.0)
    return approach_flight.ApproachRecipe(
        ident="TEST", name=name, family="rnav", approach_runway="27",
        landing_runway="27", line="LNAV/VNAV", minima_ft=400.0,
        circle_minima_ft=0.0, final_course=course,
        threshold_lat=t_lat, threshold_lon=t_lon, field_elev_ft=elev,
        faf_lat=faf_lat, faf_lon=faf_lon, faf_alt_ft=faf_alt,
        missed_alt_ft=5000.0,
        leg_path=((faf_lat, faf_lon, faf_alt, 0.0),
                  (t_lat, t_lon, vpa_alt, 0.0)),
        map_lat=t_lat, map_lon=t_lon, map_course=course,
        glide_angle_deg=angle, vpa_lat=t_lat, vpa_lon=t_lon,
        vpa_alt_ft=vpa_alt, offset_final=offset)


def _vertical_recipe_fo():
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.config = SimpleNamespace(
        immersion=SimpleNamespace(autonomous_pid=False))
    return fo


@pytest.mark.parametrize("angle,expected", [(5.5, 1350.0), (4.49, 1100.0)])
def test_london_city_steep_vertical_paths_are_not_capped_at_three_degrees(
        angle, expected):
    """London City is not a three-degree runway: the published steep
    ILS/RNP path needs well over a thousand feet a minute at jet speed.
    The computed fallback must use the procedure's own angle rather than
    the hard-coded/capped three-degree path."""
    recipe = _complex_recipe(
        "EGLC steep", (51.504894, 0.066026), 273.0, 19.0,
        2500.0, 69.0, angle)
    from meridianatc.navdata.build import project
    lat, lon = project(recipe.threshold_lat, recipe.threshold_lon,
                       (recipe.final_course + 180.0) % 360.0, 3.0)
    desired = 69.0 + 3.0 * 6076.12 * __import__("math").tan(
        __import__("math").radians(angle))
    state = SimpleNamespace(latitude=lat, longitude=lon,
                            altitude_ft=desired, ground_speed_kt=140.0)
    vs = _vertical_recipe_fo()._recipe_vertical(state, recipe)
    assert vs == pytest.approx(-expected, rel=0.08)


def test_paros_three_and_a_half_degree_final_is_flown_at_its_own_rate():
    """VQPR's RNP cloud-break final is steeper than three degrees; at a
    140-kt ground speed the charted 3.5-degree path is about 870 fpm,
    not the generic 743 fpm."""
    recipe = _complex_recipe(
        "VQPR RNP AR", (27.412162, 89.41906), 151.0, 7361.0,
        10500.0, 7411.0, 3.5)
    from meridianatc.navdata.build import project
    lat, lon = project(recipe.threshold_lat, recipe.threshold_lon,
                       (recipe.final_course + 180.0) % 360.0, 4.0)
    desired = 7411.0 + 4.0 * 6076.12 * __import__("math").tan(
        __import__("math").radians(3.5))
    state = SimpleNamespace(latitude=lat, longitude=lon,
                            altitude_ft=desired, ground_speed_kt=140.0)
    vs = _vertical_recipe_fo()._recipe_vertical(state, recipe)
    assert vs == pytest.approx(-870.0, rel=0.08)


def test_a_transition_handoff_does_not_duplicate_the_finals_first_fix():
    """A feeder route ends by flying into the final's initial fix; it is
    not a second zero-length leg. LECO's RNAV-A otherwise builds CO05W
    twice, shifting the profile and pursuit indices onto nothing."""
    from meridianatc.atc import approach_flight
    from meridianatc.atc.approaches import Approach
    from meridianatc.atc.procedure_legs import ProcedureLeg, ProcedureTransition
    from meridianatc.navdata.db import Runway

    def leg(index, ident, lat, lon, alt):
        return ProcedureLeg(index=index, path="TF" if index else "IF",
                            fix_ident=ident, lat=lat, lon=lon,
                            alt_desc=1, alt1_ft=alt)
    transition = ProcedureTransition(name="IDOTU", legs=(
        leg(0, "IDOTU", 43.33408, -8.67406, 5000.0),
        leg(1, "CO05W", 43.29858, -8.54594, 2500.0)))
    final = (
        leg(0, "CO05W", 43.29858, -8.54594, 2500.0),
        leg(1, "CO03W", 43.28672, -8.50328, 2500.0),
        leg(2, "CO401", 43.26800, -8.43608, 1500.0))
    approach = Approach("RNAV", "", suffix="A", lines=frozenset({"LNAV"}),
                        legs=final, transitions=(transition,))
    choice = SimpleNamespace(approach=approach, runway="03", circle_to="03",
                             circle_side="", why="")
    session = SimpleNamespace(
        destination=SimpleNamespace(ident="LECO"), arrival_runway="03",
        approach_choice=choice, approach_key=("LECO",),
        profile=SimpleNamespace(airliner=False))
    rw = Runway("LECO", "03", "21", 7000.0, 148.0, "ASP", True, False,
                le_lat=43.2917, le_lon=-8.3858, le_heading=34.0,
                he_lat=43.3086, he_lon=-8.3719, he_heading=214.0,
                le_elev_ft=327.0)
    navdb = SimpleNamespace(runways=lambda ident: [rw])
    state = SimpleNamespace(has_position=True, latitude=43.33408,
                            longitude=-8.67406)
    recipe = approach_flight.resolve(session, None, navdb, state)
    fixes = [(round(lat, 5), round(lon, 5))
             for lat, lon, _alt, _speed in recipe.leg_path]
    assert fixes.count((43.29858, -8.54594)) == 1


def test_leco_rnp03_descends_continuously_to_the_map_on_its_offset_final():
    """LECO RNP 03's instrument final ends at CO401, eighty degrees off
    the runway. Its 2500-to-1500-ft final is a continuous VPA to the
    MAPt, not a level wait at each published-leg point."""
    from meridianatc.atc import approach_flight
    from meridianatc.navdata.build import project
    map_lat, map_lon = 43.2680, -8.4361          # CO401
    faf_lat, faf_lon = 43.2867, -8.5033          # CO03W
    course = 111.0
    recipe = approach_flight.ApproachRecipe(
        ident="LECO", name="RNP 03", family="rnav", approach_runway="03",
        landing_runway="03", line="LNAV", minima_ft=1170.0,
        circle_minima_ft=1170.0, final_course=32.0,
        threshold_lat=43.291698, threshold_lon=-8.385761,
        field_elev_ft=327.0, faf_lat=faf_lat, faf_lon=faf_lon,
        faf_alt_ft=2500.0, missed_alt_ft=5000.0,
        leg_path=((faf_lat, faf_lon, 2500.0, 0.0),
                  (map_lat, map_lon, 1500.0, 0.0)),
        map_lat=map_lat, map_lon=map_lon, map_course=course,
        glide_angle_deg=3.0, vpa_lat=map_lat, vpa_lon=map_lon,
        vpa_alt_ft=1500.0, offset_final=True)
    lat, lon = project(map_lat, map_lon, (course + 180.0) % 360.0, 1.0)
    state = SimpleNamespace(latitude=lat, longitude=lon,
                            altitude_ft=1818.0, ground_speed_kt=100.0)
    vs = _vertical_recipe_fo()._recipe_vertical(state, recipe)
    assert -620.0 < vs < -430.0


def test_radar_vectors_use_an_offset_published_final_not_the_runway_axis():
    """The live LECO scan: with simulator CIFP data available the RNAV 03
    arrival was still vectored for runway 03's extended centreline. That
    straight-in does not exist -- the published final ends at CO401 on
    about 111 degrees -- so the vectoring frame must be the procedure's
    final segment, not the runway's."""
    from meridianatc.atc.arrival import ArrivalWatch
    from meridianatc.atc.procedure_legs import ProcedureLeg
    legs = []
    rows = (
        ("IDOTU", 43.00075, -8.67406, 5000.0),
        ("CO05W", 43.29858, -8.54594, 2500.0),
        ("CO03W", 43.28672, -8.50328, 2500.0),
        ("CO401", 43.26800, -8.43608, 1500.0),
    )
    for index, (ident, lat, lon, alt) in enumerate(rows):
        legs.append(ProcedureLeg(
            index=index, path="TF" if index else "IF", fix_ident=ident,
            lat=lat, lon=lon, alt_desc=1, alt1_ft=alt,
            is_faf=ident == "CO03W", is_map=ident == "CO401"))
    choice = SimpleNamespace(approach=SimpleNamespace(
        runway="03", name="RNP 03", legs=tuple(legs)))
    watch = ArrivalWatch.__new__(ArrivalWatch)
    watch.navdb = SimpleNamespace(runways=lambda ident: [])
    final = watch._vector_final(
        SimpleNamespace(ident="LECO"), "03", choice)
    assert final is not None
    assert final.lat == pytest.approx(43.268, abs=0.001)
    assert final.lon == pytest.approx(-8.43608, abs=0.001)
    assert final.course == pytest.approx(111.0, abs=1.0)

    # The live position east/southeast of the field was given heading
    # 062 toward the runway's centreline and then simply flew away level.
    # Against the charted final the same position is re-sequenced back
    # toward the procedure instead of receiving that impossible close-in
    # intercept.
    from meridianatc.atc import vectors as vec
    leg = vec.vector(final, 43.245, -8.340, speed_kt=130.0,
                     heading_true=60.0)
    assert leg.leg in {"join", "downwind", "base"}
    assert not 30.0 <= leg.heading_true <= 90.0


def test_intentions_direction_comes_from_the_clearance_not_the_gust():
    """2026-11-28 LEVX: still powered upward through FL150, the Baron
    answered "climb flight level seven zero" to a descend-to-FL070
    clearance. Intentions are the clearance's direction from the
    altimeter, never the current vertical speed's."""
    eng = _engine_for_reports()
    eng.session.assigned_heading = None
    eng.session.assigned_altitude_ft = 7000.0
    eng.state = SimpleNamespace(
        vertical_speed_fpm=500.0, indicated_altitude_ft=15000.0,
        altitude_ft=14900.0)
    text, why = eng.first_officer_call("intentions")
    assert why == ""
    assert "descend" in text.lower()
    assert "climb" not in text.lower()


def test_autothrottle_holding_climb_power_in_descent_is_distrusted():
    """2026-11-28 LECO: X-Plane reported an autothrottle in the Baron and
    it held full power through the descent because the speed was below the
    bug. The high-power shallow descent put the aeroplane miles above the
    approach path. Climb power while height is owed is proof the thing on
    the levers is not flying the descent."""
    import time as _time
    fo = _fo_descent()
    fo._at_bad_since = _time.monotonic() - 16.0
    fo._emit = Mock()
    fo._dir.autothrottle_disconnect = Mock()
    state = _airspeed_state(
        autothrottle=True, indicated_airspeed_kt=100.0,
        throttle_pct=100.0, altitude_ft=15000.0,
        indicated_altitude_ft=15000.0)

    fo._manage_throttle(state, 140.0)

    fo._dir.autothrottle_disconnect.assert_called_once()
    assert fo._at_distrusted


def test_afis_only_destination_needs_no_landing_clearance():
    """The live SR22 final at Grabenstätt was still on Salzburg Approach,
    but EDJG has only information stations: nobody there can issue the
    landing clearance the flare was waiting for."""
    from meridianatc.atc.autonomous import AutonomousFlight
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.session = SimpleNamespace(
        destination=SimpleNamespace(ident="EDJG"), cleared_landing=False)
    info = SimpleNamespace(position="INFO")
    fo.navdb = SimpleNamespace(stations=lambda ident: [info])
    fo.brain = SimpleNamespace(issues_clearances=lambda station: True)
    assert not fo._landing_clearance_needed()


def test_tower_destination_still_needs_landing_clearance():
    from meridianatc.atc.autonomous import AutonomousFlight
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.session = SimpleNamespace(
        destination=SimpleNamespace(ident="LOWS"), cleared_landing=False)
    tower = SimpleNamespace(position="TWR")
    fo.navdb = SimpleNamespace(stations=lambda ident: [tower])
    fo.brain = SimpleNamespace(issues_clearances=lambda station: True)
    assert fo._landing_clearance_needed()


@pytest.fixture
def _no_final_data(monkeypatch):
    import meridianatc.atc.final as fin
    monkeypatch.setattr(fin, "final_for", lambda navdb, ident, rwy: None)
    yield


class _ReState:
    def __init__(self, vs, agl, dist, altitude_ft=0.0):
        self.vertical_speed_fpm = vs
        self.altitude_agl_ft = agl
        self.altitude_ft = altitude_ft
        self._dist = dist
        self.has_position = True


class _ReSession:
    def __init__(self):
        self.going_around = True
        self.arrival_runway = "03"


class _ReAirport:
    ident = "LECO"


class _ReRadar(RadarArrivalMixin):
    LANDING_CLEARANCE_NM = 5.0

    def __init__(self):
        self.navdb = None

    def _distance_to(self, state, airport):
        return state._dist


def test_re_established_visual_level_circle_reclears(_no_final_data):
    """A circling or visual-pattern re-entry is level flight until short
    final: the descending-in-cone test never answers for it, and without
    the visual path the tower never re-cleared -- every second approach
    died below minimums without a clearance."""
    radar = _ReRadar()
    session = _ReSession()
    assert radar.re_established(session, _ReAirport(),
                                _ReState(vs=0, agl=800, dist=3.0)) is True
    assert session.going_around is False


def test_re_established_missed_climbout_stays_blocked(_no_final_data):
    radar = _ReRadar()
    session = _ReSession()
    assert radar.re_established(session, _ReAirport(),
                                _ReState(vs=800, agl=600, dist=2.0)) is False
    assert session.going_around is True


def test_a_fresh_go_around_order_is_not_erased_by_the_final_it_interrupts(
        _no_final_data):
    """The first tick after the order is still descending in the cone: that
    is the order not yet executed, not a new final to re-clear."""
    radar = _ReRadar()
    session = _ReSession()
    session.going_around_revision = 1
    first = _ReState(vs=-600, agl=35, dist=1.0, altitude_ft=535.0)
    assert radar.re_established(session, _ReAirport(), first) is False
    assert session.going_around is True
    climbing = _ReState(vs=700, agl=180, dist=1.5, altitude_ft=680.0)
    assert radar.re_established(session, _ReAirport(), climbing) is False
    assert session.going_around is True
    assert session.going_around_climbed is True
    returning = _ReState(vs=-500, agl=700, dist=3.0, altitude_ft=1200.0)
    assert radar.re_established(session, _ReAirport(), returning) is True
    assert session.going_around is False


def test_re_established_high_or_far_stays_blocked(_no_final_data):
    radar = _ReRadar()
    for vs, agl, dist in ((0, 3000, 3.0), (0, 800, 8.0), (-600, 900, 9.0)):
        session = _ReSession()
        assert radar.re_established(session, _ReAirport(),
                                    _ReState(vs=vs, agl=agl, dist=dist)) is False


def test_missed_revectoring_waits_for_the_climb_and_safe_level():
    """FAA JO 7110.65 4-8-9 permits vectors after the missed is commenced at
    or above the safe altitude. The first seconds low beside the runway are
    still the missed approach, not a new final to re-clear."""
    radar = _ReRadar()
    session = _ReSession()
    session.going_around_revision = 1
    session.assigned_altitude_ft = 3000.0

    low = _ReState(vs=-800, agl=900, dist=4.0, altitude_ft=900.0)
    assert radar.missed_approach_unresolved(session, _ReAirport(), low)
    climbing = _ReState(vs=700, agl=1200, dist=4.2, altitude_ft=1200.0)
    assert radar.missed_approach_unresolved(session, _ReAirport(), climbing)
    near_level = _ReState(vs=500, agl=2800, dist=5.0, altitude_ft=2800.0)
    assert not radar.missed_approach_unresolved(
        session, _ReAirport(), near_level)
    assert session.going_around_missed_reached is True
    # Once the safe level has been reached, the later descent onto the next
    # intercept must not make the unfinished-missed gate true again.
    descending = _ReState(vs=-500, agl=1800, dist=6.0, altitude_ft=1800.0)
    assert not radar.missed_approach_unresolved(
        session, _ReAirport(), descending)


def test_a_second_pilot_report_does_not_restart_the_same_missed_episode():
    """The same missed approach may be reported on the old and new frequency.
    Only a fresh controller order renumbers/resets it; the second pilot report
    is coordination of the episode already underway."""
    from meridianatc.atc.controller.radar_arrival import RadarArrivalMixin
    from meridianatc.atc.phraseology import Aircraft, Phraseology
    from meridianatc.atc.session import FlightSession
    from meridianatc.atc.speech import parse_callsign
    from meridianatc.navdata.db import Station

    brain = RadarArrivalMixin()
    brain.realism = SimpleNamespace(go_around_vectors=True)
    brain.go_around_altitude = lambda airport, runway="", name="": 3000.0
    brain.altitude_source = lambda *a, **k: "test"
    brain._transition_altitude = lambda airport: 5000
    brain.approach_data = {}
    session = FlightSession(Aircraft(parse_callsign("N1MG")))
    session.ifr = True
    session.arrival_runway = "04R"
    airport = SimpleNamespace(ident="KBOS")
    p = Phraseology()
    app = Station("KBOS", "APP", 118.25, "Boston")
    twr = Station("KBOS", "TWR", 128.8, "Boston")

    first = brain.go_around(session, app, None, p, airport)
    assert first is not None
    assert session.going_around_revision == 1
    assert session.going_around_ordered_revision == 0
    session.going_around_climbed = True

    second = brain.go_around(session, twr, None, p, airport)
    assert second is not None
    assert session.going_around_revision == 1
    assert session.going_around_ordered_revision == 0
    assert session.going_around_climbed is True

    brain.go_around(session, twr, None, p, airport, ordered=True)
    assert session.going_around_revision == 2
    assert session.going_around_ordered_revision == 2
    assert session.going_around_climbed is False


def test_radar_does_not_visual_reclear_a_missed_still_low():
    """KBOS live: six seconds after the first go-around, still descending
    through 900 ft beside the runway, the 'visual re-clearance' shortcut
    re-issued the ILS and handed the flight to the tower. That geometry is
    the departure end of the missed approach, not a new final."""
    import meridianatc.atc.arrival as arrival
    from meridianatc.atc.final import Final
    from meridianatc.atc.phraseology import Aircraft, Phraseology
    from meridianatc.atc.session import FlightSession
    from meridianatc.atc.speech import parse_callsign
    from meridianatc.navdata.db import Station

    brain = _ReRadar()
    brain.realism = SimpleNamespace(vectors=True, go_around_vectors=True)
    choice = SimpleNamespace(
        kind="ILS", runway="04R",
        approach=SimpleNamespace(runway="04R", name="ILS 04R"))
    brain.approach_choice = lambda *a: choice
    watch = arrival.ArrivalWatch.__new__(arrival.ArrivalWatch)
    watch.brain = brain
    watch._runway = lambda *a: "04R"
    watch._weather = lambda *a: None
    watch._vector_final = lambda *a: Final("04R", 42.0, -71.0, 34.0)
    watch._on_a_star_to_the_final = lambda *a: None
    watch._still_on_star = lambda *a: False
    watch._intercept = Mock(return_value="RE-CLEARED")

    session = FlightSession(Aircraft(parse_callsign("N1MG")))
    session.ifr = True
    session.going_around = True
    session.going_around_revision = 1
    session.assigned_altitude_ft = 3000.0
    session.arrival_runway = "04R"
    state = _ReState(vs=-800, agl=900, dist=4.0, altitude_ft=900.0)
    state.latitude = 42.1
    state.longitude = -71.1
    state.heading_true = 34.0
    state.ground_speed_kt = 130.0

    reply = watch._radar_vectors(
        session, Station("KBOS", "APP", 118.25, "Boston"), state,
        SimpleNamespace(ident="KBOS", elev_ft=20.0), 4.0, None,
        Phraseology())

    assert reply is None
    watch._intercept.assert_not_called()


def test_a_too_high_arrival_is_descended_before_the_next_vector(monkeypatch):
    """The Salzburg TBM failure was circular: too high triggered a recovery
    vector, the recovery changed the leg before the same-leg step-down gate
    could run, and no descent was ever issued. Height recovery must first
    descend on the heading the aircraft already has."""
    import meridianatc.atc.arrival as arrival
    from meridianatc.atc import vectors as vec
    from meridianatc.atc.final import Final
    from meridianatc.atc.phraseology import Aircraft, Phraseology
    from meridianatc.atc.session import FlightSession
    from meridianatc.atc.speech import parse_callsign
    from meridianatc.navdata.db import Station

    monkeypatch.setattr(arrival.vec, "mva_ft", lambda *a: 0.0)
    final = Final("33", 47.7820587, 13.0110893, 337.0)
    choice = SimpleNamespace(
        kind="ILS", runway="33",
        approach=SimpleNamespace(runway="33", name="ILS 33"))
    watch = arrival.ArrivalWatch.__new__(arrival.ArrivalWatch)
    watch.brain = SimpleNamespace(
        realism=SimpleNamespace(vectors=True),
        approach_choice=lambda *a: choice,
        intercept_altitude=lambda *a: 3000.0,
        descent_terms=lambda *a, **k: {})
    watch._runway = lambda *a: "33"
    watch._weather = lambda *a: None
    watch._vector_final = lambda *a: final
    watch._on_a_star_to_the_final = lambda *a: None
    watch._still_on_star = lambda *a: False

    session = FlightSession(Aircraft(parse_callsign("N45XS")))
    session.ifr = True
    session.vector_leg = "base"
    session.vector_side = -1.0
    session.assigned_altitude_ft = 14000.0
    session.assigned_heading = 62.0
    state = SimpleNamespace(
        latitude=47.3947, longitude=12.5673, altitude_ft=14000.0,
        heading_true=156.0, ground_speed_kt=139.0)
    monkeypatch.setattr(
        arrival.vec, "vector",
        lambda *a, **k: vec.Vector(62.0, "base", 30.0, -1.0))
    monkeypatch.setattr(arrival.vec, "too_high", lambda *a, **k: True)

    reply = watch._radar_vectors(
        session, Station("LOWS", "APP", 123.7, "Salzburg"), state,
        SimpleNamespace(ident="LOWS", elev_ft=1411.0), 30.0, None,
        Phraseology())

    assert reply is not None
    assert reply.instruction.kind == "altitude"
    assert reply.instruction.values["altitude_ft"] == 5500


def test_a_close_final_reentered_far_too_high_positions_again():
    """The EBSP no-sim chain climbed away from a missed approach, turned
    back onto the centreline only a mile out still 2,200 ft above the
    field, and then crossed the threshold hundreds high on every circuit.
    Centreline geometry alone is not a final: there must be a flyable
    descent path from here."""
    fo, state = _fo_for_join(assigned=None, out_nm=1.0, course=29.0,
                             track=29.0, side_nm=0.0)
    state.altitude_ft = 310.0 + 2200.0
    state.indicated_altitude_ft = state.altitude_ft
    state.altitude_agl_ft = 2200.0
    state.distance_to = lambda lat, lon: 1.0
    fo._into_wind = lambda state, heading: heading
    fo._magnetic = lambda heading, state: heading

    assert fo._join_final(state, None) is True
    fo._hold_level.assert_called_once()


def test_a_final_already_being_flown_is_not_silently_repositioned():
    """Once final guidance owns the aeroplane, an impossible height is the
    stabilized-approach gates' go-around decision, not a silent reposition."""
    fo, state = _fo_for_join(assigned=None, out_nm=1.0, course=29.0,
                             track=29.0, side_nm=0.0)
    fo.state.sub = "final"
    state.altitude_ft = 2530.0
    state.altitude_agl_ft = 2220.0

    assert fo._join_final(state, None) is False
    fo._hold_level.assert_not_called()


def test_an_established_short_final_is_not_repositioned_after_a_prior_miss():
    """LECO live: one weather go-around earlier left ``go_arounds`` at one.
    On the next approach the aeroplane was 0.64 NM out, exactly on the ILS
    final course and two metres off the centreline, yet the missed-approach
    re-entry guard threw it back onto the positioning circuit and climbed it
    away. That guard ends when final guidance legitimately owns the retry."""
    fo, state = _fo_for_join(assigned=None, out_nm=0.64, course=210.9,
                             track=210.7, side_nm=-0.001,
                             threshold=(43.308594444, -8.371891667))
    fo.state.sub = "final"
    fo.state.go_arounds = 1

    assert fo._join_final(state, None) is False
    assert fo._rejoin_path is None
    fo._hold_level.assert_not_called()


def test_a_positive_short_final_rejoined_after_a_miss_is_not_an_overrun():
    """The overrun guard is geography as well as history: a flyable final
    inside seven tenths of a mile is still short final even when the join
    itself is happening there after a missed approach."""
    fo, state = _fo_for_join(assigned=None, out_nm=0.64, course=210.9,
                             track=210.9, side_nm=0.0,
                             threshold=(43.308594444, -8.371891667))
    fo.state.sub = "intercept"
    fo.state.go_arounds = 1
    state.altitude_ft = 543.0
    state.indicated_altitude_ft = 543.0
    state.altitude_agl_ft = 216.0

    assert fo._join_final(state, None) is False
    assert fo._rejoin_path is None


def test_the_missed_reentry_guard_still_applies_before_final_is_joined():
    """The original over-the-runway case remains positioning while the
    missed approach is still being re-entered; only the established retry
    is exempt."""
    fo, state = _fo_for_join(assigned=None, out_nm=-0.2, course=210.9,
                             track=210.9, side_nm=0.0,
                             threshold=(43.308594444, -8.371891667))
    fo.state.sub = "intercept"
    fo.state.go_arounds = 1
    state.altitude_ft = 900.0
    state.indicated_altitude_ft = 900.0
    state.altitude_agl_ft = 570.0
    fo._into_wind = lambda state, heading: heading
    fo._magnetic = lambda heading, state: heading

    assert fo._join_final(state, None) is True


def test_a_collapsed_rejoin_is_not_a_final():
    """Sequencing away every circuit point must not declare positioning
    complete for one tick and hand a still-high aeroplane over the threshold
    to final guidance. A collapsed circuit is more positioning."""
    fo, state = _fo_for_join(assigned=None, out_nm=1.0, course=29.0,
                             track=209.0, side_nm=0.0)
    state.altitude_ft = 310.0 + 2200.0
    state.indicated_altitude_ft = state.altitude_ft
    state.altitude_agl_ft = 2200.0
    state.distance_to = lambda lat, lon: 1.0
    state.ground_speed_kt = 70.0
    fo._into_wind = lambda state, heading: heading
    fo._magnetic = lambda heading, state: heading
    fo._rejoin_path = [(43.295, -8.377)]

    assert fo._join_final(state, None) is True
    assert fo._rejoin_path == []
    fo._hold_level.assert_not_called()


def test_consuming_the_final_intercept_hands_off_to_final_guidance():
    """Bitburg live: the intercept was reached, but the threshold sentinel
    behind it was still more than 120 degrees off the nose during the turn.
    Treating that as a collapsed circuit reset the rejoin at the exact
    handoff, and the aeroplane repeated circuits until the stabilization
    gate sent it around. A consumed intercept is the handoff."""
    fo, state = _fo_for_join(assigned=None, out_nm=3.0, course=29.0,
                             track=209.0, side_nm=1.0)
    state.altitude_ft = 1310.0
    state.indicated_altitude_ft = state.altitude_ft
    state.altitude_agl_ft = 1000.0
    intercept = (state.latitude, state.longitude)
    fo._rejoin_path = [intercept, (43.295, -8.377)]
    fo._rejoin_completed = False
    fo._into_wind = lambda state, heading: heading
    fo._magnetic = lambda heading, state: heading

    assert fo._join_final(state, None) is False
    assert fo._rejoin_path == []
    assert not getattr(fo, "_rejoin_completed", False)


def test_the_final_intercept_is_not_dropped_in_the_base_turn():
    """The intercept is meant to be behind the wing for part of the
    base-to-final turn. Treating that as a stale point leaves only the
    threshold, which immediately collapses back into another circuit."""
    from meridianatc.navdata.build import project
    fo, state = _fo_for_join(assigned=None, out_nm=1.0, course=29.0,
                             track=209.0, side_nm=0.0)
    state.altitude_ft = 310.0 + 1400.0
    state.indicated_altitude_ft = state.altitude_ft
    state.altitude_agl_ft = 1400.0
    state.distance_to = lambda lat, lon: 2.0
    state.ground_speed_kt = 70.0
    intercept = project(state.latitude, state.longitude, 29.0, 2.0)
    fo._rejoin_path = [intercept, (43.295, -8.377)]
    fo._into_wind = lambda state, heading: heading
    fo._magnetic = lambda heading, state: heading

    assert fo._join_final(state, None) is True
    assert len(fo._rejoin_path) == 2
    assert abs(fo._hold_level.call_args.args[2] - 29.0) < 1.0


def test_expecting_an_approach_does_not_turn_a_departure_into_the_descent():
    """The Brussels turnaround hop was still climbing away from runway 25R
    when Charleroi came inside the expect-approach radius: the advisory is
    briefing information, not evidence that the aeroplane has begun its
    descent. Marking the session DESCENT there made the FO leave its climb
    phase at six hundred feet and run the arrival configuration schedule."""
    import meridianatc.atc.arrival as arrival
    from meridianatc.atc.phraseology import Aircraft, Phraseology
    from meridianatc.atc.session import FlightSession, Phase
    from meridianatc.atc.speech import parse_callsign
    from meridianatc.navdata.db import Station

    watch = arrival.ArrivalWatch.__new__(arrival.ArrivalWatch)
    watch._runway = Mock(return_value="24")
    choice = SimpleNamespace(
        approach=SimpleNamespace(runway="24", name="ILS 24"), runway="24")
    watch.brain = SimpleNamespace(
        approach_choice=lambda *a, **k: choice,
        approach_said=lambda p, c: "ILS runway 24",
        circle_said=lambda p, c: "")
    session = FlightSession(Aircraft(parse_callsign("BEL8KA")))
    session.ifr = True
    session.phase = Phase.DEPARTURE
    station = Station("EBBR", "DEP", 126.630, "Brussels")
    destination = SimpleNamespace(ident="EBCI", spoken="Charleroi")

    reply = watch._expect_approach(
        session, station, SimpleNamespace(), destination, 27.0, None,
        Phraseology())

    assert reply is not None
    assert session.phase is Phase.DEPARTURE


def test_a_vector_step_down_marks_the_flight_in_descent():
    """A vector step-down is the descent clearance, not merely a number on
    the same frequency. The autonomous flight keys the descent phase off
    the session; without the mark it can keep the climb checklist and top
    of climb logic alive after being told to come down."""
    import meridianatc.atc.arrival as arrival
    from meridianatc.atc.phraseology import Aircraft, Phraseology
    from meridianatc.atc.session import FlightSession, Phase
    from meridianatc.atc.speech import parse_callsign
    from meridianatc.navdata.db import Station

    watch = arrival.ArrivalWatch.__new__(arrival.ArrivalWatch)
    watch.brain = SimpleNamespace(
        intercept_altitude=lambda *a: 3000.0,
        descent_terms=lambda *a, **k: {})
    session = FlightSession(Aircraft(parse_callsign("BEL8KA")))
    session.assigned_altitude_ft = 6000.0
    session.phase = Phase.ENROUTE
    station = Station("EBBR", "APP", 126.630, "Brussels")
    destination = SimpleNamespace(ident="EBCI", elev_ft=614.0)
    state = SimpleNamespace(altitude_ft=6000.0, latitude=50.7,
                            longitude=4.3)
    leg = SimpleNamespace(track_nm=20.0, heading_true=129.0)
    choice = SimpleNamespace(
        approach=SimpleNamespace(runway="24", name="ILS 24"), runway="24")

    reply = watch._vector_step(session, station, state, destination, leg,
                               choice, None, Phraseology(), 100.0)

    assert reply is not None
    assert session.phase is Phase.DESCENT


def test_committed_final_selects_landing_flap_instead_of_both_stages():
    """Inside three miles the independent six-mile and three-mile gates
    both fired: every tick wrote 0.75 and then full flap, oscillating the
    handle through the flare. The final stage is a replacement, not an
    additional command."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.state.sub = "final"
    fo._dir = SimpleNamespace(gear=Mock(), spoilers_arm=Mock(), speed=Mock(), sim=None)
    fo._perf = SimpleNamespace(landing_flaps=1.0)
    fo._find_runway = Mock()
    fo._field_elevation = Mock(return_value=300.0)
    fo._gear_allowed = Mock(return_value=False)
    fo._set_flaps = Mock()
    fo._vapp = Mock(return_value=100.0)
    fo._distance_to_landing_threshold_nm = Mock(return_value=2.0)
    state = SimpleNamespace(altitude_ft=1000.0, altitude_agl_ft=700.0,
                            gear_down=True, flaps_index=2,
                            distance_to=lambda a, b: 2.0)

    fo._configure_final(state)

    assert [call.args[1] for call in fo._set_flaps.call_args_list] == [1.0]


def test_intermediate_final_flap_never_exceeds_the_landing_stage():
    """A type whose landing configuration is partial flap must not be put
    beyond it by the generic three-quarter intermediate gate."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.state.sub = "final"
    fo._dir = SimpleNamespace(gear=Mock(), spoilers_arm=Mock(), speed=Mock(), sim=None)
    fo._perf = SimpleNamespace(landing_flaps=0.5)
    fo._find_runway = Mock()
    fo._field_elevation = Mock(return_value=300.0)
    fo._gear_allowed = Mock(return_value=False)
    fo._set_flaps = Mock()
    fo._vapp = Mock(return_value=100.0)
    fo._distance_to_landing_threshold_nm = Mock(return_value=4.0)
    state = SimpleNamespace(altitude_ft=1000.0, altitude_agl_ft=700.0,
                            gear_down=True, flaps_index=1,
                            distance_to=lambda a, b: 4.0)

    fo._configure_final(state)

    assert [call.args[1] for call in fo._set_flaps.call_args_list] == [0.5]


def _trim_fight_fo(sub: str, ap_master: bool):
    """An FO mid-flight with a mock director, for the trim-fight watch."""
    from meridianatc.atc.autonomous import AutonomousFlight, AutonomousState
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.state.sub = sub
    fo.state.ap_master = ap_master
    director = Mock()
    director.sim = None
    fo._dir = director
    fo._emit = Mock()
    return fo, director


def _trim_state(trim_pct: float, ap_on: bool):
    return SimpleNamespace(elevator_trim_pct=trim_pct, on_ground=False,
                           autopilot=ap_on)


def test_a_trim_runaway_while_hand_flying_disengages_the_autopilot():
    """The live LECO fight: a sim AP left engaged winds the stabiliser
    against the FO's hand-flown leg. The watch now switches it off
    rather than only saying so."""
    fo, director = _trim_fight_fo("initial_climb", ap_master=True)
    fo._watch_trim_fight(_trim_state(20.0, True), 100.0)
    fo._watch_trim_fight(_trim_state(36.0, True), 105.0)

    director.autopilot.assert_called_once_with(False)
    director.approach.assert_called_once_with(False)
    director.vs_hold.assert_called_once_with(False)
    director.alt_hold.assert_called_once_with(False)
    assert fo.state.ap_master is False
    keys = [call.args[2] for call in fo._emit.call_args_list]
    assert "autonomous.trim.fight_off" in keys


def test_a_trim_runaway_on_an_ap_flown_leg_only_warns():
    """A leg the sim AP is flying by the FO's own request: the winding
    is its ordinary autotrim -- a warning, not a disengage the very next
    pass would have to take back."""
    fo, director = _trim_fight_fo("final", ap_master=True)
    fo._watch_trim_fight(_trim_state(20.0, True), 100.0)
    fo._watch_trim_fight(_trim_state(36.0, True), 105.0)

    director.autopilot.assert_not_called()
    assert fo.state.ap_master is True
    keys = [call.args[2] for call in fo._emit.call_args_list]
    assert "autonomous.trim.fight" in keys


def test_a_trim_runaway_with_no_ap_to_switch_still_warns():
    """Hand-flying with the AP already off: the winding belongs to an
    autotrim system the watch cannot reach -- the pilot is told."""
    fo, director = _trim_fight_fo("initial_climb", ap_master=False)
    fo._watch_trim_fight(_trim_state(20.0, False), 100.0)
    fo._watch_trim_fight(_trim_state(36.0, False), 105.0)

    director.autopilot.assert_not_called()
    keys = [call.args[2] for call in fo._emit.call_args_list]
    assert "autonomous.trim.fight" in keys


def _landing_swap_fo(cleared: str, locked: str, sub: str = "flare"):
    """An FO in the landing phase, locked on ``locked`` while the
    session's clearance reads ``cleared``."""
    from meridianatc.atc.autonomous import (
        AutonomousFlight, AutonomousPhase, AutonomousState)
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.state.phase = AutonomousPhase.LANDING
    fo.state.sub = sub
    fo.state.landing_runway = locked
    fo.session = SimpleNamespace(arrival_runway=cleared)
    fo.sim = None
    director = Mock()
    director.sim = None
    fo._dir = director
    fo._refresh_speeds = lambda *_a, **_k: None
    fo._controller_go_around = lambda: False
    fo._clear_flare_sink = Mock()
    fo._start_go_around = Mock()
    return fo


def _airborne():
    return SimpleNamespace(on_ground=False, landing_light=True)


def test_a_runway_swap_below_the_flare_gate_is_a_go_around():
    """The live LECO change: cleared 03, committed to its flare, then
    the tower re-cleared 21. A swap under five hundred feet cannot be
    repositioned for -- the FO goes around on its own call rather than
    waiting to be caught on the vacated centreline."""
    fo = _landing_swap_fo("21", "03")
    fo._phase_landing(_airborne(), 10.0)
    fo._start_go_around.assert_called_once()
    fo._clear_flare_sink.assert_called_once()


def test_a_runway_swap_once_down_is_the_rollout():
    """The same re-clearance after touchdown is just the rollout: the
    clearance moved, but the landing it was judging is already done."""
    fo = _landing_swap_fo("21", "03", sub="vacate")
    fo._phase_landing(
        SimpleNamespace(on_ground=True, landing_light=True), 10.0)
    fo._start_go_around.assert_not_called()


def test_an_unchanged_clearance_lands():
    """Locked and cleared on the same end: nothing to answer."""
    fo = _landing_swap_fo("03", "03", sub="vacate")
    fo._phase_landing(_airborne(), 10.0)
    fo._start_go_around.assert_not_called()


def test_the_lock_is_the_clearance_at_the_handover():
    """``_transition`` snapshots what the session held when the flare
    was handed the aeroplane -- the before a later swap is measured
    against, not whichever end the approach first planned."""
    from meridianatc.atc.autonomous import (
        AutonomousFlight, AutonomousPhase, AutonomousState)
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.session = SimpleNamespace(arrival_runway="36L")
    fo.on_event = Mock()
    fo._transition(AutonomousPhase.LANDING)
    assert fo.state.landing_runway == "36L"


def test_a_late_first_clearance_locks_then_compares():
    """No runway at handover (the clearance was still coming): the
    first pass takes what the session then says as the lock rather
    than going around on the difference."""
    fo = _landing_swap_fo("21", "", sub="vacate")
    fo._phase_landing(_airborne(), 10.0)
    fo._start_go_around.assert_not_called()
    assert fo.state.landing_runway == "21"
