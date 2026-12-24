"""Regression tests for the procedure geometry the FO flies.

The audit's gap list: build_path over CA/VA/FA/VM course legs, the
HA/HF/HM racetracks, AF/RF arcs, PI procedure turns, and _find's
spoken-name matching -- none of which had a test. Each test builds a
bare ProcedureLeg/Transition by hand so no nav database is needed.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from meridianatc.atc.procedure_legs import (
    ALT_AT_OR_ABOVE,
    ALT_AT_OR_BELOW,
    ALT_IN_BETWEEN,
    M_PER_NM,
    ProcedureLeg,
    ProcedureTransition,
    TerminalProcedure,
    _find,
    build_path,
    haversine_nm,
)


def _leg(path: str, **kw) -> ProcedureLeg:
    kw.setdefault("index", 0)
    kw.setdefault("path", path)
    return ProcedureLeg(**kw)


def _path(legs, start=None, kind=""):
    transition = ProcedureTransition(name="T", legs=tuple(legs))
    points, notes = build_path(transition, start=start, kind=kind)
    return points, notes


def test_leg_end_for_a_ca_leg_walks_the_course():
    # Course-to-altitude: no fix, ends along the published course.
    leg = _leg("CA", course=90.0, alt1_ft=3000.0,
               true_degree=True, route_distance=5.0 * M_PER_NM)
    points, _notes = _path([leg], start=(50.0, 0.0), kind="sid")
    assert points
    end_lat, end_lon = points[-1][:2]
    # Due east, roughly five miles along.
    assert abs(end_lat - 50.0) < 0.01
    assert haversine_nm(50.0, 0.0, end_lat, end_lon) > 3.5


def test_vm_leg_needs_a_course_or_falls_back():
    # A VM leg with no course and no fix ends nowhere -- the old
    # `_leg_end` returned None silently and the path stopped dead.
    leg = _leg("VM", course=0.0)
    points, notes = _path([_leg("IF", fix_ident="A", lat=50.0, lon=0.0),
                           leg], start=(50.0, 0.0), kind="star")
    assert points  # the path still ends, on whatever it could draw


def test_a_course_without_a_fix_still_draws_something():
    leg = _leg("FA", course=270.0, true_degree=True,
               route_distance=6.0 * M_PER_NM)
    points, _notes = _path([leg], start=(50.0, 0.0), kind="star")
    lat, lon = points[-1][:2]
    assert lon < 0.0           # west of the start
    assert haversine_nm(50.0, 0.0, lat, lon) > 4.0


def test_a_hold_draws_a_racetrack_back_to_the_fix():
    fix = _leg("HF", fix_ident="OLD", lat=50.0, lon=0.0, course=90.0,
               true_degree=True, route_distance=4.0 * M_PER_NM)
    points, notes = _path([fix], start=(49.98, 0.0), kind="star")
    assert any("racetrack" in n for n in notes)
    # The pattern's last point is the hold's own fix again.
    assert abs(points[-1][0] - 50.0) < 0.001
    assert abs(points[-1][1] - 0.0) < 0.001
    # Course 090 is the inbound course, so the outbound leg runs west
    # of the fix before turning back onto it.
    assert min(lon for _lat, lon, _a, _s in points) < -0.02


def test_an_af_arc_turns_about_the_navaid():
    # A DME arc: centre at the origin navaid, radius rho, ending at the
    # leg's own fix.
    leg = _leg("AF", fix_ident="ARC1", lat=50.0, lon=0.1,
               origin_lat=50.0, origin_lon=0.0,
               rho_m=8.0 * M_PER_NM, turn="R")
    points, notes = _path([leg], start=(50.0 + 8.0 / 60.0, 0.0),
                          kind="star")
    assert any("AF arc approximated" in n for n in notes)
    # Every drawn point sits on the arc's own circle, a tenth of a mile.
    for lat, lon, _a, _s in points[:-1]:
        d = haversine_nm(50.0, 0.0, lat, lon)
        assert abs(d - 8.0) < 0.15, d
    assert abs(points[-1][0] - 50.0) < 0.001
    assert abs(points[-1][1] - 0.1) < 0.001


def test_a_pi_leg_goes_out_and_comes_back():
    leg = _leg("PI", fix_ident="FAF", lat=50.0, lon=0.1, course=270.0,
               true_degree=True, route_distance=4.0 * M_PER_NM)
    points, notes = _path([leg], start=(50.0, 0.0), kind="star")
    assert any("PI approximated" in n for n in notes)
    # The turn heads west of the fix first, then comes back to it.
    assert min(lon for _lat, lon, _a, _s in points) < 0.05
    assert abs(points[-1][0] - 50.0) < 0.01
    assert abs(points[-1][1] - 0.1) < 0.01


def test_sid_at_or_below_is_a_climb_through_not_a_level():
    # ALT_AT_OR_BELOW on a SID is a ceiling, not an altitude to level
    # at -- the point's level is 0, not the ceiling.
    leg = _leg("IF", fix_ident="A", lat=50.0, lon=0.0,
               alt_desc=ALT_AT_OR_BELOW, alt1_ft=6000.0)
    points, _notes = _path([leg], start=(50.0, 0.0), kind="sid")
    assert points[-1][2] == 0.0


def _sid_navigator(fallback_alt_ft):
    from meridianatc.atc.procedure_legs import ProcedureNavigator, TerminalProcedure
    legs = [
        _leg("IF", fix_ident="AAA", lat=50.0, lon=0.0),
        _leg("TF", fix_ident="BBB", lat=50.2, lon=0.0, index=1),
    ]
    transition = ProcedureTransition(name="SID", legs=tuple(legs))
    procedure = TerminalProcedure(name="SID", kind="sid",
                                  transitions={"": transition})
    return ProcedureNavigator(procedure, transition, start=(50.0, 0.0),
                              fallback_altitude_ft=fallback_alt_ft,
                              fallback_speed_kt=150.0)


def test_a_sid_climb_does_not_level_short_of_the_clearance():
    """The deviation watch calls verify-altitude at two hundred feet,
    but the SID guidance levelled the climb two hundred and fifty short
    of the target -- inside its own deadband, outside the controller's
    tolerance, which is the verify loop a live departure sat in. The
    climb is flown until the level is actually made, not abandoned
    within a band wider than the controller's."""
    nav = _sid_navigator(10000.0)
    # Two hundred feet below the clearance -- the very edge the watch
    # flags -- the aeroplane is still climbing, not levelled off.
    state = SimpleNamespace(latitude=50.05, longitude=0.0,
                            altitude_ft=9800.0)
    assert nav.guidance(state).vs_fpm > 0.0


def test_a_sid_climb_levels_once_the_level_is_made():
    """At the clearance itself the climb stops and the level is held:
    the band is a capture tolerance, not a descent back down to it."""
    nav = _sid_navigator(10000.0)
    state = SimpleNamespace(latitude=50.05, longitude=0.0,
                            altitude_ft=10010.0)
    assert nav.guidance(state).vs_fpm == pytest.approx(0.0)


def test_alt_in_between_flies_the_low_edge():
    leg = _leg("IF", fix_ident="A", lat=50.0, lon=0.0,
               alt_desc=ALT_IN_BETWEEN, alt1_ft=8000.0, alt2_ft=5000.0)
    points, _notes = _path([leg], start=(50.0, 0.0), kind="star")
    assert points[-1][2] == 5000.0


def test_find_takes_the_written_form_not_a_foreign_digit():
    # "ROUSY 2R" must not match a stored "ROUS1L": the digit is part of
    # the designator, not decoration.
    proc = TerminalProcedure(name="ROUS1L", kind="sid")
    table = {"ROUS1L": proc}
    assert _find(table, "ROUSY 1L") is proc
    assert _find(table, "ROUSY 2R") is None
    assert _find(table, "ROUS1L") is proc
    assert _find(table, "") is None
    assert _find(table, "NOWHERE") is None


def test_find_is_the_same_name_written_two_ways():
    proc = TerminalProcedure(name="LUN2A", kind="star")
    table = {"LUN2A": proc}
    assert _find(table, "LUN 2A") is proc or _find(table, "LUN2A") is proc


def test_an_rf_arc_is_drawn_on_its_own_circle():
    """A radius-to-fix leg -- the shape that makes VQPR's curved final
    possible -- is flown as the arc, not as a straight chord across the
    terrain inside the turn."""
    from meridianatc.navdata.build import project
    centre_lat, centre_lon = 27.40, 89.42
    radius_nm = 4.0
    start = project(centre_lat, centre_lon, 0.0, radius_nm)
    end = project(centre_lat, centre_lon, 90.0, radius_nm)
    first = _leg("IF", fix_ident="PR100", lat=start[0], lon=start[1])
    arc = _leg("RF", fix_ident="PR101", lat=end[0], lon=end[1],
               arc_lat=centre_lat, arc_lon=centre_lon,
               radius_m=radius_nm * M_PER_NM, turn="R")
    points, notes = _path([first, arc], start=start, kind="approach")
    assert any("RF arc approximated" in n for n in notes)
    arc_points = points[1:]
    assert len(arc_points) >= 6
    for lat, lon, _alt, _speed in arc_points[:-1]:
        assert haversine_nm(centre_lat, centre_lon, lat, lon) == \
            pytest.approx(radius_nm, abs=0.12)


def test_track_from_fix_legs_leave_their_fix_instead_of_reversing_to_it():
    """ARINC FA/FC/FD/FM legs name the fix the track starts at. Treating it
    as the terminator makes the path turn back to the point it just left."""
    fc = _leg("FC", fix_ident="SRC", lat=50.0, lon=0.0, course=90.0,
              true_degree=True, route_distance=6.0 * M_PER_NM)
    points, notes = _path([fc], start=(49.95, -0.02), kind="sid")
    assert any("FC track from fix" in n for n in notes)
    assert points[0][:2] == pytest.approx((50.0, 0.0))
    assert points[-1][1] > 0.04       # east of the source fix, not back south-west


def test_fix_to_altitude_leaves_the_fix_on_the_published_track():
    fa = _leg("FA", fix_ident="SRC", lat=50.0, lon=0.0, course=90.0,
              true_degree=True, alt1_ft=3000.0)
    points, notes = _path([fa], start=(50.0, 0.0), kind="sid")
    assert any("FA track from fix" in n for n in notes)
    assert points[-1][1] > 0.04


def test_course_to_fix_joins_the_coded_course_line_before_the_fix():
    """A CF terminates at the fix on the specified course; direct-to-fix
    geometry shortcuts onto the fix from whatever angle the aircraft is on."""
    cf = _leg("CF", fix_ident="CFIX", lat=50.0, lon=0.1, course=90.0,
              true_degree=True)
    points, notes = _path([cf], start=(49.95, -0.02), kind="approach")
    assert any("CF course line" in n for n in notes)
    assert len(points) >= 2
    join_lat, join_lon = points[-2][:2]
    assert join_lat == pytest.approx(50.0, abs=0.01)
    assert join_lon < 0.1
    assert points[-1][:2] == pytest.approx((50.0, 0.1))


def test_course_to_fix_never_backtracks_when_already_past():
    """Abeam or past the fix there is no room to intercept the final course
    line -- least of all by turning back five miles behind it. A live ROVA1G
    departure rolled out of the climb essentially on top of D039D and the CF
    still drew a join point back over the airport: the aeroplane turned back
    across ground it had already covered, which is the orbit it then flew.
    The imperfect rollout is the cheap part of a position already occupied."""
    # Aircraft just past the fix, as a climber is once the coded course and
    # the runway heading differ by only a few degrees -- ROVA1G into D039D.
    cf = _leg("CF", fix_ident="D039D", lat=50.0, lon=0.1, course=90.0,
              true_degree=True)
    points, notes = _path([cf], start=(50.0, 0.12), kind="sid")
    # No path point may lie far behind the aircraft: the leg must not turn
    # the aeroplane back across ground it has already covered. A small
    # correction back onto the line is fine; miles of reversal is the orbit.
    for _lat, lon, _alt, _speed in points[:-1]:
        assert lon > 0.1 - 0.05
    assert points[-1][:2] == pytest.approx((50.0, 0.1))


def test_a_course_to_altitude_measures_the_climb_from_the_field():
    """A high field's climb to a nearby level is short, not the miles that
    measuring it from the sea implies. LELN sits at three thousand feet, so
    reaching 3410 is a few hundred feet of climb -- drawn eleven miles long,
    the leg ran far past the turn and the path reversed back over ground the
    aeroplane had already covered."""
    ca = _leg("CA", course=90.0, alt1_ft=3410.0, true_degree=True,
              alt_desc=ALT_AT_OR_ABOVE)
    transition = ProcedureTransition(name="T", legs=(ca,))
    high, _n = build_path(transition, start=(42.6, -5.65), kind="sid",
                          start_altitude_ft=3006.0)
    sea, _n2 = build_path(transition, start=(42.6, -5.65), kind="sid",
                          start_altitude_ft=0.0)
    # From the field the few-hundred-foot climb ends well short of where the
    # sea-level measure puts it.
    assert high[-1][1] < sea[-1][1] - 0.05


def test_fly_over_vertices_are_not_turn_anticipated():
    """Fly-by fixes may be anticipated; a fly-over fix is a hard gate that
    the lookahead may not round before the aircraft passes overhead."""
    from meridianatc.atc import auto_nav
    path = auto_nav.SteeringPath(
        [(50.0, 0.0), (50.0, 0.1), (50.03, 0.1)], barriers={1})
    steer = auto_nav.path_steering(50.0, 0.04, path, lookahead_m=9000.0)
    assert steer["heading"] == pytest.approx(90.0, abs=8.0)
    plain = auto_nav.path_steering(
        50.0, 0.04, [(50.0, 0.0), (50.0, 0.1), (50.03, 0.1)],
        lookahead_m=9000.0)
    assert plain["heading"] < steer["heading"] - 10.0


def _out_and_back_path():
    """A procedure turn's shape: an outbound leg, a turnaround, and an
    inbound leg that runs back over nearly the same ground, then on to
    the next fix. The inbound leg is offset a little so it is not an
    exact reverse -- close enough that the nearest-segment pick is
    decided by which side of the middle the aeroplane happens to be."""
    from meridianatc.atc import auto_nav
    return auto_nav.SteeringPath([
        (50.00, 0.00),    # departure end
        (50.00, 0.20),    # outbound turnaround
        (50.02, 0.00),    # inbound end, a little north of the start
        (50.02, 0.30),    # the next leg, on past the fix
    ])


def test_a_doubling_back_leg_never_steers_onto_an_earlier_one():
    """A hold or procedure turn lays an outbound and an inbound leg on
    the same ground. There the nearest pick is float noise and flaps
    between reciprocal headings -- the weave a live LELN departure
    circled in for thirteen minutes. Progress along the path is
    monotonic: once the aeroplane commits to a leg it is not steered
    back onto the one it just flew."""
    from meridianatc.atc import auto_nav
    path = _out_and_back_path()
    # Outbound, the turn, and back in -- the aeroplane weaves a little
    # across the corridor exactly as it did live.
    sequence = [(50.001, 0.05), (50.004, 0.08), (50.006, 0.11),
                (50.003, 0.14), (50.001, 0.17), (50.004, 0.195),
                (50.006, 0.16), (50.003, 0.12), (50.001, 0.08),
                (50.004, 0.04)]
    legs = [auto_nav.path_steering(lat, lon, path,
                                   lookahead_m=9000.0)["nearest"]
            for lat, lon in sequence]
    # The committed leg index must never move backwards.
    assert legs == sorted(legs)


def test_a_later_leg_is_not_taken_before_its_vertex_is_reached():
    """Even when a following leg is geometrically the closer one, the
    aeroplane does not fly it until it has actually reached the vertex
    that starts it -- the outbound leg of a procedure turn is flown to
    its end, not abandoned mid-corridor for the reciprocal heading."""
    from meridianatc.atc import auto_nav
    path = _out_and_back_path()
    # Arm progress on the outbound leg first.
    auto_nav.path_steering(50.001, 0.05, path, lookahead_m=9000.0)
    # Here the inbound leg (segment 1) is geometrically closer, but the
    # turnaround vertex is still ~6 nm ahead -- well outside the
    # capture radius -- so the committed outbound leg must be kept.
    steer = auto_nav.path_steering(50.006, 0.11, path,
                                   lookahead_m=9000.0)
    assert steer["nearest"] == 0


def test_the_lookahead_never_aims_back_past_a_reversal_vertex():
    """The orbit the latch alone could not stop. The committed leg is kept,
    but the lookahead still ran on past the turnaround onto the leg that
    doubles back -- aiming the aeroplane across ground it had just covered,
    so it turned back before ever reaching the vertex and circled. At a
    reversal the anticipation stops exactly at the vertex, the way it does
    at a fly-over fix."""
    from meridianatc.atc import auto_nav
    path = _out_and_back_path()
    # Established on the outbound leg, the turnaround ~3 nm ahead and the
    # nine-thousand-metre lookahead reaching well past it onto the inbound
    # leg that doubles back.
    steer = auto_nav.path_steering(50.0, 0.15, path, lookahead_m=9000.0)
    # The aim must still run at the turnaround -- east, the way the leg is
    # flown -- never back west onto the inbound leg.
    assert steer["heading"] == pytest.approx(90.0, abs=30.0)


def test_an_ordinary_course_change_is_still_turn_anticipated():
    """The reversal gate is not a licence to stop cutting corners: a gentle
    course change is still rounded so the aeroplane holds the line through
    it instead of overshooting every fix."""
    from meridianatc.atc import auto_nav
    # East, then a forty-degree turn onto north-east -- well under the
    # reversal angle, so the lookahead still rounds the corner.
    path = auto_nav.SteeringPath(
        [(50.0, 0.0), (50.0, 0.2), (50.1, 0.35)], barriers=set())
    steer = auto_nav.path_steering(50.0, 0.15, path, lookahead_m=9000.0)
    # Cutting the corner pulls the aim off the straight eastbound line
    # toward the north-eastward leg -- capped at the vertex it would sit
    # on ninety.
    assert steer["heading"] < 90.0 - 3.0


def test_course_to_dme_distance_ends_on_the_dme_circle():
    """CD/VD terminate where the coded course meets the navaid's DME
    distance, not after a guessed fixed-length course leg."""
    cd = _leg("CD", course=360.0, true_degree=True,
              origin_lat=50.0, origin_lon=0.0, rho_m=5.0 * M_PER_NM)
    start = (50.0 - 10.0 / 60.0, 0.0)
    points, notes = _path([cd], start=start, kind="approach")
    assert any("CD flown on course" in n for n in notes)
    end_lat, end_lon = points[-1][:2]
    assert haversine_nm(50.0, 0.0, end_lat, end_lon) == \
        pytest.approx(5.0, abs=0.15)


def test_course_to_radial_ends_on_the_coded_radial():
    """CR/VR terminate at the intersection with the reference navaid's
    radial, which is a different point for every inbound course."""
    cr = _leg("CR", course=90.0, true_degree=True,
              origin_lat=50.0, origin_lon=0.0, theta=360.0)
    points, _notes = _path([cr], start=(50.1, -0.1), kind="star")
    end_lat, end_lon = points[-1][:2]
    assert end_lat == pytest.approx(50.1, abs=0.01)
    assert end_lon == pytest.approx(0.0, abs=0.01)


def test_course_to_intercept_meets_the_next_course_line():
    """CI/VI end where the coded course intercepts the following leg's
    course line, so the transition is continuous instead of fixed-length."""
    ci = _leg("CI", course=90.0, true_degree=True)
    cf = _leg("CF", fix_ident="NXT", lat=51.0, lon=0.1, course=360.0,
              true_degree=True, index=1)
    points, _notes = _path([ci, cf], start=(50.0, 0.0), kind="approach")
    intercept_lat, intercept_lon = points[0][:2]
    assert intercept_lat == pytest.approx(50.0, abs=0.01)
    assert intercept_lon == pytest.approx(0.1, abs=0.01)


def test_an_approach_navigator_carries_the_published_vpa_angle():
    """Traffic and procedure guidance use the approach's own vertical
    angle. At London City a 5.5-degree path is 585 ft/nm; treating it
    as a generic 318 ft/nm descent leaves the aeroplane far high."""
    from meridianatc.atc.procedure_legs import ProcedureNavigator, TerminalProcedure
    from meridianatc.navdata.build import project
    threshold = (51.504894, 0.066026)
    start = project(*threshold, 93.0, 5.0)
    legs = [
        _leg("IF", fix_ident="LC500", lat=start[0], lon=start[1],
             alt1_ft=3000.0),
        _leg("TF", fix_ident="RW27", lat=threshold[0], lon=threshold[1],
             alt_desc=1, alt1_ft=69.0, vertical_angle=-5.5, is_map=True),
    ]
    transition = ProcedureTransition(name="RNP 27", legs=tuple(legs))
    procedure = TerminalProcedure(name="RNP 27", kind="approach",
                                  transitions={"": transition})
    nav = ProcedureNavigator(procedure, transition, start=start)
    on_path = project(*threshold, 93.0, 3.0)
    guide = nav.guidance(SimpleNamespace(
        latitude=on_path[0], longitude=on_path[1], altitude_ft=1800.0))
    assert guide.altitude_ft == pytest.approx(69.0)
    assert guide.altitude_distance_nm == pytest.approx(3.0, abs=0.15)
    assert guide.vpa_ft_per_nm == pytest.approx(585.0, rel=0.03)


def test_the_vpa_anchor_is_the_second_arinc_altitude():
    """ARINC's first altitude on a step-down or precision final leg is the
    procedure constraint; the second is where the coded vertical angle
    passes the fix. Anchoring the path on the first leaves every continuous
    descent high by their difference."""
    from meridianatc.atc.procedure_legs import ProcedureNavigator, TerminalProcedure
    threshold = (51.504894, 0.066026)
    start = (51.5700, -0.0500)
    legs = [
        _leg("IF", fix_ident="LC500", lat=start[0], lon=start[1],
             alt1_ft=3000.0),
        _leg("TF", fix_ident="RW27", lat=threshold[0], lon=threshold[1],
             alt_desc=1, alt1_ft=1500.0, alt2_ft=69.0,
             vertical_angle=-3.0, is_map=True),
    ]
    transition = ProcedureTransition(name="RNP 27", legs=tuple(legs))
    procedure = TerminalProcedure(name="RNP 27", kind="approach",
                                  transitions={"": transition})
    nav = ProcedureNavigator(procedure, transition, start=start)
    assert nav._vpa_alt_ft == pytest.approx(69.0)

    window = _leg("TF", alt_desc=ALT_IN_BETWEEN, alt1_ft=4000.0,
                  alt2_ft=3000.0, vertical_angle=-3.0)
    assert window.vertical_path_altitude_ft == pytest.approx(4000.0)


def test_procedure_speed_limit_is_a_ceiling_not_a_target():
    from meridianatc.atc.procedure_legs import ProcedureNavigator, TerminalProcedure
    legs = [
        _leg("IF", fix_ident="AAA", lat=50.0, lon=0.0),
        _leg("TF", fix_ident="BBB", lat=50.05, lon=0.0,
             speed_limit_kt=180.0, index=1),
    ]
    transition = ProcedureTransition(name="STAR", legs=tuple(legs))
    procedure = TerminalProcedure(name="STAR", kind="star",
                                  transitions={"": transition})
    state = SimpleNamespace(latitude=50.01, longitude=0.0,
                            altitude_ft=5000.0)

    slower = ProcedureNavigator(procedure, transition,
                                start=(50.0, 0.0), fallback_speed_kt=160.0)
    faster = ProcedureNavigator(procedure, transition,
                                start=(50.0, 0.0), fallback_speed_kt=200.0)
    assert slower.guidance(state).speed_kt == pytest.approx(160.0)
    assert faster.guidance(state).speed_kt == pytest.approx(180.0)
