"""The runway-crossing clearance: asked for, granted, refused and done.

Every runway a real taxi route meets is a clearance of its own. These cover
the lifecycle -- the pilot asking, ground granting or holding, the watch
spending the grant once the runway is behind, and the entry nobody cleared.
"""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc.autonomous.taxi import TaxiMixin
from meridianatc.atc.intents import Intent, IntentParser
from meridianatc.atc.phraseology import Aircraft, Phraseology
from meridianatc.atc.session import FlightSession
from meridianatc.atc.speech import parse_callsign
from meridianatc.navdata.db import Station
from meridianatc.sim.state import AircraftState


def _layout():
    """A flat plane where longitude is x and latitude is z, metres each."""
    return SimpleNamespace(
        to_xy=lambda lat, lon: (lon * 1000.0, lat * 1000.0),
        to_latlon=lambda x, z: (z / 1000.0, x / 1000.0),
    )


def _navdb():
    """One field, one runway: 09/27 along x at z=50000, 20 m long."""
    navdb = Mock()
    navdb.airport.return_value = SimpleNamespace(ident="TEST", lat=50.0,
                                                 lon=3.0)
    navdb.runways.return_value = [
        SimpleNamespace(le_lat=50.0, le_lon=3.0, he_lat=50.0, he_lon=3.02,
                        width_ft=150.0, le_ident="09", he_ident="27")]
    navdb.runway_strip.side_effect = lambda ident, runway: (
        {"09": "09/27", "27": "09/27"}.get(runway, runway))
    navdb.runway_at.side_effect = (
        lambda ident, lat, lon, heading=None:
            "09" if abs(lat - 50.0) < 0.005 and 3.0 <= lon <= 3.02 else "")
    return navdb


def _overlap_navdb():
    """KBOS's shape: 04R/22L crossed by 09/27, with published geometry."""
    from meridianatc.navdata.db import NavDB, Runway

    east_west = Runway(
        ident="TEST", le_ident="04R", he_ident="22L", length_ft=72800.0,
        width_ft=100.0, surface="ASP", lighted=True, closed=False,
        le_lat=0.0, le_lon=0.0, le_heading=40.0,
        he_lat=0.0, he_lon=0.2, he_heading=220.0)
    north_south = Runway(
        ident="TEST", le_ident="09", he_ident="27", length_ft=72800.0,
        width_ft=100.0, surface="ASP", lighted=True, closed=False,
        le_lat=0.0, le_lon=0.1, le_heading=90.0,
        he_lat=0.2, he_lon=0.1, he_heading=270.0)
    navdb = NavDB.__new__(NavDB)
    navdb.runways = lambda ident, include_closed=False: (east_west, north_south)
    navdb.airport = lambda ident: SimpleNamespace(ident="TEST", lat=0.0,
                                                  lon=0.1)
    navdb.station_for = lambda *a, **k: None
    return navdb


def _overlap_state():
    # On 09/27's centreline, inside 04R/22L's width: the ambiguous rollout
    # stop that used to read as runway 27 and hold the aeroplane.
    return AircraftState(latitude=0.00008, longitude=0.1, on_ground=True,
                         heading_true=270.0)


def _brain(navdb, layout, *, occupied=False, arrival_s=1e9, on_strip=()):
    from meridianatc.atc.controller import ControllerBrain

    brain = ControllerBrain(navdb, Phraseology())
    brain.staffed = lambda station: True
    brain.ground_layout = lambda ident: layout
    brain.traffic = Mock()
    brain.traffic.runway_occupied = (
        lambda now, ignore=None, runway="": occupied)
    brain.traffic._nearest_arrival_s = (
        lambda flight, runway="": arrival_s)
    brain.traffic.ground_occupancy = lambda lay: (list(on_strip), set())
    return brain


def _session(crossings=("09",)):
    session = FlightSession(Aircraft(parse_callsign("N123")))
    session.taxi_crossings = list(crossings)
    return session


GROUND = Station("TEST", "GND", 121.7, "Ground")

# 100 m short of the runway centreline, inside the decision distance.
HOLD = AircraftState(latitude=50.10, longitude=3.010, on_ground=True)
# Far enough out that nothing is decided yet.
AWAY = AircraftState(latitude=50.50, longitude=3.010, on_ground=True)
# On the strip itself.
ON = AircraftState(latitude=50.001, longitude=3.010, on_ground=True)
# Just off the far side of it, on the field.
OFF = AircraftState(latitude=49.90, longitude=3.010, on_ground=True)


def test_cross_runway_intent():
    parser = IntentParser()
    assert parser.parse("request cross runway").intent \
        is Intent.REQUEST_CROSS_RUNWAY
    assert parser.parse("crossing the runway").intent \
        is Intent.REQUEST_CROSS_RUNWAY
    assert parser.parse("request permission to cross").intent \
        is Intent.REQUEST_CROSS_RUNWAY


@pytest.mark.parametrize("language,text", [
    ("es", "solicito cruzar la pista"),
    ("de", "erbitte Bahnquerung"),
    ("it", "chiedo di attraversare la pista"),
    ("pt", "peco para atravessar a pista"),
])
def test_cross_runway_intent_local(language, text):
    assert IntentParser().parse(text, language=language).intent \
        is Intent.REQUEST_CROSS_RUNWAY


def test_cross_runway_intent_fr():
    parsed = IntentParser().parse("demande a traverser la piste",
                                  language="fr")
    assert parsed.intent is Intent.REQUEST_CROSS_RUNWAY


def test_crossing_session_state():
    session = _session(("09", "27"))
    assert session.pending_crossing() == "09"
    session.grant_crossing("09")
    assert session.crossing_granted == "09"
    assert session.cleared_runway == "09"
    crossed = session.spend_crossing()
    assert crossed == "09"
    assert session.crossing_granted == ""
    assert session.cleared_runway == ""
    assert session.pending_crossing() == "27"
    # The next runway is what the pilot now has to hold short of.
    assert session.hold_short_of == "27"
    session.spend_crossing()
    assert session.pending_crossing() == ""
    assert session.hold_short_of == ""


def test_crossing_clearance_grants_when_clear():
    navdb, layout = _navdb(), _layout()
    brain = _brain(navdb, layout)
    session = _session()
    p = brain.for_station(GROUND)
    reply = brain.crossing_clearance(session, GROUND, p, HOLD)
    assert reply is not None
    assert "cross" in reply.text.lower()
    assert "vacat" in reply.text.lower()
    assert session.crossing_granted == "09"
    assert session.cleared_runway == "09"
    # A crossing is a runway clearance: a readback of it is owed.
    assert session.pending is not None
    assert session.pending.kind == "cross_runway"
    assert "runway" in session.pending.owed_items
    # And the grant is not said again every look.
    assert brain.crossing_clearance(session, GROUND, p, HOLD) is None
    # Asked again, the clearance is the answer again.
    repeat = brain.crossing_clearance(session, GROUND, p, HOLD, asked=True)
    assert repeat is not None and "cross" in repeat.text.lower()


def test_crossing_clearance_waits_for_the_hold():
    navdb, layout = _navdb(), _layout()
    brain = _brain(navdb, layout)
    session = _session()
    p = brain.for_station(GROUND)
    assert brain.crossing_clearance(session, GROUND, p, AWAY) is None
    # Asked, it answers wherever the aircraft is.
    reply = brain.crossing_clearance(session, GROUND, p, AWAY, asked=True)
    assert reply is not None and "cross" in reply.text.lower()


def test_crossing_clearance_refuses_for_arrival_inside_window():
    navdb, layout = _navdb(), _layout()
    brain = _brain(navdb, layout, arrival_s=10.0)
    session = _session()
    session.departure_runway = "09"
    p = brain.for_station(GROUND)
    reply = brain.crossing_clearance(session, GROUND, p, HOLD)
    assert reply is not None
    assert "hold short" in reply.text.lower()
    assert session.crossing_granted == ""


def test_crossing_clearance_refuses_while_occupied():
    navdb, layout = _navdb(), _layout()
    brain = _brain(navdb, layout, occupied=True)
    session = _session()
    session.departure_runway = "09"
    reply = brain.crossing_clearance(
        session, GROUND, brain.for_station(GROUND), HOLD)
    assert "hold short" in reply.text.lower()


def test_crossing_clearance_refuses_with_somebody_on_another_runway():
    navdb, layout = _navdb(), _layout()
    # A crossing of a runway that is not in use: somebody on the strip is
    # still somebody on the strip.
    brain = _brain(navdb, layout, on_strip=[(3010.0, 50000.0, 30.0)])
    session = _session()
    session.departure_runway = "24"
    reply = brain.crossing_clearance(
        session, GROUND, brain.for_station(GROUND), HOLD)
    assert "hold short" in reply.text.lower()


def test_crossing_clearance_refuses_when_the_picture_is_unknown():
    navdb, layout = _navdb(), _layout()
    brain = _brain(navdb, layout)
    brain.traffic = None
    session = _session()
    reply = brain.crossing_clearance(
        session, GROUND, brain.for_station(GROUND), HOLD)
    assert "hold short" in reply.text.lower()


def test_crossing_watch_lifecycle():
    from meridianatc.atc.watch import CrossingWatch

    navdb, layout = _navdb(), _layout()
    brain = _brain(navdb, layout)
    watch = CrossingWatch(navdb, brain)
    session = _session()
    # Approaching the hold: granted.
    reply = watch.look(session, GROUND, HOLD, AWAY)
    assert reply is not None and "cross" in reply.text.lower()
    assert session.crossing_granted == "09"
    # On it with the clearance: nothing to say.
    session.occupying_runway = "09"
    assert watch.look(session, GROUND, ON, HOLD) is None
    # Off the far side: spent, and the limit is gone with the last crossing.
    session.occupying_runway = ""
    assert watch.look(session, GROUND, OFF, ON) is None
    assert session.pending_crossing() == ""
    assert session.cleared_runway == ""


def test_crossing_watch_spends_a_crossing_in_the_runway_end_zone():
    """EBBR's crossing of 01 meets the centreline at the runway end. Strict
    pavement geometry never marks the aeroplane on the runway there, so the
    grant was never spent and the departure hold could never be reached."""
    from meridianatc.atc.watch import CrossingWatch

    navdb, layout = _navdb(), _layout()
    brain = _brain(navdb, layout)
    watch = CrossingWatch(navdb, brain)
    session = _session()
    session.grant_crossing("09")
    # The approach side is learned before the strip, as it is in service.
    assert watch.look(session, GROUND, HOLD, AWAY) is None
    # Fifty metres beyond the paved end and twenty metres to the approach
    # side: outside runway_at's rectangle, inside the strip's end zone.
    end_on = AircraftState(latitude=50.0002, longitude=3.0207,
                           on_ground=True, heading_true=180.0)
    assert watch._runway_under("TEST", end_on) in ("09", "27")
    # Then genuinely off the far side, beyond the widened half-width.
    off_far = AircraftState(latitude=49.999, longitude=3.0207,
                            on_ground=True, heading_true=180.0)
    assert watch.look(session, GROUND, off_far, end_on) is None
    assert session.pending_crossing() == ""
    assert session.crossing_granted == ""


def test_crossing_watch_does_not_spend_a_crossing_when_the_aircraft_turns_back():
    from meridianatc.atc.watch import CrossingWatch

    navdb, layout = _navdb(), _layout()
    brain = _brain(navdb, layout, occupied=True)
    watch = CrossingWatch(navdb, brain)
    session = _session()
    # The approach side is seen before the crossing, then traffic reopens.
    assert watch.look(session, GROUND, HOLD, AWAY) is not None
    session.grant_crossing("09")
    session.occupying_runway = "09"
    assert watch.look(session, GROUND, ON, HOLD) is None
    session.occupying_runway = ""

    # Back off the hold side: the runway is still ahead, not behind.
    assert watch.look(session, GROUND, HOLD, ON) is None
    assert session.pending_crossing() == "09"
    assert session.crossing_granted == ""
    assert session.cleared_runway == ""


def test_crossing_watch_calls_an_uncleared_entry_once():
    from meridianatc.atc.watch import CrossingWatch

    navdb, layout = _navdb(), _layout()
    brain = _brain(navdb, layout)
    watch = CrossingWatch(navdb, brain)
    session = _session()
    session.occupying_runway = "09"
    reply = watch.look(session, GROUND, ON, HOLD)
    assert reply is not None and "hold position" in reply.text.lower()
    # Once, not every poll.
    assert watch.look(session, GROUND, ON, ON) is None


def test_surface_watch_prefers_the_cleared_strip_at_an_intersection():
    """KBOS 22 Dec: rollout stopped where 04R/22L crosses 09/27. The point
    is inside both rectangles, and the nearest-centreline answer read 27 --
    an uncleared strip -- while the aeroplane was still on its cleared
    arrival pavement. Occupancy has to prefer the strip in use."""
    from meridianatc.atc.watch import SurfaceWatch

    navdb = _overlap_navdb()
    p = SimpleNamespace(language="en")
    p.hold_position_incursion = Mock(return_value="incursion")
    brain = SimpleNamespace(
        issues_clearances=lambda station: True,
        rest_of_taxi=lambda *a, **k: None,
        for_station=lambda *a, **k: p)
    watch = SurfaceWatch(navdb, brain)
    session = _session(())
    session.cleared_runway = "04R"
    session.arrival_runway = "04R"
    state = _overlap_state()

    # The single-answer lookup still sees the nearer strip; that is exactly
    # the ambiguity the watch must not hand to the incursion check.
    assert navdb.runway_at("TEST", state.latitude, state.longitude,
                           state.heading_true) == "27"
    reply = watch.look(session, GROUND, state, state)

    assert reply is None
    assert session.occupying_runway == "22L"
    assert navdb.runway_strip("TEST", session.occupying_runway) == "04R/22L"
    assert not session.hold_position
    p.hold_position_incursion.assert_not_called()


def test_surface_watch_still_calls_the_nearest_uncleared_strip():
    from meridianatc.atc.watch import SurfaceWatch

    navdb = _overlap_navdb()
    p = SimpleNamespace(language="en")
    p.hold_position_incursion = Mock(return_value="incursion")
    brain = SimpleNamespace(
        issues_clearances=lambda station: True,
        rest_of_taxi=lambda *a, **k: None,
        for_station=lambda *a, **k: p)
    watch = SurfaceWatch(navdb, brain)
    session = _session(())
    state = _overlap_state()

    reply = watch.look(session, GROUND, state, state)

    assert reply is not None
    assert session.occupying_runway == "27"
    assert session.hold_position
    p.hold_position_incursion.assert_called_once()


def test_crossing_watch_uses_the_same_overlap_preference():
    from meridianatc.atc.watch import CrossingWatch

    navdb = _overlap_navdb()
    brain = SimpleNamespace(
        issues_clearances=lambda station: True,
        for_station=lambda *a, **k: SimpleNamespace(language="en"),
        crossing_clearance=Mock(return_value=None))
    watch = CrossingWatch(navdb, brain)
    session = _session(("09",))
    session.cleared_runway = "04R"
    state = _overlap_state()

    # Cleared for 04R, the intersection reads as 04R/22L -- not as an
    # uncleared entry on the pending 09/27 crossing.
    assert watch._runway_under("TEST", state, session) == "22L"
    session.occupying_runway = "22L"
    assert watch.look(session, GROUND, state, state) is None
    assert not session.hold_position

    # Once the crossing itself is granted, that strip is the preferred one.
    session.grant_crossing("09")
    assert watch._runway_under("TEST", state, session) == "27"


@pytest.mark.parametrize("language", ["en", "fr", "es", "de", "it", "pt"])
def test_report_vacated_in_every_book(language):
    from meridianatc.atc.language import phraseology_for

    assert phraseology_for(language, "TEST").report_vacated().strip()


def test_invented_taxi_never_holds_short_of_the_same_strip():
    """At a one-runway field "hold short of the reciprocal" was really the
    departure runway itself, so the FO was bound to incur on it."""
    from types import SimpleNamespace

    from meridianatc.atc.controller import ControllerBrain

    strip = SimpleNamespace()
    parallel = SimpleNamespace()
    navdb = SimpleNamespace(runway_ends=lambda ident: [
        ("03", 28.0, strip), ("21", 208.0, strip)])
    brain = SimpleNamespace(navdb=navdb)
    assert ControllerBrain._hold_short_candidate(
        brain, SimpleNamespace(ident="X"), "03") == ""

    navdb.runway_ends = lambda ident: [
        ("08R", 78.0, strip), ("26L", 258.0, strip),
        ("08L", 78.0, parallel), ("26R", 258.0, parallel)]
    assert ControllerBrain._hold_short_candidate(
        brain, SimpleNamespace(ident="X"), "08R") == "08L"


def test_first_officer_crossing_request_is_parsed_as_one():
    from meridianatc.atc.pilot import PilotSpeech

    aircraft = Aircraft(parse_callsign("N123"))
    said = PilotSpeech("en", Phraseology()).request_cross_runway(
        aircraft, "Ground", "09")
    assert IntentParser().parse(said, "en").intent \
        is Intent.REQUEST_CROSS_RUNWAY


def test_invented_hold_short_can_be_crossed_when_asked_without_a_layout():
    """No-sim has no taxiway graph. The controller still has the published
    strip, so a pilot held short on an invented route can be cleared across."""
    navdb, layout = _navdb(), _layout()
    brain = _brain(navdb, layout)
    brain.ground_layout = None
    session = _session(())
    session.hold_short_of = "09"
    reply = brain.crossing_clearance(
        session, GROUND, brain.for_station(GROUND), AWAY, asked=True)
    assert reply is not None and "cross" in reply.text.lower()
    assert session.crossing_granted == "09"


def test_departure_route_continues_past_a_crossing_to_its_own_hold():
    """A crossing runway's pavement is not the departure runway.

    The KMVY live flight reached the bars on the near side of runway 15/33
    and the planner mistook that connector for runway 24's holding point,
    so no crossing was ever named and the FO called ready for departure
    there. The route has to continue across the crossing -- with that
    crossing explicit -- to the assigned runway's own holding point.
    """
    from meridianatc.atc.ground import PATH_RUNWAY, PATH_TAXI, GroundLayout
    from meridianatc.atc.taxi import RunwayLine, plan_departure

    # Taxiway A runs north at x=100. It crosses runway 09/27 at z=500,
    # continues beyond it, then turns onto departure runway 18/36 at z=800.
    points = [(0, 0, x, z) for x, z in (
        (100, 0), (100, 400), (100, 500), (100, 600),
        (100, 780), (50, 800), (0, 800))]
    paths = []

    def add(kind, a, b):
        paths.append((kind, 0, 0, 0, a, b, 0))

    add(PATH_TAXI, 0, 1)
    add(PATH_RUNWAY, 1, 2)
    add(PATH_RUNWAY, 2, 3)
    add(PATH_TAXI, 3, 4)
    add(PATH_RUNWAY, 4, 5)
    add(PATH_RUNWAY, 5, 6)
    layout = GroundLayout("TEST", 42.0, -8.0, points, [], paths, ["A"])
    # XPlaneGround marks only the nodes inside published strips, not every
    # endpoint of a runway-labelled connector. Mirror that shape here.
    layout.runway_nodes = {("p", 2), ("p", 6)}
    lines = [
        RunwayLine(("18", "36"), (0.0, 0.0), (0.0, 1000.0), 15.0),
        RunwayLine(("09", "27"), (-200.0, 500.0), (200.0, 500.0), 15.0),
    ]

    start = layout.to_latlon(100.0, 0.0)
    plan, why = plan_departure(layout, *start, "18", lines, busy={"18"})
    assert plan is not None, why
    assert plan.crossings == ["09"]
    assert plan.hold_short == "09"
    # Before the fix the taxi ended at node 1/2, before the crossing, and
    # the crossing list was empty. It must reach the departure runway's own
    # connector past the crossing instead.
    assert ("p", 3) in plan.nodes and ("p", 4) in plan.nodes
    assert plan.nodes.index(("p", 4)) > plan.nodes.index(("p", 2))


def test_intersecting_crossing_runway_is_not_a_taxiway():
    """At intersecting runways, the crossing strip is not a taxiway.

    LEBL's apt.dat marks the pavement across runway 02/20 as runway edges,
    and one of those edges continues down 02/20 to its intersection with
    06L/24R. Priced as a graph edge it was a shortcut onto the departure
    runway, so the taxi ended on the crossing runway centreline and the
    crossing could never be vacated. The route must cross 02/20 squarely
    and hold short of the departure strip on the far side instead.
    """
    from meridianatc.atc.ground import PATH_RUNWAY, PATH_TAXI, GroundLayout
    from meridianatc.atc.taxi import RunwayLine, plan_departure

    points = [(0, 0, x, z) for x, z in (
        (100, 0), (100, 400), (100, 500), (100, 600),
        (100, 780), (50, 800), (0, 800), (0, 500), (20, 500))]
    paths = []

    def add(kind, a, b):
        paths.append((kind, 0, 0, 0, a, b, 0))

    for kind, a, b in (
            (PATH_TAXI, 0, 1), (PATH_RUNWAY, 1, 2), (PATH_RUNWAY, 2, 3),
            (PATH_TAXI, 3, 4), (PATH_RUNWAY, 4, 5), (PATH_RUNWAY, 5, 6),
            (PATH_RUNWAY, 2, 7), (PATH_RUNWAY, 7, 6),
            (PATH_TAXI, 7, 8), (PATH_TAXI, 8, 3)):
        add(kind, a, b)
    layout = GroundLayout("TEST", 42.0, -8.0, points, [], paths, ["A"])
    layout.runway_nodes = {("p", 2), ("p", 6), ("p", 7)}
    lines = [
        RunwayLine(("18", "36"), (0.0, 0.0), (0.0, 1000.0), 15.0),
        RunwayLine(("09", "27"), (-200.0, 500.0), (200.0, 500.0), 15.0),
    ]

    start = layout.to_latlon(100.0, 0.0)
    plan, why = plan_departure(layout, *start, "18", lines, busy={"18"})
    assert plan is not None, why
    assert plan.crossings == ["09"]
    assert ("p", 7) not in plan.nodes
    assert plan.nodes[-1] == ("p", 3)


def test_a_runway_fragment_that_never_reaches_the_strip_is_not_an_entry():
    """A mixed taxi/runway junction can belong to another runway's
    crossing. If following its marked link never reaches this runway, the
    junction is not a departure entry."""
    from meridianatc.atc.ground import PATH_RUNWAY, PATH_TAXI, GroundLayout

    points = [(0, 0, x, z) for x, z in (
        (100, 0), (100, 400), (100, 500), (100, 600),
        (100, 780), (50, 800), (0, 800))]
    paths = []
    for kind, a, b in (
            (PATH_TAXI, 0, 1), (PATH_RUNWAY, 1, 2), (PATH_RUNWAY, 2, 3),
            (PATH_TAXI, 3, 4), (PATH_RUNWAY, 4, 5), (PATH_RUNWAY, 5, 6)):
        paths.append((kind, 0, 0, 0, a, b, 0))
    layout = GroundLayout("TEST", 42.0, -8.0, points, [], paths, ["A"])
    layout.runway_nodes = {("p", 2), ("p", 6)}

    entries = layout.entries((0.0, 0.0), 0.0, 1000.0)
    assert entries == [(800.0, ("p", 6))]


def test_tower_answers_a_crossing_instead_of_takeoff_before_it():
    """Even if a premature ready call is made, the tower cannot turn the
    crossing runway's holding point into a takeoff clearance."""
    navdb, layout = _navdb(), _layout()
    brain = _brain(navdb, layout)
    session = _session(("09",))
    session.departure_runway = "24"
    tower = Station("TEST", "TWR", 118.1, "Tower")
    reply = brain._issue_takeoff(
        session, tower, Mock(), brain.for_station(tower), {}, HOLD)
    assert reply is not None
    assert "cross" in reply.text.lower()
    assert "takeoff" not in reply.text.lower()
    assert not session.cleared_takeoff
    assert session.crossing_granted == "09"


def _fo_crossing_harness():
    fo = TaxiMixin.__new__(TaxiMixin)
    session = _session(("09",))
    session.departure = SimpleNamespace(ident="TEST", lat=50.0, lon=3.0)
    session.crossing_index = 0
    session.crossing_granted = "09"
    fo.session = session
    fo.navdb = _navdb()
    fo.brain = SimpleNamespace(ground_layout=lambda ident: _layout())
    fo._get_current_airport = lambda: None
    calls = []
    fo._fo_say = lambda kind: calls.append(kind) or True
    return fo, calls


def test_a_taxiway_under_the_extended_centreline_is_not_the_runway():
    """The hold-off corridor is not the pavement beyond the strip's ends.

    LEMD's taxiway A12 passes within 36 m of the 36L centreline 1.3 km
    before the threshold, on plain taxiway edges. The old ``first_on``
    scan read that node as "reached the runway", so the taxi ended at the
    A11 bars 1.5 km short and the line-up leg swallowed the rest of the
    drive -- including a runway crossing -- as a six-minute wander up the
    extended centreline. "On the runway" has to sit within the strip's
    own span, the same bound ``strip_edges`` gives its box.
    """
    from meridianatc.atc.ground import PATH_RUNWAY, PATH_TAXI, GroundLayout
    from meridianatc.atc.taxi import RunwayLine, plan_departure

    # Departure runway 18/36 runs north at x=0 from the threshold at
    # (0, 0). Taxiway A dog-legs through the extended centreline at
    # (30, -800) -- inside the 45 m corridor, 800 m short of the strip --
    # then parallels north to the real connector at (0, 800).
    points = [(0, 0, x, z) for x, z in (
        (100, -1000), (30, -800), (100, -600), (100, 0), (100, 400),
        (100, 780), (50, 800), (0, 800))]
    paths = []

    def add(kind, a, b):
        paths.append((kind, 0, 0, 0, a, b, 0))

    for kind, a, b in (
            (PATH_TAXI, 0, 1), (PATH_TAXI, 1, 2), (PATH_TAXI, 2, 3),
            (PATH_TAXI, 3, 4), (PATH_TAXI, 4, 5),
            (PATH_RUNWAY, 5, 6), (PATH_RUNWAY, 6, 7)):
        add(kind, a, b)
    layout = GroundLayout("TEST", 42.0, -8.0, points, [], paths, ["A"])
    layout.runway_nodes = {("p", 6), ("p", 7)}
    lines = [RunwayLine(("18", "36"), (0.0, 0.0), (0.0, 1000.0), 15.0)]

    start = layout.to_latlon(100.0, -1000.0)
    plan, why = plan_departure(layout, *start, "18", lines, busy={"18"})
    assert plan is not None, why
    # The hold is the connector's base at (50, 800), not the corridor
    # touch at (30, -800) a runway-length before the pavement.
    assert ("p", 6) in plan.nodes
    assert ("p", 1) not in plan.nodes[plan.nodes.index(("p", 6)):]
    assert plan.nodes[-1] == ("p", 6)
    # And the line-up leg is the connector alone -- the strip entry and
    # a little past it -- not the whole second half of the taxi.
    assert len(plan.lineup) <= 4
    on_strip = [p for p in plan.lineup
                if layout.runway_frame(*layout.to_xy(*p), (0.0, 0.0),
                                       0.0)[0] >= 0.0]
    assert on_strip


def test_first_officer_reports_a_crossing_vacated_on_the_far_side():
    fo, calls = _fo_crossing_harness()
    for state in (HOLD, ON, OFF):
        fo._report_crossing_vacated(state)
    assert calls == ["vacated"]


def test_first_officer_does_not_report_a_crossing_back_on_the_near_side():
    fo, calls = _fo_crossing_harness()
    near_again = AircraftState(latitude=50.10, longitude=3.010,
                               on_ground=True)
    for state in (HOLD, ON, near_again):
        fo._report_crossing_vacated(state)
    assert calls == []
