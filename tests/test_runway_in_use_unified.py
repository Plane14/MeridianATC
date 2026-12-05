"""The runway in use is one decision, made once, kept, and shared.

The KMVY autonomous-flight chaos: wind 262 at 11 becoming 280 at 15, the
scenery flows finishing their asynchronous read seconds into the flight,
and every layer of the runway logic answering a different question at a
different time. Ground taxied the aeroplane to 24, the session's runway
was silently rewritten to 15 under a taxi route already issued for 24,
the tower cleared it onto 15 while it physically stood at 24's bars, the
invented traffic had long since been sent to 6, and the ATIS said
something else again. One incursion and one deadlock later the flight
was unrecoverable.

The unification: the brain's runway-in-use picker is the single source
of truth. The plan's runway wins where the airport is working it, the
scenery flow where the airport's own apt.dat says which runway the weather
works, the wind where neither speaks -- and whichever layer answered,
the answer is kept while the passing flow still works it or the wind leaves it usable,
flipping only when neither holds. The traffic field is handed the same
answer before the user has one, and a flight already told its taxi route
is never silently moved to another strip.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from meridianatc.atc import flows as flowmod
from meridianatc.atc.controller import ControllerBrain
from meridianatc.atc.phraseology import Aircraft, Phraseology, Weather
from meridianatc.atc.session import FlightSession
from meridianatc.atc.speech import parse_callsign
from meridianatc.navdata.db import DB_PATH, NavDB

pytestmark = pytest.mark.skipif(not DB_PATH.exists(),
                                reason="nav database is not built")


def _kmvy_flows() -> list:
    """KMVY's apt.dat runway-in-use rules, abridged to what matters here.

    The directional flows pass at up to 35 kt and name their ends in rule
    order; the calm flows pass at up to 5 kt; a catch-all names 24. The
    real file's authoring is preserved where it counts: flow "NW" works
    33 then 24 for props, "SE" works 15.
    """

    def use(end: str) -> flowmod.RunwayUse:
        return flowmod.RunwayUse(
            end=end, frequency=133.75, arrivals=True, departures=True,
            types=frozenset({"props", "turboprops", "jets"}),
            course=(0.0, 359.0), departure=(0.0, 359.0))

    def flow(name: str, low: float, high: float, max_kt: float,
             ends: list[str]) -> flowmod.Flow:
        f = flowmod.Flow(name=name)
        if max_kt:
            f.wind = [(low, high, max_kt)]
        f.runways = [use(end) for end in ends]
        return f

    return [
        flow("Calm 24/15", 150.0, 330.0, 5.0, ["24", "15"]),
        flow("NE", 0.0, 89.0, 35.0, ["06"]),
        flow("SE", 90.0, 134.0, 35.0, ["15"]),
        flow("SW", 135.0, 224.0, 35.0, ["15", "24"]),
        flow("NW", 225.0, 359.0, 35.0, ["33", "24"]),
        flow("Catch All", 0.0, 0.0, 0.0, ["24"]),
    ]


def _weather(wind_dir: float, wind_kt: float, gust_kt: float = 0.0) -> Weather:
    return Weather(wind_dir=wind_dir, wind_kt=wind_kt, gust_kt=gust_kt)


def _brain(with_flows: bool = True) -> ControllerBrain:
    """A brain over the real navigation database, KMVY's flows wired in."""
    brain = ControllerBrain(NavDB(), Phraseology())
    brain.staffed = lambda station: True
    flows = _kmvy_flows()
    layout = SimpleNamespace(flows=flows, ident="KMVY")
    if with_flows:
        brain.ground_layout = lambda ident: layout if ident == "KMVY" else None
    else:
        brain.ground_layout = None
    return brain


def _kmvy(brain) -> object:
    airport = brain.navdb.airport("KMVY")
    assert airport is not None, "KMVY must be in the navigation database"
    return airport


def test_the_flows_answer_is_the_first_selection_not_the_winds():
    """Wind 262 at 11: the wind alone would put departures on 24, but the
    passing flow ("NW") works 33 first -- the airport's own configuration
    outranks the wind guess from the very first call."""
    brain = _brain()
    airport = _kmvy(brain)
    weather = _weather(262.0, 11.0)

    assert brain.departure_runway(airport, weather) == "33"
    assert brain.arrival_runway(airport, weather) == "33"


def test_the_answer_is_stable_across_positions_and_moments():
    """Tower, ground, clearance and the ATIS all ask at different times:
    the answer never moves while the weather leaves it standing."""
    brain = _brain()
    airport = _kmvy(brain)
    weather = _weather(280.0, 15.0)

    first_dep = brain.departure_runway(airport, weather)
    first_arr = brain.arrival_runway(airport, weather)
    for _ in range(10):
        assert brain.departure_runway(airport, weather) == first_dep
        assert brain.arrival_runway(airport, weather) == first_arr
    # A gusty wobble inside the same flow changes nothing either.
    wobble = _weather(295.0, 18.0, gust_kt=24.0)
    assert brain.departure_runway(airport, wobble) == first_dep


def test_a_wind_answer_survives_flows_arriving_late_when_the_flow_serves_it():
    """The layout read is asynchronous: the first clearances go out on a
    wind answer. Wind 262 at 11 gives 24; when the flows finish loading,
    the passing flow works 24 as well as 33 -- the answer must not flip
    out from under the aeroplane already taxiing there."""
    brain = _brain(with_flows=False)
    airport = _kmvy(brain)
    weather = _weather(262.0, 11.0)

    first = brain.departure_runway(airport, weather)
    assert first == "24"

    # The asynchronous read finishes: the flows are now visible.
    layout = SimpleNamespace(flows=_kmvy_flows(), ident="KMVY")
    brain.ground_layout = lambda ident: layout if ident == "KMVY" else None

    assert brain.departure_runway(airport, weather) == "24"
    assert "KMVY" not in brain.runway_changes


def test_a_real_wind_shift_flips_once_and_is_announced():
    """Wind backing round to 120 at 20: neither 33 nor 24 is inside the
    tailwind limit any more and the flow that passes works 15 -- the
    runway changes, once, the change is recorded for the tower to say,
    and the new answer is then as stable as the old one was."""
    brain = _brain()
    airport = _kmvy(brain)

    assert brain.departure_runway(airport, _weather(280.0, 15.0)) == "33"
    shifted = _weather(120.0, 20.0)
    flipped = brain.departure_runway(airport, shifted)
    assert flipped == "15"
    assert brain.runway_changes.get("KMVY") == ("33", "15")
    for _ in range(5):
        assert brain.departure_runway(airport, shifted) == "15"


def test_within_the_flows_ends_the_cached_end_is_kept():
    """A field already working 24 (the flow's second end) does not jump
    to 33 just because the flow names 33 first: any end the passing flow
    works is a runway the weather authorises."""
    brain = _brain()
    airport = _kmvy(brain)
    weather = _weather(280.0, 15.0)
    brain.runway_in_use[("KMVY", True)] = "24"

    assert brain.departure_runway(airport, weather) == "24"
    assert "KMVY" not in brain.runway_changes


def test_without_flows_the_wind_hysteresis_holds_then_lets_go():
    """No scenery flows at all (MSFS, or a field without them): the wind
    answer is kept while the tailwind stays inside 5 kt and given up
    when it does not."""
    brain = _brain(with_flows=False)
    airport = _kmvy(brain)

    first = brain.departure_runway(airport, _weather(262.0, 11.0))
    assert first == "24"
    # Veering toward 300 still leaves 24 inside the crosswind/tailwind
    # limits: no flip.
    assert brain.departure_runway(airport, _weather(300.0, 12.0)) == "24"
    assert "KMVY" not in brain.runway_changes
    # Round to 050 at 15 puts a tailwind of well over 5 kt on 24: the
    # runway is taken away and the change is recorded.
    flipped = brain.departure_runway(airport, _weather(50.0, 15.0))
    assert flipped != "24"
    assert brain.runway_changes.get("KMVY") is not None


def test_departure_and_arrival_are_tracked_independently():
    brain = _brain()
    airport = _kmvy(brain)
    weather = _weather(280.0, 15.0)
    dep = brain.departure_runway(airport, weather)
    arr = brain.arrival_runway(airport, weather)
    assert dep == "33"
    assert arr == "33"
    assert brain.runway_in_use[("KMVY", True)] == "33"
    assert brain.runway_in_use[("KMVY", False)] == "33"


def test_a_planned_runway_cannot_pick_an_end_the_flow_is_not_operating():
    """LEBL west operations are segregated: 24R arrivals, 24L departures.
    A runway-specific flight plan for the non-operated end is a planning
    assumption for ATC to amend, not authority to open that end."""
    brain = _brain()
    airport = _kmvy(brain)
    weather = _weather(280.0, 15.0)

    def use(end: str) -> flowmod.RunwayUse:
        return flowmod.RunwayUse(
            end=end, frequency=133.75, arrivals=True, departures=True,
            types=frozenset({"props", "turboprops", "jets"}),
            course=(0.0, 359.0), departure=(0.0, 359.0))

    flow = flowmod.Flow(name="Segregated")
    flow.wind = [(225.0, 359.0, 35.0)]
    flow.runways = [use("33")]
    layout = SimpleNamespace(flows=[flow], ident="KMVY")
    brain.ground_layout = lambda ident: layout if ident == "KMVY" else None
    brain.plan_runways["KMVY"] = {"departing": "24"}

    assert brain.departure_runway(airport, weather) == "33"

    brain.runway_in_use.clear()
    flow.runways.append(use("24"))
    assert brain.departure_runway(airport, weather) == "24"


# ---------------------------------------------------------------------------
# The watch no longer rewrites a runway under an issued taxi route
# ---------------------------------------------------------------------------

def _watch_fixture():
    from meridianatc.atc.session import Instruction  # noqa: F401  (import order)
    from meridianatc.atc.watch import RunwayWatch
    from meridianatc.navdata.db import Station

    brain = SimpleNamespace(
        realism=SimpleNamespace(runway_change=True),
        staffed=lambda station: True,
        arrival_runway=lambda airport, weather: "15",
        departure_runway=lambda airport, weather: "15",
        runway_changes={"TEST": ("24", "15")},
        for_station=lambda station, language: Phraseology(),
        station_name=lambda station, p: "Tower")
    airport = SimpleNamespace(ident="TEST")
    navdb = SimpleNamespace(airport=lambda ident: airport)
    weather = SimpleNamespace(qnh_hpa=1013.0, altimeter_inhg=29.92)
    from meridianatc.atc.watch import RunwayWatch  # noqa: F811
    watch = RunwayWatch(navdb, brain, weather_for=lambda ident: weather)
    station = Station("TEST", "TWR", 118.1, "Tower")
    session = FlightSession(Aircraft(parse_callsign("N123")))
    session.establish(station)
    return watch, session, station


def test_a_flight_already_taxiing_keeps_the_runway_it_was_routed_to():
    """The KMVY lie: taxi instructions issued for 24, the runway in use
    flipped to 15, and the session's runway silently rewritten under a
    route that still led to 24's bars. A flight with a taxi route is not
    moved."""
    watch, session, station = _watch_fixture()
    session.departure_runway = "24"
    session.taxi_path = [(41.39, -70.61), (41.40, -70.60)]
    state = SimpleNamespace(on_ground=True, ground_speed_kt=0.0)

    watch.look(session, station, state)

    assert session.departure_runway == "24"


def test_a_flight_not_yet_routed_is_still_moved():
    """Before the taxi instructions go out the move is free: the route
    will be written for the new runway when it is."""
    watch, session, station = _watch_fixture()
    session.departure_runway = "24"
    state = SimpleNamespace(on_ground=True, ground_speed_kt=0.0)

    watch.look(session, station, state)

    assert session.departure_runway == "15"


# ---------------------------------------------------------------------------
# The crossing does not become the departure
# ---------------------------------------------------------------------------

def test_a_crossing_clearance_does_not_rewrite_the_departure_runway():
    """The KMVY contamination, exactly: taxied to 24 with a crossing of the
    15/33 strip on the way, "cross runway 15" applied its runway to the
    session and the crew called "ready for departure runway 15" from 24's
    bars. The crossing's runway is the pavement being crossed, never the
    departure."""
    session = FlightSession(Aircraft(parse_callsign("N123")))
    session.departure_runway = "24"
    assert session.phase.outbound

    session.apply({"runway": "15"}, "cross_runway")
    assert session.departure_runway == "24"

    session.apply({"runway": "15"}, "hold_short")
    assert session.departure_runway == "24"


def test_a_configured_arrival_runway_becomes_the_plan_runway():
    """LECO RNP 03 validation needs a deterministic runway without
    fabricating simulator weather. A scenario-configured runway is validated
    against the destination and then uses the same plan-runway channel a
    loaded flight plan would."""
    from unittest.mock import Mock

    from meridianatc.engine.session_mgr import _apply_configured_arrival_runway

    runway = SimpleNamespace(le_ident="03", he_ident="21")
    owner = SimpleNamespace(
        navdb=SimpleNamespace(runways=lambda ident: (runway,)),
        brain=SimpleNamespace(plan_runways={}), emit=Mock())
    session = SimpleNamespace(arrival_runway="")
    destination = SimpleNamespace(ident="LECO")
    flight = SimpleNamespace(arrival_runway="03")

    _apply_configured_arrival_runway(owner, session, destination, flight)

    assert session.arrival_runway == "03"
    assert owner.brain.plan_runways["LECO"]["landing"] == "03"
    owner.emit.assert_not_called()


def test_an_unknown_configured_arrival_runway_is_ignored():
    from unittest.mock import Mock

    from meridianatc.engine.session_mgr import _apply_configured_arrival_runway

    runway = SimpleNamespace(le_ident="03", he_ident="21")
    owner = SimpleNamespace(
        navdb=SimpleNamespace(runways=lambda ident: (runway,)),
        brain=SimpleNamespace(plan_runways={}), emit=Mock())
    session = SimpleNamespace(arrival_runway="")
    destination = SimpleNamespace(ident="LECO")
    flight = SimpleNamespace(arrival_runway="08")

    _apply_configured_arrival_runway(owner, session, destination, flight)

    assert session.arrival_runway == ""
    assert owner.brain.plan_runways == {}
    owner.emit.assert_called_once()


@pytest.mark.parametrize(("given", "expected"), [
    ("RNAV RWY 09 Z", "RNAV Z"),
    ("RNAV-A", "RNAV A"),
    ("RNP 03", "RNAV"),
    ("RNAV 15Z", "RNAV Z"),
    ("RNAV (GPS) RWY 15 Z", "RNAV Z"),
])
def test_the_configured_approach_name_is_a_pilot_request(given, expected):
    """Scenario names are chart names; the controller's request matcher
    works in type plus suffix. RNP is the operational name for what the
    CIFP feed ordinarily codes as RNAV."""
    from meridianatc.engine.session_mgr import _approach_request
    assert _approach_request(given) == expected


def test_a_runway_assigning_instruction_still_writes_the_runway():
    session = FlightSession(Aircraft(parse_callsign("N123")))
    session.departure_runway = ""

    session.apply({"runway": "24"}, "taxi_clearance")
    assert session.departure_runway == "24"


def test_a_configured_departure_runway_and_sid_become_the_filed_plan():
    """Procedure-validation scenarios file their departure exactly as a
    flight plan would: the runway constraint and the SID share the same
    plan_runways channel the clearance logic already trusts."""
    from unittest.mock import Mock

    from meridianatc.engine.session_mgr import _apply_configured_departure

    runway = SimpleNamespace(le_ident="15", he_ident="33")
    owner = SimpleNamespace(
        navdb=SimpleNamespace(runways=lambda ident: (runway,)),
        brain=SimpleNamespace(plan_runways={}), emit=Mock())
    departure = SimpleNamespace(ident="LOWI")
    flight = SimpleNamespace(departure_runway="15", departure_sid="INNSBRUCK 1A")

    _apply_configured_departure(owner, departure, flight)

    assert owner.brain.plan_runways["LOWI"] == {
        "departing": "15", "sid": "INNSBRUCK 1A"}
    owner.emit.assert_not_called()


def test_an_unknown_configured_departure_runway_is_ignored_but_the_sid_is_kept():
    from unittest.mock import Mock

    from meridianatc.engine.session_mgr import _apply_configured_departure

    runway = SimpleNamespace(le_ident="15", he_ident="33")
    owner = SimpleNamespace(
        navdb=SimpleNamespace(runways=lambda ident: (runway,)),
        brain=SimpleNamespace(plan_runways={}), emit=Mock())
    departure = SimpleNamespace(ident="LOWI")
    flight = SimpleNamespace(departure_runway="08", departure_sid="INNSBRUCK 1A")

    _apply_configured_departure(owner, departure, flight)

    assert owner.brain.plan_runways["LOWI"] == {"sid": "INNSBRUCK 1A"}
    owner.emit.assert_called_once()
