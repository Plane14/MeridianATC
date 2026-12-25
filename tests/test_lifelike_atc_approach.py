"""Regression tests for the lifelike ATC approach/arrival/watch pass.

Covers circling clearances and readback runway pairs, non-FAA intercept
altitude readback conditions, VOR/NDB request matching against VOR/DME and
NDB/DME plates, no-visual-in-IMC and weather-aware approach choice caching,
IFR runway changes and complete short-final go-arounds, and VFR diversions on
radar.
"""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc import approaches
from meridianatc.atc.approaches import (
    Approach,
    Choice,
    FieldApproaches,
    asked_for,
)
from meridianatc.atc.arrival import CLEARED_APPROACH_KEY, ArrivalWatch
from meridianatc.atc.controller import ControllerBrain
from meridianatc.atc.controller.radar_arrival import RadarArrivalMixin
from meridianatc.atc.intents import Intent, IntentParser, ParsedIntent
from meridianatc.atc.phraseology import Aircraft, Phraseology, Weather
from meridianatc.atc.phraseology_fr import FrenchPhraseology
from meridianatc.atc.session import FlightSession, Instruction, Phase, station_key
from meridianatc.atc.speech import parse_callsign
from meridianatc.atc.watch import RunwayWatch
from meridianatc.navdata.db import Station


def _aircraft(language: str = "en"):
    aircraft = Aircraft(parse_callsign("N123AB"), type_code="C172")
    aircraft.language = language
    return aircraft


def _destination(ident: str = "TEST", spoken: str = "Test"):
    return SimpleNamespace(ident=ident, spoken=spoken, lat=40.0, lon=-74.0,
                           elev_ft=0.0)


def _intercept_watch(choice, *, runway: str = "07"):
    watch = ArrivalWatch.__new__(ArrivalWatch)
    watch.navdb = SimpleNamespace()
    watch.brain = SimpleNamespace(
        realism=SimpleNamespace(vectors=True),
        approach_data={},
        intercept_altitude=lambda *a, **k: 3000.0,
        approach_said=lambda p, c: p.approach_name(c.approach.name),
        circle_said=lambda p, c: (
            p.circle_clause(c.circle_to, c.circle_side) if c.circle_to else ""),
        transition_altitude=lambda airport: 0,
        approach_choice=lambda *a, **k: choice,
        descent_terms=lambda *a, **k: {},
        altitude_source=lambda *a, **k: "field+2500",
    )
    watch._magnetic = lambda true_heading, state: true_heading
    watch._runway = lambda *a, **k: runway
    watch._vector_final = lambda *a, **k: SimpleNamespace(
        distance=lambda state: 5.0, offset=lambda state: 0.0)
    watch._on_a_star_to_the_final = lambda *a, **k: None
    return watch


def test_vector_intercept_circling_clearance_and_readback_pair():
    """A vectored circle carries both runway numbers in the clearance and the
    readback: approach runway 25 to circle to land runway 07."""
    p = Phraseology("icao")
    aircraft = _aircraft()
    session = FlightSession(aircraft)
    session.ifr = True
    session.arrival_runway = "07"
    session.phase = Phase.APPROACH
    station = Station("TEST", "APP", 120.2, "Approach")
    choice = Choice(Approach("ILS", "25", suffix="Z"), "07",
                    circle_to="07", circle_side="north", line="ILS")
    watch = _intercept_watch(choice, runway="07")
    state = SimpleNamespace(altitude_ft=3000.0, heading_true=250.0,
                            has_position=True)
    leg = SimpleNamespace(leg="final", heading_true=250.0, track_nm=5.0)

    reply = watch._intercept(
        session, station, state, _destination(), "07", choice, leg,
        Weather(), p)
    assert reply is not None
    low = reply.text.lower()
    assert "cleared ils zulu approach runway two five" in low
    assert "circle to land runway zero seven" in low
    assert "north of the airport" in low
    assert reply.instruction.values["runway"] == "07"
    assert reply.instruction.values["approach_runway"] == "25"
    assert "approach_runway" in reply.instruction.required_items

    parsed = IntentParser(["N123AB"]).parse(reply.text)
    assert parsed.readback_items["runway"] == "07"
    assert parsed.readback_items["approach_runway"] == "25"
    assert reply.instruction.mismatches(parsed.readback_items) == []

    wrong = IntentParser(["N123AB"]).parse(
        reply.text.replace("zero seven", "zero nine"))
    assert "runway" in reply.instruction.mismatches(wrong.readback_items)


def test_star_approach_circling_clearance_readback_accepts_both_runways():
    """A clearance given along a STAR also names the approach runway and the
    circle-to landing runway, and its readback checks both."""
    p = Phraseology("icao")
    aircraft = _aircraft()
    session = FlightSession(aircraft)
    session.ifr = True
    session.arrival_runway = "07"
    session.phase = Phase.APPROACH
    station = Station("TEST", "APP", 120.2, "Approach")
    choice = Choice(Approach("ILS", "25"), "07",
                    circle_to="07", line="ILS")
    watch = _intercept_watch(choice, runway="07")
    watch.brain.realism = SimpleNamespace(vectors=False)
    destination = _destination()
    state = SimpleNamespace(altitude_ft=3000.0, heading_true=250.0,
                            has_position=True)

    reply = watch._approach_clearance(
        session, station, state, destination, 6.0, None, p)
    assert reply is not None
    low = reply.text.lower()
    assert "cleared ils runway two five approach" in low
    assert "circle to land runway zero seven" in low
    assert reply.instruction.values["runway"] == "07"
    assert reply.instruction.values["approach_runway"] == "25"
    assert "approach_runway" in reply.instruction.required_items

    parsed = IntentParser(["N123AB"]).parse(reply.text)
    assert reply.instruction.mismatches(parsed.readback_items) == []

    only_approach = IntentParser(["N123AB"]).parse(
        "cleared ILS runway two five approach, three thousand")
    assert "runway" in reply.instruction.mismatches(
        only_approach.readback_items)


def test_circling_only_procedure_clearance_does_not_invent_an_approach_runway():
    """VOR-A has no approach runway of its own: its clearance must not say
    "VOR Alpha runway 03 approach, circle to land runway 03"."""
    p = Phraseology("icao")
    aircraft = _aircraft()
    session = FlightSession(aircraft)
    session.ifr = True
    session.arrival_runway = "03"
    session.phase = Phase.APPROACH
    station = Station("TEST", "APP", 120.2, "Approach")
    choice = Choice(Approach("VOR", "", suffix="A"), "03",
                    circle_to="03", line="VOR")
    watch = _intercept_watch(choice, runway="03")
    watch.brain.realism = SimpleNamespace(vectors=False)
    destination = _destination()
    state = SimpleNamespace(altitude_ft=3000.0, heading_true=030.0,
                            has_position=True)

    reply = watch._approach_clearance(
        session, station, state, destination, 6.0, None, p)
    assert reply is not None
    low = reply.text.lower()
    assert "cleared vor alpha approach" in low
    assert "circle to land runway zero three" in low
    assert "runway zero three approach" not in low
    assert "approach_runway" not in reply.instruction.values
    assert reply.instruction.values["runway"] == "03"

    parsed = IntentParser(["N123AB"]).parse(reply.text)
    assert parsed.readback_items["runway"] == "03"
    assert reply.instruction.mismatches(parsed.readback_items) == []

    expect = p.expect_approach(aircraft, "VOR Alpha", "", "Test",
                               circle=p.circle_clause("03"))
    assert "expect the vor alpha approach at test" in expect.lower()
    assert "circle to land runway zero three" in expect.lower()
    assert "runway zero three approach" not in expect.lower()


@pytest.mark.parametrize("p,language", [
    (Phraseology("icao"), "en"),
    (FrenchPhraseology(), "fr"),
])
def test_non_faa_intercept_clearance_requires_altitude_readback(p, language):
    """Localized/ICAO intercept clearances say "maintain ... until
    established"; the altitude they say is part of the owed readback too."""
    aircraft = _aircraft(language)
    session = FlightSession(aircraft)
    session.ifr = True
    session.arrival_runway = "25"
    session.phase = Phase.APPROACH
    station = Station("TEST", "APP", 120.2, "Approach")
    choice = Choice(Approach("ILS", "25"), "25", line="ILS")
    watch = _intercept_watch(choice, runway="25")
    state = SimpleNamespace(altitude_ft=3000.0, heading_true=200.0,
                            has_position=True)
    leg = SimpleNamespace(leg="final", heading_true=250.0, track_nm=6.0)

    reply = watch._intercept(
        session, station, state, _destination(), "25", choice, leg,
        Weather(), p)
    assert reply is not None
    low = reply.text.lower()
    assert ("maintain three thousand" in low
            or "maintenez trois mille" in low)
    assert reply.instruction.values["altitude_ft"] == 3000
    assert "altitude_ft" in reply.instruction.required_items
    assert session.assigned_altitude_ft == 3000.0

    parsed = IntentParser(["N123AB"]).parse(reply.text, language)
    assert reply.instruction.mismatches(parsed.readback_items) == []


def test_requesting_vor_or_ndb_selects_the_dme_plate_not_an_unrelated_ils():
    vor_field = FieldApproaches("TEST")
    vor_field.add_procedure(Approach("ILS", "09"))
    vor_field.add_procedure(Approach("VOR/DME", "09"))
    assert "VOR" in vor_field.types("09")
    assert asked_for("request VOR approach") == "VOR"
    choice = approaches.plan(
        vor_field, "09", SimpleNamespace(visibility_sm=10, clouds=[]),
        requested="VOR", region="icao")
    assert choice.kind == "VOR/DME"
    assert choice.approach.name == "VOR/DME"

    ndb_field = FieldApproaches("TEST")
    ndb_field.add_procedure(Approach("ILS", "09"))
    ndb_field.add_procedure(Approach("NDB/DME", "09"))
    assert "NDB" in ndb_field.types("09")
    assert asked_for("request NDB approach") == "NDB"
    choice = approaches.plan(
        ndb_field, "09", SimpleNamespace(visibility_sm=10, clouds=[]),
        requested="NDB", region="icao")
    assert choice.kind == "NDB/DME"
    assert choice.approach.name == "NDB/DME"


def test_issue_approach_requesting_vor_expects_vor_dme_not_ils():
    field = FieldApproaches("TEST")
    field.add_procedure(Approach("ILS", "09"))
    field.add_procedure(Approach("VOR/DME", "09"))
    navdb = SimpleNamespace(
        has_runway=lambda ident, runway: True,
        runways=lambda ident: (),
        runway_ends=lambda ident: (),
        runway_source=lambda ident: "db",
    )
    brain = ControllerBrain(navdb, Phraseology())
    brain.staffed = lambda station: True
    brain.approach_data["TEST"] = field
    brain.realism.pilot_requests = True
    station = Station("TEST", "APP", 120.2, "Approach")
    session = FlightSession(_aircraft())
    session.ifr = True
    session.arrival_runway = "09"
    session.destination = _destination()
    parsed = ParsedIntent(Intent.REQUEST_APPROACH,
                          normalized="request vor approach")
    state = SimpleNamespace(altitude_ft=4000.0, has_position=True)

    reply = brain._issue_approach(
        session, station, Weather(), Phraseology("icao"), state, parsed)
    low = reply.text.lower()
    assert "vor dme" in low
    assert "ils" not in low
    assert session.requested_approach == "VOR"


def test_empty_and_rnp_only_fields_below_vfr_never_return_visual():
    imc = SimpleNamespace(visibility_sm=0.5, clouds=[("OVC", 300)])
    empty = FieldApproaches("TEST")
    choice = approaches.plan(empty, "09", imc, region="icao")
    assert choice.kind == approaches.UNABLE
    assert choice.kind != approaches.VISUAL

    rnp_only = FieldApproaches("TEST")
    rnp_only.add_procedure(Approach("RNP", "09"))
    choice = approaches.plan(rnp_only, "09", imc, region="icao",
                             airliner=False)
    assert choice.kind == approaches.UNABLE
    assert choice.kind != approaches.VISUAL

    asked_visual = approaches.plan(empty, "09", imc, region="icao",
                                   requested="VISUAL")
    assert asked_visual.kind != approaches.VISUAL


def test_approach_cache_invalidates_when_weather_deteriorates():
    class _ChoiceBrain(RadarArrivalMixin):
        pass

    field = FieldApproaches("KAAA")
    field.add_procedure(Approach("ILS", "09"))
    brain = _ChoiceBrain()
    brain.realism = SimpleNamespace(approach_catalogue=True)
    brain.approach_data = {"KAAA": field}
    brain.navdb = SimpleNamespace(
        runway_ends=lambda ident: (),
        runways=lambda ident: (),
        runway_source=lambda ident: "db",
    )
    airport = SimpleNamespace(ident="KAAA")
    session = FlightSession(_aircraft())
    vmc = Weather(visibility_sm=10.0, clouds=[])
    imc = Weather(visibility_sm=0.5, clouds=[("OVC", 300)])

    first = brain.approach_choice(session, airport, "09", vmc)
    assert first.kind == approaches.VISUAL
    second = brain.approach_choice(session, airport, "09", imc)
    assert second.kind == "ILS"
    assert second.kind != approaches.VISUAL


def test_approach_flight_resolve_passes_weather_and_invalidates_visual():
    from meridianatc.atc import approach_flight
    from meridianatc.atc.approaches import cache_key

    airport = SimpleNamespace(ident="KAAA")
    vmc = Weather(visibility_sm=10.0, clouds=[])
    imc = Weather(visibility_sm=0.5, clouds=[("OVC", 300)])
    session = SimpleNamespace(
        destination=airport,
        arrival_runway="09",
        requested_approach="",
        approach_choice=Choice(Approach(approaches.VISUAL, "09"), "09"),
        approach_key=cache_key("KAAA", "09", "", vmc),
        profile=SimpleNamespace(airliner=True),
    )
    brain = SimpleNamespace(
        weather_for=lambda ident: imc,
        approach_choice=Mock(return_value=Choice(
            Approach(approaches.UNABLE, "09"), "09")),
    )
    state = SimpleNamespace(has_position=False)
    result = approach_flight.resolve(session, brain, SimpleNamespace(), state)
    assert result is None
    brain.approach_choice.assert_called_once()
    assert brain.approach_choice.call_args.args[3] is imc


def _runway_watch_brain(*, missed=False):
    class _Brain(RadarArrivalMixin):
        realism = SimpleNamespace(runway_change=True, go_around_vectors=True)
        def staffed(self, station):
            return True
        def arrival_runway(self, airport, weather):
            return "21"
        def departure_runway(self, airport, weather):
            return "21"
        def for_station(self, station, language):
            return Phraseology()
        def station_name(self, station, p):
            return "Tower"

        def _transition_altitude(self, airport):
            return 0

    brain = _Brain()
    brain.navdb = SimpleNamespace(airport=lambda ident: None)
    brain.approach_data = {}
    if missed:
        field = FieldApproaches("TEST")
        field.add_procedure(Approach(
            "ILS", "03", missed_legs=(SimpleNamespace(),)))
        brain.approach_data["TEST"] = field
    brain.runway_changes = {"TEST": ("03", "21")}
    return brain


def _runway_watch_session(station, *, cleared_landing=False):
    session = FlightSession(_aircraft())
    session.establish(station)
    session.arrival_runway = "03"
    session.cleared_landing = cleared_landing
    return session


def test_ifr_approach_runway_change_updates_session_and_rearms_choice():
    airport = SimpleNamespace(ident="TEST")
    navdb = SimpleNamespace(airport=lambda ident: airport)
    weather = SimpleNamespace(qnh_hpa=1013.0, altimeter_inhg=29.92)
    brain = _runway_watch_brain()
    watch = RunwayWatch(navdb, brain, weather_for=lambda ident: weather)
    station = Station("TEST", "TWR", 118.1, "Tower")
    session = _runway_watch_session(station)
    session.ifr = True
    session.approach_choice = Choice(Approach("ILS", "03"), "03")
    session.approach_key = ("TEST", "03", "", (None, 10.0))
    session.joined_final = True
    session.vector_leg = "base"
    session.advisories.update({CLEARED_APPROACH_KEY,
                               "arrival:expect_approach"})
    session.pending = Instruction(
        "approach_clearance", station_key(station), "cleared ILS runway three",
        {"runway": "03"})
    state = SimpleNamespace(on_ground=False, altitude_agl_ft=2500.0)

    reply = watch.look(session, station, state)
    assert reply is not None
    assert "runway two one" in reply.text.lower()
    assert session.arrival_runway == "21"
    assert session.approach_choice is None
    assert session.approach_key == ()
    assert session.joined_final is False
    assert session.vector_leg == ""
    assert CLEARED_APPROACH_KEY not in session.advisories
    assert "arrival:expect_approach" not in session.advisories
    assert session.pending is None


def test_short_final_runway_change_issues_complete_go_around_with_readback():
    airport = SimpleNamespace(ident="TEST", elev_ft=0.0)
    navdb = SimpleNamespace(airport=lambda ident: airport)
    weather = SimpleNamespace(qnh_hpa=1013.0, altimeter_inhg=29.92)
    brain = _runway_watch_brain()
    watch = RunwayWatch(navdb, brain, weather_for=lambda ident: weather)
    station = Station("TEST", "TWR", 118.1, "Tower")
    session = _runway_watch_session(station, cleared_landing=True)
    state = SimpleNamespace(on_ground=False, altitude_agl_ft=250.0)

    reply = watch.look(session, station, state)
    assert reply is not None
    low = reply.text.lower()
    assert "go around" in low
    assert "runway change to runway two one" in low
    assert "runway heading" in low
    assert "climb" in low
    assert not session.cleared_landing
    assert session.going_around
    assert session.going_around_ordered_revision > 0
    assert session.arrival_runway == "21"
    assert session.assigned_altitude_ft == 3000.0
    assert reply.instruction is not None
    assert reply.instruction.kind == "go_around"
    assert reply.instruction.values["altitude_ft"] == 3000
    assert session.pending is reply.instruction


def test_short_final_go_around_uses_published_missed_when_charted():
    airport = SimpleNamespace(ident="TEST", elev_ft=0.0)
    navdb = SimpleNamespace(airport=lambda ident: airport)
    weather = SimpleNamespace(qnh_hpa=1013.0, altimeter_inhg=29.92)
    brain = _runway_watch_brain(missed=True)
    watch = RunwayWatch(navdb, brain, weather_for=lambda ident: weather)
    station = Station("TEST", "TWR", 118.1, "Tower")
    session = _runway_watch_session(station, cleared_landing=True)
    state = SimpleNamespace(on_ground=False, altitude_agl_ft=250.0)

    reply = watch.look(session, station, state)
    assert reply is not None
    low = reply.text.lower()
    assert "published missed approach" in low
    assert "climb" in low
    assert reply.instruction is not None
    assert reply.instruction.kind == "go_around"


@pytest.mark.parametrize("intent", [Intent.REQUEST_DIVERSION,
                                    Intent.REQUEST_RETURN])
def test_vfr_diversion_and_return_are_handled_on_radar(intent):
    brain = ControllerBrain(Mock(), Phraseology())
    brain.staffed = lambda station: True
    target = SimpleNamespace(ident="KABC", spoken="Alpha", lat=41.0, lon=-73.0)
    departure = SimpleNamespace(ident="KDEP", spoken="Delta", lat=40.0,
                                lon=-74.0)
    brain._airport_named = lambda parsed: target
    station = Station("KTEST", "APP", 120.2, "Approach")
    session = FlightSession(_aircraft())
    session.ifr = False
    session.phase = Phase.ENROUTE
    session.departure = departure
    parsed = ParsedIntent(intent, normalized="request diversion to KABC")
    state = SimpleNamespace(on_ground=False, altitude_ft=3000.0,
                            has_position=True)

    reply = brain._radar(parsed, session, station, Weather(), Phraseology(),
                         state)
    low = reply.text.lower()
    assert "cleared to" not in low
    assert "direct" in low
    assert "vfr" in low
    assert "discretion" in low
    expected = departure if intent is Intent.REQUEST_RETURN else target
    assert session.destination is expected
    assert session.pending is None
