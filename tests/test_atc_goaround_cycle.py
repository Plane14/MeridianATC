"""Regression tests for the live LECO repeated-go-around ATC cycle.

Covers the landing clearance state a go-around spends (runway allowance,
LAHSO, withheld/anticipated landing), the per-episode diagnostic latch that
hid the second and third tower gates, the per-geometry vector decision row,
and the approach name carried by a clearance for a restated instruction.
"""

from __future__ import annotations

import time
from types import SimpleNamespace

from meridianatc.atc import arrival
from meridianatc.atc.approaches import Approach, Choice
from meridianatc.atc.arrival import ArrivalWatch
from meridianatc.atc.controller.radar_arrival import RadarArrivalMixin
from meridianatc.atc.final import Final
from meridianatc.atc.phraseology import Aircraft, Phraseology, Weather
from meridianatc.atc.session import (
    FlightSession,
    Phase,
    clear_going_around,
    clear_landing_clearance,
    mark_going_around,
)
from meridianatc.atc.speech import parse_callsign
from meridianatc.navdata.db import Station


def _session(callsign: str = "EC-MGG") -> FlightSession:
    return FlightSession(Aircraft(parse_callsign(callsign)))


def _go_around_brain() -> RadarArrivalMixin:
    brain = RadarArrivalMixin()
    brain.realism = SimpleNamespace(go_around_vectors=True)
    brain.go_around_altitude = lambda airport, runway="", name="": 3000.0
    brain.altitude_source = lambda *a, **k: "test"
    brain._transition_altitude = lambda airport: 5000
    brain.approach_data = {}
    return brain


def test_go_around_spends_the_landing_clearance_and_runway_allowance():
    """The tower already cleared the aircraft to land before it went round.
    The clearance, the runway allowance, the LAHSO restriction and any
    withheld/anticipated landing all belong to that abandoned approach."""
    brain = _go_around_brain()
    session = _session()
    session.ifr = True
    session.arrival_runway = "21"
    session.cleared_landing = True
    session.cleared_runway = "21"
    session.landing_withheld = True
    session.landing_anticipated = "2"
    session.lahso_runway = "03"
    session.lahso_distance_nm = 1.2
    session.assigned_heading = 212.0
    airport = SimpleNamespace(ident="LECO")
    p = Phraseology()
    station = Station("LECO", "TWR", 118.305, "A Coruna Tower")

    reply = brain.go_around(session, station, None, p, airport)

    assert reply is not None
    assert reply.instruction is not None
    assert reply.instruction.kind == "go_around"
    assert reply.instruction.values["altitude_ft"] == 3000
    assert session.going_around is True
    assert session.phase is Phase.APPROACH
    assert session.cleared_landing is False
    assert session.cleared_runway == ""
    assert session.landing_withheld is False
    assert session.landing_anticipated == ""
    assert session.lahso_runway == ""
    assert session.lahso_distance_nm == 0.0
    assert session.assigned_heading is None


def test_clear_landing_clearance_is_reusable_on_a_shaped_session():
    session = SimpleNamespace(cleared_landing=True, cleared_runway="21",
                              landing_withheld=True, landing_anticipated="1",
                              cleared_option=True)
    clear_landing_clearance(session)
    assert session.cleared_landing is False
    assert session.cleared_runway == ""
    assert session.landing_withheld is False
    assert session.landing_anticipated == ""
    # A VFR go-around still clears the option flag at its own call site.
    assert session.cleared_option is True


def test_tower_gate_logs_again_for_each_go_around_episode(monkeypatch):
    """The tower gate narrates once per reason per session. The live LECO
    log showed the gate on the first go-around and not the next three
    because the latch was never reset for a fresh episode."""
    calls = []
    monkeypatch.setattr(
        arrival.log, "info",
        lambda *args, **kwargs: calls.append(args))
    watch = ArrivalWatch.__new__(ArrivalWatch)
    session = _session()
    reason = "going around, not re-established"

    watch._tower_gate(session, reason)
    watch._tower_gate(session, reason)
    assert len(calls) == 1

    mark_going_around(session)
    watch._tower_gate(session, reason)
    assert len(calls) == 2

    clear_going_around(session)
    watch._tower_gate(session, reason)
    assert len(calls) == 3


def test_too_high_vector_decision_is_one_row_per_recovery_geometry(monkeypatch):
    """The live LECO re-approaches logged 'too high' on every poll (~0.26 s
    for 15-20 s) because the recovery holds the same leg while the level
    step is blocked by the terrain floor."""
    import meridianatc.atc.vectors as vec

    watch = ArrivalWatch.__new__(ArrivalWatch)
    watch._vectoring = lambda *a, **k: True
    watch._runway = lambda *a, **k: "33"
    watch._weather = lambda *a, **k: None
    watch._vector_final = lambda *a, **k: Final("33", 47.7820587,
                                                13.0110893, 337.0)
    watch._on_a_star_to_the_final = lambda *a, **k: None
    watch._still_on_star = lambda *a, **k: False
    watch._vector_step = lambda *a, **k: None
    watch.brain = SimpleNamespace(
        realism=SimpleNamespace(vectors=True),
        approach_choice=lambda *a, **k: SimpleNamespace(
            kind="ILS", runway="33",
            approach=Approach("ILS", "33")),
        missed_approach_unresolved=lambda *a, **k: False,
    )

    monkeypatch.setattr(vec, "vector", lambda *a, **k: vec.Vector(
        62.0, "base", 8.7, -1.0))
    monkeypatch.setattr(vec, "too_high", lambda *a, **k: True)
    rows = []
    monkeypatch.setattr(arrival, "decision",
                        lambda what, **fields: rows.append((what, fields)))

    session = _session("N45XS")
    session.ifr = True
    session.vector_leg = "base"
    session.vector_side = -1.0
    session.vector_at = time.monotonic() + 1000.0
    session.assigned_altitude_ft = 3000.0
    state = SimpleNamespace(
        latitude=47.3947, longitude=12.5673, altitude_ft=2892.0,
        heading_true=156.0, ground_speed_kt=110.0,
        altitude_agl_ft=1400.0, vertical_speed_fpm=0.0)
    station = Station("LOWS", "APP", 123.7, "Salzburg")
    destination = SimpleNamespace(ident="LOWS", elev_ft=1411.0)

    watch._radar_vectors(session, station, state, destination, 20.0, None,
                         Phraseology())
    watch._radar_vectors(session, station, state, destination, 20.0, None,
                         Phraseology())

    too_high = [f for what, f in rows
                if what == "vectors" and f.get("event") == "too high"]
    assert len(too_high) == 1
    assert too_high[0]["altitude_ft"] == 2892


def test_intercept_clearance_carries_the_approach_name_for_restating():
    p = Phraseology("icao")
    session = _session("N123AB")
    session.ifr = True
    session.arrival_runway = "25"
    session.phase = Phase.APPROACH
    choice = Choice(Approach("RNAV", "25", suffix="Y"), "25", line="RNAV")
    watch = ArrivalWatch.__new__(ArrivalWatch)
    watch.brain = SimpleNamespace(
        realism=SimpleNamespace(vectors=True),
        approach_data={},
        intercept_altitude=lambda *a, **k: 3000.0,
        approach_said=lambda ph, c: ph.approach_name(c.approach.name),
        circle_said=lambda ph, c: "",
        transition_altitude=lambda airport: 0,
        approach_choice=lambda *a, **k: choice,
        descent_terms=lambda *a, **k: {},
        altitude_source=lambda *a, **k: "field+2500",
    )
    watch._magnetic = lambda true_heading, state: true_heading
    watch._runway = lambda *a, **k: "25"
    station = Station("TEST", "APP", 120.2, "Approach")
    destination = SimpleNamespace(ident="TEST", spoken="Test", lat=40.0,
                                  lon=-74.0, elev_ft=0.0)
    state = SimpleNamespace(altitude_ft=3000.0, heading_true=250.0,
                            has_position=True, latitude=40.0, longitude=-74.0)
    leg = SimpleNamespace(leg="final", heading_true=250.0, track_nm=5.0)

    reply = watch._intercept(
        session, station, state, destination, "25", choice, leg,
        Weather(), p)

    assert reply is not None
    assert reply.instruction is not None
    assert reply.instruction.values["approach"] == "RNAV Y"
    assert "rnav yankee approach" in reply.text.lower()
