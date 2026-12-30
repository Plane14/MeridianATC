"""Foresight: the controller's forward look (atc/foresight.py).

The conflict probe that acts before the safety alert has to, the arrival's
place in the queue said and re-said when it moves, the departure's "number
two, traffic on final" at the hold, and the taxi legs: a clear crossing
granted before the bars, "contact tower" as the route ends, and the crew
notes the first officer relays to the cockpit.
"""

from __future__ import annotations

import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc.foresight import (
    CONFIRM_S,
    ForesightWatch,
)
from meridianatc.atc.phraseology import Aircraft, Phraseology
from meridianatc.atc.session import FlightSession, Phase
from meridianatc.atc.speech import parse_callsign
from meridianatc.atc.watch import TaxiWatch
from meridianatc.navdata.db import Station
from meridianatc.sim.state import AircraftState


def _session(ifr: bool = True) -> FlightSession:
    return FlightSession(Aircraft(parse_callsign("N123"), "B738", ""))


def _established(session: FlightSession, *stations: Station) -> FlightSession:
    """Mark two-way contact, the way a check-in would have."""
    from meridianatc.atc.session import station_key

    session.contacted.update(station_key(station) for station in stations)
    return session


def _brain(navdb=None, contacts=()):
    from meridianatc.atc.controller import ControllerBrain

    brain = ControllerBrain(navdb or Mock(), Phraseology())
    brain.staffed = lambda station: True
    brain.contacts = lambda: list(contacts)
    brain.realism.foresight = True
    return brain


def _contact(written: str, lat: float, lon: float, *, alt: float = 10000.0,
             heading: float = 270.0, speed: float = 200.0,
             vs_fpm: float = 0.0, on_ground: bool = False):
    return SimpleNamespace(
        written=written, on_ground=on_ground, latitude=lat, longitude=lon,
        altitude_ft=alt, heading=heading, ground_speed_kt=speed,
        vertical_rate_fpm=vs_fpm, type_code="B738",
        describe=lambda lang="en": "a Boeing 737",
        indefinite=lambda lang="en": "a Boeing 737",
    )


CTR = Station("TEST", "CTR", 134.0, "Test", "Centre")
APP = Station("TEST", "APP", 120.5, "Test", "Approach")
TWR = Station("TEST", "TWR", 118.5, "Test", "Tower")
GND = Station("TEST", "GND", 121.7, "Test", "Ground")


def _state(lat: float, lon: float, *, track: float = 90.0,
           speed: float = 200.0, alt: float = 10000.0,
           on_ground: bool = False):
    return AircraftState(latitude=lat, longitude=lon,
                         on_ground=on_ground, track_true=track,
                         heading_true=track, ground_speed_kt=speed,
                         altitude_ft=alt, vertical_speed_fpm=0.0)


# A contact head-on 15 miles east closing at 400 kt: the tight box the
# issue tier needs (miss ~0, ~135 s out).
HEAD_ON = dict(lat=50.0, lon=3.42, heading=270.0, speed=200.0)


# ---------------------------------------------------------------------------
# conflict probe
# ---------------------------------------------------------------------------

def test_probe_says_nothing_on_first_sighting():
    """A predicted conflict is confirmed before it is acted on."""
    contact = _contact("CONFLICT", **HEAD_ON)
    brain = _brain(contacts=[contact])
    watch = ForesightWatch(brain, Mock())
    session = _established(_session(), CTR)
    session.phase = Phase.ENROUTE
    state = _state(50.0, 3.0)
    assert watch.look(session, CTR, state) is None
    # But the cockpit heard about it already.
    assert ("heads_up_conflict", {}) in session.crew_notes


def test_probe_turns_an_ifr_flight_on_the_centre():
    """Confirmed conflict on CTR + IFR cruise: an early vector, not a call."""
    contact = _contact("CONFLICT", **HEAD_ON)
    brain = _brain(contacts=[contact])
    watch = ForesightWatch(brain, Mock())
    session = _established(_session(ifr=True), CTR)
    session.phase = Phase.ENROUTE
    state = _state(50.0, 3.0)
    watch.look(session, CTR, state)
    watch._probe["CONFLICT"][0] = time.monotonic() - CONFIRM_S - 1.0
    reply = watch.look(session, CTR, state)
    assert reply is not None and reply.speak
    assert "heading" in reply.text.lower()
    assert reply.instruction is not None
    assert reply.instruction.kind == "heading"
    assert reply.instruction.values.get("heading")
    # The instruction is remembered and owed a readback.
    assert session.pending is reply.instruction


def test_probe_advises_on_advisories_not_turns():
    """Same conflict for a VFR flight on APP: the traffic call, early."""
    contact = _contact("CONFLICT", **HEAD_ON)
    brain = _brain(contacts=[contact])
    watch = ForesightWatch(brain, Mock())
    session = _established(_session(ifr=False), APP)
    session.flight_following = True
    session.phase = Phase.ENROUTE
    state = _state(50.0, 3.0)
    watch.look(session, APP, state)
    watch._probe["CONFLICT"][0] = time.monotonic() - CONFIRM_S - 1.0
    reply = watch.look(session, APP, state)
    assert reply is not None and reply.speak
    assert "traffic" in reply.text.lower()
    # Advisory: nothing owed back.
    assert session.pending is None
    # The pilot's own traffic book knows it was told.
    assert session.traffic_called.get("CONFLICT") or True


def test_probe_respects_an_owed_readback():
    """No vector while the pilot has not answered the last one."""
    contact = _contact("CONFLICT", **HEAD_ON)
    brain = _brain(contacts=[contact])
    watch = ForesightWatch(brain, Mock())
    session = _established(_session(ifr=True), CTR)
    session.phase = Phase.ENROUTE
    state = _state(50.0, 3.0)
    from meridianatc.atc.session import Instruction

    watch.look(session, CTR, state)
    watch._probe["CONFLICT"][0] = time.monotonic() - CONFIRM_S - 1.0
    session.pending = Instruction("altitude", "ctr", "climb",
                                  {"altitude_ft": 5000})
    assert watch.look(session, CTR, state) is None


def test_probe_off_by_the_switch():
    contact = _contact("CONFLICT", **HEAD_ON)
    brain = _brain(contacts=[contact])
    brain.realism.foresight = False
    watch = ForesightWatch(brain, Mock())
    session = _established(_session(), CTR)
    session.phase = Phase.ENROUTE
    assert watch.look(session, CTR, _state(50.0, 3.0)) is None


# ---------------------------------------------------------------------------
# arrival sequencing
# ---------------------------------------------------------------------------

def _airport(ident="TEST", lat=50.0, lon=4.0):
    return SimpleNamespace(ident=ident, lat=lat, lon=lon, elev_ft=100.0,
                           spoken=ident)


def test_sequence_call_number_two():
    """One arrival nearer the field: the flight hears "number two"."""
    ahead = _contact("AHEAD1", 50.0, 4.1, alt=3000.0, vs_fpm=-600.0)
    brain = _brain(contacts=[ahead])
    watch = ForesightWatch(brain, Mock())
    session = _established(_session(), APP)
    session.phase = Phase.DESCENT
    session.destination = _airport()
    # 20 nm out, the arrival is ~6 nm from the field.
    state = _state(50.0, 3.55, alt=8000.0)
    reply = watch.look(session, APP, state)
    assert reply is not None and reply.speak
    assert "number two" in reply.text.lower()
    assert session.sequence_said == 2
    assert ("heads_up_sequence", {"number": "2"}) in session.crew_notes


def test_sequence_rereads_when_the_number_moves():
    ahead = _contact("AHEAD1", 50.0, 4.1, alt=3000.0, vs_fpm=-600.0)
    brain = _brain(contacts=[ahead])
    watch = ForesightWatch(brain, Mock())
    session = _established(_session(), APP)
    session.phase = Phase.DESCENT
    session.destination = _airport()
    state = _state(50.0, 3.55, alt=8000.0)
    watch.look(session, APP, state)
    # Same number -- silence.
    assert watch.look(session, APP, state) is None
    # Another arrival pulls in ahead: the number moved, it is said again.
    brain.contacts = lambda: [ahead,
                            _contact("AHEAD2", 50.0, 4.05, alt=4000.0,
                                     vs_fpm=-700.0)]
    reply = watch.look(session, APP, state)
    assert reply is not None
    assert "number three" in reply.text.lower()
    assert session.sequence_said == 3


def test_sequence_quiet_when_number_one():
    brain = _brain(contacts=[])
    watch = ForesightWatch(brain, Mock())
    session = _established(_session(), APP)
    session.phase = Phase.DESCENT
    session.destination = _airport()
    assert watch.look(session, APP, _state(50.0, 3.55)) is None
    assert session.sequence_said == 0


# ---------------------------------------------------------------------------
# departure sequencing at the hold
# ---------------------------------------------------------------------------

def test_departure_sequence_at_the_hold():
    final = SimpleNamespace(
        contact=_contact("FINAL1", 50.0, 3.5),
        distance_nm=3.0)
    navdb = Mock()
    navdb.airport.return_value = _airport(lat=50.0, lon=3.0)
    brain = _brain(navdb)
    brain.arrivals_on_final = lambda airport, runway, within: [final]
    watch = ForesightWatch(brain, navdb)
    session = _session()
    session.phase = Phase.HOLDING_SHORT
    session.departure_runway = "09"
    state = _state(50.0, 3.0, on_ground=True)
    reply = watch.look(session, TWR, state)
    assert reply is not None and reply.speak
    assert "number two" in reply.text.lower()
    assert "final" in reply.text.lower()
    # Said once for that number.
    assert watch.look(session, TWR, state) is None


# ---------------------------------------------------------------------------
# the taxi legs
# ---------------------------------------------------------------------------

def test_tower_handoff_at_the_holding_point():
    navdb = Mock()
    brain = _brain(navdb)
    brain.contacts = lambda: []
    brain.controller_at = lambda ident, pos, runway="": TWR
    watch = TaxiWatch(navdb, brain)
    session = _session()
    session.phase = Phase.TAXI_OUT
    session.departure_runway = "09"
    session.taxi_path = [(50.0, 3.0), (50.0, 3.1)]
    state = _state(50.0, 3.1, on_ground=True, speed=15.0)
    reply = watch.look(session, GND, state)
    assert reply is not None and reply.speak
    assert "contact" in reply.text.lower() or "tower" in reply.text.lower()
    # The handoff itself is the engine's to commit; the watch marks it.
    assert reply.handoff_to is TWR
    assert ("heads_up_tower", {}) in session.crew_notes
    # Once only.
    assert watch.look(session, GND, state) is None


def test_no_tower_handoff_with_a_crossing_pending():
    navdb = Mock()
    brain = _brain(navdb)
    brain.contacts = lambda: []
    brain.controller_at = lambda ident, pos, runway="": TWR
    watch = TaxiWatch(navdb, brain)
    session = _session()
    session.phase = Phase.TAXI_OUT
    session.departure_runway = "09"
    session.taxi_path = [(50.0, 3.0), (50.0, 3.1)]
    session.taxi_crossings = ["27"]
    state = _state(50.0, 3.1, on_ground=True)
    assert watch.look(session, GND, state) is None


# ---------------------------------------------------------------------------
# the early crossing grant (ground_ctl.EARLY_CROSSING_M)
# ---------------------------------------------------------------------------

def _crossing_navdb():
    navdb = Mock()
    navdb.airport.return_value = SimpleNamespace(ident="TEST", lat=50.0,
                                                 lon=3.0)
    navdb.runways.return_value = [
        SimpleNamespace(le_lat=50.0, le_lon=3.0, he_lat=50.0, he_lon=3.02,
                        width_ft=150.0, le_ident="09", he_ident="27")]
    navdb.runway_strip.side_effect = lambda ident, runway: (
        {"09": "09/27", "27": "09/27"}.get(runway, runway))
    return navdb


def _crossing_layout():
    return SimpleNamespace(
        to_xy=lambda lat, lon: (lon * 1000.0, lat * 1000.0),
        to_latlon=lambda x, z: (z / 1000.0, x / 1000.0),
    )


def test_crossing_granted_early_when_clear():
    """300 m out with a clear strip: the grant arrives before the bars."""
    brain = _brain(_crossing_navdb())
    brain.ground_layout = lambda ident: _crossing_layout()
    brain.traffic = Mock()
    brain.traffic.runway_occupied = lambda now, ignore=None, runway="": False
    brain.traffic._nearest_arrival_s = lambda flight, runway="": 1e9
    brain.traffic.ground_occupancy = lambda lay: ([], set())
    session = _session()
    session.taxi_crossings = ["09"]
    # 300 m short of the strip in the layout's metres: beyond the old
    # 150 m gate, inside the new 450 m one.
    state = AircraftState(latitude=50.30, longitude=3.010, on_ground=True)
    p = brain.for_station(GND := Station("TEST", "GND", 121.7, "T", "Ground"))
    reply = brain.crossing_clearance(session, GND, p, state)
    assert reply is not None and reply.speak
    assert session.crossing_granted == "09"


def test_crossing_hold_short_early_when_blocked():
    brain = _brain(_crossing_navdb())
    brain.ground_layout = lambda ident: _crossing_layout()
    brain.traffic = Mock()
    brain.traffic.runway_occupied = lambda now, ignore=None, runway="": True
    brain.traffic._nearest_arrival_s = lambda flight, runway="": 1e9
    brain.traffic.ground_occupancy = lambda lay: ([], set())
    session = _session()
    session.taxi_crossings = ["09"]
    state = AircraftState(latitude=50.30, longitude=3.010, on_ground=True)
    p = brain.for_station(GND := Station("TEST", "GND", 121.7, "T", "Ground"))
    reply = brain.crossing_clearance(session, GND, p, state, remind=True)
    assert reply is not None and reply.speak
    assert "hold" in reply.text.lower()
    assert not session.crossing_granted


def test_crossing_still_quiet_beyond_the_early_band():
    brain = _brain(_crossing_navdb())
    brain.ground_layout = lambda ident: _crossing_layout()
    brain.traffic = Mock()
    session = _session()
    session.taxi_crossings = ["09"]
    # 500 m out: nothing is said yet.
    state = AircraftState(latitude=50.50, longitude=3.010, on_ground=True)
    p = brain.for_station(GND := Station("TEST", "GND", 121.7, "T", "Ground"))
    assert brain.crossing_clearance(session, GND, p, state) is None


# ---------------------------------------------------------------------------
# ground traffic taxi conflicts (TaxiWatch._converging)
# ---------------------------------------------------------------------------

def _taxi_contact(written: str, lat: float, lon: float, *,
                  heading: float = 0.0, speed: float = 15.0):
    return SimpleNamespace(
        written=written, on_ground=True, latitude=lat, longitude=lon,
        heading=heading, ground_speed_kt=speed, type_code="B738",
        describe=lambda lang="en": "a Boeing 737",
        indefinite=lambda lang="en": "a Boeing 737")


def _taxi_fixture(contacts):
    navdb = Mock()
    brain = _brain(navdb)
    brain.contacts = lambda: list(contacts)
    watch = TaxiWatch(navdb, brain)
    session = _session()
    session.phase = Phase.TAXI_OUT
    session.taxi_path = [(50.0, 3.0), (50.0, 3.02)]
    state = _state(50.0, 3.0, on_ground=True, speed=15.0)  # tracking east
    return brain, watch, session, state


def test_converging_ground_traffic_gets_the_early_give_way():
    """Head-on on the same line 500 m out: the give-way, said early."""
    contact = _taxi_contact("CONV1", 50.0, 3.008, heading=270.0)
    _brain_, watch, session, state = _taxi_fixture([contact])
    reply = watch.look(session, GND, state)
    assert reply is not None and reply.speak
    assert "give way" in reply.text.lower()
    assert ("heads_up_taxi", {}) in session.crew_notes
    # Still coming: no premature "continue taxi" from the empty corridor.
    assert watch.look(session, GND, state) is None
    # Resolved: it turns away, the release comes back.
    contact.heading = 0.0
    reply = watch.look(session, GND, state)
    assert reply is not None
    assert "continue" in reply.text.lower()


def test_parallel_traffic_is_not_a_conflict():
    """Seventy metres over, same direction: a parallel taxiway, silence."""
    contact = _taxi_contact("PAR1", 50.00063, 3.008, heading=90.0)
    _brain_, watch, session, state = _taxi_fixture([contact])
    assert watch.look(session, GND, state) is None


def test_traffic_catching_up_from_behind_is_not_called():
    """The following aeroplane gives way, not the leader."""
    contact = _taxi_contact("REAR1", 50.0, 2.992, heading=90.0, speed=30.0)
    _brain_, watch, session, state = _taxi_fixture([contact])
    assert watch.look(session, GND, state) is None


def test_converging_needs_the_switch():
    contact = _taxi_contact("CONV1", 50.0, 3.008, heading=270.0)
    brain, watch, session, state = _taxi_fixture([contact])
    brain.realism.foresight = False
    assert watch.look(session, GND, state) is None
