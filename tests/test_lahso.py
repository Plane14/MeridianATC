"""Intersecting-runway geometry and LAHSO phrase/readback."""

from types import SimpleNamespace

from meridianatc.atc import lahso
from meridianatc.atc.phraseology import Aircraft, Phraseology, Weather
from meridianatc.atc.pilot import PilotSpeech
from meridianatc.atc.session import FlightSession, Instruction
from meridianatc.atc.speech import parse_callsign
from meridianatc.navdata.build import project
from meridianatc.navdata.db import Runway


def _runway(ident1, ident2, lat1, lon1, hdg1, length_ft):
    length_nm = length_ft / 6076.11549
    lat2, lon2 = project(lat1, lon1, hdg1, length_nm)
    return Runway(
        f"{ident1}/{ident2}", ident1, ident2, length_ft, 150.0,
        "ASPHALT", True, False,
        le_lat=lat1, le_lon=lon1, le_heading=hdg1,
        he_lat=lat2, he_lon=lon2, he_heading=(hdg1 + 180.0) % 360.0)


def _crossing_field():
    # 27 runs east from (40, -74). 18 runs south and crosses it exactly
    # half a mile from both thresholds.
    east = _runway("27", "09", 40.0, -74.0, 90.0, 8000.0)
    cx, cy = project(40.0, -74.0, 90.0, 0.5)
    nlat, nlon = project(cx, cy, 0.0, 0.5)
    south = _runway("18", "36", nlat, nlon, 180.0, 7000.0)
    rows = [

            ("27", 90.0, east), ("09", 270.0, east),
            ("18", 180.0, south), ("36", 0.0, south)]
    return SimpleNamespace(
        runways=lambda ident: [east, south],
        runway_ends=lambda ident: rows)


def test_crossing_geometry_measures_both_distances():
    hit = lahso.crossing(_crossing_field(), "TEST", "27", "18")
    assert hit is not None
    assert hit.runway == "18"
    assert abs(hit.along_nm - 0.5) < 0.01
    assert abs(hit.other_along_nm - 0.5) < 0.01
    assert hit.ald_ft > lahso.MIN_ALD_FT


def test_parallel_and_reciprocal_runways_do_not_cross():
    navdb = _crossing_field()
    assert lahso.crossing(navdb, "TEST", "27", "09") is None
    assert lahso.crossing(navdb, "TEST", "27", "27") is None
    hits = lahso.crossings(navdb, "TEST", "27")
    assert [one.runway for one in hits] == ["18"]


def test_acceptance_needs_enough_height_and_landing_distance():
    navdb = _crossing_field()
    hit = lahso.crossing(navdb, "TEST", "27", "18")
    assert lahso.acceptable(hit, "C172", light=True, agl_ft=1500.0)
    assert not lahso.acceptable(hit, "C172", light=True, agl_ft=900.0)
    short = lahso.Crossing("18", 0.35, 0.5, 40.0, -74.0)
    assert not lahso.acceptable(short, "C172", light=True, agl_ft=1500.0)


def test_landing_clearance_and_readback_carry_the_hold_short():
    p = Phraseology("faa")
    aircraft = Aircraft(parse_callsign("N123AB"), type_code="C172")
    weather = Weather(wind_dir=270.0, wind_kt=8.0)
    text = p.cleared_to_land(aircraft, "27", weather, hold_short="18",
                             traffic="traffic, a Cessna departing runway one eight")
    low = text.lower()
    assert "runway two seven" in low
    assert "cleared to land" in low
    assert "hold short of runway one eight" in low
    assert "traffic" in low
    readback = PilotSpeech("en", p).land(aircraft, "27", hold_short="18")
    assert "hold short of runway one eight" in readback.lower()


def test_lahso_is_recorded_only_when_the_clearance_is_read_back():
    session = FlightSession(Aircraft(parse_callsign("N123AB")))
    instruction = Instruction(
        "landing_clearance", "TEST_TWR", "cleared to land", {
            "runway": "27", "lahso_runway": "18", "lahso_lat": 40.0,
            "lahso_lon": -74.0, "lahso_distance_nm": 0.5})
    assert session.lahso_runway == ""
    session.apply(instruction.values, instruction.kind)
    assert session.lahso_runway == "18"
    assert session.lahso_lat == 40.0
    assert session.lahso_distance_nm == 0.5
    session.clear_lahso()
    assert session.lahso_runway == ""


def test_traffic_sees_the_user_before_but_not_past_a_crossing_intersection():
    from meridianatc.atc.traffic.x_the_live_ones import _The_live_ones

    navdb = _crossing_field()
    hit = lahso.crossing(navdb, "TEST", "27", "18")
    obj = _The_live_ones.__new__(_The_live_ones)
    obj.navdb = navdb
    obj.field = SimpleNamespace(ident="TEST")
    obj.ON_RUNWAY_NM = 30.0 / 1852.0

    before = project(hit.lat, hit.lon, 0.0, 0.1)
    obj.user = SimpleNamespace(latitude=before[0], longitude=before[1],
                               heading=180.0, on_ground=True,
                               has_position=True)
    assert obj._user_on_crossing_conflict("27")

    beyond = project(hit.lat, hit.lon, 180.0, 0.1)
    obj.user.latitude, obj.user.longitude = beyond
    assert not obj._user_on_crossing_conflict("27")
