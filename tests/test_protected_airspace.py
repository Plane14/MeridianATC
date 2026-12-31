"""Restricted/prohibited/danger airspace is protected before entry."""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock

from meridianatc.atc.phraseology import Phraseology
from meridianatc.atc.route import Route, RouteFix
from meridianatc.atc.routing import (
    RouteWatch,
    protected_path_conflict,
    route_protected_conflict,
)
from meridianatc.atc.session import FlightSession
from meridianatc.navdata.db import Station
from meridianatc.navdata.vfrdata import _volume


def restricted_volume(upper_ft="40000"):
    return _volume({
        "id": "R1", "name": "Test restricted", "class": "R",
        "airport": "", "lower_ft": "0", "lower_ref": "MSL",
        "upper_ft": upper_ft, "upper_ref": "MSL",
        "shape": "circle", "lat": "50.0", "lon": "-0.5",
        "radius_nm": "5", "points": "", "hours": "", "source": "test"})


class FakeNavDB:
    def __init__(self, volume):
        self.volume = volume

    def airspace_at(self, lat, lon, altitude_ft, ground_ft=None):
        if self.volume.contains(lat, lon, altitude_ft):
            return [self.volume]
        return []


def route():
    return Route(
        fixes=(
            RouteFix("ORIG", 50.0, -1.0, 0, kind="apt"),
            RouteFix("BEFOR", 50.0, -0.7, 30000),
            RouteFix("AFTER", 50.0, -0.2, 30000),
            RouteFix("DEST", 50.0, 0.2, 0, kind="apt"),
        ),
        origin="ORIG", destination="DEST", cruise_ft=30000)


def state_at(lon=-1.0, altitude=30000.0):
    state = Mock()
    state.latitude = 50.0
    state.longitude = lon
    state.altitude_ft = altitude
    state.ground_speed_kt = 240.0
    state.track_true = 90.0
    state.heading_true = 90.0
    state.vertical_speed_fpm = 0.0
    state.on_ground = False
    state.distance_to.return_value = 99.0
    return state


def test_csv_volume_parser_accepts_protected_classes():
    for cls in "RPQ":
        row = {
            "id": cls, "name": cls, "class": cls, "shape": "circle",
            "lat": "50", "lon": "0", "radius_nm": "5",
            "lower_ft": "0", "lower_ref": "MSL",
            "upper_ft": "10000", "upper_ref": "MSL"}
        assert _volume(row) is not None


def test_route_conflict_detected_and_vertical_limits_respected():
    volume = restricted_volume()
    navdb = FakeNavDB(volume)
    plan = route()
    state = state_at()
    progress = plan.progress(state.latitude, state.longitude, 240.0)
    conflict = route_protected_conflict(plan, progress, state, navdb)
    assert conflict is not None
    assert conflict.volume is volume
    assert 5.0 < conflict.distance_nm < 20.0

    low = restricted_volume(upper_ft="10000")
    assert route_protected_conflict(
        plan, progress, state, FakeNavDB(low)) is None


def test_straight_path_conflict_is_detected():
    volume = restricted_volume()
    hit = protected_path_conflict(
        FakeNavDB(volume), 50.0, -1.0, 50.0, 0.0, 30000, 30000)
    assert hit is not None and hit.volume is volume


def test_centre_issues_deviation_before_restricted_entry():
    volume = restricted_volume()
    navdb = FakeNavDB(volume)
    plan = route()
    state = state_at()
    progress = plan.progress(state.latitude, state.longitude, 240.0)
    p = Phraseology("faa")
    realism = SimpleNamespace(
        protected_airspace=True, off_route_watch=False,
        plan_steps=False, shortcuts=False)
    brain = SimpleNamespace(
        realism=realism, navdb=navdb, route=plan, route_progress=progress,
        for_station=lambda station, language: p)
    station = Station("TEST", "CTR", 123.45, "Test")
    aircraft = SimpleNamespace(spoken=lambda abbreviated=False: "Test one",
                               language="en")
    session = FlightSession(aircraft)
    session.ifr = True
    session.establish(station)

    reply = RouteWatch(brain).look(session, station, state, 100.0, p)

    assert reply is not None
    assert "deviation" in reply.text.lower()
    assert session.deviating == "approved"
    assert session.weather_deviation_degrees == 30
    assert session.weather_deviation_side == "left"
    assert session.weather_deviation_rejoin == "AFTER"


def test_centre_does_not_offer_shortcut_through_protected_airspace():
    from meridianatc.navdata.build import haversine_nm

    volume = restricted_volume()
    navdb = FakeNavDB(volume)
    plan = route()
    state = state_at()
    state.distance_to.side_effect = lambda lat, lon: haversine_nm(
        state.latitude, state.longitude, lat, lon)
    progress = SimpleNamespace(leg=0, to_next_nm=0.0, leg_name="ORIG-BEFOR")
    p = Phraseology("faa")
    realism = SimpleNamespace(
        protected_airspace=True, off_route_watch=False,
        plan_steps=False, shortcuts=True)
    brain = SimpleNamespace(
        realism=realism, navdb=navdb, route=plan, route_progress=progress,
        for_station=lambda station, language: p)
    station = Station("TEST", "CTR", 123.45, "Test")
    aircraft = SimpleNamespace(spoken=lambda abbreviated=False: "Test one",
                               language="en")
    session = FlightSession(aircraft)
    session.ifr = True
    session.establish(station)

    reply = RouteWatch(brain)._shortcut(session, station, state, plan,
                                        progress, 100.0, p)

    assert reply is None
    assert session.route_offer == ""
