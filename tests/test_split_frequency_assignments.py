"""Split controller positions are selected by responsibility, not sorted first."""

from types import SimpleNamespace

import pytest

from meridianatc.navdata.db import DB_PATH, NavDB, Station


def _db(monkeypatch, stations):
    db = NavDB.__new__(NavDB)
    from pathlib import Path

    db.path = Path("data/navdata/nav.sqlite")
    db._frequency_assignments = None
    monkeypatch.setattr(db, "stations", lambda ident, position=None: stations)
    monkeypatch.setattr(db, "runway_ends", lambda ident: [])
    return db


def test_barcelona_tower_follows_the_runway_pair(monkeypatch):
    stations = [
        Station("LEBL", "TWR", 118.10, "Barcelona", "TWR ARR"),
        Station("LEBL", "TWR", 118.33, "Barcelona", "TWR DPT"),
    ]
    db = _db(monkeypatch, stations)

    north = db.station_for_runway("LEBL", "TWR", "24R")
    south = db.station_for_runway("LEBL", "TWR", "24L")

    assert north is stations[0]
    assert south is stations[1]


def test_barcelona_preferential_runways_change_at_night(monkeypatch):
    db = NavDB.__new__(NavDB)
    from pathlib import Path

    db.path = Path("data/navdata/nav.sqlite")
    db._preferences = None
    monkeypatch.setattr(db, "airport",
                        lambda ident: SimpleNamespace(lon=2.07))
    import meridianatc.navdata.db as db_module

    monkeypatch.setattr(db_module, "_civil_hour", lambda tz, lon: 14.0)
    assert db._preference("LEBL", departing=True).runways[:2] == ["24L", "06R"]
    assert db._preference("LEBL", departing=False).runways[:2] == ["24R", "06L"]

    monkeypatch.setattr(db_module, "_civil_hour", lambda tz, lon: 2.0)
    assert db._preference("LEBL", departing=True).runways[:2] == ["06R", "24L"]
    assert db._preference("LEBL", departing=False).runways[:2] == ["02", "24L"]


def test_barcelona_filed_24r_departure_is_amended_to_the_operated_runway(monkeypatch):
    """A Baron does not open LEBL's length-restricted 24R by filing it."""
    if not DB_PATH.exists():
        pytest.skip("nav database is not built")
    import meridianatc.navdata.db as db_module
    from meridianatc.atc.controller.core import ControllerBrain
    from meridianatc.atc.phraseology import Phraseology, Weather

    monkeypatch.setattr(db_module, "_civil_hour", lambda tz, lon: 14.0)
    nav = NavDB()
    brain = ControllerBrain(nav, Phraseology())
    airport = nav.airport("LEBL")
    weather = Weather(wind_dir=157, wind_kt=2)
    brain.plan_runways["LEBL"] = {"departing": "24R", "landing": "24R"}
    brain.runway_in_use[("LEBL", True)] = "06R"

    assert brain.departure_runway(airport, weather) == "24L"
    assert brain.arrival_runway(airport, weather) == "24R"


def test_worldwide_runway_numbers_in_descriptions_are_understood(monkeypatch):
    stations = [
        Station("LEMD", "TWR", 118.075, "Madrid", "TWR 36L"),
        Station("LEMD", "TWR", 118.675, "Madrid", "TWR 36R"),
    ]
    db = _db(monkeypatch, stations)
    monkeypatch.setattr(db, "runway_ends", lambda ident: [
        ("36L", 360.0, None), ("18R", 180.0, None),
        ("36R", 360.0, None), ("18L", 180.0, None),
    ])

    assert db.station_for_runway("LEMD", "TWR", "36L") is stations[0]
    assert db.station_for_runway("LEMD", "TWR", "36R") is stations[1]


def test_worldwide_cardinal_tower_names_follow_runway_geography(monkeypatch):
    stations = [
        Station("EDDF", "TWR", 119.905, "Frankfurt", "TOWER SOUTH"),
        Station("EDDF", "TWR", 136.5, "Frankfurt", "TOWER NORTH"),
    ]
    db = _db(monkeypatch, stations)
    runway = SimpleNamespace(le_lat=50.03, le_lon=8.53,
                             he_lat=50.04, he_lon=8.58)
    monkeypatch.setattr(db, "airport",
                        lambda ident: SimpleNamespace(lat=50.033, lon=8.56))
    monkeypatch.setattr(db, "runway_ends", lambda ident: [
        ("07C", 70.0, runway), ("25C", 250.0, runway)])

    assert db.station_for_runway("EDDF", "TWR", "07C") is stations[1]
