"""Split controller positions are selected by responsibility, not sorted first."""

from types import SimpleNamespace

from meridianatc.navdata.db import NavDB, Station


def _db(monkeypatch, stations):
    db = NavDB.__new__(NavDB)
    from pathlib import Path

    db.path = Path("data/navdata/nav.sqlite")
    db._frequency_assignments = None
    monkeypatch.setattr(db, "stations", lambda ident, position=None: stations)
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
