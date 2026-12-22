"""Aerodrome flight information service behaviour."""

from types import SimpleNamespace

from meridianatc.atc import afis
from meridianatc.atc.intents import Intent
from meridianatc.atc.phraseology import Aircraft, Phraseology, Weather
from meridianatc.atc.session import FlightSession, station_key
from meridianatc.atc.speech import parse_callsign
from meridianatc.navdata.db import Airport, Station


class _Parsed:
    intent = Intent.REQUEST_TAKEOFF
    normalized = "ready for departure runway 14"
    text = normalized

    def get(self, key, default=None):
        return {"runway": "14"}.get(key, default)


def _afis_field():
    airport = Airport(
        ident="EBSH", icao="EBSH", iata="", name="Saint Hubert Airfield",
        spoken="Saint Hubert", type="small_airport", lat=50.0359,
        lon=5.40425, elev_ft=1930.0, country="BE", region="BE-WLX",
        municipality="Saint Hubert", scheduled=0, size_rank=1)
    station = Station("EBSH", "INFO", 122.175, "Saint Hubert",
                      dialect="icao")
    navdb = SimpleNamespace(
        airport=lambda ident: airport,
        stations=lambda ident: [station])
    brain = SimpleNamespace(
        navdb=navdb,
        station_name=lambda st, p: "Saint Hubert Information",
        _departure_runway=lambda airport, weather: "14",
        _arrival_runway=lambda airport, weather: "32",
        _on_final=lambda state, airport, runway: True,
        _runway_blocked=lambda airport=None, runway="": False,
        _circuit_at=lambda session, airport, runway: None,
        circuit_traffic=lambda circuit: [])
    return airport, station, brain


def test_afis_takeoff_at_discretion_releases_the_lined_up_departure():
    _airport, station, brain = _afis_field()
    session = FlightSession(Aircraft(parse_callsign("BEL8KA")))
    session.establish(station)
    session.field_given_by.add(station_key(station))
    state = SimpleNamespace(on_ground=True, has_position=True,
                            latitude=50.0359, longitude=5.40425)

    reply = afis.answer(brain, _Parsed(), session, station,
                        Weather(wind_dir=0.0, wind_kt=0.0),
                        Phraseology("icao"), state)

    assert "discretion" in reply.text.lower()
    assert session.phase.name == "LINED_UP"
    assert session.cleared_takeoff
    assert session.cleared_takeoff_at > 0.0


class _FinalParsed:
    intent = Intent.REQUEST_LANDING
    normalized = "final runway 32"
    text = normalized

    def get(self, key, default=None):
        return {"runway": "32", "pattern_leg": "final"}.get(key, default)


def test_afis_landing_at_discretion_releases_the_final_arrival():
    _airport, station, brain = _afis_field()
    session = FlightSession(Aircraft(parse_callsign("BEL8KA")))
    session.establish(station)
    state = SimpleNamespace(on_ground=False, has_position=True,
                            latitude=50.0359, longitude=5.40425)

    reply = afis.answer(brain, _FinalParsed(), session, station,
                        Weather(wind_dir=0.0, wind_kt=0.0),
                        Phraseology("icao"), state)

    assert "land at your discretion" in reply.text.lower()
    assert session.phase.name == "LANDING"
    assert session.cleared_landing
