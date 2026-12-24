"""Regression tests for Phase 2 realism fixes across ATC, traffic, navdata, weather, and FO."""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock


def test_perftable_a359_and_ceiling_clamp():
    from meridianatc.atc.perftable import ceiling_for, clamp_cruise_altitude, type_perf

    perf = type_perf("A359")
    assert perf is not None and perf.takeoff_m == 2600
    assert ceiling_for("C172") == 13000.0
    assert clamp_cruise_altitude(36000, type_code="C172") == 13000.0
    assert clamp_cruise_altitude(36000, type_code="A359") == 36000


def test_popup_ifr_preserves_airborne_phase_and_clamps_altitude():
    from meridianatc.atc.controller import ControllerBrain
    from meridianatc.atc.intents import Intent, ParsedIntent
    from meridianatc.atc.phraseology import Aircraft, Phraseology, Weather
    from meridianatc.atc.session import FlightSession, Phase
    from meridianatc.atc.speech import parse_callsign
    from meridianatc.navdata.db import Airport, Station

    dep = Airport(
        ident="KMVY", icao="KMVY", iata="MVY", name="Martha's Vineyard",
        spoken="Martha's Vineyard", type="medium_airport", lat=41.39, lon=-70.61,
        elev_ft=67.0, country="US", region="US-MA", municipality="Vineyard Haven",
        scheduled=0, size_rank=2,
    )
    dest = Airport(
        ident="KACK", icao="KACK", iata="ACK", name="Nantucket",
        spoken="Nantucket", type="medium_airport", lat=41.25, lon=-70.06,
        elev_ft=48.0, country="US", region="US-MA", municipality="Nantucket",
        scheduled=0, size_rank=2,
    )
    navdb = SimpleNamespace(
        airport=lambda code: {"KMVY": dep, "KACK": dest}.get(code),
        stations=lambda code: [],
        runways=lambda code: [],
        runway_ends=lambda code: [],
        airspace_over=lambda lat, lon: [],
        circuit_data=lambda *a, **kw: None,
        runway_heading=lambda *a, **kw: None,
        runway_strip=lambda *a, **kw: None,
        airport_named=lambda name, **kw: dest if "nantucket" in (name or "").lower() else None,
        station_for=lambda ident, pos: None,
    )
    brain = ControllerBrain(navdb, Phraseology("faa"))
    brain.staffed = lambda st: True
    station = Station("KACK", "APP", 119.1, "Cape")
    session = FlightSession(Aircraft(parse_callsign("N412MA"), type_code="C172"))
    session.destination = dest
    session.cruise_altitude_ft = 36000
    session.phase = Phase.ENROUTE
    session.establish(station)
    state = SimpleNamespace(on_ground=False, altitude_ft=5500.0, heading_true=120.0)

    parsed = ParsedIntent(
        intent=Intent.REQUEST_CLEARANCE,
        normalized="request ifr clearance to nantucket",
        values={"destination": "KACK", "rules": "ifr"},
    )
    reply = brain.respond(parsed, session, station, Weather(), state)
    assert reply is not None
    assert reply.instruction is not None
    assert reply.instruction.kind == "ifr_popup"
    assert reply.instruction.values["altitude_ft"] <= 13000

    rb = ParsedIntent(
        intent=Intent.READBACK,
        normalized="cleared to nantucket maintain",
        readback_items=dict(reply.instruction.values),
    )
    brain.respond(rb, session, station, Weather(), state)
    assert session.phase == Phase.ENROUTE


def test_crossing_watch_emits_hold_short_once_per_strip():
    from meridianatc.atc.controller import ControllerBrain
    from meridianatc.atc.phraseology import Aircraft, Phraseology
    from meridianatc.atc.session import FlightSession
    from meridianatc.atc.speech import parse_callsign
    from meridianatc.atc.watch import CrossingWatch
    from meridianatc.navdata.db import Station
    from meridianatc.sim.source import AircraftState

    navdb = Mock()
    navdb.airport.return_value = SimpleNamespace(ident="TEST", lat=50.0, lon=3.0)
    navdb.runways.return_value = [
        SimpleNamespace(le_lat=50.0, le_lon=3.0, he_lat=50.0, he_lon=3.02,
                        width_ft=150.0, le_ident="09", he_ident="27")
    ]
    navdb.runway_strip.side_effect = lambda ident, runway: (
        {"09": "09/27", "27": "09/27"}.get(runway, runway)
    )
    navdb.runway_at.side_effect = (
        lambda ident, lat, lon, heading=None:
            "09" if abs(lat - 50.0) < 0.005 and 3.0 <= lon <= 3.02 else ""
    )
    layout = SimpleNamespace(
        to_xy=lambda lat, lon: (lon * 1000.0, lat * 1000.0),
        to_latlon=lambda x, z: (z / 1000.0, x / 1000.0),
    )
    brain = ControllerBrain(navdb, Phraseology("faa"))
    brain.staffed = lambda station: True
    brain.ground_layout = lambda ident: layout
    brain.traffic = Mock()
    brain.traffic.runway_occupied = lambda now, ignore=None, runway="": True
    brain.traffic._nearest_arrival_s = lambda flight, runway="": 1e9
    brain.traffic.ground_occupancy = lambda lay: ([], set())

    session = FlightSession(Aircraft(parse_callsign("N123")))
    session.taxi_crossings = ["09"]
    session.departure_runway = "09"

    watch = CrossingWatch(navdb, brain)
    station = Station("TEST", "GND", 121.7, "Ground")
    hold = AircraftState(latitude=50.10, longitude=3.010, on_ground=True)
    away = AircraftState(latitude=50.50, longitude=3.010, on_ground=True)

    r1 = watch.look(session, station, hold, away)
    assert r1 is not None and r1.instruction.kind == "hold_short"
    session.clear_pending()
    r2 = watch.look(session, station, hold, hold)
    assert r2 is None


def test_wake_b752_heavy_and_srs_turboprop():
    from meridianatc.atc.controller import ControllerBrain
    from meridianatc.atc.occupancy import _srs_category
    from meridianatc.atc.phraseology import Phraseology

    brain = ControllerBrain(Mock(), Phraseology())
    assert "B752" in brain._WAKE_HEAVY_LEADERS
    assert "B753" in brain._WAKE_HEAVY_LEADERS
    assert _srs_category("C208") == 1
    assert _srs_category("PC12") == 1
    assert _srs_category("BE20") == 2
    assert _srs_category("B738") == 3


def test_adsb_filters_non_aircraft_and_live_ground_range():
    from meridianatc.integrations.adsb import parse

    payload = {
        "now": 1000.0,
        "ac": [
            {"hex": "111111", "lat": 40.6, "lon": -73.7, "category": "C1", "r": "TUG1", "alt_baro": "ground", "gs": 5},
            {"hex": "222222", "lat": 40.6, "lon": -73.7, "category": "A1", "r": "TWR", "alt_baro": "ground", "gs": 0},
            {"hex": "333333", "lat": 40.6, "lon": -73.7, "squawk": "7777", "t": "C172", "alt_baro": 3000, "gs": 110},
            {"hex": "444444", "lat": 40.6, "lon": -73.7, "alt_baro": "ground", "gs": 0.2},
            {"hex": "555555", "lat": 40.6, "lon": -73.7, "t": "A320", "r": "N555JB", "flight": "JBU555", "alt_baro": 4500, "gs": 210},
        ],
    }
    parsed = parse(payload)
    assert [f.hex for f in parsed] == ["555555"]


def test_fleet_regional_and_telephony_afr_kap():
    from meridianatc.atc.fleet import REGIONAL_RUNWAY_M, classify
    from meridianatc.atc.speech import TELEPHONY
    from meridianatc.navdata.db import Runway, Station

    assert TELEPHONY["AFR"] == "Air France"
    assert TELEPHONY["KAP"] == "Cair"

    rw = Runway(
        ident="09-27", le_ident="09", he_ident="27",
        length_ft=5500.0, width_ft=100.0, surface="asphalt",
        lighted=True, closed=False,
        le_lat=41.0, le_lon=-70.0, le_heading=90.0,
        he_lat=41.0, he_lon=-69.9, he_heading=270.0,
    )
    ap = SimpleNamespace(size_rank=3, scheduled=1)
    navdb = SimpleNamespace(
        airport=lambda ident: ap,
        runways=lambda ident: [rw],
        stations=lambda ident: [Station("KMVY", "TWR", 121.4, "Vineyard")],
    )
    kind = classify(navdb, "KMVY")
    assert kind.airline is True
    assert kind.runway_m < REGIONAL_RUNWAY_M
    assert kind.regional is True


def test_navdata_transition_level_parallel_headings_and_atis():
    from meridianatc.atc.atis import AtisGenerator
    from meridianatc.atc.phraseology import Phraseology, Weather
    from meridianatc.navdata.db import Airport, NavDB, Runway, Station, transition_level

    # Valid FAA flight levels (never FL185 / FL195)
    assert transition_level(18000, 1013.25, "KJFK") == 18000
    assert transition_level(18000, 995.0, "KJFK") == 19000
    assert transition_level(18000, 955.0, "KJFK") == 20000
    assert transition_level(5000, 1013.25, "LFPG") == 6000

    # Parallel runway detection using actual TRUE headings under strong magvar (~16 deg E at KSEA)
    rw_l = Runway(
        ident="16L-34R", le_ident="16L", he_ident="34R",
        length_ft=11900.0, width_ft=150.0, surface="concrete",
        lighted=True, closed=False,
        le_lat=47.46, le_lon=-122.31, le_heading=179.0,
        he_lat=47.43, he_lon=-122.31, he_heading=359.0,
    )
    rw_r = Runway(
        ident="16R-34L", le_ident="16R", he_ident="34L",
        length_ft=8500.0, width_ft=150.0, surface="concrete",
        lighted=True, closed=False,
        le_lat=47.46, le_lon=-122.32, le_heading=179.0,
        he_lat=47.43, he_lon=-122.32, he_heading=359.0,
    )
    ap = Airport(
        "KSEA", "KSEA", "SEA", "Seattle-Tacoma", "Seattle", "large_airport",
        47.45, -122.31, 433.0, "US", "US-WA", "Seattle", 1, 5,
    )
    fake_db = NavDB.__new__(NavDB)
    fake_db.runways = lambda ident: [rw_l, rw_r]
    fake_db.airport = lambda ident: ap
    assert "16R" in fake_db.parallel_runways("KSEA", "16L")

    # CAVOK ATIS omits clouds
    fr_ap = Airport(
        "LFPG", "LFPG", "CDG", "Charles de Gaulle", "Charles de Gaulle",
        "large_airport", 49.0, 2.55, 392.0, "FR", "FR-J", "Paris", 1, 5,
    )
    atis_db = SimpleNamespace(
        airport=lambda ident: fr_ap,
        stations=lambda ident: [Station("LFPG", "TWR", 119.25, "De Gaulle")],
        station_for=lambda ident, pos: None,
        runways=lambda ident: [],
        runway_ends=lambda ident: [],
    )
    gen = AtisGenerator(
        atis_db, fr_ap, Phraseology("icao"),
        transition_altitude=5000,
    )
    text_cavok = gen.compose(
        "A",
        Weather(wind_dir=270, wind_kt=8, visibility_sm=10.0, clouds=[("FEW", 8000)]),
        ["27R"], ["27L"],
    )
    assert "CAVOK" in text_cavok
    assert "clouds" not in text_cavok.lower()


def test_weather_merge_and_fo_icing_mixture_guards():
    from meridianatc.atc.autonomous._shared import AutonomousPhase
    from meridianatc.atc.autonomous.core import AutonomousFlight
    from meridianatc.weather.metar import Weather, WeatherSample, merge_weather

    sim = Weather(wind_dir=180, wind_kt=5, visibility_sm=10.0, clouds=[], cb=False, present="")
    real = WeatherSample(Weather(clouds=[("OVC", 300)], cb=True, present="TSRA"), "metar", "TEST", "000000Z")
    merged = merge_weather(sim, real)
    # The simulator ambient feed does not publish clouds/present/CB; its
    # empty list is not a clear-sky report and must not erase the METAR's
    # IFR ceiling, thunderstorm or observation time.
    assert merged.weather.clouds == [("OVC", 300)]
    assert merged.weather.present == "TSRA"
    assert merged.weather.cb is True
    assert merged.weather.observed_utc == "000000Z"

    # Engine mixture announcement happens once per climb; icing respects 60s cooldown + 2C deadband
    fo = AutonomousFlight.__new__(AutonomousFlight)
    emitted = []
    fo._emit = lambda kind, text, key="": emitted.append((kind, text, key))
    fo._aircraft_class = "piston_single"
    fo.sim = None
    fo._dir = Mock()
    fo._dir.sim = None
    fo._dir.mixture = lambda v: True
    fo._any_engine_running = lambda st: True
    fo.state = SimpleNamespace(
        phase=AutonomousPhase.CLIMB,
        icing_said=False, icing_said_at=0.0, carb_set=False,
    )
    fo.session = SimpleNamespace(aircraft=SimpleNamespace(type_code="C172"))
    st = SimpleNamespace(
        on_ground=False, pressure_altitude_ft=5500.0, altitude_ft=5500.0,
        ambient_in_cloud=True, ambient_precip_state=0, total_air_temperature_c=2.0,
        ambient_temperature_c=2.0, engine_count=1,
    )
    fo._lean_mixture(st)
    st2 = SimpleNamespace(
        on_ground=False, pressure_altitude_ft=6500.0, altitude_ft=6500.0,
        ambient_in_cloud=True, ambient_precip_state=0, total_air_temperature_c=2.0,
        ambient_temperature_c=2.0, engine_count=1,
    )
    fo._lean_mixture(st2)
    assert [e for e in emitted if e[2] == "autonomous.engines.lean"] == [
        ("info", "Mixture leaned for altitude", "autonomous.engines.lean")
    ]

    emitted.clear()
    fo._watch_icing(st, 100.0)
    st_warm7 = SimpleNamespace(
        on_ground=False, ambient_in_cloud=True, ambient_precip_state=0,
        total_air_temperature_c=7.0, ambient_temperature_c=7.0, engine_count=1,
    )
    fo._watch_icing(st_warm7, 110.0)
    fo._watch_icing(st, 120.0)
    assert len([e for e in emitted if e[2] == "autonomous.weather.icing"]) == 1
