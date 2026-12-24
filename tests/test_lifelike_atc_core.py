"""Regression tests for the lifelike ATC core fixes.

Covers localized landing/emergency phraseology, composite MAYDAY parsing,
tower ground check-ins, runway occupancy, circuit final geometry, UNABLE /
NEGATIVE handling, speed requests, localized intent parity/readbacks,
localized go-arounds, ICAO clearances, localized pressure, ATIS materiality
and the smaller correctness fixes in this pass.
"""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from meridianatc.atc.controller import ControllerBrain
from meridianatc.atc.controller import circuit_ctl as circuit_mod
from meridianatc.atc.controller import takeoff_landing as takeoff_mod
from meridianatc.atc.intents import Intent, IntentParser, ParsedIntent, extract_hold_short
from meridianatc.atc.language import phraseology_for
from meridianatc.atc.phrasebook import LocalisedPhraseology
from meridianatc.atc.phrasebooks import BOOKS
from meridianatc.atc.phraseology import Aircraft, Phraseology, Weather
from meridianatc.atc.phraseology_fr import FrenchPhraseology
from meridianatc.atc.pilot import PilotSpeech
from meridianatc.atc.session import (
    FlightSession,
    Instruction,
    Phase,
    station_key,
)
from meridianatc.atc.speech import parse_callsign
from meridianatc.navdata.db import Station

LOCALIZED = ("fr", "es", "de", "it", "pt")


def _brain(navdb=None):
    brain = ControllerBrain(navdb if navdb is not None else Mock(), Phraseology())
    brain.staffed = lambda station: True
    return brain


def _aircraft(language: str = "en", type_code: str = "C172"):
    aircraft = Aircraft(parse_callsign("N123AB"), type_code=type_code)
    aircraft.language = language
    return aircraft


def _simple_airport(ident="TEST", lat=40.0, lon=-74.0):
    return SimpleNamespace(ident=ident, lat=lat, lon=lon, elev_ft=0.0,
                           spoken=ident, size_rank=1)


def _fake_navdb(ident="TEST"):
    airport = _simple_airport(ident)

    def airport_for(wanted):
        return airport if wanted == ident else None

    return SimpleNamespace(
        airport=airport_for,
        runways=lambda _ident: [],
        runway_ends=lambda _ident: [],
        runway_at=lambda *a, **k: "",
        at_the_runway=lambda *a, **k: True,
        station_for=lambda *a, **k: None,
        station_for_runway=lambda *a, **k: None,
        stations=lambda *a, **k: [],
        airspace_over=lambda *a, **k: [],
        circuit_data=lambda *a, **k: None,
    )


# ---------------------------------------------------------------------------
# 1. Localized landing clearances
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("language", LOCALIZED)
def test_localized_landing_clearance_accepts_traffic_and_lahso(language):
    p = phraseology_for(language)
    aircraft = _aircraft(language)
    weather = Weather(wind_dir=270, wind_kt=8)
    text = p.cleared_to_land(
        aircraft, "27", weather, hold_short="18",
        traffic="traffic, a Cessna landing runway one eight")
    assert text
    assert "cessna" in text.lower()
    assert "27" not in text or "two seven" in text.lower()

    taxi = p.cleared_to_land(
        aircraft, "27", weather, hold_short="taxiway B13",
        traffic="traffic, a Cessna crossing")
    low = taxi.lower()
    assert "hold short" not in low  # localized wording, not an English leak
    assert "bravo" in low
    assert "b13" not in low


@pytest.mark.parametrize("language", LOCALIZED)
def test_controller_landing_clearance_speaks_every_localized_language(language):
    brain = _brain(_fake_navdb())
    brain.realism = SimpleNamespace(conditional_clearances=False,
                                    tower_continue=False)
    brain.acknowledged_lahso_traffic = lambda *a, **k: (
        "traffic, a Cessna landing runway one eight")
    station = Station("TEST", "TWR", 118.1, "Tower")
    p = phraseology_for(language, "TEST")
    session = FlightSession(_aircraft(language))
    session.phase = Phase.APPROACH
    session.arrival_runway = "27"
    parsed = ParsedIntent(Intent.REQUEST_LANDING, normalized="inbound for landing")
    state = SimpleNamespace(on_ground=False, has_position=False)
    reply = brain._issue_landing(session, station, Weather(wind_dir=270, wind_kt=8),
                                 p, parsed, state)
    assert reply.speak
    assert "cessna" in reply.text.lower()
    assert session.cleared_landing is True


# ---------------------------------------------------------------------------
# 2. Localized emergency priority
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("language", LOCALIZED)
@pytest.mark.parametrize("nature,word", [
    ("fire", {"fr": "évacu", "es": "evacuar", "de": "evaku",
              "it": "evacuer", "pt": "evacuar"}),
    ("medical", {"fr": "médicale", "es": "médica", "de": "medizin",
                 "it": "medica", "pt": "médica"}),
    ("gear", {"fr": "train", "es": "tren", "de": "fahrwerk",
              "it": "carrello", "pt": "trem"}),
    ("fuel", {"fr": "retard", "es": "demora", "de": "verzögerung",
              "it": "ritardo", "pt": "demora"}),
])
def test_localized_emergency_priority_has_nature_clause(language, nature, word):
    p = phraseology_for(language)
    text = p.emergency_priority(
        _aircraft(language), "27", nature=nature,
        equipment=nature != "medical")
    assert word[language] in text.lower()


# ---------------------------------------------------------------------------
# 3. Composite MAYDAY / PAN
# ---------------------------------------------------------------------------

def test_composite_mayday_is_an_emergency_not_details_roger():
    parser = IntentParser(["Speedbird 123", "Speedbird one two three"])
    parsed = parser.parse(
        "Mayday mayday mayday, Speedbird 123, engine fire, "
        "150 souls on board, two hours fuel", "en")
    assert parsed.intent is Intent.EMERGENCY
    assert parsed.get("souls") == 150
    assert parsed.get("fuel_minutes") == 120

    brain = _brain(_fake_navdb("KJFK"))
    session = FlightSession(_aircraft("en"))
    session.arrival_runway = "27"
    station = Station("KJFK", "APP", 127.4, "Approach")
    reply = brain.respond(parsed, session, station, Weather(),
                          state=SimpleNamespace(on_ground=False, has_position=False))
    assert session.emergency == "emergency"
    assert session.emergency_detail == "fire"
    assert session.emergency_details == {"souls": 150, "fuel_minutes": 120}
    assert "priority" in reply.text.lower()
    assert "evacuate" in reply.text.lower()


def test_composite_mayday_is_an_emergency_in_localized_languages():
    parser = IntentParser(["Speedbird 123", "Speedbird one two three"])
    esp = parser.parse(
        "Mayday mayday mayday, Speedbird 123, fuego en el motor, "
        "ciento cincuenta personas a bordo, dos horas de combustible", "es")
    assert esp.intent is Intent.EMERGENCY
    assert esp.get("souls") == 150
    assert esp.get("fuel_minutes") == 120

    brain = _brain(_fake_navdb("LEMD"))
    session = FlightSession(_aircraft("es"))
    session.arrival_runway = "27"
    station = Station("LEMD", "APP", 120.2, "Madrid Approach")
    reply = brain.respond(esp, session, station, Weather(),
                          state=SimpleNamespace(on_ground=False, has_position=False))
    assert session.emergency == "emergency"
    assert session.emergency_detail == "fire"
    assert "prioridad" in reply.text.lower()
    assert "evacuar" in reply.text.lower()

    for language, text in (
        ("fr", "Mayday mayday mayday, Speedbird 123, cent cinquante "
               "personnes a bord, deux heures de carburant"),
        ("de", "Mayday mayday mayday, Speedbird 123, einhundertfunfzig "
               "Personen an bord, zwei Stunden Kraftstoff"),
        ("it", "Mayday mayday mayday, Speedbird 123, centocinquanta "
               "persone a bordo, due ore di carburante"),
        ("pt", "Mayday mayday mayday, Speedbird 123, cento e cinquenta "
               "pessoas a bordo, duas horas de combustivel"),
    ):
        parsed = parser.parse(text, language)
        assert parsed.intent is Intent.EMERGENCY, language
        assert parsed.get("souls") == 150, language
        assert parsed.get("fuel_minutes") == 120, language


# ---------------------------------------------------------------------------
# 4. Tower ground check-in
# ---------------------------------------------------------------------------

def test_tower_check_in_on_ground_gives_field_info_not_takeoff():
    brain = _brain(_fake_navdb("KTEST"))
    brain.realism = SimpleNamespace(tower_continue=False,
                                    conditional_clearances=False,
                                    ifr_departure=False, delays=True)
    station = Station("KTEST", "TWR", 118.1, "Tower")
    session = FlightSession(_aircraft())
    session.phase = Phase.HOLDING_SHORT
    session.departure_runway = "27"
    parsed = ParsedIntent(Intent.CHECK_IN,
                          normalized="tower cessna one two three with you")
    weather = Weather(wind_dir=270, wind_kt=10,
                      altimeter_inhg=29.92, qnh_hpa=1013.25)
    state = SimpleNamespace(on_ground=True, ground_speed_kt=0.0,
                            has_position=True, latitude=40.0, longitude=-74.0)
    reply = brain._tower(parsed, session, station, weather,
                         brain.for_station(station), state)
    low = reply.text.lower()
    assert "cleared for takeoff" not in low
    assert "runway two seven" in low
    assert "wind two seven zero" in low
    assert "altimeter two niner niner two" in low
    assert "report ready for departure" in low
    assert session.cleared_takeoff is False
    assert session.pending is None


# ---------------------------------------------------------------------------
# 5. Runway occupancy and anticipated separation
# ---------------------------------------------------------------------------

def test_takeoff_is_not_cleared_to_line_up_on_an_occupied_runway():
    brain = _brain(_fake_navdb())
    brain.realism = SimpleNamespace(conditional_clearances=True,
                                    ifr_departure=False, delays=True)
    brain._below_vmc = lambda *a, **k: None
    brain._runway_blocked = lambda *a, **k: True
    brain.landing_on_top = lambda *a, **k: None
    brain._wake_delay_s = lambda *a, **k: 0.0
    brain.departure_conflicts = lambda *a, **k: []
    brain.runway_occupants = lambda *a, **k: [
        SimpleNamespace(
            written="N456",
            contact=SimpleNamespace(type_code="C172"),
            describe=lambda language="en": "a Cessna")]
    station = Station("TEST", "TWR", 118.1, "Tower")
    session = FlightSession(_aircraft())
    session.phase = Phase.HOLDING_SHORT
    session.departure_runway = "27"
    parsed = SimpleNamespace(intent=Intent.REQUEST_TAKEOFF,
                             get=lambda key, default=None: default)
    reply = brain._issue_takeoff(session, station, Weather(),
                                 brain.for_station(station), parsed)
    low = reply.text.lower()
    assert "line up" not in low
    assert "cleared for takeoff" not in low
    assert "hold position" in low
    assert session.lined_up is False
    assert session.cleared_runway == ""
    assert session.held_for_departure_release is True


def test_anticipated_separation_only_for_a_departing_occupant(monkeypatch):
    brain = _brain(_fake_navdb())
    brain.realism = SimpleNamespace(conditional_clearances=True)
    brain._lahso_landing = lambda *a, **k: None
    final = SimpleNamespace(course=270.0, distance=lambda state: 6.0)
    monkeypatch.setattr(takeoff_mod, "final_for", lambda *a, **k: final)
    station = Station("TEST", "TWR", 118.1, "Tower")
    airport = SimpleNamespace(ident="TEST", lat=40.0, lon=-74.0, elev_ft=0.0)
    p = Phraseology("faa")

    rollout = SimpleNamespace(
        contact=SimpleNamespace(heading=270.0, type_code="C172",
                                phase="landed", arriving=True, observed=False),
        along_nm=0.1, moving=True, written="N999",
        describe=lambda language="en": "a Cessna")
    brain.runway_occupants = lambda *a, **k: [rollout]
    session = FlightSession(_aircraft())
    reply = brain.landing_or_withheld(session, station, Weather(), p,
                                      airport, "27")
    assert "cleared to land" not in reply.text.lower()
    assert session.landing_anticipated == ""
    assert session.landing_withheld is True

    departing = SimpleNamespace(
        contact=SimpleNamespace(heading=270.0, type_code="B738",
                                phase="takeoff", arriving=False, observed=False),
        along_nm=0.1, moving=True, written="N888",
        describe=lambda language="en": "a Boeing")
    brain.runway_occupants = lambda *a, **k: [departing]
    session2 = FlightSession(_aircraft())
    reply = brain.landing_or_withheld(session2, station, Weather(), p,
                                      airport, "27")
    assert "cleared to land" in reply.text.lower()
    assert "departing prior to your arrival" in reply.text.lower()
    assert session2.landing_anticipated == "N888"


# ---------------------------------------------------------------------------
# 6. VFR final geometry
# ---------------------------------------------------------------------------

def _circuit_brain(monkeypatch, *, distance, in_cone, re_established=True):
    brain = _brain(_fake_navdb())
    brain.realism = SimpleNamespace(delays=False)
    fake_final = SimpleNamespace(
        distance=lambda state: state.distance_nm,
        in_cone=lambda state, within, aligned=True: state.in_cone)
    monkeypatch.setattr(circuit_mod, "final_for", lambda *a, **k: fake_final)
    brain._circuit_at = lambda *a, **k: None
    brain._where_in = lambda *a, **k: None
    brain._pattern_direction = lambda *a, **k: "left"
    brain._station_name = lambda *a, **k: "Tower"
    brain._traffic_ahead = lambda *a, **k: []
    brain.re_established = lambda *a, **k: re_established
    cleared = []
    brain._clear_the_circuit = lambda *a, **k: (
        cleared.append(True) or ReplyForTest("CLEARED"))
    return brain, cleared, fake_final


class ReplyForTest:
    """A minimal stand-in for a Reply in circuit tests."""

    def __init__(self, text):
        self.text = text
        self.speak = bool(text)
        self.instruction = None
        self.handoff_to = None


def _run_final_call(brain, *, going_around=False):
    station = Station("TEST", "TWR", 118.1, "Tower")
    session = FlightSession(_aircraft())
    session.arrival_runway = "27"
    session.going_around = going_around
    session.phase = Phase.APPROACH
    parsed = ParsedIntent(Intent.POSITION_REPORT, normalized="final",
                          values={"pattern_leg": "final"})
    state = SimpleNamespace(
        has_position=True, on_ground=False, descending=True,
        distance_nm=3.0, in_cone=True, distance_to=lambda lat, lon: 3.0)
    return brain._work_the_circuit(session, station, Weather(),
                                   Phraseology(), parsed, state), session


@pytest.mark.parametrize("distance,in_cone", [(15.0, True), (3.0, False)])
def test_distant_or_outside_final_report_gets_report_not_clearance(
        monkeypatch, distance, in_cone):
    brain, cleared, fake_final = _circuit_brain(
        monkeypatch, distance=distance, in_cone=in_cone)

    def _run():
        station = Station("TEST", "TWR", 118.1, "Tower")
        session = FlightSession(_aircraft())
        session.arrival_runway = "27"
        session.phase = Phase.APPROACH
        parsed = ParsedIntent(Intent.POSITION_REPORT, normalized="final",
                              values={"pattern_leg": "final"})
        state = SimpleNamespace(
            has_position=True, on_ground=False, descending=True,
            distance_nm=distance, in_cone=in_cone,
            distance_to=lambda lat, lon: distance)
        return brain._work_the_circuit(session, station, Weather(),
                                       Phraseology(), parsed, state), session

    reply, session = _run()
    assert not cleared
    assert session.cleared_landing is False
    low = reply.text.lower()
    assert "continue approach" in low or "report" in low
    assert "cleared to land" not in low


def test_near_final_report_clears_and_requires_re_established(monkeypatch):
    brain, cleared, fake_final = _circuit_brain(
        monkeypatch, distance=3.0, in_cone=True, re_established=False)
    reply, session = _run_final_call(brain, going_around=True)
    assert not cleared
    assert "cleared to land" not in reply.text.lower()

    brain2, cleared2, _ = _circuit_brain(
        monkeypatch, distance=3.0, in_cone=True, re_established=True)
    reply2, session2 = _run_final_call(brain2, going_around=True)
    assert cleared2
    assert "CLEARED" in reply2.text


# ---------------------------------------------------------------------------
# 7. UNABLE / NEGATIVE to an ordinary pending instruction
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("kind,values", [
    ("line_up_and_wait", {"runway": "27"}),
    ("takeoff_clearance", {"runway": "27"}),
    ("landing_clearance", {"runway": "27"}),
    ("hold_short", {"runway": "27", "hold_short": "27"}),
    ("heading", {"heading": 90}),
])
def test_unable_or_negative_settles_and_reverts_pending_instruction(kind, values):
    station = Station("TEST", "CTR", 124.5, "Test Center")
    brain = _brain()
    p = brain.for_station(station, "en")
    session = FlightSession(_aircraft())
    session.lined_up = True
    session.cleared_takeoff = True
    session.cleared_landing = True
    session.cleared_runway = "27"
    session.phase = Phase.TAKEOFF
    session.remember(Instruction(kind, station_key(station), "x", dict(values)))
    parsed = SimpleNamespace(intent=Intent.UNABLE, readback_items={})
    reply = brain._settle_pending(parsed, session, station, p)
    assert reply is not None
    assert session.pending is None
    low = reply.text.lower()
    assert "read back" not in low
    assert "roger" not in low
    if kind == "line_up_and_wait":
        assert session.lined_up is False
        assert session.cleared_runway == ""
        assert "hold position" in low
    elif kind == "takeoff_clearance":
        assert session.cleared_takeoff is False
        assert session.cleared_runway == ""
        assert "cancel takeoff" in low
    elif kind == "landing_clearance":
        assert session.cleared_landing is False
        assert session.cleared_runway == ""
        assert "continue approach" in low
    elif kind == "hold_short":
        assert session.cleared_runway == ""
        assert "hold position" in low
    else:
        assert "intentions" in low


def test_negative_also_refuses_a_pending_landing_clearance():
    station = Station("TEST", "TWR", 118.1, "Tower")
    brain = _brain()
    p = brain.for_station(station, "en")
    session = FlightSession(_aircraft())
    session.cleared_landing = True
    session.cleared_runway = "27"
    session.remember(Instruction(
        "landing_clearance", station_key(station), "cleared to land",
        {"runway": "27"}))
    reply = brain._settle_pending(
        SimpleNamespace(intent=Intent.NEGATIVE, readback_items={}),
        session, station, p)
    assert reply is not None
    assert session.cleared_landing is False
    assert session.pending is None
    assert "read back" not in reply.text.lower()


# ---------------------------------------------------------------------------
# 8. Speed requests
# ---------------------------------------------------------------------------

def _speed_setup():
    brain = _brain()
    station = Station("TEST", "CTR", 124.5, "Test Center")
    session = FlightSession(_aircraft())
    session.phase = Phase.ENROUTE
    p = brain.for_station(station, "en")
    return brain, station, session, p


def _speed_asked(knots):
    return SimpleNamespace(get=lambda key, default=None: {
        "speed_kt": knots}.get(key, default))


def test_numeric_speed_request_issues_and_stores_a_restriction():
    brain, station, session, p = _speed_setup()
    state = SimpleNamespace(altitude_ft=15000.0, indicated_airspeed_kt=250.0,
                            has_position=False)
    reply = brain._answer_speed(_speed_asked(210), session, station, p, state)
    assert "reduce speed to two one zero knots" in reply.text.lower()
    assert session.assigned_speed_kt == 210.0
    assert session.speed_given == "requested"
    assert session.pending is not None
    assert session.pending.values["speed_kt"] == 210


def test_speed_request_respects_the_below_10000_limit():
    brain, station, session, p = _speed_setup()
    low = SimpleNamespace(altitude_ft=5000.0, indicated_airspeed_kt=220.0,
                          has_position=False)
    reply = brain._answer_speed(_speed_asked(300), session, station, p, low)
    assert "unable" in reply.text.lower()
    assert "250" in reply.text.lower()
    assert session.pending is None
    assert session.assigned_speed_kt is None

    reply = brain._answer_speed(_speed_asked(210), session, station, p, low)
    assert "unable" not in reply.text.lower()
    assert session.assigned_speed_kt == 210.0


def test_own_speed_lifts_a_restriction_but_not_the_regulatory_limit():
    brain, station, session, p = _speed_setup()
    high = SimpleNamespace(altitude_ft=15000.0, indicated_airspeed_kt=250.0,
                           has_position=False)
    session.speed_given = "pattern"
    session.assigned_speed_kt = 140.0
    reply = brain._answer_speed(_speed_asked(0), session, station, p, high)
    assert ("resume normal speed" in reply.text.lower()
            or "no speed restrictions" in reply.text.lower())
    assert session.speed_lifted is True
    assert session.assigned_speed_kt is None

    session2 = FlightSession(_aircraft())
    session2.phase = Phase.ENROUTE
    low = SimpleNamespace(altitude_ft=5000.0, indicated_airspeed_kt=220.0,
                          has_position=False)
    reply = brain._answer_speed(_speed_asked(0), session2, station, p, low)
    assert "unable" in reply.text.lower()
    assert "250" in reply.text.lower()
    assert "resume normal speed" not in reply.text.lower()


# ---------------------------------------------------------------------------
# 9. Localized intents parity and wrong readbacks
# ---------------------------------------------------------------------------

_MISSING_INTENTS = {
    "es": {
        "request_position": "solicito mi posicion",
        "open_flight_plan": "abrir plan de vuelo",
        "close_flight_plan": "cerrar plan de vuelo",
        "request_weather": "solicito el metar",
        "report_lined_up": "alineado",
        "report_runway_vacated": "pista libre",
        "report_leaving": "abandonando la zona",
        "emergency_details": "personas a bordo",
    },
    "de": {
        "request_position": "erbitte meine position",
        "open_flight_plan": "Flugplan öffnen",
        "close_flight_plan": "Flugplan schließen",
        "request_weather": "erbitte das metar",
        "report_lined_up": "aufgerollt",
        "report_runway_vacated": "Piste geräumt",
        "report_leaving": "verlasse die Kontrollzone",
        "emergency_details": "Personen an bord",
    },
    "it": {
        "request_position": "chiedo la mia posizione",
        "open_flight_plan": "aprire piano di volo",
        "close_flight_plan": "chiudere piano di volo",
        "request_weather": "chiedo il metar",
        "report_lined_up": "allineato",
        "report_runway_vacated": "pista libera",
        "report_leaving": "lascio la zona",
        "emergency_details": "persone a bordo",
    },
    "pt": {
        "request_position": "peco a minha posicao",
        "open_flight_plan": "abrir plano de voo",
        "close_flight_plan": "fechar plano de voo",
        "request_weather": "peco o metar",
        "report_lined_up": "alinhado",
        "report_runway_vacated": "pista livre",
        "report_leaving": "deixo a zona",
        "emergency_details": "pessoas a bordo",
    },
}


@pytest.mark.parametrize("language", ["es", "de", "it", "pt"])
def test_localized_parser_understands_the_missing_core_calls(language):
    parser = IntentParser()
    for expected, text in _MISSING_INTENTS[language].items():
        assert parser.parse(text, language).intent.value == expected, (
            language, expected, text)


@pytest.mark.parametrize("language,text", [
    ("fr", "nous maintenons le niveau de vol 120"),
    ("es", "mantenemos nivel de vuelo 120"),
    ("de", "wir halten Flugfläche 120"),
    ("it", "manteniamo livello di volo 120"),
    ("pt", "mantemos nivel de voo 120"),
])
def test_wrong_maintain_readback_is_corrected_not_insisted_on(language, text):
    parser = IntentParser()
    parsed = parser.parse(text, language)
    assert parsed.intent is Intent.READBACK
    assert parsed.get("altitude_ft") == 12000

    station = Station("TEST", "CTR", 124.5, "Test Center")
    brain = _brain()
    session = FlightSession(_aircraft(language))
    session.remember(Instruction(
        "altitude", station_key(station), "climb and maintain one zero thousand",
        {"altitude_ft": 10000}))
    reply = brain.respond(parsed, session, station, Weather())
    assert reply.speak
    assert session.pending is not None
    assert session.pending.attempts == 1


# ---------------------------------------------------------------------------
# 10. Localized go-around reason insertion
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("language", LOCALIZED)
def test_localized_order_go_around_inserts_the_reason_once(language):
    from meridianatc.atc.traffic import runway_traffic

    brain = _brain()
    brain.runway_occupants = lambda *a, **k: [SimpleNamespace(written="N999")]
    brain.go_around_altitude = lambda *a, **k: 3000.0
    brain._transition_altitude = lambda *a: 5000
    brain.approach_data = {}
    p = phraseology_for(language)
    airport = SimpleNamespace(ident="TEST")
    station = Station("TEST", "TWR", 118.1, "Tower")
    session = FlightSession(_aircraft(language))
    session.ifr = True
    session.arrival_runway = "27"
    session.phase = Phase.LANDING
    reply = brain.order_go_around(session, station, Weather(), p, airport,
                                  "runway_incursion")
    reason = runway_traffic(language)
    assert reason
    assert reply.text.count(reason) == 1
    assert reply.text.count(session.aircraft.spoken(True)) == 1


# ---------------------------------------------------------------------------
# 11. ICAO clearance wording and localized route wording
# ---------------------------------------------------------------------------

def test_icao_ifr_clearance_says_expect_cruise_and_flight_planned_route():
    p = Phraseology("icao")
    text = p.ifr_clearance(
        _aircraft(), "Tower", "Boston",
        route=p.ROUTE_RADAR_VECTORS, initial_altitude=5000,
        cruise_altitude=12000, expect_minutes=12, squawk="1200")
    low = text.lower()
    assert "flight planned route" in low
    assert "as filed" not in low
    assert "expect" in low
    assert "minutes after departure" in low
    faa = Phraseology("faa")
    assert faa.ROUTE_RADAR_VECTORS == "radar vectors, then as filed"
    assert "flight planned route" not in faa.ROUTE_RADAR_VECTORS


@pytest.mark.parametrize("language", ["es", "de", "it", "pt"])
def test_localized_route_wording_is_not_radar_vectors_for_as_filed(language):
    p = phraseology_for(language)
    assert p.ROUTE_AS_FILED
    assert p.ROUTE_AS_FILED != p.ROUTE_RADAR_VECTORS


# ---------------------------------------------------------------------------
# 12. Localized pressure at US fields
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("language", ["es", "de", "it", "pt"])
def test_localized_vfr_release_at_us_field_uses_altimeter_inches(language):
    from meridianatc.atc.language import phraseology_for as phrase_for

    brain = _brain(_fake_navdb("KMIA"))
    brain.realism = SimpleNamespace(special_vfr=False)
    station = Station("KMIA", "DEL", 121.7, "Miami Delivery")
    p = phrase_for(language, "KMIA")
    aircraft = _aircraft(language)
    session = FlightSession(aircraft)
    session.ifr = False
    weather = Weather(wind_dir=90, wind_kt=5,
                      altimeter_inhg=29.92, qnh_hpa=1013.24)
    reply = brain._issue_vfr_release(session, station, p, None, weather)
    low = reply.text.lower()
    assert "qnh 30" not in low
    assert "qnh" not in low
    assert ("altímetro" in low or "altimeter" in low
            or "altimetro" in low)
    assert abs(reply.instruction.values["altimeter"] - 29.92) < 0.001
    said = PilotSpeech(language, p).vfr_release(
        aircraft, squawk=session.squawk, ceiling_ft=2500.0,
        pressure=reply.instruction.values["altimeter"])
    heard = IntentParser().parse(said, language)
    assert abs(heard.get("altimeter") - 29.92) < 0.01
    assert heard.get("squawk") == session.squawk


# ---------------------------------------------------------------------------
# ATIS: gusts, present weather, CB and vicinity remarks
# ---------------------------------------------------------------------------

def _atis_generator():
    from meridianatc.atc.atis import AtisGenerator

    airport = SimpleNamespace(ident="KTEST", spoken="Test", dialect="faa",
                              lat=40.0, lon=-74.0)
    db = SimpleNamespace(
        airport=lambda ident: airport,
        runways=lambda ident: [],
        runway_ends=lambda ident: [],
        stations=lambda ident: [],
        station_for=lambda ident, position: None,
    )
    generator = AtisGenerator(db, airport, Phraseology("faa"))
    generator._runway_choice = lambda weather, departing=False: ("27",)
    return generator


def test_atis_reissues_for_gusts_present_weather_and_cb_only_changes():
    generator = _atis_generator()
    base = dict(altimeter_inhg=29.92, qnh_hpa=1013.25, wind_dir=270,
                wind_kt=10, gust_kt=0.0, visibility_sm=10.0,
                clouds=[], temperature_c=18.0)
    calm = Weather(**base)
    gusty = Weather(**{**base, "gust_kt": 25.0})
    assert generator._materially_changed(calm, gusty)
    ts = Weather(**{**base, "present": "TSRA"})
    assert generator._materially_changed(calm, ts)
    cb = Weather(**{**base, "cb": True})
    assert generator._materially_changed(calm, cb)

    first = generator.update(calm)
    gust_letter = generator.update(gusty)
    assert gust_letter.letter != first.letter
    ts_letter = generator.update(Weather(**{**base, "gust_kt": 25.0,
                                            "present": "TSRA"}))
    assert ts_letter.letter != gust_letter.letter
    cb_letter = generator.update(Weather(**{**base, "gust_kt": 25.0,
                                            "present": "TSRA", "cb": True}))
    assert cb_letter.letter != ts_letter.letter


def test_atis_vicinity_weather_does_not_make_runways_wet():
    from meridianatc.atc.atis import AtisGenerator

    assert AtisGenerator._remarks(Weather(present="VCSH", temperature_c=18.0)) == []
    assert AtisGenerator._remarks(Weather(present="VCRA", temperature_c=18.0)) == []
    assert "runways wet" in AtisGenerator._remarks(
        Weather(present="-SHRA", temperature_c=18.0))


# ---------------------------------------------------------------------------
# Quick correctness fixes
# ---------------------------------------------------------------------------

def test_ifr_clearance_stores_the_computed_default_cruise():
    from meridianatc.atc.controller.clearance import ClearanceMixin

    ctl = ClearanceMixin.__new__(ClearanceMixin)
    ctl.navdb = SimpleNamespace(
        airport=lambda ident: SimpleNamespace(ident="KJFK"),
        station_for=lambda *a: None)
    ctl.realism = SimpleNamespace(ifr_departure=True)
    ctl._departure_runway = lambda airport, weather: "09"
    ctl._planned_sid = lambda airport, weather: ""
    ctl._fms_sid = lambda airport, runway: ""
    ctl._departure_altitudes = lambda *a: (5000, 10)
    ctl._sid_for_runway = lambda *a: ""
    ctl._transition_altitude = lambda airport: 18000
    ctl._station_name = lambda station, p: ""
    ctl._plan_idents = lambda: ()
    ctl._default_cruise = lambda session: 9000
    session = FlightSession(_aircraft())
    session.destination = None
    session.destination_input = "BOS"
    session.cruise_altitude_ft = 0.0
    session.initial_altitude_ft = 0.0
    station = Station("KJFK", "DEL", 121.7, "Delivery")
    ctl._issue_clearance(session, station, None, Phraseology("faa"))
    assert session.cruise_altitude_ft == 9000.0


def test_runway_change_records_landing_and_departure_separately():
    brain = _brain()
    airport = SimpleNamespace(ident="KJFK")
    weather = Weather()
    brain._record_runway_change(airport, weather, False, "27R", "09R")
    brain._record_runway_change(airport, weather, True, "27L", "09L")
    assert brain.runway_changes["KJFK"] == ("27R", "09R")
    assert brain.runway_changes_by_direction[("KJFK", False)] == ("27R", "09R")
    assert brain.runway_changes_by_direction[("KJFK", True)] == ("27L", "09L")


def test_low_speed_rejected_takeoff_starts_the_abort_watch():
    from meridianatc.atc.departure import DepartureWatch

    brain = _brain(_fake_navdb())
    station = Station("KTEST", "TWR", 118.1, "Tower")
    session = FlightSession(_aircraft())
    session.phase = Phase.TAKEOFF
    session.departure_runway = "04"
    session.cleared_takeoff = True
    session.cleared_takeoff_at = 50.0
    parsed = SimpleNamespace(intent=Intent.REJECTED_TAKEOFF)
    state = SimpleNamespace(on_ground=True, ground_speed_kt=0.0)
    reply = brain._tower(parsed, session, station, Weather(),
                         brain.for_station(station), state)
    assert reply.speak
    assert session.rejected_takeoff is True
    assert "hold position" in reply.text.lower()
    assert session.cleared_takeoff is True

    watch = DepartureWatch.__new__(DepartureWatch)
    watch.navdb = SimpleNamespace(
        airport=lambda ident: SimpleNamespace(ident="KTEST"))
    watch.brain = Mock()
    watch.brain._issue_taxi_in = Mock(return_value="ROUTE")
    watch._rolled_for = 0.0
    watch._stopped_since = 0.0
    stopped = SimpleNamespace(ground_speed_kt=0.0, on_ground=True,
                              has_position=True, latitude=40.0,
                              longitude=-74.0, altitude_ft=10.0,
                              heading_true=40.0)
    with patch("meridianatc.atc.occupancy.on_the_runway",
               return_value=[object()]):
        assert watch._vacate_the_stopped(
            session, station, stopped, 100.0, lambda ident: None, "en") is None
        result = watch._vacate_the_stopped(
            session, station, stopped,
            100.0 + DepartureWatch.ABORT_AFTER_S + 1.0,
            lambda ident: None, "en")
    assert result == "ROUTE"
    assert session.cleared_takeoff is False
    watch.brain._issue_taxi_in.assert_called_once()


def test_taxiway_lahso_readback_checks_the_taxiway_and_corrects_its_wording():
    assert extract_hold_short("holding short of taxiway bravo one three") == "B13"
    assert extract_hold_short("holding short of taxiway charlie one three") == "C13"
    assert extract_hold_short("holding short of runway one eight") == "18"

    station = Station("KTEST", "TWR", 118.1, "Tower")
    brain = _brain()
    p = brain.for_station(station, "en")
    session = FlightSession(_aircraft())
    values = {"runway": "27", "lahso_runway": "taxiway B13",
              "hold_short": "B13", "lahso_lat": 40.0, "lahso_lon": -74.0,
              "lahso_distance_nm": 0.5}
    session.remember(Instruction(
        "landing_clearance", station_key(station),
        "runway 27 cleared to land, hold short of taxiway Bravo one three",
        values))
    parsed = ParsedIntent(
        Intent.READBACK, normalized="holding short of taxiway charlie one three",
        readback_items={"runway": "27", "hold_short": "C13"})
    reply = brain.respond(parsed, session, station, Weather())
    assert reply is not None
    low = reply.text.lower()
    assert "taxiway bravo one three" in low
    assert "runway bravo" not in low
    assert session.pending is not None

    parsed.readback_items = {"runway": "27", "hold_short": "B13"}
    reply = brain.respond(parsed, session, station, Weather())
    assert reply is not None
    assert session.pending is None
    assert session.lahso_runway == "taxiway B13"


def test_cross_at_does_not_say_at_at():
    p = Phraseology()
    assert "at at" not in p.cross_at("ABC", 5000, at_or_above=True).lower()
    assert "at or above" in p.cross_at("ABC", 5000, at_or_above=True).lower()
    assert "at or below" in p.cross_at("ABC", 5000, at_or_below=True).lower()
    for language in ("es", "de", "it", "pt"):
        text = phraseology_for(language).cross_at(
            "ABC", 5000, at_or_above=True)
        low = text.lower()
        assert " a a " not in low
        assert " in auf " not in low


def test_climb_steps_are_realistic_in_the_flight_levels():
    from meridianatc.atc.climb import centre_step

    brain = _brain()
    session = FlightSession(_aircraft(type_code="B738"))
    session.departure = SimpleNamespace(ident="EGLL")
    session.cruise_altitude_ft = 35000.0
    state = SimpleNamespace(altitude_ft=20000.0, has_position=False,
                            track_true=90.0)
    nxt = brain._next_level_up(session, state)
    assert 20000.0 < nxt <= 22000.0
    assert nxt != 35000.0
    intermediate = centre_step("Boston Center", 24000.0, 24000.0, 35000.0)
    assert 24000.0 < intermediate < 35000.0


def test_vfr_diversion_uses_vfr_wording_not_an_ifr_clearance():
    brain = _brain()
    session = FlightSession(_aircraft())
    session.ifr = False
    session.phase = Phase.ENROUTE
    target = SimpleNamespace(ident="KABC", spoken="Alpha", lat=41.0, lon=-73.0)
    brain._airport_named = lambda parsed: target
    station = Station("KTEST", "TWR", 118.1, "Tower")
    p = Phraseology("icao")
    parsed = SimpleNamespace(text="request divert to KABC")
    state = SimpleNamespace(altitude_ft=3000.0)
    reply = brain._divert(parsed, session, station, p, state, back=False)
    low = reply.text.lower()
    assert "cleared to" not in low
    assert "direct alpha" in low
    assert "vfr" in low
    assert "discretion" in low
    assert session.destination is target
    assert session.pending is None


def test_intercept_clearance_carries_circle_and_non_faa_maintain():
    aircraft = _aircraft()
    faa = Phraseology("faa")
    text = faa.intercept_clearance(
        aircraft, 270, "left", "RNAV Z", "27",
        maintain_ft=3000, localizer=False,
        circle="circle to land runway 09")
    low = text.lower()
    assert "maintain three thousand until established on the final approach course" in low
    assert "cleared rnav z runway two seven approach" in low
    assert "circle to land runway 09" in low
    assert low.index("maintain") < low.index("cleared")

    icao = Phraseology("icao")
    text = icao.intercept_clearance(
        aircraft, 270, "left", "RNAV Z", "27",
        maintain_ft=3000, localizer=False,
        circle="circle to land runway 09")
    low = text.lower()
    assert "maintain three thousand" in low
    assert "until established on the final approach course" in low
    assert "cleared rnav z approach runway two seven" in low
    assert "circle to land runway 09" in low
    assert "report established" in low

    fr = FrenchPhraseology()
    text = fr.intercept_clearance(
        aircraft, 270, "left", "RNAV Z", "27",
        maintain_ft=3000, localizer=False,
        circle="suivie d'une MVL piste 09")
    low = text.lower()
    assert "maintenez" in low
    assert "localizer" not in low
    assert "mvl" in low
    assert low.index("maintenez") < low.index("autorisé")


@pytest.mark.parametrize("language", ["es", "de", "it", "pt"])
def test_localized_cleared_approach_orders_altitude_and_uses_right_reference(language):
    p = phraseology_for(language)
    aircraft = _aircraft(language)
    rnav = p.cleared_approach(
        aircraft, "RNAV Z", "27", maintain_ft=3000)
    low = rnav.lower()
    assert "localiz" not in low
    verb = {"es": "mantenga", "de": "halten", "it": "mantenga",
            "pt": "mantenha"}[language]
    clearance = {"es": "autorizado", "de": "freigabe", "it": "autorizzato",
                 "pt": "autorizado"}[language]
    assert low.index(verb) < low.index(clearance)
    ils = p.cleared_approach(aircraft, "ILS", "27", maintain_ft=3000).lower()
    assert "localiz" in ils
    ic = p.intercept_clearance(
        aircraft, 270, "left", "RNAV Z", "27",
        maintain_ft=3000, localizer=False,
        circle="circle to land runway 09")
    low_ic = ic.lower()
    assert "localiz" not in low_ic
    assert "circle to land runway 09" in low_ic
