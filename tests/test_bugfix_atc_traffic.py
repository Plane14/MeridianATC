"""Regression tests for Batch 3 (ATC & Traffic) bug fixes."""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from meridianatc.atc.arrival import CLEARED_APPROACH_KEY, ArrivalWatch
from meridianatc.atc.callsigns import every_language
from meridianatc.atc.controller import ControllerBrain, Reply
from meridianatc.atc.final import Final
from meridianatc.atc.holds import Hold
from meridianatc.atc.intents import Intent, ParsedIntent
from meridianatc.atc.lahso import Crossing
from meridianatc.atc.occupancy import OnRunway
from meridianatc.atc.phraseology import Aircraft, Weather
from meridianatc.atc.session import (
    FlightSession,
    Instruction,
    Phase,
    clear_landing_clearance,
)
from meridianatc.atc.traffic import Flight, TrafficInjector, UserAircraft
from meridianatc.navdata.build import haversine_nm, project
from meridianatc.navdata.db import transition_level


def _aircraft(callsign: str = "BAW123", type_code: str = "B738",
              dialect: str = "icao") -> Aircraft:
    forms = every_language(callsign, type_code, dialect=dialect)
    return Aircraft(forms["en"], type_code, "", callsigns=forms,
                    wake_every=(dialect == "faa"))


def _station(ident: str, position: str, mhz: float, callsign: str,
             *, is_controller: bool = True):
    return SimpleNamespace(
        ident=ident,
        position=position,
        mhz=mhz,
        callsign=callsign,
        facility=callsign.split()[0],
        is_controller=is_controller,
        callsign_in=lambda lang, short=False: callsign,
    )


def _airport(ident: str, lat: float, lon: float, elev_ft: float = 100.0,
             name: str = ""):
    spoken = name or ident
    return SimpleNamespace(
        ident=ident, name=spoken, spoken=spoken,
        lat=lat, lon=lon, elev_ft=elev_ft,
    )


def _navdb(airports: dict | None = None, stations: dict | None = None,
           strips: dict | None = None):
    airports = airports or {}
    stations = stations or {}
    strips = strips or {}
    return SimpleNamespace(
        airport=lambda ident: airports.get(ident),
        stations=lambda ident, pos=None: list(
            stations.get((ident, pos), ()) if pos is not None
            else stations.get(ident, ())
        ),
        station_for=lambda ident, pos: (stations.get((ident, pos)) or [None])[0],
        station_for_runway=lambda ident, pos, rwy="": (
            (stations.get((ident, pos)) or [None])[0]
        ),
        runways=lambda ident: [],
        runway_ends=lambda ident: [],
        runway_strip=lambda ident, rwy: strips.get((ident, rwy), rwy),
        has_runway=lambda ident, rwy: True,
        current_runway=lambda ident, rwy: rwy,
        circuit_data=lambda ident, rwy: None,
        minimum_altitude=lambda ident: 0.0,
        vrps=lambda ident: [],
        airspace_over=lambda lat, lon: [],
    )


def _make_contact(written: str, *, phase: str = "landed",
                  arriving: bool = True, heading: float = 270.0,
                  ground_speed_kt: float = 0.0, type_code: str = "B738",
                  observed: bool = False, on_ground: bool = True,
                  latitude: float = 0.0, longitude: float = 0.0,
                  altitude_ft: float = 100.0):
    return SimpleNamespace(
        written=written,
        phase=phase,
        arriving=arriving,
        heading=heading,
        ground_speed_kt=ground_speed_kt,
        type_code=type_code,
        observed=observed,
        on_ground=on_ground,
        latitude=latitude,
        longitude=longitude,
        altitude_ft=altitude_ft,
        source="sim",
        describe=lambda lang="en": "a Boeing 737",
        indefinite=lambda lang="en": "a Boeing 737",
    )


# ---------------------------------------------------------------------------
# Bug 1 & Bug 2: LAHSO / taxiway LAHSO / UK land-after exceptions and
#                multi-occupant landing_or_withheld()
# ---------------------------------------------------------------------------


def test_cancel_landing_respects_uk_land_after_and_rejects_intruder(monkeypatch):
    egll = _airport("EGLL", 51.47, -0.45, 83.0, "Heathrow")
    twr = _station("EGLL", "TWR", 118.7, "Heathrow Tower")
    navdb = _navdb(airports={"EGLL": egll}, stations={("EGLL", "TWR"): [twr]})
    brain = ControllerBrain(navdb)
    brain.contacts = lambda: []
    brain._lahso_landing = lambda *a, **kw: None
    brain.intersecting_runway_blocked = lambda field, rwy: None
    watch = ArrivalWatch(navdb, brain)

    final_27l = Final("27L", 51.47, -0.45, 270.0)
    monkeypatch.setattr(
        "meridianatc.atc.controller.takeoff_landing.final_for",
        lambda db, ident, rwy: final_27l,
    )
    monkeypatch.setattr(
        "meridianatc.atc.controller.takeoff_landing.runway_length_nm",
        lambda db, ident, rwy: 2.0,
    )
    monkeypatch.setattr("meridianatc.atc.svfr.is_night", lambda *a, **kw: False)

    lead = OnRunway(_make_contact("BAW100", phase="landed", arriving=True,
                                  heading=270.0, ground_speed_kt=80.0),
                    along_nm=0.8, moving=True)
    intruder = OnRunway(_make_contact("EZY999", phase="lineup", arriving=False,
                                      heading=270.0, ground_speed_kt=0.0),
                        along_nm=0.1, moving=False)
    occupants_now = [lead]
    brain.runway_occupants = lambda apt, rwy: list(occupants_now)

    session = FlightSession(aircraft=_aircraft("BAW123", dialect="icao"),
                            destination=egll)
    session.arrival_runway = "27L"
    wx = Weather(wind_dir=270.0, wind_kt=8.0, qnh_hpa=1013.0,
                 raw="EGLL 121200Z 27008KT CAVOK")
    p = brain.for_station(twr, "en")
    state = SimpleNamespace(has_position=True, on_ground=False,
                            latitude=51.47, longitude=-0.40, altitude_ft=800.0)

    reply = brain.landing_or_withheld(
        session, twr, wx, p, egll, "27L", station_name="Heathrow Tower",
        state=state)
    assert reply is not None
    assert session.cleared_landing is True
    assert session.land_after_behind == "BAW100"

    # Authorized preceding landing aircraft must not trigger a go-around.
    assert watch._cancel_the_landing(
        session, twr, state, egll, lambda ident: wx, p) is None

    # An unrelated second occupant must still cancel the landing.
    go_around_calls = []
    brain.order_go_around = lambda s, st, w, ph, apt, why: (
        go_around_calls.append(why) or Reply("go around", st)
    )
    occupants_now.append(intruder)
    res = watch._cancel_the_landing(
        session, twr, state, egll, lambda ident: wx, p)
    assert res is not None
    assert go_around_calls == ["runway_incursion"]

    # Clearing landing clearance resets land_after_behind and lahso_taxiway_behind.
    session.lahso_taxiway_behind = "UAL456"
    clear_landing_clearance(session)
    assert session.land_after_behind == ""
    assert session.lahso_taxiway_behind == ""


def test_cancel_landing_respects_taxiway_lahso_and_rejects_intruder(monkeypatch):
    kjfk = _airport("KJFK", 40.64, -73.78, 13.0, "Kennedy")
    twr = _station("KJFK", "TWR", 119.1, "Kennedy Tower")
    navdb = _navdb(airports={"KJFK": kjfk}, stations={("KJFK", "TWR"): [twr]})
    brain = ControllerBrain(navdb)
    brain.contacts = lambda: []
    brain.intersecting_runway_blocked = lambda field, rwy: None
    brain._layout_for = lambda ident: SimpleNamespace(
        to_latlon=lambda x, z: (40.64, -73.78)
    )
    watch = ArrivalWatch(navdb, brain)

    final_22l = Final("22L", 40.64, -73.78, 220.0)
    monkeypatch.setattr(
        "meridianatc.atc.controller.separation.final_for",
        lambda db, ident, rwy: final_22l,
    )
    monkeypatch.setattr(
        "meridianatc.atc.lahso.published_taxiway_ald",
        lambda ident, rwy: [("A", 5000.0)],
    )
    monkeypatch.setattr(
        "meridianatc.atc.lahso.visual_reference_acceptable",
        lambda *a, **kw: True,
    )
    monkeypatch.setattr(
        "meridianatc.atc.lahso.runway_vgsi", lambda *a, **kw: True
    )
    monkeypatch.setattr(
        "meridianatc.atc.lahso.weather_acceptable", lambda *a, **kw: True
    )
    monkeypatch.setattr("meridianatc.atc.lahso.acceptable", lambda *a, **kw: True)

    crossing_contact = _make_contact("UAL456", phase="taxi", arriving=False,
                                     heading=130.0, ground_speed_kt=10.0)
    crossing_hit = SimpleNamespace(taxiway="A", x=0.0, z=0.0)
    intruder = _make_contact("DAL999", phase="lineup", arriving=False,
                             heading=220.0, ground_speed_kt=0.0)

    session = FlightSession(aircraft=_aircraft("AAL200", dialect="faa"),
                            destination=kjfk)
    session.arrival_runway = "22L"
    wx = Weather(wind_dir=220.0, wind_kt=8.0, altimeter_inhg=29.92,
                 qnh_hpa=1013.25)
    p = brain.for_station(twr, "en")
    state = SimpleNamespace(has_position=True, on_ground=False,
                            latitude=40.68, longitude=-73.74, altitude_ft=800.0,
                            altitude_agl_ft=787.0)

    reply = brain._taxiway_lahso(
        session, twr, wx, p, kjfk, "22L", station_name="Kennedy Tower",
        sequence="", caution="", state=state,
        crossing=[(crossing_hit, crossing_contact, 20.0)],
    )
    assert reply is not None
    assert session.lahso_taxiway_behind == "UAL456"

    # Readback of taxiway LAHSO must keep lahso_taxiway_behind intact.
    session.apply(reply.instruction.values, "landing_clearance")
    assert session.lahso_runway == "taxiway A"
    assert session.lahso_taxiway_behind == "UAL456"

    occupants_now = [OnRunway(crossing_contact, along_nm=0.6, moving=True)]
    brain.runway_occupants = lambda apt, rwy: list(occupants_now)
    assert watch._cancel_the_landing(
        session, twr, state, kjfk, lambda ident: wx, p) is None

    go_around_calls = []
    brain.order_go_around = lambda s, st, w, ph, apt, why: (
        go_around_calls.append(why) or Reply("go around", st)
    )
    occupants_now.append(OnRunway(intruder, along_nm=0.1, moving=False))
    assert watch._cancel_the_landing(
        session, twr, state, kjfk, lambda ident: wx, p) is not None
    assert go_around_calls == ["runway_incursion"]

    session.clear_lahso()
    assert session.lahso_taxiway_behind == ""


def test_cancel_landing_respects_runway_lahso_only_when_stopped_same_runway():
    kjfk = _airport("KJFK", 40.64, -73.78, 13.0, "Kennedy")
    twr = _station("KJFK", "TWR", 119.1, "Kennedy Tower")
    navdb = _navdb(airports={"KJFK": kjfk}, stations={("KJFK", "TWR"): [twr]})
    brain = ControllerBrain(navdb)
    brain.runway_occupants = lambda apt, rwy: []
    go_around_calls = []
    brain.order_go_around = lambda s, st, w, ph, apt, why: (
        go_around_calls.append(why) or Reply("go around", st)
    )
    watch = ArrivalWatch(navdb, brain)

    session = FlightSession(aircraft=_aircraft("AAL201", dialect="faa"),
                            destination=kjfk)
    session.arrival_runway = "22L"
    session.cleared_landing = True
    session.lahso_runway = "31"
    wx = Weather(wind_dir=220.0, wind_kt=8.0, altimeter_inhg=29.92)
    p = brain.for_station(twr, "en")
    state = SimpleNamespace(has_position=True, on_ground=False)

    stopped = OnRunway(_make_contact("DEP1", phase="lineup", arriving=False,
                                     ground_speed_kt=0.0),
                       along_nm=0.1, moving=False)
    rolling = OnRunway(_make_contact("DEP1", phase="takeoff", arriving=False,
                                     ground_speed_kt=15.0),
                       along_nm=0.3, moving=True)

    # Same crossing runway (and reciprocal), stopped, status "occupied" -> allowed.
    for rwy in ("31", "13"):
        brain.intersecting_runway_blocked = (
            lambda field, rw, r=rwy: (Crossing(r, 0.7, 0.4, 40.64, -73.78),
                                      stopped, "occupied")
        )
        assert watch._cancel_the_landing(
            session, twr, state, kjfk, lambda ident: wx, p) is None

    # Rolling crossing traffic, arrival on crossing runway, or different runway -> go-around.
    for label, conflict in (
        ("rolling", (Crossing("31", 0.7, 0.4, 40.64, -73.78), rolling, "occupied")),
        ("arrival", (Crossing("31", 0.7, 0.4, 40.64, -73.78), stopped, "arrival")),
        ("other_rwy", (Crossing("09", 0.7, 0.4, 40.64, -73.78), stopped, "occupied")),
    ):
        go_around_calls.clear()
        brain.intersecting_runway_blocked = lambda field, rw, c=conflict: c
        res = watch._cancel_the_landing(
            session, twr, state, kjfk, lambda ident: wx, p)
        assert res is not None, label
        assert go_around_calls == ["runway_incursion"], label

    # Intruder on the landing runway itself -> go-around despite lahso_runway.
    go_around_calls.clear()
    brain.intersecting_runway_blocked = lambda field, rw: None
    brain.runway_occupants = lambda apt, rwy: [
        OnRunway(_make_contact("INC1", phase="lineup", arriving=False),
                 along_nm=0.1, moving=False)
    ]
    assert watch._cancel_the_landing(
        session, twr, state, kjfk, lambda ident: wx, p) is not None
    assert go_around_calls == ["runway_incursion"]


def test_landing_or_withheld_rejects_second_occupant(monkeypatch):
    monkeypatch.setattr("meridianatc.atc.svfr.is_night", lambda *a, **kw: False)
    monkeypatch.setattr(
        "meridianatc.atc.controller.takeoff_landing.runway_length_nm",
        lambda db, ident, rwy: 2.0,
    )

    for ident, region_phase, arriving in (
        ("EGLL", "landed", True),
        ("KJFK", "takeoff", False),
    ):
        apt = _airport(ident, 51.47 if ident == "EGLL" else 40.64,
                       -0.45 if ident == "EGLL" else -73.78, 50.0, ident)
        twr = _station(ident, "TWR", 118.7, f"{ident} Tower")
        navdb = _navdb(airports={ident: apt}, stations={(ident, "TWR"): [twr]})
        brain = ControllerBrain(navdb)
        brain._lahso_landing = lambda *a, **kw: None
        final_27 = Final("27", apt.lat, apt.lon, 270.0)
        monkeypatch.setattr(
            "meridianatc.atc.controller.takeoff_landing.final_for",
            lambda db, i, r, f=final_27: f,
        )
        first = OnRunway(_make_contact("FIRST", phase=region_phase,
                                       arriving=arriving, heading=270.0,
                                       ground_speed_kt=70.0),
                         along_nm=0.4, moving=True)
        second = OnRunway(_make_contact("SECOND", phase="lineup",
                                        arriving=False, heading=270.0,
                                        ground_speed_kt=0.0),
                          along_nm=0.1, moving=False)
        brain.runway_occupants = lambda a, r, occ=(first, second): list(occ)

        session = FlightSession(
            aircraft=_aircraft("TEST1", dialect="faa" if ident == "KJFK" else "icao"),
            destination=apt,
        )
        wx = Weather(wind_dir=270.0, wind_kt=5.0, qnh_hpa=1013.0,
                     raw=f"{ident} 121200Z 27005KT CAVOK")
        p = brain.for_station(twr, "en")

        reply = brain.landing_or_withheld(
            session, twr, wx, p, apt, "27", station_name=twr.callsign)
        assert reply is not None
        assert reply.instruction.kind == "continue_approach"
        assert session.landing_withheld is True
        assert session.cleared_landing is False
        assert session.land_after_behind == ""
        assert session.landing_anticipated == ""


# ---------------------------------------------------------------------------
# Bug 3: _runway_owed() must not ignore other occupants when landing_anticipated
# ---------------------------------------------------------------------------


def test_runway_owed_orders_go_around_for_other_occupant():
    kjfk = _airport("KJFK", 40.64, -73.78, 13.0, "Kennedy")
    twr = _station("KJFK", "TWR", 119.1, "Kennedy Tower")
    navdb = _navdb(airports={"KJFK": kjfk}, stations={("KJFK", "TWR"): [twr]})
    brain = ControllerBrain(navdb)
    brain.intersecting_runway_blocked = lambda field, rwy: None
    brain.arrivals_ahead = lambda field, rwy, st: []
    go_around_calls = []
    brain.order_go_around = lambda s, st, w, ph, apt, why: (
        go_around_calls.append(why) or Reply("go around", st)
    )
    watch = ArrivalWatch(navdb, brain)

    anticipated = OnRunway(_make_contact("AAL123", phase="takeoff",
                                         arriving=False, ground_speed_kt=80.0),
                           along_nm=0.4, moving=True)
    intruder = OnRunway(_make_contact("DAL999", phase="lineup",
                                      arriving=False, ground_speed_kt=0.0),
                        along_nm=0.1, moving=False)

    session = FlightSession(aircraft=_aircraft("UAL100", dialect="faa"),
                            destination=kjfk)
    session.arrival_runway = "22L"
    session.landing_anticipated = "AAL123"
    p = brain.for_station(twr, "en")
    far_lat, far_lon = project(40.64, -73.78, 40.0, 4.0)
    state = SimpleNamespace(has_position=True, on_ground=False,
                            latitude=far_lat, longitude=far_lon,
                            altitude_ft=1500.0, altitude_agl_ft=1487.0)

    # Only the anticipated departure present far out -> wait.
    brain.runway_occupants = lambda apt, rwy: [anticipated]
    assert watch._runway_owed(session, twr, state, kjfk, None, p) is None
    assert go_around_calls == []

    # Second unrelated aircraft enters -> immediate runway_incursion go-around.
    brain.runway_occupants = lambda apt, rwy: [anticipated, intruder]
    reply = watch._runway_owed(session, twr, state, kjfk, None, p)
    assert reply is not None
    assert go_around_calls == ["runway_incursion"]

    # Anticipated departure gone and no others -> clearance stands.
    go_around_calls.clear()
    brain.runway_occupants = lambda apt, rwy: []
    assert watch._runway_owed(session, twr, state, kjfk, None, p) is None
    assert session.landing_anticipated == ""


# ---------------------------------------------------------------------------
# Bug 4 & Bug 5: per-runway final and circuit awareness
# ---------------------------------------------------------------------------


def test_live_safety_parallel_runway_no_false_go_around_or_frozen_release():
    navdb = _navdb()
    inj = TrafficInjector(navdb)
    inj.field.ident = "KTEST"
    inj.field.arrival_runway = "27L"
    inj.field.departure_runway = "27L"
    inj.field.arrival_runways = ["27L", "27R"]
    inj.field.departure_runways = ["27L", "27R"]
    inj.field.thresholds = {
        "27L": (40.00, -75.00, 270.0),
        "27R": (40.02, -75.00, 270.0),
    }
    held_calls = []
    inj.hold_live = lambda hx, flag: (held_calls.append((hx, flag)) or True)
    go_arounds = []
    inj._take_over_for_a_go_around = lambda fl, now: go_arounds.append(fl.written)

    u_lat, u_lon = project(40.02, -75.00, 90.0, 1.0)
    inj.user = UserAircraft(
        callsign="N12345", type_code="C172",
        latitude=u_lat, longitude=u_lon, altitude_ft=500.0,
        heading=270.0, ground_speed_kt=90.0, on_ground=False,
    )

    found = inj._user_final_for()
    assert found is not None
    assert found[0] == "27R"
    assert found[1] == pytest.approx(1.0, abs=0.05)
    assert inj._user_on_final() == pytest.approx(1.0, abs=0.05)

    arr_27l = Flight(
        written="DAL10", type_code="A320", aircraft=_aircraft("DAL10", "A320", "faa"),
        language="en", operator=None, arriving=True, runway="27L",
        phase="final", distance_nm=1.5, on_ground=False, observed=True,
        source="live", observed_id=1,
    )
    dep_27l = Flight(
        written="UAL20", type_code="B738", aircraft=_aircraft("UAL20", "B738", "faa"),
        language="en", operator=None, arriving=False, runway="27L",
        phase="ready", on_ground=True, observed=True, source="live",
        observed_id=2, hex="HEX27L", live_held="runway",
    )
    dep_27r = Flight(
        written="SWA30", type_code="B738", aircraft=_aircraft("SWA30", "B738", "faa"),
        language="en", operator=None, arriving=False, runway="27R",
        phase="ready", on_ground=True, observed=True, source="live",
        observed_id=3, hex="HEX27R", live_held="runway",
    )
    inj.flights = [arr_27l, dep_27l, dep_27r]
    inj._last_release = 0.0

    inj._protect_the_pilot(200.0)
    assert go_arounds == []
    assert dep_27l.live_held == ""
    assert dep_27r.live_held == "runway"
    assert ("HEX27L", False) in held_calls

    # Same-runway arrival behind user on 27L IS sent around.
    u_lat_l, u_lon_l = project(40.00, -75.00, 90.0, 1.0)
    inj.user.latitude, inj.user.longitude = u_lat_l, u_lon_l
    inj._protect_the_pilot(210.0)
    assert go_arounds == ["DAL10"]


def test_tower_watch_circuit_preserves_runway(monkeypatch):
    navdb = _navdb()
    inj = TrafficInjector(navdb)
    inj.field.ident = "KTEST"
    inj.field.arrival_runway = "27L"
    inj.field.arrival_runways = ["27L", "27R"]
    inj.field.thresholds = {
        "27L": (40.00, -75.00, 270.0),
        "27R": (40.02, -75.00, 270.0),
    }
    inj.user = UserAircraft(
        callsign="N777AB", type_code="C172",
        latitude=40.04, longitude=-74.98, altitude_ft=1000.0,
        heading=90.0, ground_speed_kt=80.0, on_ground=False,
    )

    def fake_circuit_for(db, ident, runway, side="left"):
        if runway == "27L":
            return SimpleNamespace(
                locate_at=lambda *a: SimpleNamespace(leg="upwind", to_go_nm=10.0)
            )
        return SimpleNamespace(
            locate_at=lambda *a: SimpleNamespace(leg="base", to_go_nm=2.2)
        )

    monkeypatch.setattr("meridianatc.atc.circuit.circuit_for", fake_circuit_for)
    assert inj._user_circuit_for() == ("27R", 2.2)
    assert inj._user_in_circuit() == pytest.approx(2.2)

    assert inj._approaching(runway="27L") == []
    approaching_27r = inj._approaching(runway="27R")
    assert len(approaching_27r) == 1
    assert approaching_27r[0].runway == "27R"
    assert approaching_27r[0].distance_nm == pytest.approx(2.2)


# ---------------------------------------------------------------------------
# Bug 6: Airborne REQUEST_SPECIAL_VFR must not override INFO or DEL/GND
# ---------------------------------------------------------------------------


def test_dispatch_special_vfr_does_not_override_info_or_airborne_del_gnd(monkeypatch):
    monkeypatch.setattr("meridianatc.atc.afis.is_open", lambda db, st: True)
    info = _station("EGKB", "INFO", 129.8, "Biggin Radio", is_controller=False)
    delivery = _station("EGKB", "DEL", 121.6, "Biggin Delivery")
    ground = _station("EGKB", "GND", 121.7, "Biggin Ground")
    twr = _station("EGKB", "TWR", 118.7, "Biggin Tower")
    apt = _airport("EGKB", 51.33, 0.03, 598.0, "Biggin Hill")
    navdb = _navdb(
        airports={"EGKB": apt},
        stations={("EGKB", "TWR"): [twr], ("EGKB", "DEL"): [delivery],
                  ("EGKB", "GND"): [ground], ("EGKB", "INFO"): [info]},
    )
    brain = ControllerBrain(navdb)
    brain.note_circuit = lambda *a, **kw: None

    called = []
    brain._info = lambda *a, **kw: (called.append("info") or Reply("info", info))
    brain._special_vfr = lambda parsed, session, station, *a, **kw: (
        called.append(f"svfr:{station.position}") or Reply("svfr", station)
    )

    session = FlightSession(aircraft=_aircraft("GABCD", "C172"), destination=apt)
    wx = Weather(visibility_sm=3.0)
    airborne = SimpleNamespace(has_position=True, on_ground=False, altitude_ft=2000.0)
    on_ground = SimpleNamespace(has_position=True, on_ground=True, altitude_ft=598.0)
    parsed = ParsedIntent(intent=Intent.REQUEST_SPECIAL_VFR,
                          text="request special vfr",
                          normalized="request special vfr")

    # INFO while airborne must stay on _info.
    brain.respond(parsed, session, info, wx, airborne)
    assert called == ["info"]

    # DEL / GND while airborne must hand off to TWR when staffed.
    for st in (delivery, ground):
        called.clear()
        reply = brain.respond(parsed, session, st, wx, airborne)
        assert reply.handoff_to is twr
        assert called == []

    # DEL while on the ground still routes to _special_vfr.
    called.clear()
    brain.respond(parsed, session, delivery, wx, on_ground)
    assert called == ["svfr:DEL"]


# ---------------------------------------------------------------------------
# Bug 7: Hold cleared on visual approach & go_around; _radar doesn't silence
# ---------------------------------------------------------------------------


def test_visual_approach_and_go_around_clear_hold_and_radar_does_not_silence():
    egll = _airport("EGLL", 51.47, -0.45, 83.0, "Heathrow")
    app = _station("EGLL", "APP", 119.725, "Heathrow Approach")
    navdb = _navdb(airports={"EGLL": egll}, stations={("EGLL", "APP"): [app]})
    brain = ControllerBrain(navdb)
    watch = ArrivalWatch(navdb, brain)

    hold = Hold(fix="BNN", lat=51.7, lon=-0.5, inbound_true=90.0, side="west",
                leg_minutes=1.0, altitude_ft=8000.0, reason="sequence",
                efc_hhmm="1200")
    session = FlightSession(aircraft=_aircraft("BAW123"), destination=egll)
    session.arrival_runway = "27L"
    session.hold = hold
    session.hold_requested = True
    p = brain.for_station(app, "en")

    brain._issue_visual_approach(
        session, app, Weather(visibility_sm=10.0, clouds=[]), p)
    assert session.hold is None
    assert session.hold_requested is False
    assert CLEARED_APPROACH_KEY in session.advisories

    session.hold = hold
    session.hold_requested = True
    brain.go_around(session, app, Weather(), p, egll, told=True)
    assert session.hold is None
    assert session.hold_requested is False

    # Even if session.hold remained populated after approach clearance,
    # ArrivalWatch._radar must continue rather than returning None.
    session.hold = hold
    session.ifr = True
    session.advisories.add(CLEARED_APPROACH_KEY)
    sentinel = Reply("vector", app)
    watch._cancel_approach = lambda *a, **kw: None
    watch._approach_clearance = lambda *a, **kw: None
    watch._radar_vectors = lambda *a, **kw: sentinel
    state = SimpleNamespace(has_position=True, on_ground=False,
                            latitude=51.47, longitude=-0.20, altitude_ft=4000.0)
    assert watch._radar(session, app, state, egll, 12.0, None, p) is sentinel


# ---------------------------------------------------------------------------
# Bug 8: _scan_departure_wake scans crossing runways
# ---------------------------------------------------------------------------


def test_scan_departure_wake_detects_heavy_on_crossing_runway(monkeypatch):
    kord = _airport("KORD", 41.97, -87.90, 672.0, "O'Hare")
    navdb = _navdb(
        airports={"KORD": kord},
        strips={("KORD", "09"): "09/27", ("KORD", "18"): "18/36"},
    )
    brain = ControllerBrain(navdb)

    final_09 = Final("09", 41.97, -87.92, 90.0)
    final_18 = Final("18", 41.99, -87.90, 180.0)
    h_lat, h_lon = project(final_18.lat, final_18.lon, 180.0, 0.5)
    heavy = _make_contact(
        "BAW117", phase="departed", arriving=False, heading=180.0,
        ground_speed_kt=160.0, type_code="B744", on_ground=False,
        latitude=h_lat, longitude=h_lon, altitude_ft=kord.elev_ft + 400.0,
    )
    brain.contacts = lambda: [heavy]

    monkeypatch.setattr(
        "meridianatc.atc.lahso.crossings",
        lambda db, ident, rwy: (
            [Crossing("18", 0.5, 0.5, 41.97, -87.90)] if rwy == "09" else []
        ),
    )
    monkeypatch.setattr(
        "meridianatc.atc.final.final_for",
        lambda db, ident, rwy: {"09": final_09, "18": final_18}.get(rwy),
    )
    monkeypatch.setattr(
        "meridianatc.atc.circuit.runway_length_nm",
        lambda db, ident, rwy: 1.5,
    )

    brain._scan_departure_wake(kord, "09")
    assert ("KORD", "18/36", "BAW117") in brain._wake_rolls
    assert brain._wake_delay_s(kord, "09", behind_type="C172") > 0.0


# ---------------------------------------------------------------------------
# Bug 9: _give_hold threads weather_for from _holding and _answer_hold
# ---------------------------------------------------------------------------


def test_give_hold_uses_weather_for_transition_level():
    egll = _airport("EGLL", 51.47, -0.45, 83.0, "Heathrow")
    app = _station("EGLL", "APP", 119.725, "Heathrow Approach")
    navdb = _navdb(airports={"EGLL": egll}, stations={("EGLL", "APP"): [app]})
    brain = ControllerBrain(navdb)
    brain.contacts = lambda: []
    fix_lat, fix_lon = project(egll.lat, egll.lon, 270.0, 20.0)
    brain.route = SimpleNamespace(
        destination="EGLL", star="",
        fixes=[SimpleNamespace(ident="OCKEY", lat=fix_lat, lon=fix_lon,
                               is_marker=False, kind="fix")],
    )
    watch = ArrivalWatch(navdb, brain)
    watch._hold_reason = lambda session, dest, st, wx_for: ("sequence", 6)
    brain.arrivals = watch

    low_wx = Weather(qnh_hpa=980.0, altimeter_inhg=28.94)
    weather_for = lambda ident: low_wx
    brain.weather_for = weather_for

    seen_qnh = []
    real_terms = brain.descent_terms

    def spy_terms(airport, weather, p, from_ft, target_ft):
        seen_qnh.append(weather.qnh_hpa)
        return real_terms(airport, weather, p, from_ft, target_ft)

    brain.descent_terms = spy_terms
    session = FlightSession(aircraft=_aircraft("BAW123"), destination=egll)
    p = brain.for_station(app, "en")
    state = SimpleNamespace(
        has_position=True, on_ground=False, latitude=fix_lat, longitude=fix_lon,
        altitude_ft=9000.0, heading_true=90.0, heading_magnetic=90.0,
        distance_to=lambda lat, lon: haversine_nm(fix_lat, fix_lon, lat, lon),
    )

    assert watch._holding(session, app, state, egll, 20.0, weather_for, p) is not None
    assert seen_qnh[-1] == 980.0
    assert transition_level(6000, 980.0, "EGLL") > transition_level(6000, 1013.25, "EGLL")

    session.hold = None
    assert brain._answer_hold(session, app, p, state) is not None
    assert seen_qnh[-1] == 980.0


# ---------------------------------------------------------------------------
# Bug 10: REQUEST_DESCENT uses session.destination for layer & descent_terms
# ---------------------------------------------------------------------------


def test_request_descent_uses_destination_airport_for_layer_and_terms():
    kjfk = _airport("KJFK", 40.64, -73.78, 13.0, "Kennedy")
    egll = _airport("EGLL", 51.47, -0.45, 83.0, "Heathrow")
    ctr = _station("KJFK", "CTR", 128.5, "New York Center")
    navdb = _navdb(airports={"KJFK": kjfk, "EGLL": egll},
                   stations={("KJFK", "CTR"): [ctr]})
    brain = ControllerBrain(navdb)

    seen_airports = {}

    def fake_floor(airport, state=None, runway="", cleared=False):
        seen_airports["floor"] = airport
        return 3000.0

    def fake_layer(airport, weather, target_ft, floor_ft=0.0):
        seen_airports["layer"] = airport
        return target_ft

    def fake_terms(airport, weather, p, from_ft, target_ft):
        seen_airports["terms"] = airport
        return {"transition_altitude": 6000, "transition_level": 7000}

    brain.descent_floor = fake_floor
    brain.out_of_the_layer = fake_layer
    brain.descent_terms = fake_terms

    session = FlightSession(aircraft=_aircraft("BAW123"),
                            departure=kjfk, destination=egll)
    parsed = ParsedIntent(intent=Intent.REQUEST_DESCENT,
                          text="request descent 10000",
                          normalized="request descent 10000",
                          values={"altitude_ft": 10000.0})
    state = SimpleNamespace(has_position=True, on_ground=False,
                            latitude=51.0, longitude=-0.45, altitude_ft=20000.0,
                            vertical_speed_fpm=0.0, distance_to=lambda lat, lon: 30.0)
    p = brain.for_station(ctr, "en")

    reply = brain._radar(parsed, session, ctr, Weather(), p, state)
    assert reply is not None
    assert seen_airports == {"floor": egll, "layer": egll, "terms": egll}
