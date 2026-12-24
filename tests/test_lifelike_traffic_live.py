"""Regression tests for realistic traffic radio, non-fixed-wing handling,
observed/live traffic phases, SimAircraft thread safety and renderer flags."""

from __future__ import annotations

import math
import random
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------

THRESHOLD_25R = (50.901, 4.484, 247.0)


def _radio_injector():
    from meridianatc.atc.traffic.core import TrafficInjector
    from meridianatc.navdata.db import Station

    injector = TrafficInjector(Mock(), seed=1)
    injector.field.ident = "EBSP"
    injector.field.latitude = 50.482
    injector.field.longitude = 5.913
    injector.field.elevation_ft = 1000.0
    injector.field.stations = {}
    injector.field.advisory = Station("EBSP", "CTAF", 124.64, "Spa")
    injector.field.afis = None
    return injector


def _radio_flight(**over):
    from meridianatc.atc.phraseology import Aircraft
    from meridianatc.atc.speech import parse_callsign
    from meridianatc.atc.traffic import Flight

    aircraft = Aircraft(parse_callsign("OOABC"), "C172")
    flight = Flight(
        written="OOABC", type_code="C172", aircraft=aircraft,
        language="en", operator=None, arriving=False,
        runway="23", destination="", origin="",
        phase="downwind", observed=False,
    )
    for key, value in over.items():
        setattr(flight, key, value)
    return flight


def _tracker(**over):
    from meridianatc.atc.profile import DEFAULT
    from meridianatc.atc.traffic.core import TrafficInjector

    injector = TrafficInjector.__new__(TrafficInjector)
    injector.field = SimpleNamespace(
        ident="EBBR", latitude=50.9, longitude=4.48, elevation_ft=184.0,
        arrival_runway="25R", departure_runway="25R", stations={},
        thresholds={"25R": THRESHOLD_25R},
        surfaces={"25R": (184.0, 184.0, 2.0)})
    injector.radius_nm = 100.0
    injector.observed_nm = 100.0
    injector.profile = DEFAULT
    injector._used_callsigns = set()
    injector._final_for = lambda one: None
    injector._pick_runway = lambda arriving, type_code="": "25R"
    injector._final_distance = lambda one: None
    injector._live_flew = set()
    injector._live_stands = {}
    injector._live_moving = set()
    injector._taken_over = set()
    injector._adopted_live = set()
    injector._flown_for = {}
    injector._parked_since = {}
    injector.ground = None
    injector.flights = []
    injector.statics = []
    injector._materialising = []
    injector._asked_for = []
    injector._parked_observed = {}
    injector.pending = []
    injector._threshold = lambda runway: THRESHOLD_25R
    injector._on_runway = lambda one: bool(
        getattr(one, "on_ground", False) and getattr(one, "on_runway", True))
    injector._lined_up = lambda one: bool(getattr(one, "lined_up", False))
    injector._on_the_strip = lambda one: None
    injector._pushback_nose_reference = lambda one: None
    for key, value in over.items():
        setattr(injector, key, value)
    return injector


def _seen(**over):
    one = SimpleNamespace(
        object_id=12345, hex="abc123", callsign="BAW123", source="live",
        feed="adsb.lol", on_ground=False, type_code="A320",
        adsb_category="A3", title="",
        latitude=50.9, longitude=4.5, heading=247.0, track=247.0,
        altitude_ft=3000.0, ground_speed_kt=180.0, vertical_speed_fpm=-800.0,
        origin="EGLL", destination="EBBR", registration="G-ABCD",
        squawk="1000", category="")
    for key, value in over.items():
        setattr(one, key, value)
    return one


def _flight(**over):
    flight = SimpleNamespace(
        written="BAW123", type_code="A320", category="airline",
        operator="BAW", language="en", ifr=True,
        observed=True, observed_id=12345, source="live",
        origin="EGLL", destination="EBBR", destination_icao="EBBR",
        hex="abc123", squawk="1000",
        arriving=True, runway="25R", phase="final", step=0, next_at=0.0,
        distance_nm=8.0, airborne_model=False, on_ground=False,
        on_layout=False, taxi=None, line_up=None, planned=None, stand=None,
        commands=[], doing=None, lead_at=None, lead_distance_nm=0.0,
        live_held="", assigned_heading=None, assigned_altitude_ft=None,
        assigned_speed_kt=None, target=SimpleNamespace(clear=lambda: None),
        extending=False, held_since=0.0, static=False, parked_at=None,
        done=False, retire=False, drawn=True, boarded_at=None,
        latitude=50.9, longitude=4.5, heading=250.0, altitude_ft=3000.0,
        ground_speed_kt=180.0, vertical_rate_fpm=-800.0, performance=None,
        cleared=False, pattern_direction="left", pattern_work=False,
        handed_off=False, taxi_rest=[], taxi_split_xy=None,
        airframe_kind="fixed_wing")
    for key, value in over.items():
        setattr(flight, key, value)
    return flight


def _adopter(**over):
    injector = _tracker()
    injector._release_all = Mock()
    injector._release_held = Mock()
    injector._free_stand = Mock(return_value=SimpleNamespace(index=7))
    injector._route_end = Mock(return_value=("Malaga", "LEMG"))
    injector._nearby_field = Mock(return_value="Charleroi")
    injector._elsewhere = Mock(return_value="ANTWERP")
    injector._get_stand = None
    for key, value in over.items():
        setattr(injector, key, value)
    return injector


# ---------------------------------------------------------------------------
# 6. uncontrolled radio exchanges
# ---------------------------------------------------------------------------

def test_uncontrolled_downwind_report_is_said_once_without_a_readback():
    injector = _radio_injector()
    injector._midfield_downwind = lambda flight: True
    flight = _radio_flight(phase="downwind", step=0, pattern_work=True,
                           last_circuit=False)
    injector._advance_departure(flight, 100.0)
    assert flight.step == 1
    assert len(injector.pending) == 1
    call = injector.pending[0]
    assert call.position == "CTAF" and call.from_pilot
    assert "downwind" in call.text.lower()
    # The controller's answer and its "wilco" readback are not CTAF calls.
    assert "wilco" not in call.text.lower()


def test_uncontrolled_field_never_broadcasts_a_bare_readback():
    injector = _radio_injector()
    flight = _radio_flight(observed=False, distance_nm=1.0, on_ground=False,
                           altitude_ft=1500.0)
    injector._exchange(
        flight, 100.0, "TWR",
        controller=lambda c, a, s: "wind check",
        pilot_back=lambda p, a, s: p.roger(a))
    assert injector.pending == []


def test_uncontrolled_observed_aircraft_outside_the_circuit_is_silent():
    injector = _radio_injector()
    far = _radio_flight(observed=True, on_ground=False, distance_nm=25.0,
                        altitude_ft=5000.0)
    injector._exchange(
        far, 100.0, "APP",
        pilot_first=lambda p, a, s: "checking in",
        controller=lambda c, a, s: "radar contact")
    assert injector.pending == []
    # An observed pushback is a readback only: also no bare CTAF call.
    push = _radio_flight(observed=True, on_ground=True, distance_nm=0.2,
                         altitude_ft=1000.0, phase="pushback")
    injector._exchange(
        push, 101.0, "GND",
        controller=lambda c, a, s: "pushback approved",
        pilot_back=lambda p, a, s: p.wilco(a))
    assert injector.pending == []


def test_vfr_flight_never_requests_an_ifr_clearance_on_delivery():
    from meridianatc.navdata.db import Station

    injector = _radio_injector()
    injector.field.stations = {
        "DEL": Station("EBSP", "DEL", 121.8, "Spa Delivery")}
    flight = _radio_flight(ifr=False, destination="EBSP")
    injector._exchange(
        flight, 100.0, "DEL",
        pilot_first=lambda p, a, s: p.request_clearance(
            a, s, "EBSP", type_name="Cessna"),
        controller=lambda c, a, s: c.ifr_clearance(
            a, s, "EBSP", initial_altitude=4000, squawk="1234"),
        pilot_back=lambda p, a, s: p.clearance(
            a, "EBSP", "1234", 4000))
    assert injector.pending == []


def test_uncontrolled_observed_aircraft_in_the_circuit_is_heard():
    injector = _radio_injector()
    near = _radio_flight(observed=True, on_ground=False, distance_nm=4.0,
                         altitude_ft=2000.0)
    injector._exchange(
        near, 100.0, "APP",
        pilot_first=lambda p, a, s: "downwind",
        controller=lambda c, a, s: "roger")
    assert len(injector.pending) == 1
    assert injector.pending[0].position == "CTAF"
    assert injector.pending[0].from_pilot


# ---------------------------------------------------------------------------
# 7. non-fixed-wing types and adoption
# ---------------------------------------------------------------------------

def test_observed_type_accepts_letter_and_five_character_designators():
    from meridianatc.atc.live import observed_type

    assert observed_type("CUB") == "CUB"
    assert observed_type("TT:ATCCOM.AC_MODEL_CUB.0.text") == "CUB"
    assert observed_type("GLID") == "GLID"
    assert observed_type("BALL") == "BALL"
    assert observed_type("ASK21") == "ASK21"
    assert observed_type("H125") == "H125"
    assert observed_type("R44") == "R44"
    # Plain model names with no designator still come back empty.
    assert observed_type("Cherokee") == ""


def test_type_kind_classifies_rotorcraft_glider_balloon_and_fixed_wing():
    from meridianatc.atc.live import type_kind

    assert type_kind("H125") == "rotorcraft"
    assert type_kind("R44") == "rotorcraft"
    assert type_kind("ASK21") == "glider"
    assert type_kind("GLID") == "glider"
    assert type_kind("BALL") == "balloon"
    assert type_kind("CUB") == "fixed_wing"
    assert type_kind("", "A7") == "rotorcraft"
    assert type_kind("", "B1") == "glider"
    assert type_kind("", "B2") == "balloon"


def test_airfield_fleet_now_includes_rotorcraft():
    from meridianatc.atc import fleet

    assert "H125" in fleet.ROTORCRAFT and "R44" in fleet.ROTORCRAFT
    assert set(fleet.ROTORCRAFT) <= set(fleet.GA_TYPES)
    kind = fleet.FieldKind(airline=False, business=False,
                           circuit_share=0.4, rule="test", europe=True)
    drawn = {fleet.light_type(kind, random.Random(seed))
             for seed in range(400)}
    assert drawn & set(fleet.ROTORCRAFT)


def test_rotorcraft_never_get_a_fixed_wing_circuit_pattern():
    from meridianatc.atc import fleet

    injector = _radio_injector()
    injector.field.size_rank = 2
    injector.field.kind = fleet.FieldKind(
        airline=False, business=False, circuit_share=0.4, rule="test",
        europe=True)
    injector.navdb.nearest_airports.return_value = []
    injector.navdb.circuit_data.return_value = SimpleNamespace(
        side="left", height_ft_agl=1000.0)
    injector.force_types = ("H125",)
    injector.random = random.Random(3)
    flight = injector._new_flight(100.0, arriving=False, parked=False)
    assert flight is not None and flight.type_code == "H125"
    assert flight.ifr is False
    assert flight.pattern_work is False
    assert flight.airframe_kind == "rotorcraft"


def test_observed_non_fixed_wing_types_are_not_adopted_as_fixed_wing():
    injector = _adopter()
    for type_code in ("H125", "R44", "ASK21", "BALL", "GLID"):
        flight = _flight(observed=True, observed_id=900,
                         type_code=type_code,
                         airframe_kind=None, ifr=False, operator=None,
                         category="ga")
        # Let the helper derive the kind from the type as _observed_flight
        # would have set it.
        del flight.airframe_kind
        one = _seen(object_id=900, type_code=type_code, source="live")
        assert injector._adopt_live(flight, one, 100.0) is False
        assert flight.observed is True
        assert 900 not in injector._taken_over


def test_observed_flight_keeps_letter_type_codes_and_defaults_vfr():
    injector = _tracker()
    for type_code, callsign in (("CUB", "N123AB"), ("ASK21", "N21K"),
                                ("BALL", "N100B"), ("R44", "N44R")):
        one = _seen(type_code=type_code, callsign=callsign, origin="",
                    destination="", category="", adsb_category="A1")
        flight = injector._observed_flight(one)
        assert flight is not None
        assert flight.type_code == type_code
        assert flight.ifr is False


def test_ambient_helicopter_transit_uses_rotorcraft_type_and_low_profile():
    from meridianatc.atc.traffic.enroute_traffic import _HELI_TYPES
    from tests.test_ambient_fill import _injector as ambient_injector

    assert "H125" in _HELI_TYPES and "R44" in _HELI_TYPES
    injector = ambient_injector()
    heli = injector._transit_heli()
    assert heli is not None
    assert heli.type_code in _HELI_TYPES
    assert heli.ifr is False
    assert heli.alt_ft < 10000.0


# ---------------------------------------------------------------------------
# 8. observed IFR vs VFR
# ---------------------------------------------------------------------------

def test_live_ga_and_rotorcraft_default_vfr_while_airliner_is_ifr():
    injector = _tracker()
    cessna = injector._observed_flight(_seen(
        callsign="N123AB", type_code="C172", adsb_category="A1",
        origin="", destination="", category=""))
    assert cessna is not None and cessna.ifr is False
    assert cessna.category == "ga"

    robinson = injector._observed_flight(_seen(
        object_id=12346, callsign="N44R", type_code="R44",
        adsb_category="A7", origin="", destination="", category=""))
    assert robinson is not None and robinson.ifr is False
    assert robinson.category == "ga"

    airliner = injector._observed_flight(_seen(
        object_id=12347, callsign="BAW123", type_code="A320",
        adsb_category="A3", category="airline"))
    assert airliner is not None and airliner.ifr is True
    assert airliner.category == "airline"


def test_vfr_live_arrival_gets_a_light_stand_not_an_airliner_stand():
    ground = Mock()
    ground.to_xy.return_value = (100.0, 50.0)
    ground.stand_at.return_value = None
    ground.to_stand.return_value = object()
    injector = _adopter(ground=ground)
    injector._on_runway = lambda one: False
    injector._live_flew.add("abc123")
    flight = _flight(observed=True, type_code="C172", operator=None,
                     category="ga", ifr=False, airframe_kind="fixed_wing",
                     on_ground=True, arriving=True, origin="", destination="")
    one = _seen(on_ground=True, ground_speed_kt=15.0,
                vertical_speed_fpm=0.0, type_code="C172",
                adsb_category="A1", origin="", destination="")
    assert injector._adopt_live(flight, one, 100.0)
    assert injector._free_stand.call_args.kwargs["airliner"] is False
    assert flight.phase == "taxi_in"


def test_ifr_live_arrival_gets_an_airliner_stand():
    ground = Mock()
    ground.to_xy.return_value = (100.0, 50.0)
    ground.stand_at.return_value = None
    ground.to_stand.return_value = object()
    injector = _adopter(ground=ground)
    injector._on_runway = lambda one: False
    injector._live_flew.add("abc123")
    flight = _flight(observed=True, type_code="A320", operator="BAW",
                     category="airline", ifr=True,
                     airframe_kind="fixed_wing", on_ground=True,
                     arriving=True)
    one = _seen(on_ground=True, ground_speed_kt=15.0,
                vertical_speed_fpm=0.0)
    assert injector._adopt_live(flight, one, 100.0)
    assert injector._free_stand.call_args.kwargs["airliner"] is True


# ---------------------------------------------------------------------------
# 9. observed ground phase transitions
# ---------------------------------------------------------------------------

def test_observed_phase_final_touchdown_accelerate_depart():
    injector = _tracker()
    flight = SimpleNamespace(
        phase="final", destination="EBBR", origin="", distance_nm=1.0,
        ground_speed_kt=70.0, vertical_speed_fpm=-700.0, arriving=True)

    def pose(on_ground, gs, vs, on_runway=True):
        return SimpleNamespace(
            on_ground=on_ground, ground_speed_kt=gs,
            vertical_speed_fpm=vs, on_runway=on_runway,
            lined_up=True, heading=247.0, track=247.0,
            latitude=50.9, longitude=4.48, altitude_ft=184.0)

    flight.phase = injector._observed_phase(
        flight, pose(False, 70.0, -700.0), 1.0, now=100.0)
    assert flight.phase == "final"

    flight.phase = injector._observed_phase(
        flight, pose(True, 68.0, 0.0), None, now=105.0)
    assert flight.phase == "landed"

    # Decelerating rollout on the runway stays landed.
    flight.phase = injector._observed_phase(
        flight, pose(True, 30.0, 0.0), None, now=108.0)
    assert flight.phase == "taxi_in"

    # Accelerating back up on the runway is a touch-and-go/re-departure.
    flight.phase = injector._observed_phase(
        flight, pose(True, 80.0, 0.0), None, now=112.0)
    assert flight.phase == "takeoff"

    # Airborne and climbing clears the arrival status.
    flight.phase = injector._observed_phase(
        flight, pose(False, 90.0, 800.0, on_runway=False), None, now=116.0)
    assert flight.phase == "departed"
    # _read_observed derives arriving from the phase, so a departure is no
    # longer an arrival.
    flight.arriving = flight.phase in ("inbound", "final")
    assert flight.arriving is False


def test_observed_phase_can_line_up_again_after_taxiing_in():
    injector = _tracker()
    flight = SimpleNamespace(
        phase="taxi_in", destination="EBBR", origin="", distance_nm=0.2,
        ground_speed_kt=0.0, vertical_speed_fpm=0.0)
    one = SimpleNamespace(
        on_ground=True, ground_speed_kt=0.0, vertical_speed_fpm=0.0,
        on_runway=True, lined_up=True, heading=247.0, track=247.0,
        latitude=50.9, longitude=4.48, altitude_ft=184.0)
    flight.phase = injector._observed_phase(flight, one, None, now=200.0)
    assert flight.phase == "lineup"


# ---------------------------------------------------------------------------
# 12. SimAircraft thread safety
# ---------------------------------------------------------------------------

def _aircraft_reply(object_id, is_user=0.0):
    return SimpleNamespace(
        dwObjectID=object_id,
        callsign=b"N123AB",
        airline=b"",
        flight_number=b"",
        model=b"C172",
        title=b"Cessna 172",
        latitude=40.0 + object_id * 1e-4,
        longitude=-74.0,
        altitude_ft=2000.0,
        heading=90.0,
        ground_speed_kt=100.0,
        vertical_speed_fpm=0.0,
        on_ground=0.0,
        is_user=is_user,
    )


def test_simaircraft_poll_and_callback_are_thread_safe():
    from meridianatc.integrations.simaircraft import SimAircraft

    watcher = SimAircraft(enabled=False)
    watcher._ready = True
    watcher._failed = False
    watcher._polled_at = 1e12
    errors = []
    stop = threading.Event()

    def pump():
        try:
            for i in range(4000):
                if stop.is_set():
                    break
                watcher.on_aircraft(_aircraft_reply(i % 25,
                                                   1.0 if i % 41 == 0 else 0.0))
        except Exception as exc:                    # pragma: no cover
            errors.append(exc)

    writer = threading.Thread(target=pump)
    writer.start()
    try:
        for _ in range(500):
            snapshot = watcher.poll(now=100.0)
            assert isinstance(snapshot, list)
        watcher.detach()
    finally:
        stop.set()
        writer.join(2.0)
    assert not errors
    assert not writer.is_alive()
    assert watcher.count == 0
    # A callback that races with detach must not re-populate the dictionary.
    watcher.on_aircraft(_aircraft_reply(999))
    assert watcher.count == 0


def test_simaircraft_poll_returns_last_snapshot_if_internal_read_fails():
    from meridianatc.integrations.simaircraft import SimAircraft

    watcher = SimAircraft(enabled=False)
    watcher._ready = True
    watcher._failed = False
    watcher._polled_at = 1e12
    watcher.on_aircraft(_aircraft_reply(7))
    first = watcher.poll(now=100.0)
    assert len(first) == 1

    class Exploding(dict):
        def items(self):
            raise RuntimeError("dictionary changed size during iteration")

    watcher._seen = Exploding(watcher._seen)
    again = watcher.poll(now=100.0)
    assert [one.object_id for one in again] == [7]


# ---------------------------------------------------------------------------
# 13. phase/rollout flags in the renderer packet
# ---------------------------------------------------------------------------

def test_packet_takeoff_roll_has_no_reversers_or_spoilers():
    from meridianatc.integrations.xptraffic import aircraft_packet
    from tests.test_xptraffic import position

    takeoff = position()
    takeoff.update(phase="takeoff", on_ground=True, ground_speed_kt=100.0,
                   vertical_rate_fpm=0.0, altitude_ft=184.0)
    packet = aircraft_packet(takeoff)
    assert packet["phase"] == "takeoff"
    assert packet["rollout"] is False
    assert not packet["spoilers"]
    assert not packet["reversers"]

    landed = position()
    landed.update(phase="landed", on_ground=True, ground_speed_kt=100.0,
                  vertical_rate_fpm=0.0, altitude_ft=184.0)
    landing = aircraft_packet(landed)
    assert landing["phase"] == "landed"
    assert landing["rollout"] is True
    assert landing["spoilers"]
    assert landing["reversers"]


def test_cpp_renderer_reads_the_phase_and_rollout_fields():
    root = Path(__file__).resolve().parents[1] / "xplane" / "plugin" / "src"
    header = (root / "Traffic.h").read_text(encoding="utf-8")
    renderer = (root / "TrafficRenderer.cpp").read_text(encoding="utf-8")
    assert 'Text(a, "phase", 24)' in header
    assert 'Light(a, "rollout")' in header
    assert 's.phase == "landed"' in renderer


# ---------------------------------------------------------------------------
# 14. EVOT is a fixed-wing turboprop
# ---------------------------------------------------------------------------

def test_evot_is_not_a_helicopter_and_gets_fixed_wing_pilot():
    from meridianatc.atc.live import observed_type, type_kind
    from meridianatc.integrations.xpnative import HELICOPTER_TYPES, NativePilot

    assert "EVOT" not in HELICOPTER_TYPES
    assert observed_type("EVOT") == "EVOT"
    assert type_kind("EVOT") == "fixed_wing"
    pilot = NativePilot("EVOT", helicopter="EVOT" in HELICOPTER_TYPES)
    assert pilot.helicopter is False
    assert hasattr(pilot, "_throttle") and not hasattr(pilot, "_collective")

    root = Path(__file__).resolve().parents[1] / "xplane" / "plugin" / "src"
    renderer = (root / "TrafficRenderer.cpp").read_text(encoding="utf-8")
    heli_block = renderer.split("static const std::set<std::string> heliTypes", 1)[1]
    heli_block = heli_block.split("};", 1)[0]
    assert '"EVOT"' not in heli_block
    assert '{"EVOT", {"TBM9"' in renderer
