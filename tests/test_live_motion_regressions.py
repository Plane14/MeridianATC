"""Regressions measured in the live sim, 1 Dec 2026: feed teleports, frozen
positions still reporting speed, the touchdown altitude snap, and adoption
of another airport's ground traffic."""

import math
from dataclasses import dataclass
from types import SimpleNamespace

import pytest


@dataclass
class Pose:
    latitude: float = 0.0
    longitude: float = 0.0
    heading: float = 0.0
    on_ground: bool = False
    ground_speed_kt: float = 0.0
    altitude_ft: float = 0.0
    hex: str = ""
    callsign: str = ""
    source: str = "live"

from meridianatc.atc.live import (
    CARRY_AIR_S,
    GONE_AFTER_S,
    IMPLAUSIBLE_RESET,
    LiveRoster,
    Sample,
    _between,
)


def _flight(hex_="abc123", lat=40.5, lon=-74.0, alt=5000.0, gs=120.0,
            track=90.0, vs=0.0, t=1000.0, on_ground=False):
    return SimpleNamespace(hex=hex_, callsign="N1", registration="N1",
                           type="C172", category="", lat=lat, lon=lon,
                           alt_ft=alt, on_ground=on_ground, gs_kt=gs,
                           track=track, vs_fpm=vs, squawk="", t=t)


def _feed(roster, flights, at):
    roster.update(flights, at)


# -- impossible motion between reports is not drawn -------------------------

def test_teleport_report_rejected():
    roster = LiveRoster(delay_s=30.0)
    f1 = _flight(t=1000.0)
    _feed(roster, [f1], 1001.0)
    # 60 nm away 30 s later: 7200 kt, impossible.
    f2 = _flight(lat=41.5, t=1030.0)
    _feed(roster, [f2], 1031.0)
    samples = roster.history["abc123"]
    assert len(samples) == 1, "the impossible jump was added to the history"


def test_teleport_accepted_after_repeated_reports():
    roster = LiveRoster(delay_s=30.0)
    _feed(roster, [_flight(t=1000.0)], 1001.0)
    for i in range(IMPLAUSIBLE_RESET):
        _feed(roster, [_flight(lat=41.5, t=1030.0 + i * 10)], 1031.0 + i * 10)
    samples = roster.history["abc123"]
    assert samples[-1].lat == 41.5, "persistent new position never accepted"


def test_plausible_motion_kept():
    roster = LiveRoster(delay_s=30.0)
    _feed(roster, [_flight(t=1000.0)], 1001.0)
    # 120 kt for 30 s is exactly one nautical mile: fine.
    _feed(roster, [_flight(lat=40.5, lon=-74.0 + 1.0 / (60 * math.cos(math.radians(40.5))), t=1030.0)], 1031.0)
    assert len(roster.history["abc123"]) == 2


# -- a pinned carry reports no speed ----------------------------------------

def test_pinned_carry_reports_zero_speed():
    roster = LiveRoster(delay_s=30.0)
    _feed(roster, [_flight(t=1000.0, gs=150.0)], 1001.0)
    field = SimpleNamespace(latitude=40.5, longitude=-74.0, elevation_ft=13.0)
    # Drawn while the carry is still gliding: it moves and says so.
    t_glide = 1000.0 + CARRY_AIR_S - 10.0
    one = roster._at("abc123", t_glide, field)
    assert one.ground_speed_kt == 150.0
    # Past the horizon the position is pinned; the speed must not claim otherwise.
    t_pinned = 1000.0 + CARRY_AIR_S + 2.0
    one = roster._at("abc123", t_pinned, field)
    assert one is not None and one != "gone"
    assert one.ground_speed_kt == 0.0
    assert one.vertical_speed_fpm == 0.0
    # And it is gone once the carry truly runs out.
    t_gone = 1000.0 + CARRY_AIR_S + roster.delay_s + GONE_AFTER_S + 1.0
    assert roster._at("abc123", t_gone, field) == "gone"


# -- altitude glides through the touchdown ----------------------------------

def test_touchdown_altitude_is_continuous():
    air = Sample(t=0.0, lat=40.0, lon=-74.0, alt=200.0, track=90.0,
                 gs=70.0, vs=-600.0, on_ground=False, heading=90.0)
    ground = Sample(t=20.0, lat=40.005, lon=-73.995, alt=None, track=90.0,
                    gs=40.0, vs=0.0, on_ground=True, heading=90.0)
    elevation = 13.0
    alts = []
    for u in (0.3, 0.5, 0.7, 0.9):
        t = u * 20.0
        lat, lon, alt, heading, gs, vs, og = _between(air, ground, t, elevation)
        alts.append(alt)
    # Nothing like the old one-step drop of the whole height at the middle:
    # each step descends part of the way, never below the ground.
    for before, after in zip(alts, alts[1:], strict=False):
        assert after < before
        assert before - after < 80.0, f"vertical snap of {before - after:.0f} ft"
    assert alts[-1] >= elevation
    lat, lon, alt, *_ = _between(air, ground, 20.0, elevation)
    assert alt == elevation


def test_airborne_interval_unchanged():
    a = Sample(t=0.0, lat=40.0, lon=-74.0, alt=5000.0, track=90.0,
               gs=200.0, vs=1000.0, on_ground=False, heading=90.0)
    b = Sample(t=20.0, lat=40.02, lon=-73.95, alt=6000.0, track=90.0,
               gs=210.0, vs=1000.0, on_ground=False, heading=90.0)
    _, _, alt, *_ = _between(a, b, 10.0, 13.0)
    assert 5400.0 < alt < 5600.0


# -- adoption stays on this field -------------------------------------------

def test_ground_adoption_needs_the_field():
    from meridianatc.atc.traffic.core import TrafficInjector
    injector = TrafficInjector.__new__(TrafficInjector)
    injector.field = SimpleNamespace(
        ident="KJFK", latitude=40.6413, longitude=-73.7781, elevation_ft=13.0)
    injector.radius_nm = 100.0
    injector._live_flew = {"abc123"}
    flight = SimpleNamespace(origin="", destination="", phase="inbound")
    one = SimpleNamespace(on_ground=True, hex="abc123",
                          latitude=40.85, longitude=-74.06,  # Teterboro, ~18 nm
                          altitude_ft=9.0, vertical_speed_fpm=0.0)
    assert injector._live_arriving(flight, one) is None
    # Same aircraft on the ground at the field itself: still adoptable.
    near = SimpleNamespace(on_ground=True, hex="abc123",
                           latitude=40.6450, longitude=-73.7800,
                           altitude_ft=13.0, vertical_speed_fpm=0.0)
    assert injector._live_arriving(flight, near) is True


# -- handbacks are continuous, not one aeroplane popping after another -----------

def test_mass_unadoption_is_not_staggered():
    from meridianatc.atc.traffic.core import TrafficInjector
    injector = TrafficInjector.__new__(TrafficInjector)
    injector.field = SimpleNamespace(
        ident="KJFK", latitude=40.6413, longitude=-73.7781, elevation_ft=13.0,
        stations={}, thresholds={}, surfaces={}, weather=None)
    injector.live_managed = False
    injector.user = SimpleNamespace(has_position=True)
    injector.ground = None
    # A dozen adopted live aeroplanes, the way a busy sky hands them back.
    unadopted = []

    class F:
        observed = False
        source = "live"
        done = False
        observed_id = 0
        written = "N00000"
        static = False

        def __init__(self, i):
            self.written = f"N{i:05d}"

    injector.flights = [F(i) for i in range(12)]
    injector.statics = []
    injector._materialising = []
    injector._asked_for = []
    injector._parked_observed = {}
    injector._unadopt = lambda f, now: unadopted.append(f.written)
    injector._rejoin_the_feed = lambda seen, now: list(seen)
    injector._live_pose = lambda one, now: one
    injector._is_user = lambda one: False
    injector._note_parked = lambda *a, **k: None
    injector.works_here = lambda *a, **k: False
    injector._works_here = lambda *a, **k: False
    injector.set_observed([], 1000.0)
    assert len(unadopted) == 12, \
        "staggering the handbacks leaves adopted traffic on stale positions"


# -- the nose swings round onto the stand at a walking pace ------------------

def test_stand_heading_is_rate_limited():
    from meridianatc.atc.traffic.core import TrafficInjector
    injector = TrafficInjector.__new__(TrafficInjector)
    injector.field = SimpleNamespace(
        ident="KJFK", latitude=40.6413, longitude=-73.7781, elevation_ft=13.0,
        stations={}, thresholds={}, surfaces={}, weather=None)
    injector.ground = SimpleNamespace(
        to_xy=lambda lat, lon: (0.0, 0.0),
        to_latlon=lambda x, z: (40.6413, -73.7781),
        stand_at=lambda x, z: SimpleNamespace(x=0.0, z=0.0, heading=200.0))
    injector.navdb = None
    injector._roll_in = lambda one, now: None
    injector._live_flew = set()
    injector.live_snapped = {}
    injector._stand_turning = {}
    one = Pose(latitude=40.6413, longitude=-73.7781, heading=110.0,
               on_ground=True, ground_speed_kt=0.0, altitude_ft=13.0,
               callsign="N1")
    first = injector._live_pose(one, 1000.0)
    # A quarter of a second in, the nose has moved no more than a couple of
    # degrees -- not the 90 it used to snap.
    turn = abs((first.heading - 110.0 + 180.0) % 360.0 - 180.0)
    assert turn <= 3.0, f"snapped {turn:.0f} degrees in one pass"
    # Given time it does come round onto the stand's line.
    last = first
    for i in range(1, 40):
        last = injector._live_pose(one, 1000.0 + i * 0.5)
    assert abs((last.heading - 200.0 + 180.0) % 360.0 - 180.0) < 2.0


# -- runways at the next airport over snap the same --------------------------

def test_neighbour_runway_snapping():
    from meridianatc.atc.traffic.core import TrafficInjector
    injector = TrafficInjector.__new__(TrafficInjector)
    injector.field = SimpleNamespace(
        ident="KJFK", latitude=40.6413, longitude=-73.7781, elevation_ft=13.0,
        stations={}, thresholds={}, surfaces={}, weather=None)
    injector.ground = None
    injector._roll_in = lambda one, now: None
    injector._live_flew = set()
    injector.live_snapped = {}
    injector._stand_turning = {}
    # A runway 5 nm off, 3000 m long on a 90/270 line, east-west.
    rw_lat, rw_lon = 40.72, -73.78
    runway = SimpleNamespace(
        closed=False, length_ft=9842.0,
        ends=lambda: [("09", 90.0, rw_lat, rw_lon - 0.02),
                      ("27", 270.0, rw_lat, rw_lon + 0.02)])
    injector.navdb = SimpleNamespace(
        nearest_airport=lambda lat, lon, **kw: SimpleNamespace(ident="KLGA"),
        runways=lambda ident: [runway])
    injector._neighbour_cache = {}
    # Rolling out on 09, a touch left of the line, at the neighbour's.
    one = Pose(latitude=rw_lat - 0.0001, longitude=rw_lon - 0.01,
               heading=88.0, on_ground=True, ground_speed_kt=80.0,
               altitude_ft=20.0, callsign="N2")
    posed = injector._live_pose(one, 1000.0)
    assert abs(posed.latitude - rw_lat) < 1e-6, \
        "not pulled onto the neighbour's centreline"
    assert posed.heading == 90.0
    # And nowhere near a runway: the pose is the feed's own.
    far = Pose(latitude=40.0, longitude=-73.0, heading=88.0,
               on_ground=False, ground_speed_kt=200.0, altitude_ft=5000.0,
               callsign="N3")
    injector.navdb = SimpleNamespace(
        nearest_airport=lambda lat, lon, **kw: None,
        runways=lambda ident: [])
    injector._neighbour_cache = {}
    posed = injector._live_pose(far, 1000.0)
    assert posed.latitude == 40.0 and posed.heading == 88.0


def test_handback_blends_managed_pose_onto_the_feed():
    from meridianatc.atc.traffic.core import TrafficInjector
    injector = TrafficInjector.__new__(TrafficInjector)
    injector._taken_over = {1}
    injector._flown_for = {1: object()}
    injector._parked_since = {}
    injector._live_stands = {}
    injector._release_all = lambda flight: None
    injector.pending = []
    injector.statics = []
    target = SimpleNamespace(clear=lambda: None)
    flight = SimpleNamespace(
        observed_id=1, static=False, target=target, commands=[], doing=None,
        assigned_heading=None, assigned_altitude_ft=None,
        assigned_speed_kt=None, extending=True, live_airborne=True,
        held_since=1.0, step=3, next_at=4.0, written="N12345",
        latitude=40.0, longitude=-74.0, altitude_ft=1000.0,
        heading=90.0, track=90.0, ground_speed_kt=150.0,
        vertical_rate_fpm=-500.0)

    injector._unadopt(flight, 1000.0)
    # The feed's first corrected pose is a mile away and heading north.
    flight.latitude = 40.1
    flight.longitude = -73.9
    flight.altitude_ft = 1400.0
    flight.heading = 360.0
    flight.track = 360.0
    flight.ground_speed_kt = 170.0
    flight.vertical_rate_fpm = -300.0
    injector._blend_readback(flight, 1002.5)

    assert flight.latitude == pytest.approx(40.05)
    assert flight.longitude == pytest.approx(-73.95)
    assert flight.altitude_ft == pytest.approx(1200.0)
    # Ninety degrees of turn is blended circularly through northeast.
    assert flight.heading == pytest.approx(45.0)
    assert flight.track == pytest.approx(45.0)
    assert flight.ground_speed_kt == pytest.approx(160.0)
    assert flight.vertical_rate_fpm == pytest.approx(-400.0)

    injector._blend_readback(flight, 1006.0)
    assert flight._feed_blend_from is None
