"""Regressions measured in the live sim, 1 Dec 2026: feed teleports, frozen
positions still reporting speed, the touchdown altitude snap, and adoption
of another airport's ground traffic."""

import math
from types import SimpleNamespace

from meridianatc.atc.live import (
    CARRY_AIR_S, GONE_AFTER_S, IMPLAUSIBLE_RESET, LiveRoster, Sample, _between)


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
    for before, after in zip(alts, alts[1:]):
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
