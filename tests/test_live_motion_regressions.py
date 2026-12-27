"""Regressions measured in the live sim, 1 Dec 2026: feed teleports, frozen
positions still reporting speed, the touchdown altitude snap, and adoption
of another airport's ground traffic."""

import math
from dataclasses import dataclass
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


@dataclass
class Pose:
    latitude: float = 0.0
    longitude: float = 0.0
    heading: float = 0.0
    track: float = 0.0
    on_ground: bool = False
    ground_speed_kt: float = 0.0
    altitude_ft: float = 0.0
    hex: str = ""
    callsign: str = ""
    source: str = "live"
    object_id: int = 0
    type_code: str = ""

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


def test_a_reported_nose_heading_is_not_replaced_by_the_ground_track():
    f = _flight(track=90.0)
    f.heading = 82.0
    assert Sample.of(f, None).heading == 82.0
    assert Sample.of(f, None).track == 90.0


def test_an_older_answer_does_not_rewind_the_feed_clock():
    """Out-of-order source batches must not make an outage look young again."""
    roster = LiveRoster(delay_s=30.0)
    _feed(roster, [_flight(t=1000.0)], 200.0)
    _feed(roster, [_flight(t=1010.0)], 199.0)
    assert roster.answered_at == 200.0


# -- the map joins across the antimeridian -----------------------------------

def test_live_interpolation_crosses_the_antimeridian_the_short_way():
    """179.9 to -179.9 is 0.2 degrees east, not 359.8 degrees west."""
    a = Sample(t=100.0, lat=0.0, lon=179.8, alt=10000.0, track=90.0,
               gs=120.0, vs=0.0, on_ground=False, heading=90.0)
    b = Sample(t=110.0, lat=0.0, lon=-179.8, alt=10000.0, track=90.0,
               gs=120.0, vs=0.0, on_ground=False, heading=90.0)

    _, lon, *_ = _between(a, b, 105.0, 0.0)

    assert abs(abs(lon) - 180.0) < 0.01


def test_follower_local_plane_crosses_the_antimeridian_the_short_way():
    from meridianatc.atc.follow import Follower
    follower = Follower({"lat": 0.0, "lon": 179.9, "alt": 0.0}, 100.0)

    x, z = follower._xy(0.0, -179.9)
    assert x > 0.0
    assert abs(x) < 25000.0

    lat, lon = follower._latlon(x, z)
    assert lat == pytest.approx(0.0, abs=1e-6)
    assert lon == pytest.approx(-179.9, abs=1e-6)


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


def test_fallback_landing_carries_on_without_the_delay_jump():
    """The drawn aeroplane is already live-delay seconds down its path when
    the feed outage begins. Taking the pose's historical timestamp as the
    integration clock moved it the whole delay again in one tick -- a mile
    forward at approach speed."""
    from meridianatc.navdata.build import haversine_nm

    roster = LiveRoster(fallback_after_s=60.0, delay_s=30.0)
    field = SimpleNamespace(latitude=40.0, longitude=-74.0,
                            elevation_ft=100.0)
    west_10nm = -74.0 - 10.0 / (60.0 * math.cos(math.radians(40.0)))
    _feed(roster, [_flight(lat=40.0, lon=west_10nm, alt=3000.0,
                           gs=120.0, track=90.0, t=1000.0)], 1001.0)
    before = roster.seen(1060.9, field)[0]
    after = roster.seen(1061.1, field)[0]
    jumped_nm = haversine_nm(before.latitude, before.longitude,
                             after.latitude, after.longitude)
    # Two tenths of a second at 120 kt is seven thousandths of a mile,
    # not the whole thirty-second display delay again.
    assert jumped_nm < 0.05


def test_fallback_landing_turns_its_track_with_the_heading():
    """Once the fallback steers the arrival at the field, heading and track
    are the same again: leaving the feed's original track on the pose makes
    every renderer extrapolate along the old line."""
    roster = LiveRoster(fallback_after_s=60.0, delay_s=30.0)
    field = SimpleNamespace(latitude=40.0, longitude=-74.0,
                            elevation_ft=100.0)
    west_10nm = -74.0 - 10.0 / (60.0 * math.cos(math.radians(40.0)))
    _feed(roster, [_flight(lat=39.95, lon=west_10nm, alt=3000.0,
                           gs=120.0, track=90.0, t=1000.0)], 1001.0)
    roster.seen(1061.1, field)
    one = roster.seen(1062.1, field)[0]
    assert one.heading != pytest.approx(90.0, abs=1.0)
    assert one.track == pytest.approx(one.heading, abs=0.2)


def test_fallback_landing_survives_until_the_returning_feed_is_visible():
    """A feed that returns has no thirty seconds of history yet. Dropping
    the fallback copy at the first new report makes the arrival vanish for
    the whole display delay even though nothing drawable has replaced it."""
    roster = LiveRoster(fallback_after_s=60.0, delay_s=30.0)
    field = SimpleNamespace(latitude=40.0, longitude=-74.0,
                            elevation_ft=100.0)
    west_10nm = -74.0 - 10.0 / (60.0 * math.cos(math.radians(40.0)))
    _feed(roster, [_flight(lat=40.0, lon=west_10nm, alt=3000.0,
                           gs=120.0, track=90.0, t=1000.0)], 1001.0)
    assert roster.seen(1061.1, field)
    _feed(roster, [_flight(lat=40.0, lon=-74.05, alt=500.0,
                           gs=120.0, track=90.0, t=1100.0)], 1100.0)
    assert roster.seen(1101.0, field), \
        "the fallback was dropped before the delayed feed could be drawn"
    visible = roster.seen(1130.1, field)
    assert len(visible) == 1
    assert not visible[0].landed_by_us
    assert "abc123" not in roster.carried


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


# -- handbacks are continuous, not staggered onto stale positions -----------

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


def test_two_live_airframes_cannot_work_one_callsign():
    """Duplicate transponders happen in real feeds. Two hexes with one
    callsign are not two aircraft ATC can work: the nearer report is the
    strip, and the other is not admitted."""
    from meridianatc.atc.traffic.core import TrafficInjector
    injector = TrafficInjector.__new__(TrafficInjector)
    injector.field = SimpleNamespace(
        ident="KJFK", latitude=40.0, longitude=-74.0, elevation_ft=13.0,
        stations={}, thresholds={}, surfaces={}, weather=None)
    injector.live_managed = False
    injector.user = SimpleNamespace(has_position=True)
    injector.flights = []
    injector.statics = []
    injector._materialising = []
    injector._asked_for = []
    injector._parked_observed = {}
    injector._rejoin_the_feed = lambda seen, now: list(seen)
    injector._live_pose = lambda one, now: one
    injector._is_user = lambda one: False
    injector._note_parked = lambda *a, **k: None
    injector._works_here = lambda *a, **k: True

    def strip(one):
        return SimpleNamespace(
            observed=True, source="live", done=False,
            observed_id=one.object_id, written=one.callsign,
            type_code="", category="", origin="", destination="")

    injector._observed_flight = strip
    injector._read_observed = lambda *a, **k: None
    farther = Pose(latitude=40.01, longitude=-74.0, on_ground=False,
                   altitude_ft=5000.0, callsign="DUP1", object_id=101,
                   hex="aaa001")
    nearer = Pose(latitude=40.001, longitude=-74.0, on_ground=False,
                  altitude_ft=5000.0, callsign="DUP1", object_id=102,
                  hex="bbb002")

    injector.set_observed([farther, nearer], 1000.0)

    strips = [f.observed_id for f in injector.flights if f.written == "DUP1"]
    assert strips == [102]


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

    creeping = Pose(latitude=40.6413, longitude=-73.7781, heading=110.0,
                    track=110.0, on_ground=True, ground_speed_kt=2.0,
                    altitude_ft=13.0, callsign="N1")
    pinned = injector._live_pose(creeping, 1021.0)
    assert pinned.ground_speed_kt == 0.0, \
        "a pose pinned to the stand still carried speed for extrapolation"


def test_a_slow_move_out_of_a_stand_borrows_the_stands_nose_reference():
    """The feed's first surface report carries a ground track, not a nose.
    A few knots directly backwards out of a stand is a pushback, so the
    stand's parked heading is the only truthful nose reference available."""
    from meridianatc.atc.traffic.core import TrafficInjector
    injector = TrafficInjector.__new__(TrafficInjector)
    injector.field = SimpleNamespace(
        ident="KJFK", latitude=40.6413, longitude=-73.7781,
        elevation_ft=13.0, thresholds={}, surfaces={}, weather=None)
    injector.ground = SimpleNamespace(
        to_xy=lambda lat, lon: (0.0, 0.0),
        to_latlon=lambda x, z: (40.6413, -73.7781),
        stand_at=lambda x, z: SimpleNamespace(x=0.0, z=0.0, heading=20.0),
        edges={})
    injector.navdb = None
    injector._roll_in = lambda one, now: None
    injector._live_flew = set()
    injector.live_snapped = {}
    injector._stand_turning = {}
    one = Pose(latitude=40.6413, longitude=-73.7781, heading=200.0,
               track=200.0, on_ground=True, ground_speed_kt=5.0,
               altitude_ft=13.0, callsign="N1")

    posed = injector._live_pose(one, 1000.0)

    assert posed.heading == pytest.approx(20.0)
    assert posed.ground_speed_kt == pytest.approx(5.0)


def test_first_contact_reverse_movement_is_a_pushback():
    """A session can start after the tug is already moving. Even when the
    first surface report seeds the nose with its ground track, the stand it
    is reversing out of still identifies the pushback."""
    from meridianatc.atc.traffic.core import TrafficInjector
    injector = TrafficInjector.__new__(TrafficInjector)
    injector.field = SimpleNamespace(
        latitude=40.6413, longitude=-73.7781, thresholds={})
    injector.ground = SimpleNamespace(
        to_xy=lambda lat, lon: (0.0, 0.0),
        stand_at=lambda x, z: SimpleNamespace(x=0.0, z=0.0, heading=20.0))
    flight = SimpleNamespace(phase="taxi")
    one = Pose(latitude=40.6413, longitude=-73.7781,
               heading=200.0, track=200.0, on_ground=True,
               ground_speed_kt=5.0)
    assert injector._observed_phase(flight, one, None) == "pushback"


def test_a_pushback_yields_to_the_pilot_in_its_direction_of_travel():
    """The give-way cone is about the path, not the nose. A live aircraft
    pushing tail-first otherwise ignores the pilot it is reversing towards
    and freezes for somebody ahead of its nose instead."""
    from meridianatc.atc.traffic.core import TrafficInjector
    injector = TrafficInjector.__new__(TrafficInjector)
    injector.user = SimpleNamespace(
        has_position=True, on_ground=True, latitude=40.0,
        longitude=-74.0012, heading=90.0, ground_speed_kt=0.0)
    flight = SimpleNamespace(
        on_ground=True, ground_speed_kt=6.0, latitude=40.0,
        longitude=-74.0, heading=90.0, track=270.0, live_held="",
        _nose_to_nose_at=0.0)

    assert injector._pilot_ahead(flight, 100.0)


def test_roll_in_carries_the_track_toward_the_stand():
    """The stand roll-in is a movement the pose fixer itself creates. If it
    changes only the heading, dead-reckoning still follows the feed's old
    track rather than the path being drawn."""
    from meridianatc.atc.traffic.core import TrafficInjector
    injector = TrafficInjector.__new__(TrafficInjector)
    injector.field = SimpleNamespace(
        ident="KJFK", latitude=40.0, longitude=-74.0, elevation_ft=13.0)
    injector.ground = SimpleNamespace(
        to_xy=lambda lat, lon: ((lon + 74.0) * 111320.0,
                                (lat - 40.0) * 111320.0),
        to_latlon=lambda x, z: (40.0 + z / 111320.0,
                                -74.0 + x / 111320.0))
    stand = SimpleNamespace(index=1, x=0.0, z=50.0, heading=0.0, radius=20.0)
    injector._stand_ahead = lambda one: stand
    injector._live_stands = {}
    injector._live_moving = set()
    injector._live_flew = {"abc123"}
    injector.live_snapped = {}
    one = Pose(latitude=40.0, longitude=-74.0, heading=210.0, track=220.0,
               on_ground=True, ground_speed_kt=8.0, altitude_ft=13.0,
               hex="abc123", callsign="N1", object_id=42)

    posed = injector._roll_in(one, 1000.0)

    assert posed is not None
    assert posed.heading == pytest.approx(0.0, abs=0.5)
    assert posed.track == pytest.approx(posed.heading, abs=0.5)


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
               heading=88.0, track=120.0, on_ground=True,
               ground_speed_kt=80.0, altitude_ft=20.0, callsign="N2")
    posed = injector._live_pose(one, 1000.0)
    assert abs(posed.latitude - rw_lat) < 1e-6, \
        "not pulled onto the neighbour's centreline"
    assert posed.heading == 90.0
    assert posed.track == pytest.approx(90.0)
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


def test_an_airborne_lead_drops_a_permanent_ground_ghost():
    """The LECU failure mode: the feed's lead says the real aircraft has
    departed, while the delayed copy is still a motionless statue on the
    runway long after the display delay should have caught up."""
    roster = LiveRoster(delay_s=30.0)
    roster.answered_at = 1000.0
    roster.history["347402"] = [object()]
    field = SimpleNamespace(latitude=40.37, longitude=-3.776, elevation_ft=2269.0)

    calls = []

    def fake_at(hex_, t, field_):
        from meridianatc.atc.live import LiveSeen
        base = dict(object_id=1, callsign="QFY62F", type_code="P208",
                    latitude=40.370, longitude=-3.776, altitude_ft=2269.0,
                    heading=274.0, vertical_speed_fpm=0.0,
                    registration="", hex=hex_)
        calls.append(t)
        if len(calls) % 2:
            return LiveSeen(ground_speed_kt=0.0, on_ground=True, **base)
        return LiveSeen(ground_speed_kt=80.0, on_ground=False, **base)

    roster._at = fake_at
    first = roster.seen(1030.0, field)
    assert first and first[0].lead is not None
    assert roster.seen(1081.0, field) == []
    assert "347402" not in roster.history


def test_runway_occupancy_uses_the_live_lead_not_the_delayed_ghost(monkeypatch):
    """A live departure may be drawn behind the feed; separation is worked
    against where the real aircraft is now."""
    import meridianatc.atc.occupancy as occupancy

    final = SimpleNamespace(lat=40.370240221264886,
                            lon=-3.776372213204695,
                            course=273.8398742675781,
                            displaced_nm=0.0)
    monkeypatch.setattr(occupancy, "final_for", lambda *a: final)
    monkeypatch.setattr(occupancy, "runway_length_nm", lambda *a: 0.8)
    monkeypatch.setattr(occupancy, "runway_half_width_nm", lambda *a: 0.008)
    airport = SimpleNamespace(ident="LECU", elev_ft=2269.0)
    lead = SimpleNamespace(latitude=40.36, longitude=-3.79,
                           altitude_ft=2500.0, heading=274.0,
                           ground_speed_kt=86.0, on_ground=False,
                           vertical_speed_fpm=700.0)
    contact = SimpleNamespace(
        latitude=40.370258, longitude=-3.776706, altitude_ft=2269.0,
        heading=274.0, ground_speed_kt=0.0, on_ground=True,
        source="live", live_held="", lead_pose=lead,
        describe=lambda language="en": "a P208", written="QFY62F")

    assert occupancy.on_the_runway(None, airport, "27", [contact]) == []

    contact.live_held = "runway"
    assert occupancy.on_the_runway(None, airport, "27", [contact])


def test_proactive_takeoff_release_waits_for_the_actual_lineup(monkeypatch):
    """LECU: heading 020 fifty-eight metres off the centreline is still the
    connector, however clear the runway itself is."""
    import meridianatc.atc.circuit as circuit
    import meridianatc.atc.final as final_mod
    from meridianatc.atc.departure import DepartureWatch

    final = SimpleNamespace(lat=40.370240221264886,
                            lon=-3.776372213204695,
                            course=273.8398742675781)
    monkeypatch.setattr(final_mod, "final_for", lambda *a: final)
    monkeypatch.setattr(circuit, "runway_length_nm", lambda *a: 0.8)
    watch = DepartureWatch.__new__(DepartureWatch)
    watch.navdb = SimpleNamespace()
    session = SimpleNamespace(departure_runway="27", lined_up=True,
                              aircraft=SimpleNamespace(type_code="BE9L"))
    field = SimpleNamespace(ident="LECU")

    turning = SimpleNamespace(has_position=True, latitude=40.369732,
                              longitude=-3.776701, heading_true=20.6)
    assert not watch._positioned_for_takeoff(field, session, turning)

    aligned = SimpleNamespace(has_position=True, latitude=40.37027,
                              longitude=-3.777345, heading_true=277.2)
    assert watch._positioned_for_takeoff(field, session, aligned)


def test_holding_point_release_is_not_blocked_by_a_lineup_never_instructed(monkeypatch):
    """Wake/night/occupied-runway holds are held short, not LUAW: their
    release must not wait for a line-up the crew was never told to perform."""
    import meridianatc.atc.circuit as circuit
    import meridianatc.atc.final as final_mod
    from meridianatc.atc.departure import DepartureWatch

    final = SimpleNamespace(lat=40.370240221264886,
                            lon=-3.776372213204695,
                            course=273.8398742675781)
    monkeypatch.setattr(final_mod, "final_for", lambda *a: final)
    monkeypatch.setattr(circuit, "runway_length_nm", lambda *a: 0.8)
    watch = DepartureWatch.__new__(DepartureWatch)
    watch.navdb = SimpleNamespace()
    session = SimpleNamespace(departure_runway="27", lined_up=False,
                              held_for_landing="",
                              aircraft=SimpleNamespace(type_code="BE9L"))
    field = SimpleNamespace(ident="LECU")
    holding_short = SimpleNamespace(has_position=True, latitude=40.369732,
                                    longitude=-3.776701, heading_true=20.6)
    assert watch._positioned_for_takeoff(field, session, holding_short)


def test_conditional_lineup_behind_does_not_run_the_luaw_clock():
    """LECU: "behind the landing Cessna, line up behind" is not yet LUAW
    status while the crew is still correctly outside the runway."""
    import time as time_mod

    from meridianatc.atc.callsigns import parse_callsign
    from meridianatc.atc.departure import DepartureWatch
    from meridianatc.atc.phraseology import Aircraft
    from meridianatc.atc.session import FlightSession, Phase

    aircraft = Aircraft(parse_callsign("EC-MGG"), type_code="BE9L")
    session = FlightSession(aircraft)
    session.phase = Phase.LINED_UP
    session.departure_runway = "27"
    session.lined_up = True
    session.lined_up_at = time_mod.monotonic() - 200.0
    session.conditional_lineup_behind = "the landing Cessna"
    brain = Mock()
    brain.runway_available = Mock(return_value=False)
    brain.realism = SimpleNamespace(delays=True)
    watch = DepartureWatch(SimpleNamespace(
        airport=lambda ident: SimpleNamespace(ident=ident)), brain)
    watch._luaw_advisory = Mock()
    station = SimpleNamespace(ident="LECU", position="TWR", mhz=118.7)
    state = SimpleNamespace(on_ground=True)
    assert watch.look(session, station, state, time_mod.monotonic()) is None
    watch._luaw_advisory.assert_not_called()


def test_releasing_the_conditional_lineup_starts_the_luaw_clock_then():
    """The ninety seconds belong to the effective line-up, not the minutes
    spent waiting for the landing traffic the conditional was behind."""
    import time as time_mod

    from meridianatc.atc.callsigns import parse_callsign
    from meridianatc.atc.phraseology import Aircraft
    from meridianatc.atc.session import FlightSession
    from meridianatc.atc.watch import SurfaceWatch

    aircraft = Aircraft(parse_callsign("EC-MGG"), type_code="BE9L")
    session = FlightSession(aircraft)
    session.departure_runway = "27"
    session.conditional_lineup_behind = "the landing Cessna"
    session.lined_up_at = time_mod.monotonic() - 300.0
    navdb = Mock()
    navdb.runway_strip = lambda ident, runway: (runway or "")[:2]
    navdb.airport = Mock(return_value=SimpleNamespace(ident="LECU"))
    brain = Mock()
    brain.landing_on_top = Mock(return_value=None)
    brain._runway_blocked = Mock(return_value=False)
    watch = SurfaceWatch(navdb, brain)
    before = time_mod.monotonic()
    assert watch._allowed("LECU", session, "27")
    assert session.conditional_lineup_behind == ""
    assert session.lined_up_at >= before
