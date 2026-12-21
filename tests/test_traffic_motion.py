"""Regression coverage for the traffic movement model's speed bookkeeping."""

from types import SimpleNamespace

import pytest

from meridianatc.atc.flying import (
    AIRLINER,
    Target,
    airspeed_from_ground,
    step,
)


def aircraft(**overrides):
    state = dict(
        latitude=50.0,
        longitude=8.0,
        altitude_ft=5000.0,
        heading=360.0,
        ground_speed_kt=150.0,
        air_speed_kt=150.0,
        vertical_rate_fpm=0.0,
        on_ground=False,
        track=360.0,
        wind_deg=0.0,
        wind_kt=0.0,
    )
    state.update(overrides)
    return SimpleNamespace(**state)


def fly(flight, seconds=1.0, speed=150.0):
    step(flight, Target(heading=360.0, altitude_ft=5000.0, speed_kt=speed),
         AIRLINER, seconds, energy=True)


def test_no_wind_keeps_airspeed_and_groundspeed_together():
    flight = aircraft()
    fly(flight)
    assert flight.air_speed_kt == pytest.approx(150.0)
    assert flight.ground_speed_kt == pytest.approx(150.0)
    assert flight.track % 360.0 == pytest.approx(0.0)


def test_headwind_reduces_groundspeed_not_airspeed():
    # Wind *from* the north is a headwind for a northbound aeroplane.
    flight = aircraft(wind_deg=360.0, wind_kt=20.0)
    fly(flight)
    assert flight.air_speed_kt == pytest.approx(150.0)
    assert flight.ground_speed_kt == pytest.approx(130.0)
    assert flight.track % 360.0 == pytest.approx(0.0)


def test_crosswind_drifts_the_track_withoutchanging_the_commanded_airspeed():
    # Wind *from* the east blows toward the west, so the northbound track
    # drifts left of the heading while the airframe still flies 150 kt.
    flight = aircraft(wind_deg=90.0, wind_kt=20.0)
    fly(flight)
    assert flight.air_speed_kt == pytest.approx(150.0)
    assert flight.ground_speed_kt == pytest.approx((150.0 ** 2 + 20.0 ** 2) ** 0.5)
    assert 345.0 < flight.track < 360.0


def test_legacy_states_adopt_groundspeed_as_airspeed_once():
    # Live aircraft and older harnesses only carry groundspeed. With no wind
    # the distinction does not exist, so the first integrated step adopts it.
    flight = aircraft(air_speed_kt=0.0, ground_speed_kt=140.0)
    fly(flight, speed=140.0)
    assert flight.air_speed_kt == pytest.approx(140.0)
    assert flight.ground_speed_kt == pytest.approx(140.0)


def test_course_navigation_crabs_into_the_wind_and_holds_the_track():
    flight = aircraft(heading=360.0, wind_deg=90.0, wind_kt=25.0,
                      longitude=8.0)
    start_lon = flight.longitude
    for _ in range(120):
        step(flight, Target(course=360.0, speed_kt=150.0), AIRLINER, 0.5,
             energy=True)
    assert 2.0 < flight.heading < 15.0
    track_error = abs((flight.track - 360.0 + 540.0) % 360.0 - 180.0)
    assert track_error < 0.5
    assert flight.longitude == pytest.approx(start_lon, abs=0.002)


def test_observed_groundspeed_is_converted_back_to_airspeed_for_adoption():
    assert airspeed_from_ground(130.0, 360.0, 360.0, 20.0) == pytest.approx(150.0)
    assert airspeed_from_ground(150.0, 360.0, 0.0, 0.0) == pytest.approx(150.0)


def test_the_field_wind_reaches_the_movement_model():
    from unittest.mock import Mock

    from meridianatc.atc.traffic import TrafficInjector
    from meridianatc.atc.traffic._shared import Flight

    navdb = Mock()
    navdb.airport.return_value = None
    navdb.runways.return_value = []
    injector = TrafficInjector(navdb, seed=1)
    injector.field.weather = SimpleNamespace(wind_dir=90.0, wind_kt=20.0)
    injector.field.elevation_ft = 0.0
    injector.field.surfaces = {}
    injector.field.thresholds = {}
    flight = Flight(written="TST1", type_code="B738", aircraft=Mock(),
                    language="en", operator=None, arriving=False)
    flight.phase = "departed"
    flight.runway = "09"
    flight.on_ground = False
    flight.airborne_model = True
    flight.performance = AIRLINER
    flight.heading = 90.0
    flight.latitude = 50.0
    flight.longitude = 8.0
    flight.altitude_ft = 1000.0

    injector._aim(flight)

    assert flight.wind_deg == pytest.approx(90.0)
    assert flight.wind_kt == pytest.approx(20.0)
    assert flight.target.course == pytest.approx(90.0)

def test_an_assigned_speed_is_indicated_not_true_at_altitude():
    """'Maintain two five zero' is 250 KIAS. At twenty thousand feet the
    movement model must integrate the corresponding true airspeed, not
    drag the airframe forty knots slow."""
    from unittest.mock import Mock

    from meridianatc.atc.flying import ias_to_tas
    from meridianatc.atc.traffic import TrafficInjector
    from meridianatc.atc.traffic._shared import Flight

    navdb = Mock()
    navdb.airport.return_value = None
    navdb.runways.return_value = []
    injector = TrafficInjector(navdb, seed=1)
    injector.field.weather = None
    injector.field.elevation_ft = 0.0
    injector.field.surfaces = {}
    injector.field.thresholds = {}
    flight = Flight(written="TST1", type_code="B738", aircraft=Mock(),
                    language="en", operator=None, arriving=False)
    flight.phase = "departed"
    flight.runway = "09"
    flight.on_ground = False
    flight.airborne_model = True
    flight.performance = AIRLINER
    flight.heading = 90.0
    flight.latitude = 50.0
    flight.longitude = 8.0
    flight.altitude_ft = 20000.0
    flight.assigned_speed_kt = 250.0

    injector._aim(flight)

    assert flight.target.speed_kt == pytest.approx(
        ias_to_tas(250.0, 20000.0), rel=1e-4)


def test_motion_carries_the_ground_track():
    """The follower's extrapolation needs the course over the ground, not
    only the nose's heading: a live pushback moves tail-first, and a
    crosswind moves every airborne aeroplane off its nose."""
    from unittest.mock import Mock

    from meridianatc.atc.traffic import TrafficInjector
    from meridianatc.atc.traffic._shared import Flight

    navdb = Mock()
    navdb.airport.return_value = None
    navdb.runways.return_value = []
    injector = TrafficInjector(navdb, seed=1)
    injector.field.weather = None
    injector.field.elevation_ft = 100.0
    injector.field.surfaces = {}
    injector.field.thresholds = {}
    flight = Flight(written="TST2", type_code="A320", aircraft=Mock(),
                    language="en", operator=None, arriving=False)
    flight.latitude = 40.0
    flight.longitude = -74.0
    flight.altitude_ft = 100.0
    flight.heading = 90.0
    flight.track = 270.0
    flight.ground_speed_kt = 5.0
    flight.on_ground = True

    assert injector.motion_of(flight)["track"] == pytest.approx(270.0)


def test_follower_dead_reckons_along_track_not_the_nose():
    """A pushback's nose keeps its stand heading while the aircraft moves
    backwards. Extrapolating along the nose drove the drawn copy forwards
    between ticks."""
    from meridianatc.atc.follow import Follower

    motion = {
        "t": 0.0, "lat": 40.0, "lon": -74.0, "alt": 100.0,
        "heading": 90.0, "track": 270.0, "gs": 5.0, "vs": 0.0,
        "on_ground": True, "arriving": False, "surface_ft": 100.0,
    }
    follower = Follower(motion, 0.0)
    pose = follower.pose(2.0)
    assert pose.lon < -74.0
    assert pose.heading == pytest.approx(90.0, abs=0.01)


def test_follower_dead_reckoning_uses_crosswind_track():
    """The same distinction in the air: heading is where the nose points,
    track is where the airframe is going."""
    from meridianatc.atc.follow import Follower

    motion = {
        "t": 0.0, "lat": 40.0, "lon": -74.0, "alt": 3000.0,
        "heading": 0.0, "track": 30.0, "gs": 120.0, "vs": 0.0,
        "on_ground": False, "arriving": False, "surface_ft": 100.0,
    }
    follower = Follower(motion, 0.0)
    pose = follower.pose(1.0)
    assert pose.lon > -74.0
    assert pose.heading == pytest.approx(0.0, abs=0.01)


def test_ground_route_movement_updates_the_ground_track():
    """The taxi integration knows which way the route is moving even when
    the nose does not: without writing it back, every renderer falls back
    to the nose and a pushback is extrapolated forwards."""
    from unittest.mock import Mock

    from meridianatc.atc.ground import Taxiing
    from meridianatc.atc.traffic import TrafficInjector
    from meridianatc.atc.traffic._shared import Flight

    injector = TrafficInjector.__new__(TrafficInjector)
    injector.field = SimpleNamespace(elevation_ft=100.0)
    injector.ground = SimpleNamespace(
        to_xy=lambda lat, lon: (0.0, 0.0),
        to_latlon=lambda x, z: (40.0 + z / 111320.0, -74.0),
    )
    injector.user = SimpleNamespace(has_position=False)
    injector.flights = []
    injector._taxi_blocked = lambda *args, **kwargs: None
    injector._release_behind = lambda flight: None
    injector._arrived = lambda flight, now: None

    flight = Flight(written="TST3", type_code="A320", aircraft=Mock(),
                    language="en", operator=None, arriving=False)
    flight.latitude = 40.0
    flight.longitude = -74.0
    flight.heading = 90.0
    flight.track = 90.0
    flight.taxi = Taxiing(points=[(0.0, 0.0), (0.0, -30.0)],
                          nodes=[None, None], push=2, speed=2.0)

    injector._taxi(flight, 1.0, 10.0)

    assert flight.ground_speed_kt > 0.0
    assert flight.track == pytest.approx(180.0, abs=0.5)
    assert flight.heading == pytest.approx(0.0, abs=0.5)
