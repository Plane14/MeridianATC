"""Regression tests for the invented traffic's flight and dynamics fixes.

Each test pins one of the realism bugs fixed in the traffic subsystem:
STAR/off-axis distances, spacing speed restrictions, per-type approach and
low-altitude departure speeds, LAHSO rollout exits, wake separation,
cleared initial altitude, attitude read idempotence, and the tower conflict
probe's vertical rates and CPA-at-now handling.
"""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc.flying import Command, ias_to_tas, step as fly_step
from meridianatc.atc.perftable import traffic_performance
from meridianatc.atc.traffic import TrafficInjector
from meridianatc.atc.traffic._shared import (
    Flight,
    approach_speed,
    tas_to_ias,
)
from meridianatc.atc.traffic.attitude import step as attitude_step
from meridianatc.atc.traffic.tower_watch import TowerWatchMixin
from meridianatc.atc.ground import (
    PATH_PARKING,
    PATH_RUNWAY,
    PATH_TAXI,
    GroundLayout,
)
from meridianatc.navdata.build import project, haversine_nm
from meridianatc.navdata.db import Runway


def _injector(runway_rows=None, thresholds=None):
    navdb = Mock()
    navdb.airport.return_value = None
    navdb.runways.return_value = list(runway_rows or [])
    navdb.runway_ends.return_value = []
    injector = TrafficInjector(navdb, seed=1)
    injector.field.ident = "TEST"
    injector.field.elevation_ft = 0.0
    injector.field.latitude = 51.0
    injector.field.longitude = -1.0
    injector.field.thresholds = dict(thresholds or {})
    injector.field.surfaces = {}
    injector.field.stations = {}
    injector.field.weather = None
    injector.field.departure_runway = "09"
    injector.field.arrival_runway = "09"
    injector.field.arrival_runways = ["09"]
    injector.field.departure_runways = ["09"]
    injector.user = None
    return injector


def _flight(type_code="B738", arriving=False, written="TST1"):
    aircraft = Mock()
    aircraft.wake = ""
    aircraft.for_language.return_value = SimpleNamespace(
        spoken_short="Test one", spoken_full="Test one", kept_short=False)
    flight = Flight(
        written=written,
        type_code=type_code,
        aircraft=aircraft,
        language="en",
        operator=None,
        arriving=arriving,
        performance=traffic_performance(type_code),
    )
    return flight


# ---------------------------------------------------------------- finding 1
def test_star_entry_abeam_the_field_keeps_its_true_distance():
    injector = _injector()
    lat, lon = 51.0, -1.0
    heading = 90.0
    injector.field.thresholds = {"09": (lat, lon, heading)}

    flight = _flight("B738", arriving=True)
    flight.runway = "09"
    flight.phase = "inbound"
    flight.ifr = True
    flight.step = 1
    flight.airborne_model = True
    flight.on_ground = False
    flight.altitude_ft = 6000.0
    flight.heading = 180.0
    flight.latitude, flight.longitude = project(lat, lon, 0.0, 20.0)
    flight.star = "TEST1"
    flight.distance_nm = 0.0

    injector._after_flying(flight)
    assert flight.distance_nm == pytest.approx(20.0, abs=0.3)
    assert flight.distance_nm > injector.HANDOFF_TO_TOWER_NM

    sent = []
    injector._needs_the_hold = lambda f: False
    injector._exchange = lambda *args, **kwargs: sent.append(kwargs)
    injector._advance_arrival(flight, 100.0)
    assert not sent
    assert flight.phase == "inbound"

    # An entry only eight miles abeam in a straight line still has the
    # STAR's remaining path ahead of it, not eight miles to run.
    closer = project(lat, lon, 0.0, 8.0)
    nav = SimpleNamespace(_bare=[
        closer,
        (51.13, -0.80),
        (lat, lon),
    ])
    flight.latitude, flight.longitude = closer
    flight.procedure_nav = nav
    flight.distance_nm = 0.0
    injector._after_flying(flight)
    assert flight.distance_nm > injector.HANDOFF_TO_TOWER_NM
    assert flight.distance_nm == pytest.approx(
        haversine_nm(*closer, 51.13, -0.80)
        + haversine_nm(51.13, -0.80, lat, lon), abs=0.3)

    # Once established in the narrow final cone the along-axis distance is
    # the honest one again.
    flight.procedure_nav = None
    flight.phase = "final"
    flight.heading = heading
    flight.latitude, flight.longitude = project(
        lat, lon, (heading + 180.0) % 360.0, 5.0)
    flight.distance_nm = 0.0
    injector._after_flying(flight)
    assert flight.distance_nm == pytest.approx(5.0, abs=0.1)


# ---------------------------------------------------------------- finding 2
def test_spacing_never_tells_a_slow_aeroplane_to_speed_up_to_the_floor():
    injector = _injector()
    injector.field.thresholds = {"09": (51.0, -1.0, 90.0)}
    ahead = _flight("C172", arriving=True, written="TST2A")
    flight = _flight("C172", arriving=True, written="TST2B")
    for f, distance in ((ahead, 4.5), (flight, 7.0)):
        f.phase = "final"
        f.ifr = True
        f.runway = "09"
        f.airborne_model = True
        f.on_ground = False
        f.distance_nm = distance
        f.altitude_ft = 3000.0
        f.heading = 90.0
        f.air_speed_kt = 85.0
        f.ground_speed_kt = 85.0
        f.assigned_speed_kt = None
    injector.flights = [flight, ahead]
    sent = []
    injector._exchange = lambda *args, **kwargs: sent.append(args)
    injector._watch_spacing(flight, 100.0)
    assert not sent

    # A faster type whose speed is actually above the restriction still
    # gets the restriction: this is not a blanket disabling of spacing.
    fast_ahead = _flight("B738", arriving=True, written="TST2C")
    fast = _flight("B738", arriving=True, written="TST2D")
    for f, distance in ((fast_ahead, 6.5), (fast, 9.0)):
        f.phase = "final"
        f.ifr = True
        f.runway = "09"
        f.airborne_model = True
        f.on_ground = False
        f.distance_nm = distance
        f.altitude_ft = 5000.0
        f.heading = 90.0
        f.air_speed_kt = 220.0
        f.ground_speed_kt = 220.0
        f.assigned_speed_kt = None
    injector.flights = [fast, fast_ahead]
    injector._watch_spacing(fast, 101.0)
    assert sent


# ---------------------------------------------------------------- finding 3
def test_per_type_approach_and_departure_speeds_are_realistic():
    perf = traffic_performance("B738")
    assert getattr(perf, "approach_ias_kt", 0.0) == 250.0
    assert approach_speed(10.0, perf) <= 250.0
    assert approach_speed(15.0, perf) <= 250.0
    assert approach_speed(3.0, perf) == pytest.approx(perf.approach_kt)

    heli = traffic_performance("R44")
    assert approach_speed(20.0, heli) == pytest.approx(heli.cruise_kt)
    assert approach_speed(3.0, heli) == pytest.approx(heli.approach_kt)

    injector = _injector()
    lat, lon, heading = 51.0, -1.0, 90.0
    injector.field.thresholds = {"09": (lat, lon, heading)}
    flight = _flight("B738")
    flight.phase = "departed"
    flight.runway = "09"
    flight.ifr = True
    flight.airborne_model = True
    flight.on_ground = False
    flight.altitude_ft = 2000.0
    flight.heading = heading
    flight.latitude, flight.longitude = project(lat, lon, heading, 0.5)
    flight.air_speed_kt = 250.0
    flight.ground_speed_kt = 250.0
    injector._aim(flight)
    assert flight.target.speed_kt <= ias_to_tas(250.0, 2000.0) + 0.01
    assert tas_to_ias(flight.target.speed_kt, 2000.0) <= 250.01


# ---------------------------------------------------------------- finding 4
def _runway(ident1, ident2, lat1, lon1, hdg1, length_ft):
    length_nm = length_ft / 6076.11549
    lat2, lon2 = project(lat1, lon1, hdg1, length_nm)
    return Runway(
        f"{ident1}/{ident2}", ident1, ident2, length_ft, 150.0,
        "ASPHALT", True, False,
        le_lat=lat1, le_lon=lon1, le_heading=hdg1,
        he_lat=lat2, he_lon=lon2, he_heading=(hdg1 + 180.0) % 360.0)


def _crossing_field():
    east = _runway("27", "09", 40.0, -74.0, 90.0, 8000.0)
    cx, cy = project(40.0, -74.0, 90.0, 0.5)
    nlat, nlon = project(cx, cy, 0.0, 0.5)
    south = _runway("18", "36", nlat, nlon, 180.0, 7000.0)
    rows = [
        ("27", 90.0, east), ("09", 270.0, east),
        ("18", 180.0, south), ("36", 0.0, south),
    ]
    return SimpleNamespace(
        runways=lambda ident: [east, south],
        runway_ends=lambda ident: rows,
        airport=lambda ident: None,
    )


def _lahso_layout(exit_x: float) -> GroundLayout:
    points = [
        (0, 0, 0.0, 0.0),
        (0, 0, 600.0, 0.0),
        (0, 0, exit_x, 0.0),
        (0, 0, 2000.0, 0.0),
        (0, 0, exit_x, 100.0),
        (0, 0, exit_x, 200.0),
        (0, 0, exit_x - 100.0, 0.0),
    ]
    parkings = [(14, 0, "RAMP", "", 1, 0, 90.0, 20.0, exit_x, 200.0)]
    paths = [
        (PATH_RUNWAY, 0, 0, "", 0, 1, -1),
        (PATH_RUNWAY, 0, 0, "", 1, 2, -1),
        (PATH_RUNWAY, 0, 0, "", 2, 3, -1),
        (PATH_TAXI, 0, 0, "E", 2, 4, -1),
        (PATH_TAXI, 0, 0, "E", 4, 5, -1),
        (PATH_PARKING, 0, 0, "", 5, 0, -1),
    ]
    return GroundLayout("TEST", 40.0, -74.0, points, parkings, paths, ["E"])


def test_lahso_rejects_an_exit_beyond_the_protected_intersection():
    navdb = _crossing_field()
    east = navdb.runways("TEST")[0]
    thresholds = {
        "27": (east.le_lat, east.le_lon, east.le_heading),
        "09": (east.he_lat, east.he_lon, east.he_heading),
    }
    injector = _injector()
    injector.navdb = navdb
    injector.field.ident = "TEST"
    injector.field.thresholds = thresholds
    injector.field.arrival_runway = "27"
    injector.field.departure_runway = "27"

    # Only exit is at 1200 m, beyond the 0.5 nm (926 m) crossing.
    layout = _lahso_layout(1200.0)
    injector.ground = layout
    flight = _flight("C172", arriving=True)
    flight.runway = "27"
    flight.lahso_runway = "18"
    flight.ifr = False
    flight.category = ""
    flight.phase = "landed"
    flight.heading = 90.0
    flight.latitude, flight.longitude = layout.to_latlon(100.0, 0.0)
    injector.flights = [flight]
    injector._plan_arrival(flight)
    assert not flight.on_layout
    assert flight.taxi is None
    assert flight.lahso_runway == "18"

    # With an exit before the intersection the same LAHSO arrival can vacate.
    layout = _lahso_layout(700.0)
    injector.ground = layout
    flight.latitude, flight.longitude = layout.to_latlon(100.0, 0.0)
    injector._plan_arrival(flight)
    assert flight.on_layout and flight.taxi is not None
    assert flight.lahso_runway == "18"  # cleared by caller only when safe


# ---------------------------------------------------------------- finding 5
def _parallel_rows(sep_deg=0.004):
    def row(le, he, lat):
        r = Mock()
        r.le_ident, r.he_ident = le, he
        r.le_lat, r.le_lon, r.le_heading = lat, -1.0, 90.0
        r.he_lat, r.he_lon, r.he_heading = lat, -0.97, 270.0
        return r
    return [row("09L", "27R", 51.0), row("09R", "27L", 51.0 + sep_deg)]


def test_wake_separation_heavy_super_and_close_parallel():
    injector = _injector(_parallel_rows(0.004))   # ~1460 ft apart
    other = SimpleNamespace(runway="09R")
    injector._record_wake_event("09L", 100.0, "B77W")
    assert injector._wake_departure_wait_s(other, 110.0) == pytest.approx(110.0)
    injector._record_wake_event("09L", 100.0, "A388")
    assert injector._wake_departure_wait_s(other, 110.0) == pytest.approx(170.0)

    far = _injector(_parallel_rows(0.014))        # ~5100 ft apart
    far._record_wake_event("09L", 100.0, "A388")
    assert far._wake_departure_wait_s(other, 110.0) == 0.0


def test_landing_touchdown_records_wake_and_blocks_lined_up_departure():
    injector = _injector()
    injector.field.thresholds = {"09": (51.0, -1.0, 90.0)}
    landing = _flight("A388", arriving=True)
    landing.runway = "09"
    landing.phase = "final"
    landing.step = 1
    landing.on_ground = True
    landing.airborne_model = True
    landing.distance_nm = 0.1
    landing.pattern_work = False
    landing.type_code = "A388"
    injector.flights = [landing]
    injector._work_the_arrival(landing, 100.0)
    assert landing.phase == "landed"
    assert injector._wake_departure_wait_s(
        SimpleNamespace(runway="09"), 110.0) == pytest.approx(170.0)

    # Already lined up ("pressing") is not exempt from the wake wait.
    depart = _flight("B738")
    depart.runway = "09"
    depart.phase = "lineup"
    depart.held_since = 0.0
    depart.next_at = 0.0
    injector.flights.append(depart)
    sent = []
    injector._exchange = lambda *args, **kwargs: sent.append(kwargs)
    injector._work_the_departure(depart, 110.0)
    assert not sent
    assert depart.next_at > 110.0

    # Nor is a departure still at the holding point told to line up.
    waiting = _flight("B738", written="TST5W")
    waiting.runway = "09"
    waiting.phase = "waiting"
    waiting.held_since = 0.0
    waiting.next_at = 0.0
    injector.flights = [waiting]
    injector._work_the_departure(waiting, 110.0)
    assert not sent


# ---------------------------------------------------------------- finding 10
def test_clearance_initial_altitude_is_applied_and_held():
    injector = _injector()
    lat, lon, heading = 51.0, -1.0, 90.0
    injector.field.thresholds = {"09": (lat, lon, heading)}
    flight = _flight("B738")
    flight.phase = "clearance"
    flight.runway = "09"
    flight.ifr = True
    flight.airborne_model = True
    flight.on_ground = False
    injector._carry_out(
        flight, Command("clearance", values={"altitude_ft": 3000.0}), 0.0)
    assert flight.assigned_altitude_ft == pytest.approx(3000.0)
    assert flight.cleared_altitude_ft == pytest.approx(3000.0)

    injector._carry_out(
        flight, Command("takeoff", values={"runway": "09"}), 5.0)
    assert flight.phase == "takeoff"
    assert flight.assigned_altitude_ft == pytest.approx(3000.0)

    # The cleared level must not lift an aeroplane still rolling on the
    # runway: the surface stays the target until it is airborne.
    flight.on_ground = True
    flight.altitude_ft = 0.0
    injector._aim(flight)
    assert flight.target.altitude_ft == pytest.approx(0.0)

    flight.phase = "departed"
    flight.on_ground = False
    flight.altitude_ft = 1000.0
    flight.latitude, flight.longitude = project(lat, lon, heading, 0.5)
    flight.heading = heading
    flight.air_speed_kt = 200.0
    flight.ground_speed_kt = 200.0
    injector._aim(flight)
    assert flight.target.altitude_ft == pytest.approx(3000.0)

    for _ in range(120):
        injector._aim(flight)
        fly_step(flight, flight.target, flight.performance, 1.0,
                 injector._surface_ft(flight), energy=True)
    assert 2990.0 <= flight.altitude_ft <= 3002.0

    injector._carry_out(
        flight, Command("altitude", values={"altitude_ft": 8000.0}), 200.0)
    injector._aim(flight)
    assert flight.target.altitude_ft == pytest.approx(8000.0)


# ---------------------------------------------------------------- finding 11
def test_repeated_motion_and_positions_reads_do_not_snap_attitude():
    injector = _injector()
    lat, lon, heading = 51.0, -1.0, 90.0
    injector.field.thresholds = {"09": (lat, lon, heading)}
    flight = _flight("B738")
    flight.phase = "departed"
    flight.runway = "09"
    flight.latitude, flight.longitude = lat, lon
    flight.altitude_ft = 3000.0
    flight.heading = heading
    flight.track = heading
    flight.air_speed_kt = 150.0
    flight.ground_speed_kt = 150.0
    flight.vertical_rate_fpm = 500.0
    flight.on_ground = False
    flight.airborne_model = True
    injector.flights = [flight]

    injector._flown_at = 1.0
    injector.motion_of(flight)
    flight.heading = 93.0
    injector._flown_at = 2.0
    first = injector.motion_of(flight)
    assert first["roll"] > 0.0
    second = injector.motion_of(flight)
    assert second["roll"] == pytest.approx(first["roll"])
    assert second["pitch"] == pytest.approx(first["pitch"])

    one = injector.positions(invented_only=True)
    two = injector.positions(invented_only=True)
    assert one[0]["motion"]["roll"] == pytest.approx(first["roll"])
    assert two[0]["motion"]["roll"] == pytest.approx(first["roll"])
    assert flight.att_roll == pytest.approx(first["roll"])


# ---------------------------------------------------------------- finding 15
def _conflict_flight(written, lon, heading, *, lat=0.0, alt=3000.0,
                     gs=200.0, vs=0.0):
    return SimpleNamespace(
        written=written, latitude=lat, longitude=lon, altitude_ft=alt,
        heading=heading, ground_speed_kt=gs, vertical_rate_fpm=vs,
        phase="downwind", on_ground=False, done=False, position="TWR",
        assigned_heading=None, assigned_speed_kt=None)


def test_tower_conflict_probe_uses_vertical_rates_and_cpa_now():
    tower = TowerWatchMixin.__new__(TowerWatchMixin)
    mine = _conflict_flight("AAA1", 0.0, 90.0, alt=3000.0, vs=1000.0)
    # Head-on, 4.8 nm apart: CPA in ~43 s. Current height gap is 800 ft
    # (outside 600), but the two converge vertically to ~280 ft.
    hit = tower._conflict(
        mine, 0.0, 0.08, 3800.0, 270.0, 200.0, other_vs=-500.0)
    assert hit is not None
    miss, t, vgap = hit
    assert miss < tower.CONFLICT_NM
    assert 0.0 < t <= tower.CONFLICT_LOOKAHEAD_S
    assert vgap < tower.CONFLICT_FT

    # Diverging vertically: currently 500 ft apart, but the gap opens to
    # nearly 2,000 ft by CPA, so there is no conflict.
    mine_desc = _conflict_flight("AAA2", 0.0, 90.0, alt=3000.0, vs=-1000.0)
    assert tower._conflict(
        mine_desc, 0.0, 0.08, 3500.0, 270.0, 200.0,
        other_vs=1000.0) is None

    # CPA at now, stationary relative geometry, already inside the box.
    mine_now = _conflict_flight("AAA3", 0.0, 90.0, alt=3000.0)
    now_hit = tower._conflict(
        mine_now, 0.0, 0.004, 3300.0, 90.0, 200.0)
    assert now_hit is not None
    assert now_hit[1] == 0.0
    assert now_hit[0] < tower.CONFLICT_NM
    assert now_hit[2] < tower.CONFLICT_FT

    # Opening far apart has CPA behind them and is not a conflict.
    mine_open = _conflict_flight("AAA4", 0.0, 90.0, alt=3000.0)
    assert tower._conflict(
        mine_open, 0.0, 0.05, 3000.0, 90.0, 300.0) is None


class _Tower(TowerWatchMixin):
    def __init__(self, flights):
        self.flights = flights
        self.user = None
        self.said = []

    def _already_told(self, flight, kind):
        return False

    def _exchange(self, flight, now, position, *, controller, pilot_back,
                  command):
        self.said.append(command)


def test_watch_conflict_threads_the_other_vertical_rate():
    mine = _conflict_flight("BBB1", 0.0, 90.0, alt=3000.0, vs=1000.0)
    other = _conflict_flight("BBB2", 0.08, 270.0, alt=3800.0, vs=-500.0)
    tower = _Tower([mine, other])
    tower._watch_conflict(mine, 100.0)
    assert tower.said and tower.said[0][0] == "heading"
