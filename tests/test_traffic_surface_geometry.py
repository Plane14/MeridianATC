"""Shared runway/surface geometry and the sequencing helpers built on it.

Covers the extraction of the pavement/final/crossing geometry into
``atc.traffic._shared`` and the bugs fixed alongside it: circuit airborne
phases being ranked and counted as the pattern rather than unknown phases,
a same-distance arrival not counting as ahead of itself, the crossing
lookup cache, and the taxiway-edge snap's bounding-box filter.
"""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc.surface import nearest_taxiway_edge
from meridianatc.atc.traffic import TrafficInjector
from meridianatc.atc.traffic._shared import (
    Flight,
    _final_distance_nm,
    _final_offset_nm,
    _on_pavement,
)
from meridianatc.navdata.build import project


def _injector(*, runways=None):
    navdb = Mock()
    navdb.airport.return_value = None
    if runways is not None:
        navdb.runways.return_value = runways
    injector = TrafficInjector(navdb, seed=1, density=1.0)
    injector.field.ident = "KSEA"
    injector.field.latitude = 47.5
    injector.field.longitude = -122.3
    injector.field.arrival_runways = ["16C", "16R"]
    injector.field.departure_runways = ["16C", "16R"]
    injector.field.arrival_runway = "16C"
    injector.field.departure_runway = "16C"
    injector.field.thresholds = {
        "16C": (47.5, -122.3, 160.0),
        "16R": (47.5, -122.295, 160.0),
    }
    injector.field.surfaces = {}
    injector._exchange = Mock()
    return injector


def test_pick_runway_counts_circuit_legs_and_ignores_stale_phase():
    injector = _injector()
    pattern = SimpleNamespace(done=False, arriving=True, phase="upwind",
                              runway="16C")
    injector.flights = [pattern]
    assert injector._pick_runway(True, "B738") == "16R"

    pattern.phase = "crosswind"
    assert injector._pick_runway(True, "B738") == "16R"

    # "circuit" was never a phase the flight model uses; it must not be
    # counted as if it were one.
    pattern.phase = "circuit"
    assert injector._pick_runway(True, "B738") == "16C"

    # The departure queue counts lineup, not the old "line_up" spelling.
    waiting = SimpleNamespace(done=False, arriving=False, phase="lineup",
                              runway="16C")
    injector.flights = [waiting]
    assert injector._pick_runway(False, "B738") == "16R"
    waiting.phase = "line_up"
    assert injector._pick_runway(False, "B738") == "16C"


def test_relevance_key_ranks_airborne_circuit_legs_with_the_pattern():
    injector = _injector()
    key = injector._relevance_key()
    for phase in ("upwind", "crosswind", "downwind", "base"):
        rank = key({"phase": phase, "on_ground": False,
                    "lat": 47.5, "lon": -122.3})[0]
        assert rank == 0, phase
    # An ordinary airborne arrival keeps rank 1; the bogus legacy phase does
    # not accidentally get promoted.
    assert key({"phase": "inbound", "on_ground": False,
                "lat": 47.5, "lon": -122.3})[0] == 1
    assert key({"phase": "circuit", "on_ground": False,
                "lat": 47.5, "lon": -122.3})[0] == 1
    assert key({"phase": "departed", "on_ground": False,
                "lat": 47.5, "lon": -122.3})[0] == 0


def test_arrivals_ahead_does_not_count_an_equal_distance_arrival():
    injector = _injector()
    navdb = injector.navdb
    rows = []
    for le, he, lat in (("09L", "27R", 51.0), ("09R", "27L", 51.014)):
        row = Mock()
        row.le_ident, row.he_ident = le, he
        row.le_lat, row.le_lon, row.le_heading = lat, -1.0, 90.0
        row.he_lat, row.he_lon, row.he_heading = lat, -0.97, 270.0
        rows.append(row)
    navdb.runways.return_value = rows
    injector.field.ident = "KXXX"
    injector.field.latitude = 51.0
    injector.field.longitude = -1.0

    def inbound(distance: float) -> Flight:
        flight = Flight(written="TST123", type_code="B738",
                        aircraft=Mock(), language="en", operator=None,
                        arriving=True)
        flight.ifr = True
        flight.phase = "inbound"
        flight.step = 1
        flight.runway = "09L"
        flight.distance_nm = distance
        flight.latitude = 51.0
        flight.longitude = -1.0 - distance / 60.0
        flight.altitude_ft = 9000.0
        flight.on_ground = False
        flight.airborne_model = True
        return flight

    first = inbound(20.0)
    twin = inbound(20.0)
    injector.flights = [first, twin]
    assert injector._arrivals_ahead(first) == 0
    assert injector._arrivals_ahead(twin) == 0


def test_pavement_and_final_geometry_boundaries():
    end = (51.0, -1.0, 90.0)

    # Five miles out on the extended centreline, heading for the threshold.
    lat, lon = project(51.0, -1.0, 270.0, 5.0)
    assert _final_distance_nm(lat, lon, 90.0, end) == pytest.approx(
        5.0, abs=0.05)
    found = _final_offset_nm(lat, lon, 90.0, end)
    assert found is not None and found[0] == pytest.approx(5.0, abs=0.05)
    assert abs(found[1]) < 0.05
    assert _final_distance_nm(lat, lon, 130.0, end) is None
    lat_far, lon_far = project(51.0, -1.0, 270.0, 12.5)
    assert _final_distance_nm(lat_far, lon_far, 90.0, end) is None
    # Inside the extended centreline box but a mile and a half off it.
    lat_wide, lon_wide = project(51.0, -1.0, 0.0, 1.5)
    assert _final_distance_nm(lat_wide, lon_wide, 90.0, end) is None

    # The threshold itself is pavement; so is a mile along the runway.
    assert _on_pavement(51.0, -1.0, end)
    lat_run, lon_run = project(51.0, -1.0, 90.0, 1.0)
    assert _on_pavement(lat_run, lon_run, end)
    # Sixty metres off the centreline is inside the generous strip box but
    # outside the thirty-metre paved-surface box used for runway occupancy.
    lat_off, lon_off = project(51.0, -1.0, 0.0, 60.0 / 1852.0)
    assert _on_pavement(lat_off, lon_off, end)
    assert not _on_pavement(lat_off, lon_off, end, half_width_nm=30.0 / 1852.0)
    # Behind the threshold is not on the runway.
    lat_back, lon_back = project(51.0, -1.0, 270.0, 0.5)
    assert not _on_pavement(lat_back, lon_back, end)


def _row(le: str, he: str, lat: float):
    row = Mock()
    row.le_ident, row.he_ident = le, he
    row.le_lat, row.le_lon, row.le_heading = lat, -1.0, 90.0
    row.he_lat, row.he_lon, row.he_heading = lat, -0.97, 270.0
    return row


def test_parallel_spacing_methods_agree_and_gate_wake():
    rows = [_row("09L", "27R", 51.0), _row("09R", "27L", 51.014)]
    injector = _injector(runways=rows)
    arrival_spacing = injector._parallel_spacing_ft("09L/27R", "09R/27L")
    wake_spacing = injector._wake_parallel_spacing_ft("09L/27R", "09R/27L")
    assert arrival_spacing == pytest.approx(0.014 * 364000.0, abs=2.0)
    assert wake_spacing == pytest.approx(arrival_spacing, abs=0.01)
    # 5,000 feet apart: independent for wake purposes (>= 2,500 ft).
    assert not injector._wake_reaches_runway("09L", "09R")

    close = _injector(runways=[_row("09L", "27R", 51.0),
                               _row("09R", "27L", 51.006)])
    assert close._wake_reaches_runway("09L", "09R")


def test_crossing_lookup_is_cached_and_cleared_with_the_field(monkeypatch):
    import meridianatc.atc.lahso as lahso

    calls = []

    def crossings(navdb, ident, runway):
        calls.append(("cross", ident, runway))
        return [SimpleNamespace(runway="16")]

    def converging(navdb, ident, runway):
        calls.append(("converge", ident, runway))
        return []

    monkeypatch.setattr(lahso, "crossings", crossings)
    monkeypatch.setattr(lahso, "converging_crossings", converging)
    injector = _injector()
    injector.navdb.runways.return_value = [object()]
    other = SimpleNamespace(runway="16")
    assert injector._conflicts("09", other)
    assert injector._conflicts("09", other)
    assert len([c for c in calls if c[0] == "cross"]) == 1
    assert len([c for c in calls if c[0] == "converge"]) == 1

    injector.set_field("KSEA")
    assert injector._conflicts("09", other)
    assert len([c for c in calls if c[0] == "cross"]) == 2


def test_crossing_lookup_known_geometry_is_independent():
    injector = _injector()
    injector.navdb.runways.return_value = [object()]
    other = SimpleNamespace(runway="16")
    assert not injector._conflicts("09", other)
    injector.navdb.runways.return_value = []
    injector._crossing_cache.clear()
    assert injector._conflicts("09", other)


def test_nearest_taxiway_edge_prefilter_matches_projection():
    layout = SimpleNamespace(
        xy={("p", 0): (0.0, 0.0), ("p", 1): (100.0, 0.0),
            ("p", 2): (100.0, 100.0), ("far", 0): (900.0, 900.0),
            ("far", 1): (1000.0, 900.0)},
        edges={
            ("p", 0): [(("p", 1), 100.0, False, "B")],
            ("p", 1): [(("p", 0), 100.0, False, "B"),
                       (("p", 2), 100.0, False, "A")],
            ("p", 2): [(("p", 1), 100.0, False, "A")],
            ("far", 0): [(("far", 1), 100.0, False, "Z")],
        },
    )
    found = nearest_taxiway_edge(layout, 50.0, 1.0, 80.0)
    assert found is not None
    a, b, fraction, offset, name, px, pz = found
    assert {a, b} == {("p", 0), ("p", 1)}
    assert fraction == pytest.approx(0.5)
    assert offset == pytest.approx(1.0)
    assert name == "B"
    assert (px, pz) == pytest.approx((50.0, 0.0))
    # Beyond the limit: the bounding-box filter rejects everything.
    assert nearest_taxiway_edge(layout, 500.0, 500.0, 80.0) is None

    zero = SimpleNamespace(
        xy={("z", 0): (10.0, 10.0), ("z", 1): (10.0, 10.0)},
        edges={("z", 0): [(("z", 1), 0.0, False, "Z")]},
    )
    assert nearest_taxiway_edge(zero, 10.0, 10.0, 5.0) is None
    kept = nearest_taxiway_edge(zero, 10.0, 10.0, 5.0,
                                skip_zero_length=False)
    assert kept is not None and kept[4] == "Z" and kept[3] == 0.0


def test_crossing_falls_back_to_the_runway_length_constant():
    injector = _injector()
    injector.field.thresholds = {"09": (51.0, -1.0, 90.0)}
    injector.field.surfaces = {}
    # A runway node 2,500 m along a 3,500 m runway: past the old hard-coded
    # 2,000 m guess, inside the runway the injector actually assumes.
    injector.ground = SimpleNamespace(
        xy={1: (2500.0, 0.0)},
        runway_nodes={1},
        to_xy=lambda lat, lon: (0.0, 0.0),
        runway_frame=lambda x, z, threshold_xy, heading: (
            x - threshold_xy[0], z - threshold_xy[1]),
    )
    flight = SimpleNamespace(taxi=SimpleNamespace(nodes=[1]), runway="09")
    stretch = injector._runway_stretch(flight, 0)
    assert stretch == [1]
    assert injector._crossed_runway(stretch) == "09"
    assert injector.RUNWAY_LENGTH_M > 2500.0
