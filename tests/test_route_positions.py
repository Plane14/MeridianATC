"""Route position fixes, including the diversion's present-position origin."""

import pytest

from meridianatc.atc.route import _latlon, from_string, latlon_token


def test_decimal_minute_position_round_trips():
    token = latlon_token(50.90123, 4.48456)
    lat, lon = _latlon(token)
    assert lat == pytest.approx(50.90123, abs=0.0001)
    assert lon == pytest.approx(4.48456, abs=0.0001)


def test_present_position_can_start_a_route():
    token = latlon_token(40.4, -3.5)

    def resolve(ident, region, kind):
        return (40.47, -3.57) if ident == "LEMD" else None

    route = from_string("DCT LEMD", token, "LEMD", resolve)
    assert route.fixes[0].lat == pytest.approx(40.4, abs=0.0001)
    assert route.fixes[0].lon == pytest.approx(-3.5, abs=0.0001)
    assert route.fixes[-1].ident == "LEMD"


def test_minute_rounding_carries_into_the_degree():
    token = latlon_token(50.999999, 4.999999)
    assert "60.00" not in token
    lat, lon = _latlon(token)
    assert lat == pytest.approx(51.0, abs=0.0001)
    assert lon == pytest.approx(5.0, abs=0.0001)
