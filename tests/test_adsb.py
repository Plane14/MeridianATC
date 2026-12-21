"""Rate-limit handling for the live ADS-B dependency."""

from meridianatc.integrations import adsb


def test_retry_after_extends_the_429_rest(monkeypatch):
    class Response:
        status_code = 429
        headers = {"Retry-After": "180"}

    monkeypatch.setattr("requests.get", lambda *a, **k: Response())
    try:
        adsb.http_get("https://example.test/feed")
    except adsb.SourceError as exc:
        assert exc.status == 429
        assert exc.retry_after_s == 180.0
    else:
        raise AssertionError("the 429 should be a SourceError")

    feed = adsb.Feed(sources=(("one", "http://one"),),
                     fetch=lambda url: (_ for _ in ()).throw(
                         adsb.SourceError("HTTP 429", 429, 180.0)),
                     clock=lambda: 1000.0)
    feed.poll(40.0, -74.0)
    assert feed.sources[0].resting_until == 1180.0


def test_retry_after_http_date_is_understood():
    from datetime import UTC, datetime
    now = datetime(2028, 11, 29, 21, 0, 0, tzinfo=UTC).timestamp()
    assert adsb.retry_after_seconds(
        "Wed, 29 Nov 2028 21:00:30 GMT", now=now) == 30.0
    assert adsb.retry_after_seconds("not a date", now=1000.0) == 0.0


def test_retry_after_also_extends_a_503_rest():
    feed = adsb.Feed(sources=(("one", "http://one"),),
                     fetch=lambda url: (_ for _ in ()).throw(
                         adsb.SourceError("HTTP 503", 503, 150.0)),
                     clock=lambda: 1000.0)
    feed.poll(40.0, -74.0)
    assert feed.sources[0].resting_until == 1150.0
    assert feed.sources[0].why == "busy (HTTP 503)"


def test_lookup_retry_after_extends_the_flightbook_rest():
    book = adsb.FlightBook(
        path=None,
        fetch=lambda url: (_ for _ in ()).throw(
            adsb.SourceError("HTTP 429", 429, 180.0)),
        clock=lambda: 1000.0)
    assert book._ask_route("RYR1") is None
    assert book._busy_until == 1180.0

    book = adsb.FlightBook(
        path=None,
        fetch=lambda url: (_ for _ in ()).throw(
            adsb.SourceError("HTTP 503", 503, 150.0)),
        clock=lambda: 1000.0)
    assert book._ask_aircraft("abc123") is None
    assert book._busy_until == 1150.0


def test_parse_keeps_the_reported_nose_heading_separate_from_track():
    payload = {
        "now": 1000.0,
        "ac": [{"hex": "abc123", "lat": 40.6, "lon": -73.7,
                "flight": "CPA830", "t": "B77W", "r": "B-KPQ",
                "alt_baro": 5000, "gs": 180, "track": 90.0,
                "true_heading": 82.0}],
    }

    one = adsb.parse(payload)[0]

    assert one.track == 90.0
    assert one.heading == 82.0


def test_parse_uses_the_receivers_calculated_track_when_none_is_sent():
    payload = {
        "now": 1000.0,
        "ac": [{"hex": "abc124", "lat": 40.6, "lon": -73.7,
                "flight": "CPA831", "t": "B77W", "alt_baro": 5000,
                "gs": 180, "calc_track": 94.0, "true_heading": 82.0}],
    }

    one = adsb.parse(payload)[0]

    assert one.track == 94.0
    assert one.heading == 82.0
