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
