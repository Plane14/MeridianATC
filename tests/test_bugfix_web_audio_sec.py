"""Regression tests for Batch 5 (logs, web guard/CORS, voice preview/TTS, settings, ADS-B, audio I/O, weather, LLM, secrets)."""

from __future__ import annotations

import asyncio
import gzip
import re
import threading
import time
from types import SimpleNamespace

import pytest

from meridianatc import config as cfg
from meridianatc import logs
from meridianatc.audio.io import CabinPlayer, RadioPlayer
from meridianatc.audio.tts import Synthesizer, Transmission
from meridianatc.integrations import adsb
from meridianatc.llm.providers import LocalOpenAIProvider, OpenAICompatibleProvider
from meridianatc.security.secrets import (
    InMemorySecretStore,
    ai_secret_path,
    resolve_secret,
)
from meridianatc.weather import enroute


# ---------------------------------------------------------------------------
# 1. logs.scrub()
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("raw", "secret"),
    [
        ("Authorization: Bearer supersecret123456", "supersecret123456"),
        ("authorization: bearer eyJhbGciOiJIUzI1NiJ9.payload.sig", "eyJhbGciOiJIUzI1NiJ9"),
        ("Authorization: Basic dXNlcjpwYXNzd29yZA==", "dXNlcjpwYXNzd29yZA=="),
        ("Authorization: Token my_api_token_999", "my_api_token_999"),
        ("Authorization: Bearer sk-1234567890abcdef", "1234567890abcdef"),
        ("Bearer standalone_secret_123", "standalone_secret_123"),
        ("token=bearer123456", "bearer123456"),
        ("token=bearer supersecret999", "supersecret999"),
    ],
)
def test_logs_scrub_redacts_scheme_and_credential(raw, secret):
    cleaned = logs.scrub(raw)
    assert secret not in cleaned, cleaned


def test_logs_scrub_keeps_non_secrets_and_key_prefixes():
    assert logs.scrub("") == ""
    assert "<redacted>" in logs.scrub("xoxb-1234567890abcdef")
    assert logs.scrub("ordinary clearance text") == "ordinary clearance text"


# ---------------------------------------------------------------------------
# 2. web guard & CORS
# ---------------------------------------------------------------------------


async def _run_guard(headers, kind="http", method="POST", path="/api/say"):
    reached = []
    sent = []

    async def inner(scope, receive, send):
        reached.append(True)
        if scope["type"] == "websocket":
            await send({"type": "websocket.accept"})
        else:
            await send({"type": "http.response.start", "status": 200, "headers": []})
            await send({"type": "http.response.body", "body": b"ok"})

    async def receive():
        return {"type": "http.request", "body": b"{}"}

    async def send(message):
        sent.append(message)

    from meridianatc.web import server

    app = server._OwnMachineOnly(inner)
    scope = {"type": kind, "method": method, "path": path, "headers": headers}
    await app(scope, receive, send)
    return bool(reached), sent


def _hdrs(*pairs):
    return [(k.lower().encode(), v.encode()) for k, v in pairs]


def test_web_guard_blocks_null_with_host_portless_mismatch_and_non_loopback_coui():
    pytest.importorskip("fastapi")
    from meridianatc.web import guard, server

    assert not guard._origin_ok("null", "127.0.0.1:8787")
    assert not guard._origin_ok("NULL", "127.0.0.1:8787")
    assert guard._origin_ok("null")

    assert guard._origin_ok("coui://html_ui/InGamePanels/MeridianATC", "127.0.0.1:8787")
    assert guard._origin_ok("coui://html_ui/InGamePanels/MeridianATC", "localhost:8787")
    assert guard._origin_ok("coui://html_ui/InGamePanels/MeridianATC", "[::1]:8787")
    assert not guard._origin_ok("coui://html_ui/InGamePanels/MeridianATC", "192.168.1.50:8787")

    assert not guard._origin_ok("http://127.0.0.1:8787", "127.0.0.1")
    assert not guard._origin_ok("https://127.0.0.1:8787", "127.0.0.1")
    assert guard._origin_ok("http://127.0.0.1", "127.0.0.1")
    assert guard._origin_ok("http://127.0.0.1:80", "127.0.0.1")
    assert guard._origin_ok("https://127.0.0.1:443", "127.0.0.1")
    assert not guard._host_ok("127.0.0.1:notaport")

    reached, _ = asyncio.run(
        _run_guard(_hdrs(("Host", "127.0.0.1:8787"), ("Origin", "null")))
    )
    assert not reached
    reached, _ = asyncio.run(
        _run_guard(_hdrs(("Origin", "null"), ("Sec-Fetch-Site", "same-site")))
    )
    assert not reached
    reached, _ = asyncio.run(
        _run_guard(_hdrs(("Host", "127.0.0.1"), ("Origin", "http://127.0.0.1:8787")))
    )
    assert not reached
    reached, _ = asyncio.run(
        _run_guard(_hdrs(("Host", "192.168.1.50:8787"), ("Origin", "coui://panel")))
    )
    assert not reached

    app = server.create_setup_app(cfg.Config(), server.Broadcaster())
    assert app.user_middleware[0].cls is server._OwnMachineOnly
    cors = next(m for m in app.user_middleware if m.cls.__name__ == "CORSMiddleware")
    assert cors.kwargs["allow_origins"] == []
    pattern = re.compile(cors.kwargs["allow_origin_regex"])
    assert pattern.fullmatch("http://127.0.0.1:8787")
    assert pattern.fullmatch("http://localhost:8787")
    assert pattern.fullmatch("http://[::1]:8787")
    assert pattern.fullmatch("coui://html_ui/InGamePanels/MeridianATC")
    assert not pattern.fullmatch("null")
    assert not pattern.fullmatch("https://evil.example.com")


# ---------------------------------------------------------------------------
# 3. settings routes: voice preview via render lane & missing cfg.SETTINGS
# ---------------------------------------------------------------------------


def _endpoint(app, path, method="POST"):
    for route in app.routes:
        if getattr(route, "path", None) == path and method in getattr(route, "methods", set()):
            return route.endpoint
    raise AssertionError(f"route {method} {path} not found")


def _stub_engine():
    config = cfg.Config()
    config.ui.check_updates = False
    config.network.offline = True
    played = []
    return SimpleNamespace(
        config=config,
        state=None,
        announcements=SimpleNamespace(roots=[], count=0, airlines=lambda: []),
        cabin=SimpleNamespace(play=lambda audio, sr, label="": played.append((audio, sr, label))),
        synth=None,
        _played=played,
    )


def test_voice_preview_uses_render_soon_and_handles_rejection(monkeypatch):
    fastapi = pytest.importorskip("fastapi")
    from meridianatc.web.routes import settings as settings_routes

    engine = _stub_engine()
    calls = []

    def fake_render_soon(job, on_done, priority=1):
        calls.append(priority)
        t = threading.Thread(target=lambda: on_done(job(), None))
        t.start()

    engine.synth = SimpleNamespace(render_soon=fake_render_soon)
    tx = Transmission("hi", audio=[0.0], sample_rate=22050, voice_key="v1")
    monkeypatch.setattr(
        settings_routes,
        "_first_officer_preview",
        lambda synth, config, voice: (tx, "Alex", "hi"),
    )

    app = fastapi.FastAPI()
    broadcaster = SimpleNamespace(publish=lambda _payload: None)
    settings_routes.register(app, engine, broadcaster)
    endpoint = _endpoint(app, "/api/voice-preview", "POST")

    result = asyncio.run(endpoint({"voice": "auto"}))
    assert result == {"ok": True, "name": "Alex", "text": "hi"}
    assert calls == [1]
    assert len(engine._played) == 1

    def rejecting_render_soon(_job, on_done, priority=1):
        on_done(None, RuntimeError("queue full"))

    engine.synth = SimpleNamespace(render_soon=rejecting_render_soon)
    rejected = asyncio.run(endpoint({"voice": "auto"}))
    assert rejected == {"ok": False, "error": "queue full"}


def test_settings_missing_keys_are_described_and_route_guards_get(monkeypatch):
    fastapi = pytest.importorskip("fastapi")
    from meridianatc.web.routes import settings as settings_routes

    for path in (
        "immersion.controller.cpdlc",
        "immersion.autonomous_pid",
        "immersion.autonomous_adaptive",
        "immersion.autonomous_envelope_protection",
    ):
        assert path in cfg.SETTINGS, path

    engine = _stub_engine()
    monkeypatch.setattr(cfg.Config, "save", lambda self, path=None: None)
    monkeypatch.setattr("meridianatc.security.secrets.resolve_secret", lambda *a, **k: "")
    monkeypatch.delitem(cfg.SETTINGS, "immersion.controller.cpdlc")

    app = fastapi.FastAPI()
    broadcaster = SimpleNamespace(publish=lambda _payload: None)
    settings_routes.register(app, engine, broadcaster)
    endpoint = _endpoint(app, "/api/settings", "POST")

    result = asyncio.run(endpoint({"immersion.controller.cpdlc": False}))
    assert result["ok"] is True
    assert result["changed"] == ["immersion.controller.cpdlc"]
    assert result["restart_required"] == []


def test_synthesizer_effect_and_backend_lookup_are_locked():
    synth = Synthesizer.__new__(Synthesizer)
    synth._lock = threading.Lock()
    synth._effects = {}
    synth.backends = SimpleNamespace(backends=[])

    eff_a = synth._effect(16000)
    eff_b = synth._effect(16000)
    assert eff_a is eff_b
    assert synth._backend_named("missing") is None


# ---------------------------------------------------------------------------
# 4. ADS-B own_url validation, address replacement, http_get flags, finite
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "url",
    [
        "",
        "http://127.0.0.1:8080/data/aircraft.json",
        "http://localhost:8080/data/aircraft.json",
        "https://192.168.1.42:8443/lat/{lat}/lon/{lon}/dist/{nm}",
        "http://10.0.0.5:8080/data/aircraft.json",
        "http://[::1]:8080/data/aircraft.json",
    ],
)
def test_adsb_own_url_allows_empty_loopback_and_private(url):
    assert cfg.check("traffic.live.own_url", url) == url


@pytest.mark.parametrize(
    "url",
    [
        "http://evil.example.com/aircraft.json",
        "http://8.8.8.8/aircraft.json",
        "http://169.254.169.254/latest/meta-data",
        "http://[fe80::1]:8080/aircraft.json",
        "http://0.0.0.0:8080/aircraft.json",
        "http://[::]:8080/aircraft.json",
        "http://user:pass@127.0.0.1:8080/aircraft.json",
        "file:///etc/passwd",
        "ftp://127.0.0.1/aircraft.json",
        "http://127.0.0.1:notaport/aircraft.json",
    ],
)
def test_adsb_own_url_rejects_ssrf_and_invalid_urls(url):
    with pytest.raises(cfg.SettingRefused):
        cfg.check("traffic.live.own_url", url)
    with pytest.raises(ValueError):
        adsb.sources_for(url)


def test_adsb_address_http_get_and_finite_numbers(monkeypatch):
    own = adsb.Source("own", "http://127.0.0.1:8080/{lat}/{lon}/{nm}/{__class__}/{bad}")
    assert own.address(50.5, 8.25, 60.0) == (
        "http://127.0.0.1:8080/50.5/8.25/60.0/{__class__}/{bad}"
    )
    pub = adsb.Source("adsb.lol", adsb.PUBLIC_SOURCES[0][1])
    assert pub.address(50.12345, 8.56789, 60.4) == (
        "https://api.adsb.lol/v2/lat/50.1234/lon/8.5679/dist/60"
    )

    seen = {}

    class Resp:
        status_code = 200
        headers = {}

        def json(self):
            return {"ok": True}

    def fake_get(url, **kwargs):
        seen["url"] = url
        seen["kwargs"] = kwargs
        return Resp()

    monkeypatch.setattr("requests.get", fake_get)
    assert adsb.http_get("https://example.test/data") == {"ok": True}
    assert seen["kwargs"]["allow_redirects"] is False
    assert seen["kwargs"]["proxies"] == {"http": None, "https": None, "all": None}
    assert seen["kwargs"]["auth"] == ()

    assert adsb._number(float("nan")) is None
    assert adsb._number(float("inf")) is None
    assert adsb._number(float("-inf")) is None
    assert adsb._number(42) == 42.0
    assert adsb.parse({"ac": [{"hex": "abc123", "lat": float("nan"), "lon": 8.0}]}) == []
    assert adsb.parse({"ac": [{"hex": "abc123", "lat": 50.0, "lon": float("inf")}]}) == []


# ---------------------------------------------------------------------------
# 5. audio players: _stopping flag & CabinPlayer._stream_lock
# ---------------------------------------------------------------------------


class _StuckThread:
    def join(self, timeout=None):
        return None

    def is_alive(self):
        return True


def test_players_keep_stopping_true_when_worker_stays_alive():
    radio = RadioPlayer()
    radio._thread = _StuckThread()
    radio.stop()
    assert radio._stopping is True

    cabin = CabinPlayer()
    cabin._thread = _StuckThread()
    cabin.stop()
    assert cabin._stopping is True


def test_cabin_stop_aborts_and_clears_stream_once_under_lock():
    aborted = []
    cabin = CabinPlayer()
    cabin._stream = SimpleNamespace(abort=lambda: aborted.append(True))
    cabin.stop()
    cabin.stop()
    assert aborted == [True]
    assert cabin._stream is None


# ---------------------------------------------------------------------------
# 6. enroute weather: per-category expiry, domestic SIGMET, coords, gzip cap
# ---------------------------------------------------------------------------


def test_enroute_weather_keeps_domestic_sigmet_and_expires_per_category(monkeypatch):
    provider = enroute.EnrouteWeatherProvider(enabled=True)
    now = time.time()
    domestic_row = [{
        "hazard": "CONV",
        "altitudeLow1": 5000,
        "altitudeHi1": 39000,
        "geometry": {"type": "Polygon", "coordinates": [[
            [8.0, 50.0], [8.5, 50.0], [8.5, 50.5], [8.0, 50.5], [8.0, 50.0],
        ]]},
    }]
    intl_row = [{
        "hazard": "CONV",
        "altitudeLow1": 5000,
        "altitudeHi1": 39000,
        "geometry": {"type": "Polygon", "coordinates": [[
            [9.0, 51.0], [9.5, 51.0], [9.5, 51.5], [9.0, 51.5], [9.0, 51.0],
        ]]},
    }]

    def first_get(product, _params):
        if product == "airsigmet":
            return domestic_row
        if product == "isigmet":
            return intl_row
        return []

    monkeypatch.setattr(provider, "_get", first_get)
    provider._fetch(50.2, 8.2, 30000.0)
    assert len(provider.cells()) == 2

    def partial_get(product, _params):
        if product == "airsigmet":
            raise RuntimeError("domestic down")
        if product == "isigmet":
            return intl_row
        return []

    monkeypatch.setattr(provider, "_get", partial_get)
    provider._fetch(50.2, 8.2, 30000.0)
    assert len(provider.cells()) == 2

    old_domestic = enroute.HazardCell(
        50.2, 8.2, 10.0, 0.8, "awc-sigmet", "old domestic", at=now - provider.EXPIRE_S - 5.0
    )
    provider._by_category["domestic_sigmet"] = [old_domestic]
    provider._cells = [old_domestic, *provider._by_category["intl_sigmet"]]
    provider._fetch(50.2, 8.2, 30000.0)
    remaining = provider.cells()
    assert len(remaining) == 1
    assert remaining[0].reason == "convective SIGMET"


def test_enroute_weather_coord_bounds_and_gzip_limit(monkeypatch):
    bad_metars = [
        {"lat": float("nan"), "lon": 8.0, "rawOb": "EDDF 242050Z TSRA SCT020CB"},
        {"lat": 91.0, "lon": 8.0, "rawOb": "EDDF 242050Z TSRA SCT020CB"},
        {"lat": 50.0, "lon": -181.0, "rawOb": "EDDF 242050Z TSRA SCT020CB"},
        {"lat": True, "lon": 8.0, "rawOb": "EDDF 242050Z TSRA SCT020CB"},
    ]
    assert enroute.metar_convective_cells(bad_metars) == []
    assert enroute.pirep_cells([
        {"lat": float("inf"), "lon": 8.0, "rawOb": "SEV TURB"},
        {"lat": -95.0, "lon": 8.0, "rawOb": "SEV TURB"},
        {"lat": 50.0, "lon": 190.0, "rawOb": "SEV TURB"},
    ]) == []

    provider = enroute.EnrouteWeatherProvider(enabled=True)
    provider.update(95.0, 8.0)
    assert provider._asked_at == 0.0

    class FakeResp:
        def __init__(self, content):
            self.content = content
            self.status_code = 200

        def raise_for_status(self):
            return None

    monkeypatch.setattr(provider.session, "get", lambda *a, **k: FakeResp(gzip.compress(b"[]")))
    assert provider._get("metar", {}) == []

    monkeypatch.setattr(enroute, "MAX_DECOMPRESSED_BYTES", 8)
    monkeypatch.setattr(
        provider.session, "get", lambda *a, **k: FakeResp(gzip.compress(b'[{"a": 123456}]'))
    )
    with pytest.raises(ValueError, match="maximum decompressed size"):
        provider._get("metar", {})

    truncated = gzip.compress(b"[]")[:-4]
    monkeypatch.setattr(provider.session, "get", lambda *a, **k: FakeResp(truncated))
    with pytest.raises(ValueError, match="truncated"):
        provider._get("metar", {})


# ---------------------------------------------------------------------------
# 7. OpenAI-compatible response validation
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "payload",
    [
        [],
        {},
        {"choices": []},
        {"choices": "not-a-list"},
        {"choices": [None]},
        {"choices": [{}]},
        {"choices": [{"message": None}]},
        {"choices": [{"message": {"content": 123}}]},
        {"choices": [{"message": {"content": ["part"]}}]},
    ],
)
def test_openai_compatible_and_local_providers_reject_malformed_payloads(payload):
    class FakeResp:
        status_code = 200

        def raise_for_status(self):
            return None

        def json(self):
            return payload

    remote = OpenAICompatibleProvider("openai", api_key="test-key")
    remote._session.post = lambda *a, **k: FakeResp()
    assert remote.chat([{"role": "user", "content": "hi"}]) == ""

    local = LocalOpenAIProvider(host="http://127.0.0.1:8099")
    local._session.post = lambda *a, **k: FakeResp()
    assert local._chat([{"role": "user", "content": "hi"}], temperature=0.0) == ""


def test_openai_compatible_handles_bad_json_and_strips_valid_content():
    class BadJsonResp:
        status_code = 200

        def raise_for_status(self):
            return None

        def json(self):
            raise ValueError("bad json")

    class GoodResp:
        status_code = 200

        def raise_for_status(self):
            return None

        def json(self):
            return {"choices": [{"message": {"content": "  cleared  "}}]}

    local = LocalOpenAIProvider(host="http://127.0.0.1:8099")
    local._session.post = lambda *a, **k: BadJsonResp()
    assert local._chat([{"role": "user", "content": "hi"}], temperature=0.0) == ""
    local._session.post = lambda *a, **k: GoodResp()
    assert local._chat([{"role": "user", "content": "hi"}], temperature=0.0) == "cleared"


# ---------------------------------------------------------------------------
# 8. secrets.resolve_secret()
# ---------------------------------------------------------------------------


def test_resolve_secret_does_not_leak_unscoped_ai_api_key(monkeypatch):
    monkeypatch.delenv("OPENAI_API_KEY", raising=False)
    monkeypatch.delenv("CUSTOM_AI_API_KEY", raising=False)
    config = cfg.Config()
    config.ai.api_key = "sk-legacy-unscoped"
    store = InMemorySecretStore()

    assert resolve_secret(config, ai_secret_path("openai"), store=store) == ""
    assert (
        resolve_secret(
            config,
            ai_secret_path("custom", "https://new-host.example"),
            store=store,
        )
        == ""
    )
    assert resolve_secret(config, "ai.api_key", store=store) == "sk-legacy-unscoped"

    store.set(ai_secret_path("openai"), "sk-scoped-openai")
    assert resolve_secret(config, ai_secret_path("openai"), store=store) == "sk-scoped-openai"
