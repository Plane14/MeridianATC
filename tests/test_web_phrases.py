"""Contract tests for canonical /api/phrases route and modular JS extraction."""

from __future__ import annotations

from pathlib import Path

import pytest

_fastapi_testclient = pytest.importorskip("fastapi.testclient")
TestClient = _fastapi_testclient.TestClient

from meridianatc import config as cfg
from meridianatc.web import server
from meridianatc.web.routes.phrases import (
    CANONICAL_PHRASES,
    VFR_CIRCUIT_PHRASES,
    VFR_PHRASES,
    phrases_for,
)

STATIC = Path(__file__).resolve().parents[1] / "meridianatc" / "web" / "static"


def test_canonical_phrases_match_static_js_and_setup_route():
    assert phrases_for("IFR", "preflight") == CANONICAL_PHRASES["preflight"]
    assert phrases_for("VFR", "departure", pattern_work=True) == VFR_CIRCUIT_PHRASES
    assert phrases_for("VFR", "preflight") == VFR_PHRASES["preflight"]

    app = server.create_setup_app(cfg.Config(), server.Broadcaster())
    client = TestClient(app, base_url="http://127.0.0.1:8787")
    resp = client.get("/api/phrases")
    assert resp.status_code == 200
    body = resp.json()
    assert body["phrases"] == CANONICAL_PHRASES
    assert body["vfr_phrases"] == VFR_PHRASES
    assert body["vfr_circuit"] == VFR_CIRCUIT_PHRASES

    html = (STATIC / "index.html").read_text(encoding="utf-8")
    for script in ("/js/phrases.js", "/js/api.js", "/js/cpdlc.js"):
        assert script in html
        assert (STATIC / script.lstrip("/")).is_file()
