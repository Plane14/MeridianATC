"""Tests for Checklist REST API (/api/checklists, /api/checklist, /api/checklist/action),
autonomous-mode gating when immersion.enabled=False, and simulator isolation/specificity.
"""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

_fastapi = pytest.importorskip("fastapi")
_fastapi_testclient = pytest.importorskip("fastapi.testclient")
FastAPI = _fastapi.FastAPI
TestClient = _fastapi_testclient.TestClient

from meridianatc.atc import checklist_files
from meridianatc.atc.crew import CrewDirector
from meridianatc.atc.profile import GENERAL_AVIATION, FlightProfile
from meridianatc.config import Config
from meridianatc.sim.state import AircraftState
from meridianatc.web.routes import flight as flight_routes


def _make_engine(state: AircraftState, *, immersion_enabled: bool = False,
                 autonomous_flight: bool = True, simulator: str = "xplane"):
    cfg = Config()
    cfg.immersion.enabled = immersion_enabled
    cfg.immersion.copilot = immersion_enabled
    cfg.immersion.checklists = immersion_enabled
    cfg.immersion.autonomous_flight = autonomous_flight
    cfg.sim.simulator = simulator

    session = SimpleNamespace(
        aircraft=SimpleNamespace(type_code=state.type_code, title=state.title),
        profile=FlightProfile(kind=GENERAL_AVIATION),
        ifr=False,
        phase=SimpleNamespace(value="preflight"),
        pattern_leg="",
    )
    crew = CrewDirector(cfg, Mock(), Mock())
    return SimpleNamespace(
        config=cfg,
        state=state,
        session=session,
        crew=crew,
    )


def test_checklist_rest_api_runs_even_with_immersion_disabled():
    state = AircraftState(
        connected=True,
        source="xplane",
        type_code="BE58",
        title="Beechcraft Baron 58",
        parking_brake=True,
        battery_master=True,
        beacon_light=True,
    )
    engine = _make_engine(state, immersion_enabled=False, autonomous_flight=True, simulator="xplane")
    assert not engine.crew._checklists_refused()

    app = FastAPI()
    flight_routes.register(app, engine)
    client = TestClient(app)

    resp = client.get("/api/checklists")
    assert resp.status_code == 200
    body = resp.json()
    assert body["aircraft_class"] == "piston_twin"
    assert any("xplane-baron-58.json" in f for f in body["files"])
    assert not any("blacksquare-baron.json" in f for f in body["files"])
    assert body["checklists"]

    # Manual start works even when immersion.enabled=False and checks items
    start_resp = client.post("/api/checklist", json={"name": "before_start"})
    assert start_resp.status_code == 200
    sbody = start_resp.json()
    assert sbody["ok"] is True
    assert sbody["state"]["active"]["name"] == "before_start"

    skip_resp = client.post("/api/checklist/action", json={"action": "skip"})
    assert skip_resp.status_code == 200
    assert skip_resp.json()["ok"] is True

    stop_resp = client.post("/api/checklist/action", json={"action": "stop"})
    assert stop_resp.status_code == 200
    assert stop_resp.json()["state"]["active"] is None


def test_simulator_isolation_excludes_msfs_cards_in_xplane():
    xp_c172 = [p.name for p in checklist_files._add_ons("Cessna 172 Skyhawk", "C172", "xplane")]
    assert "xplane-cessna-172.json" in xp_c172
    assert "cessna-172.json" not in xp_c172

    xp_a320 = [p.name for p in checklist_files._add_ons("ToLiss A321", "A321", "xplane")]
    assert "xplane-toliss-airbus.json" in xp_a320
    assert "a320-neo.json" not in xp_a320
    assert "fenix_a320.json" not in xp_a320

    fenix = [p.name for p in checklist_files._add_ons("Fenix Simulations A320", "A320", "simconnect")]
    assert "fenix_a320.json" in fenix

    ini = [p.name for p in checklist_files._add_ons("iniBuilds Airbus A310-300", "A310", "simconnect")]
    assert "inibuilds_a310.json" in ini


def test_all_new_and_updated_checklist_books_load_without_problems():
    cases = [
        ("helicopter", "S76", "Sikorsky S-76C", "xplane"),
        ("powered_lift", "ALIA", "BETA Technologies ALIA-250", "xplane"),
        ("airliner", "F4", "McDonnell Douglas F-4 Phantom", "xplane"),
        ("piston_single", "ASK21", "Schleicher ASK 21", "xplane"),
        ("piston_single", "A103", "Aerolite 103", "xplane"),
        ("piston_single", "L5", "Stinson L-5 Sentinel", "xplane"),
        ("helicopter", "B407", "Bell 407", "simconnect"),
        ("helicopter", "UH1", "Bell UH-1H Huey", "simconnect"),
        ("helicopter", "EC35", "Eurocopter EC135 T1", "simconnect"),
        ("helicopter", "H125", "Airbus H125", "simconnect"),
        ("helicopter", "CBRI", "Guimbal Cabri G2", "simconnect"),
        ("helicopter", "R66", "Robinson R66", "simconnect"),
        ("powered_lift", "V22", "Bell Boeing V-22 Osprey", "simconnect"),
        ("powered_lift", "JAS4", "Joby Aviation S4", "simconnect"),
    ]
    for cls, code, title, sim in cases:
        book = checklist_files.load(cls, code, title=title, simulator=sim)
        assert book.checklists, (code, title)
        assert not book.problems, (code, title, book.problems)
        assert any(Path(f).parent.name == "types" for f in book.files), (code, book.files)


def test_r22_after_start_does_not_require_starter_active_true():
    book = checklist_files.load("helicopter", "R22", title="Robinson R22 Beta II", simulator="xplane")
    after_start = book.checklists["after_start"]
    vars_expected = [(c.var, c.value) for item in after_start.items for c in item.checks]
    assert ("starter_active", True) not in vars_expected
    assert ("engines_running", True) in vars_expected


def test_specificity_ranking_puts_more_specific_match_last():
    turbo = checklist_files._add_ons("Just Flight Piper PA-28R Turbo Arrow III", "P28R", "simconnect")
    names = [p.name for p in turbo]
    assert "pa-28r-arrow-iii.json" in names
    assert "pa-28r-turbo-arrow.json" in names
    assert names.index("pa-28r-turbo-arrow.json") > names.index("pa-28r-arrow-iii.json")

    duke = checklist_files._add_ons("Black Square Beechcraft Turbine Duke", "BE60", "simconnect")
    duke_names = [p.name for p in duke]
    assert "blacksquare-duke.json" in duke_names
    assert "blacksquare-turbine-duke.json" in duke_names
    assert duke_names.index("blacksquare-turbine-duke.json") > duke_names.index("blacksquare-duke.json")


def _client_for(engine):
    app = FastAPI()
    flight_routes.register(app, engine)
    return TestClient(app)


def test_checklist_api_validates_malformed_payloads_and_missing_crew():
    state = AircraftState(
        connected=True, source="xplane", type_code="BE58",
        title="Beechcraft Baron 58",
    )
    engine = _make_engine(state)
    client = _client_for(engine)

    for payload in ({}, {"name": ""}, {"name": "   "}):
        body = client.post("/api/checklist", json=payload).json()
        assert body["ok"] is False
        assert body["error"] == "name is required"

    body = client.post("/api/checklist", json={"name": 42}).json()
    assert body["ok"] is False
    assert body["error"] == "name must be a string"

    body = client.post("/api/checklist", json={"name": "no_such_card"}).json()
    assert body["ok"] is False
    assert "no checklist" in body["error"]

    body = client.post("/api/checklist/action", json={"action": "bogus"}).json()
    assert body["ok"] is False
    assert "unknown action" in body["error"]

    body = client.post("/api/checklist/action", json={"action": 7}).json()
    assert body["ok"] is False
    assert body["error"] == "action must be a string"

    orphan = SimpleNamespace(
        config=Config(), state=state, session=None, crew=None)
    orphan_client = _client_for(orphan)
    body = orphan_client.get("/api/checklists").json()
    assert body["checklists"] == [] and body["active"] is None
    body = orphan_client.post("/api/checklist", json={"name": "before_start"}).json()
    assert body["ok"] is False
    assert body["error"] == "checklists unavailable"
    body = orphan_client.post("/api/checklist/action", json={"action": "reset"}).json()
    assert body["ok"] is False
    assert body["error"] == "checklists unavailable"


def test_checklist_api_reloads_book_without_a_session_and_after_aircraft_change():
    state = AircraftState(
        connected=True, source="xplane", type_code="BE58",
        title="Beechcraft Baron 58",
    )
    engine = _make_engine(state)
    engine.session = None
    engine.crew.checklists.use(
        checklist_files.load(
            "piston_single", "C172", title="Cessna 172 Skyhawk",
            simulator="xplane"),
        rules="vfr")
    client = _client_for(engine)

    body = client.get("/api/checklists").json()
    assert body["aircraft_class"] == "piston_twin"
    assert body["type_code"] == "BE58"
    assert any("xplane-baron-58.json" in f for f in body["files"])
    assert body["problems"] == []
    assert any(c["name"].startswith("emergency_")
               for c in body["checklists"])

    # The state changes while no session exists: the next read must not
    # serve the previous aeroplane's book.
    engine.state = AircraftState(
        connected=True, source="xplane", type_code="C172",
        title="Cessna 172 Skyhawk",
    )
    body = client.get("/api/checklists").json()
    assert body["aircraft_class"] == "piston_single"
    assert body["type_code"] == "C172"
    assert any("xplane-cessna-172.json" in f for f in body["files"])


def test_autonomous_route_rejects_non_bool_and_normalizes_status():
    status = {
        "available": True, "enabled": False, "disabled_reason": "",
        "helicopter": False, "flight_mode": "fixed_wing",
        "phase": "descent", "sub": "",
        "pushback_direction": "nose_left",
        "pushback_target_heading": 101.40276336669922,
        "error": "",
    }
    calls = []

    def engage():
        calls.append("on")
        status["enabled"] = True
        return True, ""

    def disengage():
        calls.append("off")
        status["enabled"] = False
        return True, ""

    engine = SimpleNamespace(
        autonomous_status=lambda: dict(status),
        engage_autonomous=engage,
        disengage_autonomous=disengage,
    )
    client = _client_for(engine)

    body = client.post("/api/autonomous", json={"enabled": "false"}).json()
    assert body["ok"] is False
    assert body["error"] == "enabled must be true or false"
    assert calls == []
    # Stale push-back planning from earlier in the flight is not reported
    # as current status while fixed-wing in descent.
    fo = body["autonomous"]
    assert fo["phase"] == "descent"
    assert fo["pushback_direction"] == "straight"
    assert fo["pushback_target_heading"] == -1.0
    assert set(fo) == {
        "available", "enabled", "disabled_reason", "helicopter",
        "flight_mode", "phase", "sub", "pushback_direction",
        "pushback_target_heading", "error",
    }

    body = client.post("/api/autonomous", json={"enabled": True}).json()
    assert body["ok"] is True and calls == ["on"]
    assert body["autonomous"]["enabled"] is True

    body = client.post("/api/autonomous", json={"enabled": 0}).json()
    assert body["ok"] is True and calls == ["on", "off"]
    assert body["autonomous"]["enabled"] is False

    body = client.post("/api/autonomous", json={}).json()
    assert body["ok"] is True and calls == ["on", "off", "off"]
    assert body["autonomous"]["enabled"] is False

    status.update({
        "phase": "pushback", "sub": "tug",
        "pushback_direction": "nose_left",
        "pushback_target_heading": 87.5,
    })
    body = client.post("/api/autonomous", json={"enabled": False}).json()
    fo = body["autonomous"]
    assert fo["phase"] == "pushback" and fo["sub"] == "tug"
    assert fo["pushback_direction"] == "nose_left"
    assert fo["pushback_target_heading"] == 87.5

    broken = SimpleNamespace(
        autonomous_status=lambda: {
            "available": True, "enabled": True, "helicopter": True},
        engage_autonomous=lambda: (_ for _ in ()).throw(RuntimeError("no")),
        disengage_autonomous=lambda: (True, ""),
    )
    broken_client = _client_for(broken)
    body = broken_client.post("/api/autonomous", json={"enabled": True}).json()
    assert body["ok"] is False and body["error"] == "no"
    fo = body["autonomous"]
    assert fo["helicopter"] is True and fo["flight_mode"] == "rotorcraft"
    assert fo["disabled_reason"] == "" and fo["error"] == ""
    assert fo["pushback_direction"] == "straight"
    assert fo["pushback_target_heading"] == -1.0


def test_state_snapshot_uses_normalized_autonomous_and_tolerates_bad_checklists(monkeypatch):
    pytest.importorskip("scipy")
    from meridianatc.web import server

    engine = Mock()
    engine.state = AircraftState(source="xplane", connected=True)
    engine.config = Config()
    engine.session = engine.station = None
    engine.languages = ["en"]
    engine.last_language = "en"
    engine.gsx = None
    engine.live_feed = engine.landing = None
    engine.started_at = 0
    engine.radio_powered = True
    engine.microphone.recording = engine.player.busy = False
    engine.understanding.describe.return_value = "rules"
    engine.understanding.stats.summary.return_value = {}
    engine.understanding.model_available = False
    engine.autonomous_status.return_value = {
        "available": False, "enabled": False}
    engine.crew.checklist_titles.side_effect = RuntimeError("book failed")
    engine.traffic.positions.return_value = []
    for helper in ("_standby_station", "_profile_view", "_progress"):
        monkeypatch.setattr(server, helper, lambda *args: {})
    result = server.snapshot(engine)
    assert result["checklists"] == []
    assert result["autonomous"] == {
        "available": False, "enabled": False, "disabled_reason": "",
        "helicopter": False, "flight_mode": "fixed_wing", "phase": "",
        "sub": "", "pushback_direction": "straight",
        "pushback_target_heading": -1.0, "error": "",
    }
