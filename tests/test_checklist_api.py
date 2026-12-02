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
