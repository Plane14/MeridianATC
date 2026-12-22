"""Regression tests for edge cases, gaps, and oddities found during audit."""

from __future__ import annotations

import logging
import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc import (
    auto_nav,
    cpdlc,
    envelope_model,
    flows,
    lahso,
    local_time,
    occupancy,
    taxi,
)
from meridianatc.atc.control import Pid, PidTerms
from meridianatc.atc.copilot import _altitude_words
from meridianatc.atc.final import Final
from meridianatc.atc.session import FlightSession, Instruction
from meridianatc.atc.watch import DeviationAssistWatch
from meridianatc.integrations import simbrief, xpground
from meridianatc.llm.providers import OllamaProvider, _is_local_host
from meridianatc.navdata import db, simspace
from meridianatc.security import endpoints
from meridianatc.security.redact import RedactingFilter
from meridianatc.security.redact import redact as redact_fn
from meridianatc.sim import source as sim_source


def test_sim_time_midnight_rollover_and_non_finite():
    try:
        local_time.publish_sim_time(86390.0, 3600.0)
        t0 = local_time.sim_epoch()
        local_time.publish_sim_time(10.0, 3620.0)
        t1 = local_time.sim_epoch()
        assert t1 - t0 == pytest.approx(20.0, abs=1e-6)
        assert local_time.sim_hhmm_utc() == 0

        local_time.publish_sim_time(math.nan, math.inf)
        assert local_time.sim_zulu_seconds() is None
        assert local_time.sim_local_seconds() is None
        assert local_time.sim_hhmm_utc() is None
    finally:
        local_time.publish_sim_time(None, None)


def test_flow_zero_visibility_not_treated_as_ten():
    flow = flows.Flow(name="VFR", visibility_sm=3.0)
    wx = SimpleNamespace(wind_dir=0.0, wind_kt=0.0, variation=0.0,
                         variable=False, clouds=[], visibility_sm=0.0)
    assert not flow.passes(wx, minute_utc=0)


def test_lahso_same_strip_parallels():
    assert lahso._same_strip("09L", "27R")
    assert lahso._same_strip("09R", "27L")
    assert lahso._same_strip("09C", "27C")
    assert lahso._same_strip("9", "27")
    assert not lahso._same_strip("09L", "27L")
    assert not lahso._same_strip("09L", "09R")


def test_route_crossings_keeps_distinct_crossings_and_merges_adjacent():
    layout = SimpleNamespace(
        xy={
            "a": (0.0, 0.0),
            "b": (0.0, 50.0),
            "c": (0.0, 100.0),
            "d": (0.0, 300.0),
            "e": (100.0, 300.0),
            "f": (100.0, 100.0),
            "g": (100.0, 0.0),
        },
        active_zones={
            frozenset(("a", "b")): [("ils", frozenset({"09"}))],
        },
    )
    lines = [taxi.RunwayLine(("09", "27"), (-500.0, 100.0), (500.0, 100.0), 22.5)]
    nodes = ["a", "b", "c", "d", "e", "f", "g"]
    points = [layout.xy[n] for n in nodes]
    assert taxi._route_crossings(layout, nodes, points, lines, set()) == ["09", "09"]


def test_xpground_parallel_edge_zones_merged(tmp_path):
    apt = tmp_path / "apt.dat"
    text = (
        "A\n1100\n1 100 0 0 KXYZ Test\n"
        "1201 40.0 -70.0 0 1\n"
        "1201 40.001 -70.0 0 2\n"
        "1202 1 2 twoway taxiway A\n"
        "1204 ils 09L\n"
        "1202 1 2 twoway taxiway A\n"
        "1204 arrival 09R\n"
        "1300 40.0 -70.0 0 gate jets A1\n"
        "99\n"
    )
    apt.write_text(text, encoding="utf-8")
    block = xpground._parse_block(text)
    layout = xpground.XPlaneGround._build("KXYZ", block)
    assert layout is not None
    edge_zones = list(layout.active_zones.values())[0]
    assert ("ils", frozenset({"09L"})) in edge_zones
    assert ("arrival", frozenset({"09R"})) in edge_zones


def test_deviation_watch_respects_north_heading():
    watch = DeviationAssistWatch(Mock(), Mock())
    state = SimpleNamespace(
        has_position=True,
        heading_magnetic=0.0,
        heading_true=12.0,
        latitude=40.0,
        longitude=-70.0,
        unavailable=(),
    )
    assert watch._magnetic(state) == 0.0


def test_cpdlc_supersede_does_not_clear_newer_pending():
    session = FlightSession(
        aircraft=SimpleNamespace(language="en"),
        profile=None,
        departure=None,
        destination=None,
    )
    link = cpdlc.open_link("KZNY:CTR")
    session.cpdlc = link
    first = Instruction("heading", "KZNY:CTR", "fly heading 180", {"heading": 180})
    second = Instruction("altitude", "KZNY:CTR", "climb 5000", {"altitude_ft": 5000})
    session.remember(first)
    first_msg = link.pending
    assert first_msg is not None and first_msg.instruction is first
    session.remember(second)
    assert first_msg.closed == "superseded"
    assert link.pending is not None and link.pending.instruction is second
    assert session.pending is second
    # A stale uplink object must not clear a newer session.pending.
    stale_msg = cpdlc.Message(id=99, direction="up", text=first.text, instruction=first)
    link.pending = stale_msg
    assert link.respond("wilco", session=session) is not None
    assert session.pending is second


def test_occupancy_displaced_threshold_visible():
    navdb = Mock()
    navdb.runways.return_value = []
    final = Final("09", 40.0, -70.0, 90.0, displaced_nm=0.2)
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(occupancy, "final_for", lambda *a: final)
        mp.setattr(occupancy, "runway_length_nm", lambda *a: 1.5)
        mp.setattr(occupancy, "runway_half_width_nm", lambda *a: 0.015)
        # Aircraft sitting 0.15 NM behind displaced threshold (still on pavement).
        contact = SimpleNamespace(
            on_ground=True, altitude_ft=100.0,
            latitude=40.0, longitude=-70.0 - (0.15 / (60.0 * math.cos(math.radians(40.0)))),
            heading=90.0, ground_speed_kt=0.0,
        )
        airport = SimpleNamespace(ident="KXYZ", elev_ft=100.0)
        assert len(occupancy.on_the_runway(navdb, airport, "09", [contact])) == 1


def test_steering_path_does_not_skip_looping_hold():
    # Hold racetrack starting and ending near (40.0, -70.0) with outbound leg ~6 NM north.
    path = auto_nav.SteeringPath([
        (40.0, -70.0),
        (40.1, -70.0),
        (40.1, -69.95),
        (40.0, -69.95),
        (40.0, -70.0),
    ])
    path.progress = 0
    auto_nav.path_steering(40.001, -70.0, path)
    assert path.progress == 0


def test_oxygen_system_available_empty_bottle():
    empty = SimpleNamespace(
        oxygen_capacity_liters=100.0,
        oxygen_remaining_liters=0.0,
        oxygen_on=True,
        unavailable=(),
    )
    assert not envelope_model.oxygen_system_available(empty)
    unknown_gauge = SimpleNamespace(
        oxygen_capacity_liters=100.0,
        oxygen_remaining_liters=0.0,
        oxygen_on=False,
        unavailable=("oxygen_remaining_liters",),
    )
    assert envelope_model.oxygen_system_available(unknown_gauge)


def test_pid_nan_and_negative_ki_and_copilot_negative_alt():
    pid = Pid(PidTerms(kp=1.0, ki=-1.0, slew=1.0, low=-10.0, high=10.0))
    pid.reset(output=5.0)
    assert pid._i == 0.0
    assert pid.update(math.nan, 0.0) == 5.0
    assert _altitude_words(-100, "en", 18000, 0) == "minus 100 feet"


def test_faa_transition_level_half_thousands():
    assert db.transition_level(18000, 1013.25, "KBOS") == 18000
    assert db.transition_level(18000, 29.60 * 33.8638866667, "KBOS") == 18500
    assert db.transition_level(18000, 28.60 * 33.8638866667, "KBOS") == 19500
    assert db.transition_level(18000, 27.60 * 33.8638866667, "KBOS") == 20500
    assert db.transition_level(18000, math.nan, "KBOS") == 18000


def test_openair_limit_agl_and_simbrief_decimal_altitude():
    assert simspace._limit("3000 FT AGL", upper=True) == (3000, "AGL")
    assert simspace._limit("1500M AGL", upper=True) == (round(1500 * simspace.METERS_TO_FT), "AGL")
    assert simbrief._altitude({"initial_altitude": "35000.0"}) == 35000
    assert simbrief._altitude({"initial_altitude": "FL350"}) == 35000
    assert simbrief._text({"x": True, "y": "OK"}, "x", "y") == "OK"


def test_decode_frequency_and_squawk_non_finite():
    assert sim_source.decode_frequency(math.nan) == 0.0
    assert sim_source.decode_frequency(math.inf) == 0.0
    assert sim_source.decode_squawk(math.inf) == "1200"


def test_security_endpoints_redact_and_local_host():
    assert not endpoints.is_allowed("openrouter", "https://openrouter.ai/api/v1/../other")
    assert not endpoints.is_allowed("openai", "https://@api.openai.com/v1/models")
    assert endpoints.allowed_url("openai", " https://api.openai.com/v1/models ") == "https://api.openai.com/v1/models"

    assert not _is_local_host("169.254.169.254")
    assert not _is_local_host("0.0.0.0")
    assert _is_local_host("127.0.0.1")
    with pytest.raises(ValueError):
        OllamaProvider(host="http://169.254.169.254:11434")

    rec = logging.LogRecord("test", logging.INFO, "", 0, "deepgram_key=%s", ("abc123secret",), None)
    assert RedactingFilter().filter(rec)
    assert rec.getMessage() == "deepgram_key=[REDACTED]"
    assert "[REDACTED]" in redact_fn('{"Authorization": "Token deadbeef1234567890"}')


def test_updater_rejects_traversal_and_untrusted_url(monkeypatch, tmp_path):
    from meridianatc import update

    monkeypatch.setattr(update, "updates_dir", lambda: tmp_path)
    updater = update.Updater()
    updater._download(update.Release(
        "3.0", "v3.0", asset="../evil.zip",
        asset_url="https://github.com/example/MeridianATC/releases/download/v3.0/evil.zip"))
    assert updater.snapshot()["phase"] == "failed"
    assert "unsafe" in updater.snapshot()["error"]

    updater._download(update.Release(
        "3.0", "v3.0", asset="app.zip",
        asset_url="https://example.invalid/app.zip"))
    assert updater.snapshot()["phase"] == "failed"
    assert "untrusted" in updater.snapshot()["error"]
