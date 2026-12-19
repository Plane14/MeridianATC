"""Regression tests covering ATC, Traffic, User/FO, and lifecycle realism fixes."""

from __future__ import annotations

from types import SimpleNamespace

from meridianatc.atc.controller.ground_ctl import GroundControlMixin
from meridianatc.atc.controller.separation import SeparationMixin
from meridianatc.atc.phraseology import Aircraft, Phraseology
from meridianatc.atc.traffic.arrivals import _reciprocal
from meridianatc.atc.traffic.live_safety import LiveSafetyMixin
from meridianatc.atc.trafficinfo import from_seen
from meridianatc.atc.written import as_written
from meridianatc.web.routes.phrases import phrases_for


def test_written_handles_tens_plus_hundred_callsigns():
    assert as_written("Southwest twenty nine hundred") == "Southwest 2900"
    assert as_written("American thirty four hundred") == "American 3400"
    assert as_written("Delta twenty one hundred") == "Delta 2100"


def test_reciprocal_runway_swaps_parallel_side():
    assert SeparationMixin._reciprocal_runway("09L") == "27R"
    assert SeparationMixin._reciprocal_runway("27R") == "09L"
    assert _reciprocal("16L") == "34R"
    assert LiveSafetyMixin._reciprocal_runway("04R") == "22L"
    assert SeparationMixin._lahso_acknowledged(
        SimpleNamespace(lahso_runway="09L"), "27R"
    )
    assert not SeparationMixin._lahso_acknowledged(
        SimpleNamespace(lahso_runway="09L"), "27L"
    )


def test_from_seen_preserves_true_headings():
    # High magnetic variation location (Seattle, ~+15E): true heading must not shift.
    seen = SimpleNamespace(
        callsign="AAL100",
        registration="",
        type_code="A321",
        latitude=47.45,
        longitude=-122.30,
        altitude_ft=5000.0,
        heading=160.0,
        ground_speed_kt=180.0,
        vertical_speed_fpm=-700.0,
        on_ground=False,
    )
    contact = from_seen(seen)
    assert contact.heading == 160.0


def test_ground_crossing_not_deadlocked_when_traffic_disabled():
    ctl = GroundControlMixin()
    ctl.traffic = None
    ctl.traffic_disabled = True
    assert ctl._crossing_blocked(None, None, None, "09L", 0.0) == ""
    ctl.traffic_disabled = False
    assert ctl._crossing_blocked(None, None, None, "09L", 0.0) == "runway traffic unknown"


def test_phrases_for_supports_pattern_work_independently_and_no_landing_taxi():
    assert "request taxi to parking" not in phrases_for("IFR", "landing", False)
    assert "downwind" in phrases_for("IFR", "approach", True)
    assert "request vfr departure" in phrases_for("VFR", "preflight", False)


def test_phraseology_has_no_duplicate_feet_and_preserves_squawk_leading_zero():
    p_uk = Phraseology(dialect="icao")
    p_uk.region = "uk"
    vrp_text = p_uk.vrp("NOVEMBER", 1500)
    assert "feet feet" not in vrp_text
    assert "metres feet" not in vrp_text
    from meridianatc.atc import speech as sp

    ac = Aircraft(
        sp.Callsign(
            written="G-ABCD",
            spoken_full="Golf Alpha Bravo Charlie Delta",
            spoken_short="Golf Charlie Delta",
        ),
        "C172",
    )
    call = p_uk.traffic_call(
        ac, oclock=12, distance_nm=3.0, motion="left_to_right",
        heading=270.0, traffic="C172", relative_ft=1000,
    )
    assert "feet feet" not in call
    corr = p_uk.correction(ac, ["squawk", "star"], {"squawk": "0451", "star": "BNN1A"})
    assert "zero" in corr or "0451" in corr
    assert "descend via" not in corr.lower()


def test_web_cpdlc_helper_posts_answer_key():
    from pathlib import Path

    js = (
        Path(__file__).resolve().parents[1]
        / "meridianatc/web/static/js/cpdlc.js"
    ).read_text(encoding="utf-8")
    assert "{ answer:" in js
    assert "{ response:" not in js
