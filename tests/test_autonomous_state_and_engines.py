"""Stage 1 state hygiene and engine rating consistency regressions."""

from __future__ import annotations

import ast
import collections
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc.autonomous import (
    AutonomousFlight,
    AutonomousPhase,
    AutonomousState,
)
from meridianatc.atc.autonomous.checklists import ChecklistsMixin
from meridianatc.atc.autonomous.ground_control import GroundControlMixin
from meridianatc.sim.state import AircraftState

_AUTO_DIR = Path(__file__).resolve().parent.parent / "meridianatc" / "atc" / "autonomous"


def _make_fo(type_code: str = "BE9L", aircraft_class: str = "turboprop_twin"):
    fo = AutonomousFlight.__new__(AutonomousFlight)
    fo.state = AutonomousState()
    fo.sim = None
    fo._dir = Mock()
    fo._dir.sim = None
    fo._heli = None
    fo._is_helicopter = False
    fo._powered_lift = None
    fo._specialty = None
    fo._aircraft_class = aircraft_class
    fo._ap_mode = "managed"
    fo._last_state = None
    fo._wind_z_hist = []
    fo.session = SimpleNamespace(
        aircraft=SimpleNamespace(type_code=type_code, title=""),
        assigned_heading=None,
        assigned_altitude_ft=0,
        assigned_speed_kt=0,
        cruise_altitude_ft=0,
        initial_altitude_ft=0,
    )
    fo.on_event = Mock()
    return fo


def _emit_keys(fo):
    return [call.kwargs.get("key") for call in fo.on_event.call_args_list]


def test_autonomous_state_has_no_duplicate_fields():
    tree = ast.parse((_AUTO_DIR / "_shared.py").read_text(encoding="utf-8"))
    cls = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == "AutonomousState"
    )
    names = [
        stmt.target.id
        for stmt in cls.body
        if isinstance(stmt, ast.AnnAssign) and isinstance(stmt.target, ast.Name)
    ]
    dupes = [name for name, count in collections.Counter(names).items() if count > 1]
    assert dupes == [], f"duplicate AutonomousState fields: {dupes}"


def test_autonomous_state_new_fields_default_cleanly():
    st = AutonomousState()
    assert st.crank_attempts == 0
    assert st.crank_engaged is False
    assert st.crank_cycle_at == 0.0
    assert st.push_failed is False
    assert st._push_error_latched == ""
    assert st._push_spike_since == 0.0
    assert st._push_stale_count == 0
    assert st.push_prev_lat is None
    assert st.push_prev_lon is None
    assert st.push_prev_at == 0.0
    assert st._lineup_within_since == 0.0
    assert st._rot_last_pitch is None
    assert st._rot_last_at is None
    assert st.takeoff_power_at == 0.0
    # Stage 1 AP-guard and upset fields
    assert st.ap_wanted is False
    assert st.ap_requested_at == 0.0
    assert st.ap_engaged_seen is False
    assert st.ap_dropout_since == 0.0
    assert st.ap_retry_count == 0
    assert st.ap_last_retry_at == 0.0
    assert st.ap_fallback_active is False
    assert st.ap_fallback_reason == ""
    assert st.ap_confirm_since == 0.0
    assert st.upset_active is False
    assert st.upset_kind == ""


def test_checklists_mixin_keeps_ground_control_compat_for_prop_rotation():
    # tests/test_prop_rotation.py instantiates ChecklistsMixin directly to call
    # _prop_rotation_balance; keep the base class until Stage 3 migrates it.
    assert GroundControlMixin in ChecklistsMixin.__mro__
    assert issubclass(ChecklistsMixin, GroundControlMixin)


def test_takeoff_rating_active_in_initial_climb():
    fo = _make_fo("BE9L", "turboprop_twin")
    fo.state.phase = AutonomousPhase.TAKEOFF
    fo.state.sub = "initial_climb"
    fo._OVER_PERSIST_S = 0.0
    # BE9L: 700 C takeoff vs 695 C continuous (+8 C margin -> 708 vs 703).
    state = AircraftState(on_ground=False, engines_running=True, eng_itt_c=705.0)
    assert fo._takeoff_rating_active(state, now=100.0) is True
    fo._watch_engines(state, 100.0)
    assert "autonomous.engines.overlimit" not in _emit_keys(fo)
    # Continuous rating flags the same 705 C reading.
    fo.state.phase = AutonomousPhase.CRUISE
    fo.state.sub = ""
    assert fo._takeoff_rating_active(state, now=101.0) is False
    fo._watch_engines(state, 101.0)
    assert "autonomous.engines.overlimit" in _emit_keys(fo)


def test_over_limits_uses_independent_persistence_clocks():
    fo = _make_fo("BE9L", "turboprop_twin")
    fo._OVER_PERSIST_S = 2.0

    # Continuous exceedance is not cleared by a concurrent takeoff-rating check.
    mid = AircraftState(on_ground=False, engines_running=True, eng_itt_c=705.0)
    assert fo._over_limits(mid, now=10.0, takeoff=False) == []
    assert fo._over_limits(mid, now=11.0, takeoff=True) == []
    assert ("itt", False) in fo._over_since
    assert fo._over_limits(mid, now=12.0, takeoff=False) == ["itt"]

    # Both ratings over limit keep independent start timestamps.
    fo._over_since = {}
    hot = AircraftState(on_ground=False, engines_running=True, eng_itt_c=720.0)
    assert fo._over_limits(hot, now=10.0, takeoff=True) == []
    assert fo._over_limits(hot, now=11.0, takeoff=False) == []
    assert fo._over_limits(hot, now=12.0, takeoff=True) == ["itt"]
    assert fo._over_limits(hot, now=12.0, takeoff=False) == []
    assert fo._over_limits(hot, now=13.0, takeoff=False) == ["itt"]


def test_engine_limit_cap_climb_energy_floor_and_release():
    fo = _make_fo("BE9L", "turboprop_twin")
    fo._OVER_PERSIST_S = 0.0
    fo._LIMIT_STEP_S = 0.0
    fo.state.phase = AutonomousPhase.CLIMB
    fo.state.climb_kt = 120.0
    hot = AircraftState(
        on_ground=False, engines_running=True,
        indicated_airspeed_kt=100.0, eng_itt_c=720.0,
    )
    assert fo._engine_limit_cap(hot) == pytest.approx(0.85)
    walked = [fo._engine_limit_cap(hot) for _ in range(5)]
    assert walked[-1] == pytest.approx(0.70)
    assert all(cap >= 0.70 for cap in walked)

    fo._limit_cap = 0.64
    fo.release_limit_cap_on_climb_reduction()
    assert fo._limit_cap == pytest.approx(0.85)
    fo._limit_cap = 0.90
    fo.release_limit_cap_on_climb_reduction()
    assert fo._limit_cap == pytest.approx(0.90)


def test_reset_scratch_dedupes_fuel_fields():
    tree = ast.parse((_AUTO_DIR / "entry.py").read_text(encoding="utf-8"))
    entry_cls = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == "EntryMixin"
    )
    fn = next(
        node for node in entry_cls.body
        if isinstance(node, ast.FunctionDef) and node.name == "_reset_scratch"
    )
    assigned = [
        target.attr
        for node in ast.walk(fn)
        if isinstance(node, ast.Assign)
        for target in node.targets
        if isinstance(target, ast.Attribute)
        and isinstance(target.value, ast.Name)
        and target.value.id == "self"
        and target.attr in ("_fuel_capacity_seen", "_fuel_known")
    ]
    assert assigned.count("_fuel_capacity_seen") == 1
    assert assigned.count("_fuel_known") == 1


def _populate_ap_guard(fo):
    fo.state.ap_wanted = True
    fo.state.ap_requested_at = 12.0
    fo.state.ap_engaged_seen = True
    fo.state.ap_dropout_since = 15.0
    fo.state.ap_retry_count = 2
    fo.state.ap_last_retry_at = 16.0
    fo.state.ap_fallback_active = True
    fo.state.ap_fallback_reason = "dropout"
    fo.state.ap_confirm_since = 17.0
    fo.state.upset_active = True
    fo.state.upset_kind = "bank"
    fo._climb_ctrl_state = {"mode": "test"}
    fo._upset_state = {"timer": 1.0}


def _assert_ap_guard_cleared(fo):
    assert fo.state.ap_wanted is False
    assert fo.state.ap_requested_at == 0.0
    assert fo.state.ap_engaged_seen is False
    assert fo.state.ap_dropout_since == 0.0
    assert fo.state.ap_retry_count == 0
    assert fo.state.ap_last_retry_at == 0.0
    assert fo.state.ap_fallback_active is False
    assert fo.state.ap_fallback_reason == ""
    assert fo.state.ap_confirm_since == 0.0
    assert fo.state.upset_active is False
    assert fo.state.upset_kind == ""
    assert fo._climb_ctrl_state is None
    assert fo._upset_state is None


def test_reset_scratch_and_handoff_clear_ap_guard_and_control_state(monkeypatch):
    from meridianatc.atc import adaptation

    monkeypatch.setattr(adaptation, "save", lambda force=False: None)
    fo = _make_fo()
    _populate_ap_guard(fo)
    fo._reset_scratch()
    _assert_ap_guard_cleared(fo)

    _populate_ap_guard(fo)
    fo.state.ap_master = False
    fo._dir.reset_mock()
    fo._handoff()
    fo._dir.autopilot.assert_called_once_with(False)
    fo._dir.level_change.assert_called_once_with(False)
    _assert_ap_guard_cleared(fo)


def test_begin_flight_clears_stale_gains(monkeypatch):
    from meridianatc.atc import adaptation

    monkeypatch.setattr(
        adaptation, "for_session",
        lambda session, enabled=False, state=None: SimpleNamespace(enabled=False, signs={}),
    )
    monkeypatch.setattr(adaptation, "aircraft_key", lambda title, code: code or title)
    fo = _make_fo()
    fo._enabled = False
    fo._gains = {"pitch": 99.0}
    fo.config = SimpleNamespace(immersion=SimpleNamespace(autonomous_chained_flights=False))
    fo.get_state = lambda: None
    fo._aircraft_identity = lambda aircraft: ("", "BE9L")
    fo._entry_phase = lambda session: (AutonomousPhase.PREFLIGHT, "systems")
    fo._goto_sub = lambda sub: None
    fo._compute_aircraft_performance = lambda session: None
    fo._detect_flight_mode = lambda session: "fixed_wing"
    fo._sim_ai_release = lambda state: None
    fo._begin_flight(fo.session)
    assert fo._gains is None
