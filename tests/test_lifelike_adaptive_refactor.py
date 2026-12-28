"""Regression tests for the adaptive aircraft/rotorcraft control refactor."""

from __future__ import annotations

import json
import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from meridianatc.atc import adaptation
from meridianatc.atc.adaptation import (
    STORE_SCHEMA,
    Adaptation,
    AdaptivePid,
    aircraft_key,
    for_aircraft,
)
from meridianatc.atc.autonomous import (
    AutonomousFlight,
    AutonomousState,
)
from meridianatc.atc.autonomous._shared import SimConnectSource
from meridianatc.atc.callsigns import parse_callsign
from meridianatc.atc.control import Pid, PidTerms
from meridianatc.atc.phraseology import Aircraft
from meridianatc.atc.session import FlightSession
from meridianatc.sim.state import AircraftState


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def step(self, dt):
        self.t += dt


@pytest.fixture(autouse=True)
def isolated_store(tmp_path, monkeypatch):
    path = tmp_path / "control_adaptations.json"
    monkeypatch.setattr(adaptation, "_store_path", lambda: path)
    adaptation.reset()
    yield path
    adaptation.reset()


# -- 1. aircraft-title keying / late live identification --------------------

def test_production_session_uses_live_title_and_normalises_the_key():
    # FlightSession's Aircraft dataclass has type_code only; the sim title
    # lives on the live AircraftState. The store must key by that title.
    session = FlightSession(Aircraft(parse_callsign("N123"), type_code="C172"))
    assert not hasattr(session.aircraft, "title")
    first = adaptation.for_session(
        session,
        state=AircraftState(type_code="C172",
                            title="  Asobo   Cessna 172  "))
    assert first.enabled
    again = adaptation.for_session(
        session,
        state=AircraftState(type_code="C172", title="asobo cessna 172"))
    assert again is first
    first.learn_trim("taxi", 0.4)
    other = adaptation.for_session(
        session,
        state=AircraftState(type_code="C172", title="Carenado C172"))
    assert other is not first
    assert other.trim("taxi") == 0.0
    assert aircraft_key("  Asobo   Cessna 172 ", "C172") == "asobo cessna 172"
    assert aircraft_key("", " C172 ") == "c172"


def test_legacy_type_keyed_store_is_shared_as_a_fallback(isolated_store):
    isolated_store.write_text(json.dumps({
        "C172": {
            "schema": 3,
            "trims": {"taxi": 0.37},
            "signs": {"steer": -2},
            "values": {"taxi.breakaway": 0.3},
        }
    }), encoding="utf-8")
    adapted = adaptation.for_aircraft("Cessna 172 Skyhawk", "C172")
    assert adapted.enabled
    assert adapted.trim("taxi") == pytest.approx(0.37)
    assert adapted.sign("steer") == -1
    # Saving/reloading keeps the shared legacy learning reachable.
    adaptation.save(force=True)
    adaptation.reset()
    again = adaptation.for_aircraft("Cessna 172 Skyhawk", "C172")
    assert again.trim("taxi") == pytest.approx(0.37)
    no_title = adaptation.for_aircraft("", "C172")
    assert no_title.trim("taxi") == pytest.approx(0.37)


def _sync_shell(state):
    flight = AutonomousFlight.__new__(AutonomousFlight)
    flight.state = AutonomousState()
    flight.session = SimpleNamespace(
        aircraft=SimpleNamespace(type_code="", title=""), phase=None)
    flight.config = SimpleNamespace(
        immersion=SimpleNamespace(autonomous_pid=True,
                                  autonomous_adaptive=True))
    flight.get_state = lambda: state
    flight._adapt = None
    flight._adapt_signature = None
    flight._pids = {}
    return flight


def test_late_arriving_state_title_and_type_enables_and_rebuilds_pids():
    empty = AircraftState(connected=True, on_ground=True,
                          type_code="", title="")
    flight = _sync_shell(empty)
    assert flight._sync_adaptation(empty) is True
    assert flight._adapt is not None and not flight._adapt.enabled
    # Live identification settles a tick later.
    flight._pids = {"throttle": object()}
    settled = AircraftState(connected=True, on_ground=True,
                            type_code="C172",
                            title="Asobo Cessna 172")
    assert flight._sync_adaptation(settled) is True
    assert flight._adapt.enabled
    assert flight._adapt_signature == ("asobo cessna 172", True)
    assert flight._pids == {}
    assert flight._type_code_now(settled) == "C172"


# -- 2. non-finite samples cannot poison AdaptivePid ------------------------

def test_adaptive_pid_rejects_non_finite_samples_without_corrupting_state():
    adapt = Adaptation()
    pid = AdaptivePid(
        "collective", adapt,
        PidTerms(kp=0.1, ki=0.5, low=0.0, high=1.0),
        clock=Clock())
    pid.reset(output=0.4)
    first = pid.update(2.0, dt=0.25)
    assert math.isfinite(pid._err_ref) and pid._err_ref > 0.0
    previous = pid.output
    before = (pid._err_ref, pid._assist, pid._vtime, pid._last_err,
              pid._learn_err, pid._out, pid._i, pid._sat_t)
    trim_before = dict(adapt.trims)
    scale_before = dict(adapt.scales)
    for kwargs in (
        dict(error=math.nan, dt=0.25),
        dict(error=1.0, dt=0.25, measurement=math.nan),
        dict(error=1.0, dt=0.25, rate=math.inf),
        dict(error=1.0, dt=math.nan),
        dict(error=1.0, dt=math.inf),
        dict(error=1.0, dt=0.25, effort=math.nan),
    ):
        out = pid.update(**kwargs)
        assert out == previous
        assert math.isfinite(pid._err_ref)
        after = (pid._err_ref, pid._assist, pid._vtime, pid._last_err,
                 pid._learn_err, pid._out, pid._i, pid._sat_t)
        assert after == before
        assert adapt.trims == trim_before
        assert adapt.scales == scale_before
    # The next valid sample is still processed.
    assert math.isfinite(pid.update(1.0, dt=0.25))
    assert math.isfinite(first)


# -- 3. save failure keeps dirty state and retries ---------------------------

def test_save_failure_keeps_dirty_flags_and_retries(monkeypatch, isolated_store):
    model = for_aircraft("Retry Aeroplane", "RTY")
    model.learn_trim("taxi", 0.42)
    original_replace = adaptation.os.replace

    def fail_replace(*_args, **_kwargs):
        raise OSError("disk full")

    monkeypatch.setattr(adaptation.os, "replace", fail_replace)
    adaptation.save(force=True)
    assert model._touched is True
    assert adaptation._LAST_SAVE == 0.0
    assert not isolated_store.exists()
    assert not list(isolated_store.parent.glob("*.tmp"))

    # Serialisation failure is also non-destructive.
    original_dumps = adaptation.json.dumps
    monkeypatch.setattr(adaptation.json, "dumps",
                        lambda *_a, **_k: (_ for _ in ()).throw(
                            ValueError("bad value")))
    adaptation.save(force=True)
    assert model._touched is True
    assert adaptation._LAST_SAVE == 0.0
    monkeypatch.setattr(adaptation.json, "dumps", original_dumps)

    monkeypatch.setattr(adaptation.os, "replace", original_replace)
    adaptation.save(force=True)
    assert model._touched is False
    assert adaptation._LAST_SAVE > 0.0
    data = json.loads(isolated_store.read_text(encoding="utf-8"))
    assert data["retry aeroplane"]["trims"]["taxi"] == pytest.approx(0.42)


# -- 4. store schema, validation, bounds and LRU eviction -------------------

def test_malformed_or_future_schema_is_handled_without_wiping_valid_data(
        caplog, isolated_store):
    legacy = Adaptation.from_dict({
        "schema": "not-a-number",
        "trims": {"taxi": 0.3},
        "signs": {"steer": 4},
        "values": {"steer.flip": 1.0, "steer.authority": 22.0},
    })
    # Nonnumeric schema reads as legacy: signs and explicit flip survive,
    # while pre-fix trims/authorities are safely relearned.
    assert legacy.signs["steer"] == 4
    assert legacy.value("steer.flip") == pytest.approx(1.0)
    assert legacy.trim("taxi") == 0.0
    assert legacy.value("steer.authority") == 0.0

    with caplog.at_level("WARNING"):
        future = Adaptation.from_dict({
            "schema": STORE_SCHEMA + 1,
            "trims": {"taxi": 0.7},
            "values": {"flare.bias": 30.0},
        })
    assert future.trim("taxi") == 0.0
    assert future.value("flare.bias") == 0.0
    assert any("newer" in record.message for record in caplog.records)

    # A future entry on disk is preserved verbatim when other entries save.
    isolated_store.write_text(json.dumps({
        "future plane": {"schema": STORE_SCHEMA + 1,
                         "trims": {"taxi": 0.9}},
        "c172": {"schema": STORE_SCHEMA, "trims": {"taxi": 0.2}},
    }), encoding="utf-8")
    adaptation.reset()
    current = for_aircraft("", "C172")
    assert current.trim("taxi") == pytest.approx(0.2)
    current.learn_trim("taxi", 0.25)
    adaptation.save(force=True)
    saved = json.loads(isolated_store.read_text(encoding="utf-8"))
    assert saved["future plane"]["schema"] == STORE_SCHEMA + 1
    assert saved["future plane"]["trims"]["taxi"] == pytest.approx(0.9)
    assert for_aircraft("Future Plane", "FUT").enabled is False


def test_bools_and_numeric_strings_are_rejected_in_sections():
    got = Adaptation.from_dict({
        "schema": STORE_SCHEMA,
        "trims": {"taxi": "0.4", "steer": True, "flare": 0.25},
        "scales": {"throttle": "1.2", "taxi": True, "steer": 1.1},
        "signs": {"steer": True, "taxi": "3", "pedals": -2},
        "values": {
            "steer.flip": True,
            "flare.bias": "20",
            "steer.authority": "30",
            "coll_trim": 44.0,
        },
    })
    assert got.trim("taxi") == 0.0
    assert got.trim("steer") == 0.0
    assert got.trim("flare") == pytest.approx(0.25)
    assert got.scale("steer") == pytest.approx(1.1)
    assert got.scale("taxi") == pytest.approx(1.0)
    assert got.signs == {"pedals": -2}
    assert got.value("steer.flip") == 0.0
    assert got.value("flare.bias") == 0.0
    assert got.value("steer.authority") == 0.0
    assert got.value("coll_trim") == pytest.approx(44.0)


def test_known_named_values_are_bounded_and_schema_migration_drops_rotor_trims():
    got = Adaptation.from_dict({
        "schema": STORE_SCHEMA,
        "trims": {"pedals": 99999.0, "cyclic": -99999.0, "taxi": 3.0},
        "values": {
            "cyclic.trim": -92771.6,
            "coll_trim": 9999.0,
            "coll.trim.cruise": -500.0,
            "pedals.anti_torque": -999.0,
            "steer.flip": 9.0,
            "steer.authority": 99999.0,
            "steer.authority.3": -5.0,
            "brake.authority.1": 99999.0,
            "taxi.breakaway": 9.0,
            "rotate.pitch": -20.0,
            "flare.bias": 999.0,
        },
    })
    assert -4800.0 <= got.value("cyclic.trim") <= 4800.0
    assert 0.0 <= got.value("coll_trim") <= 100.0
    assert 0.0 <= got.value("coll.trim.cruise") <= 100.0
    assert -50.0 <= got.value("pedals.anti_torque") <= 50.0
    assert 0.0 <= got.value("steer.flip") <= 1.0
    assert 0.0 <= got.value("steer.authority") <= 120.0
    assert 0.0 <= got.value("steer.authority.3") <= 120.0
    assert 0.0 <= got.value("brake.authority.1") <= 300.0
    assert 0.15 <= got.value("taxi.breakaway") <= 0.50
    assert 0.0 <= got.value("rotate.pitch") <= 25.0
    assert -50.0 <= got.value("flare.bias") <= 150.0
    assert 0.0 <= got.trim("taxi") <= 1.0

    migrated = Adaptation.from_dict({
        "schema": 3,
        "trims": {"pedals": -494.0, "cyclic": 1917.0, "taxi": 0.3},
        "values": {"cyclic.trim": -92771.6, "coll_trim": 19.5},
    })
    assert "pedals" not in migrated.trims
    assert "cyclic" not in migrated.trims
    assert migrated.trim("taxi") == pytest.approx(0.3)
    assert "cyclic.trim" not in migrated.values
    assert migrated.value("coll_trim") == pytest.approx(19.5)


def test_store_evicts_lru_model_when_full(monkeypatch):
    monkeypatch.setattr(adaptation, "MAX_MODELS", 3)
    first = for_aircraft("Model One", "")
    second = for_aircraft("Model Two", "")
    third = for_aircraft("Model Three", "")
    first.learn_trim("taxi", 0.2)
    second.learn_trim("taxi", 0.3)
    third.learn_trim("taxi", 0.4)
    # Refresh Model One, making Model Two the least recently used.
    assert for_aircraft("Model One", "") is first
    fourth = for_aircraft("Model Four", "")
    assert fourth.enabled
    store = adaptation._load_store()
    assert len(store) == 3
    assert "model one" in store
    assert "model two" not in store
    assert "model three" in store
    assert "model four" in store


def test_the_201st_model_evicts_the_oldest_instead_of_disabling():
    for i in range(adaptation.MAX_MODELS):
        model = for_aircraft(f"Fleet Model {i:03d}", "")
        assert model.enabled
    newest = for_aircraft("Fleet Model 200", "")
    assert newest.enabled
    assert len(adaptation._load_store()) == adaptation.MAX_MODELS
    newest.learn_trim("taxi", 0.33)
    assert newest.trim("taxi") == pytest.approx(0.33)


# -- 5. integrating-channel gain recovery -----------------------------------

def test_integrating_channel_scale_recovers_after_clean_flight():
    adapt = Adaptation()
    pid = AdaptivePid(
        "throttle", adapt,
        PidTerms(kp=0.1, ki=0.5, deadband=0.5, low=-1.0, high=1.0),
        clock=Clock())
    for i in range(80):
        pid.update(8.0 if i % 2 else -8.0, dt=0.25)
    shrunken = adapt.scale("throttle")
    assert shrunken < 1.0
    clean_ticks = int((adaptation.SCALE_RECOVER_S * 2.0) / 0.25) + 8
    for _ in range(clean_ticks):
        pid.update(0.0, dt=0.25)
    recovered = adapt.scale("throttle")
    assert shrunken < recovered <= 1.0


def test_scaled_down_integrating_channel_does_not_grow_on_hard_clamp():
    adapt = Adaptation()
    adapt.learn_scale("collective", 0.6)
    pid = AdaptivePid(
        "collective", adapt,
        PidTerms(kp=1.0, ki=0.2, deadband=1.0, low=0.0, high=1.0),
        clock=Clock())
    for _ in range(240):
        pid.update(50.0, dt=0.25)
    assert adapt.scale("collective") == pytest.approx(0.6)


# -- 6. derivative deadband and rate filtering ------------------------------

def test_derivative_holds_output_inside_deadband():
    pid = Pid(PidTerms(kp=0.0, ki=1.0, kd=10.0, deadband=5.0,
                       low=-10.0, high=10.0), clock=Clock())
    pid.reset(output=0.5)
    for measurement, rate in ((3.0, 500.0), (4.9, -400.0),
                              (3.0, 100.0)):
        out = pid.update(3.0, dt=0.25, measurement=measurement, rate=rate)
        assert out == pytest.approx(0.5)


def test_rate_input_is_low_pass_filtered_like_derived_derivative():
    pid = Pid(PidTerms(kd=1.0, low=-1e6, high=1e6), clock=Clock())
    first = pid.update(10.0, dt=0.1, rate=100.0)
    assert first == pytest.approx(100.0)
    second = pid.update(10.0, dt=0.1, rate=0.0)
    # alpha = dt / (DERIV_TAU + dt) = 0.1 / 0.2 = 0.5, so the spike is
    # halved rather than dropped or passed through raw.
    assert second == pytest.approx(50.0)
    third = pid.update(10.0, dt=0.1, rate=0.0)
    assert third == pytest.approx(25.0)


# -- 7. external clamp anti-windup and live adaptive switches ---------------

def test_external_clamp_prevents_integrator_windup():
    pid = Pid(PidTerms(kp=0.0, ki=1.0, low=-10.0, high=10.0),
              clock=Clock())
    for _ in range(200):
        out = pid.update(0.1, dt=0.5, external_high=0.5)
    assert out == pytest.approx(0.5, abs=1e-6)
    assert pid._i <= 0.5 + 1e-6
    # Lifting the cap does not release a wound integrator.
    lifted = pid.update(0.0, dt=0.5)
    assert lifted <= 0.51

    low = Pid(PidTerms(kp=0.0, ki=1.0, low=-10.0, high=10.0),
              clock=Clock())
    for _ in range(200):
        out = low.update(-0.1, dt=0.5, external_low=-0.5)
    assert out == pytest.approx(-0.5, abs=1e-6)
    assert low._i >= -0.5 - 1e-6


def test_adaptive_pid_forwards_external_clamp_and_rejects_nonfinite_limits():
    adapt = Adaptation()
    pid = AdaptivePid(
        "collective", adapt,
        PidTerms(kp=0.0, ki=1.0, low=-10.0, high=10.0),
        clock=Clock())
    for _ in range(100):
        pid.update(0.1, dt=0.5, external_high=0.5)
    assert pid._i <= 0.5 + 1e-6
    previous = pid.output
    before = (pid._i, pid._out, pid._vtime, pid._err_ref, pid._assist)
    assert pid.update(0.1, dt=0.5, external_high=math.inf) == previous
    assert (pid._i, pid._out, pid._vtime, pid._err_ref, pid._assist) == before


def test_adaptive_pid_keeps_pid_positional_external_clamp_order():
    pid = AdaptivePid(
        "collective", Adaptation(),
        PidTerms(kp=1.0, low=-10.0, high=10.0),
        clock=Clock())
    out = pid.update(-1.0, 0.5, None, None, 1.0, -0.5, 10.0)
    assert out == pytest.approx(-0.5)


def test_adaptive_switch_and_aircraft_identity_rebuild_pids():
    state = AircraftState(connected=True, on_ground=True,
                          type_code="C172", title="Cessna 172")
    flight = _sync_shell(state)
    assert flight._sync_adaptation(state) is True
    assert flight._adapt.enabled

    flight._pids = {"throttle": object()}
    flight.config.immersion.autonomous_adaptive = False
    assert flight._sync_adaptation(state) is True
    assert flight._pids == {}
    assert flight._adapt.enabled is False

    flight._pids = {"throttle": object()}
    flight.config.immersion.autonomous_adaptive = True
    assert flight._sync_adaptation(state) is True
    assert flight._pids == {}
    assert flight._adapt.enabled is True

    flight._pids = {"taxi": object()}
    flight.config.immersion.autonomous_pid = False
    assert flight._sync_adaptation(state) is True
    assert flight._pids == {}
    flight._pids = {"taxi": object()}
    flight.config.immersion.autonomous_pid = True
    assert flight._sync_adaptation(state) is True
    assert flight._pids == {}

    flight._pids = {"taxi": object()}
    flight._gains = object()
    flight._perf = object()
    other = AircraftState(connected=True, on_ground=True,
                          type_code="B738", title="PMDG 737-800")
    assert flight._sync_adaptation(other) is True
    assert flight._pids == {}
    assert flight._gains is None and flight._perf is None
    assert flight._adapt_signature[0] == "pmdg 737-800"


# -- 8. flare.bias evidence and clearing ------------------------------------

def _flare_shell(pid=True):
    flight = AutonomousFlight.__new__(AutonomousFlight)
    flight.state = AutonomousState()
    flight.config = SimpleNamespace(
        immersion=SimpleNamespace(autonomous_pid=pid))
    flight._adapt = Adaptation()
    flight._flare_sink = 0.0
    flight._flare_sink_at = 0.0
    return flight


def test_flare_bias_uses_contact_sink_over_stale_cache():
    flight = _flare_shell(pid=True)
    flight._flare_sink = 900.0
    flight._flare_sink_at = 9.9
    state = SimpleNamespace(on_ground=True, vertical_speed_fpm=-30.0)
    flight._learn_flare_bias(state, 10.0)
    # 100 - 30 = 70 fpm bias target, not 100 - 900 clipped to -50.
    assert flight._adapt.value("flare.bias") == pytest.approx(70.0)
    assert flight._flare_sink == 0.0


def test_flare_bias_falls_back_to_fresh_precontact_sink_and_skips_when_non_pid():
    flight = _flare_shell(pid=True)
    flight._flare_sink = 60.0
    flight._flare_sink_at = 9.5
    state = SimpleNamespace(on_ground=True, vertical_speed_fpm=0.0)
    flight._learn_flare_bias(state, 10.0)
    assert flight._adapt.value("flare.bias") == pytest.approx(40.0)

    no_pid = _flare_shell(pid=False)
    no_pid._flare_sink = 300.0
    no_pid._flare_sink_at = 9.9
    no_pid._learn_flare_bias(state, 10.0)
    assert no_pid._adapt.value("flare.bias") == 0.0
    assert no_pid._flare_sink == 0.0


def test_flare_bias_cache_clears_on_approach_and_go_around():
    flight = _flare_shell(pid=True)
    flight._flare_sink = 500.0
    flight._flare_sink_at = 9.0
    flight._refresh_speeds = lambda *_a, **_k: None
    flight._fly_go_around = lambda *_a, **_k: None
    flight.state.sub = "go_around"
    state = SimpleNamespace(on_ground=False)
    flight._phase_approach(state, 10.0)
    assert flight._flare_sink == 0.0
    assert flight._flare_sink_at == 0.0

    flight = _flare_shell(pid=True)
    flight._flare_sink = 500.0
    flight._flare_sink_at = 9.0
    flight._refresh_speeds = lambda *_a, **_k: None
    flight._controller_go_around = lambda: True
    flight._start_go_around = lambda *_a, **_k: None
    flight._dir = Mock()
    flight._dir.sim = None
    flight.sim = None
    flight.state.sub = "flare"
    state = SimpleNamespace(on_ground=False, landing_light=True)
    flight._phase_landing(state, 10.0)
    assert flight._flare_sink == 0.0
    assert flight._flare_sink_at == 0.0

    # The shared sub-step reset path (used by any external go-around
    # caller) clears the cache too.
    flight._flare_sink = 400.0
    flight._flare_sink_at = 9.0
    flight._pids = {}
    flight._apply_sub_resets("go_around")
    assert flight._flare_sink == 0.0
    assert flight._flare_sink_at == 0.0


# -- 9. steering flip seed and SimConnect manual override -------------------

def _seed_shell(adapt, sim=None):
    flight = AutonomousFlight.__new__(AutonomousFlight)
    flight._adapt = adapt
    flight.sim = sim
    return flight


def test_steering_flip_seed_uses_explicit_flip_and_negative_votes():
    explicit = Adaptation()
    explicit.set("steer.flip", 1.0)
    explicit.learn_votes("steer", 4)
    flight = _seed_shell(explicit, SimConnectSource.__new__(SimConnectSource))
    flight._seed_control_learning()
    assert flight._pedal_flip is True
    assert explicit.value("steer.flip") == pytest.approx(1.0)

    votes_only = Adaptation()
    votes_only.learn_votes("steer", -4)
    flight = _seed_shell(votes_only, SimConnectSource.__new__(SimConnectSource))
    flight._seed_control_learning()
    assert flight._pedal_flip is True

    correct = Adaptation()
    correct.learn_votes("steer", 4)
    flight = _seed_shell(correct, SimConnectSource.__new__(SimConnectSource))
    flight._seed_control_learning()
    assert flight._pedal_flip is False


def test_manual_steering_flip_survives_new_leg_on_simconnect(isolated_store):
    first_leg = for_aircraft("Cessna 172 Skyhawk", "C172")
    first_leg.set("steer.flip", 1.0)
    first_leg.learn_votes("steer", 3)
    adaptation.save(force=True)
    adaptation.reset()
    new_leg = for_aircraft("Cessna 172 Skyhawk", "C172")
    flight = _seed_shell(new_leg, SimConnectSource.__new__(SimConnectSource))
    flight._seed_control_learning()
    assert flight._pedal_flip is True
    assert new_leg.value("steer.flip") == pytest.approx(1.0)


# -- 10. corrupt and oversized adaptation stores ----------------------------

def test_oversized_store_is_ignored_bounded(caplog, isolated_store):
    isolated_store.write_text("x" * (adaptation.MAX_STORE_BYTES + 1),
                              encoding="utf-8")
    adaptation.reset()
    with caplog.at_level("WARNING"):
        store = adaptation._load_store()
    assert store == {}
    model = for_aircraft("Oversized Plane", "OVR")
    assert model.enabled
    assert model.trim("taxi") == 0.0
    assert any("exceeds" in record.message for record in caplog.records)


def test_deeply_nested_corrupt_store_is_ignored(caplog, isolated_store):
    isolated_store.write_text("[" * 5000 + "]" * 5000, encoding="utf-8")
    adaptation.reset()
    with caplog.at_level("WARNING"):
        store = adaptation._load_store()
    assert store == {}
    model = for_aircraft("Nested Plane", "NST")
    assert model.enabled
    assert any("unreadable" in record.message for record in caplog.records)


def test_store_limits_loaded_models_and_section_entries(monkeypatch,
                                                        isolated_store):
    monkeypatch.setattr(adaptation, "MAX_MODELS", 3)
    models = {
        f"plane {i}": {
            "schema": STORE_SCHEMA,
            "trims": {"taxi": 0.1},
        }
        for i in range(10)
    }
    models["plane 0"]["trims"].update(
        {f"k{i}": 0.1 for i in range(adaptation.MAX_SECTION_ENTRIES + 20)}
    )
    isolated_store.write_text(json.dumps(models), encoding="utf-8")
    adaptation.reset()
    store = adaptation._load_store()
    assert len(store) == 3
    trimmed = for_aircraft("Plane 0", "")
    assert len(trimmed.trims) <= adaptation.MAX_SECTION_ENTRIES


def test_corrupt_store_fails_closed_and_save_repairs_it(isolated_store):
    isolated_store.write_text("{truncated", encoding="utf-8")
    adaptation.reset()
    model = for_aircraft("Repair Plane", "RPR")
    assert model.enabled
    assert model.trim("taxi") == 0.0
    model.learn_trim("taxi", 0.35)
    adaptation.save(force=True)
    saved = json.loads(isolated_store.read_text(encoding="utf-8"))
    assert saved["repair plane"]["trims"]["taxi"] == pytest.approx(0.35)


def test_unserialisable_future_entry_does_not_block_saves(isolated_store):
    isolated_store.write_text(json.dumps({
        "future plane": {"schema": STORE_SCHEMA + 1,
                         "values": {"x": math.nan}},
        "c172": {"schema": STORE_SCHEMA, "trims": {"taxi": 0.2}},
    }), encoding="utf-8")
    adaptation.reset()
    current = for_aircraft("", "C172")
    assert current.trim("taxi") == pytest.approx(0.2)
    current.learn_trim("taxi", 0.25)
    adaptation.save(force=True)
    saved = json.loads(isolated_store.read_text(encoding="utf-8"))
    assert saved["c172"]["trims"]["taxi"] == pytest.approx(0.205)
    assert "future plane" not in saved
