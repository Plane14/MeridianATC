"""Regressions for weather/sim/integration/navdata realism fixes."""

from __future__ import annotations

import contextlib
import math
import sqlite3
import threading
import time
import urllib.error
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from meridianatc.atc.phraseology import Weather
from meridianatc.audio.stt import Transcript
from meridianatc.engine.sim_link import SimLinkMixin
from meridianatc.engine.transmission import TransmissionMixin
from meridianatc.engine.weather_service import WeatherServiceMixin
from meridianatc.integrations import deepgram as deepgram_mod
from meridianatc.integrations import facilities
from meridianatc.integrations.deepgram import DeepgramRecognizer
from meridianatc.integrations.network import OnlineNetwork
from meridianatc.sim.source import (
    ManualSource,
    SimConnectSource,
)
from meridianatc.sim.state import AircraftState
from meridianatc.weather.metar import (
    WeatherSample,
    merge_weather,
    parse_metar,
    weather_from_sim,
)


# --------------------------------------------------------------------------
# 1. simulator weather is only used when the simulator really published it
# --------------------------------------------------------------------------

def test_weather_from_sim_rejects_manual_replay_and_unpublished_state():
    manual = ManualSource(AircraftState(
        latitude=42.36, longitude=-71.0, on_ground=True))
    assert weather_from_sim(manual.read()) is None

    replay = AircraftState(connected=True, source="replay")
    assert weather_from_sim(replay) is None

    # Before the simulator's weather datarefs arrive, the fields still hold
    # AircraftState's synthetic defaults and are named unavailable.
    before = AircraftState(
        connected=True, source="xplane", unavailable=(
            "sea_level_pressure_hpa", "ambient_temperature_c",
            "ambient_visibility_m", "ambient_wind_direction",
            "ambient_wind_velocity"))
    assert weather_from_sim(before) is None

    disconnected = AircraftState(connected=False, source="simconnect")
    assert weather_from_sim(disconnected) is None

    published = AircraftState(
        connected=True, source="xplane", unavailable=(),
        sea_level_pressure_hpa=1008.0, ambient_temperature_c=4.0,
        ambient_visibility_m=8000.0, ambient_wind_direction=270.0,
        ambient_wind_velocity=12.0, ambient_humidity_pct=80.0)
    wx = weather_from_sim(published)
    assert wx is not None
    assert wx.qnh_hpa == pytest.approx(1008.0)
    assert wx.temperature_c == pytest.approx(4.0)
    assert wx.visibility_sm == pytest.approx(8000.0 / 1609.34)
    assert wx.wind_dir == pytest.approx(270.0)
    assert wx.wind_kt == pytest.approx(12.0)


class _WeatherService(WeatherServiceMixin):
    pass


def _weather_service(state, real_metar):
    service = _WeatherService()
    service._weather_lock = threading.Lock()
    service._weather_cache = {}
    service._weather_checked = {}
    service.config = SimpleNamespace(
        weather=SimpleNamespace(station_override="", prefer_sim=True))
    airport = SimpleNamespace(
        ident="KBOS", icao="KBOS", lat=42.36, lon=-71.0, elev_ft=20.0)
    service.navdb = SimpleNamespace(
        airport=lambda ident: airport if ident.upper() == "KBOS" else None,
        nearest_airports=lambda *args, **kwargs: [])
    wx = parse_metar(real_metar)
    sample = WeatherSample(wx, "metar", "KBOS",
                           observed_utc=wx.observed_utc)
    service.weather_provider = SimpleNamespace(
        metar=lambda station, wait=False: sample,
        nearest_metar=lambda *args, **kwargs: sample)
    service.state = state
    return service


def test_manual_no_sim_session_prefers_real_metar_near_the_field():
    metar = "KBOS 121851Z 18005KT 10SM OVC006 12/08 A2992"
    manual = ManualSource(AircraftState(
        latitude=42.36, longitude=-71.0, on_ground=True))
    service = _weather_service(manual.read(), metar)
    wx = service.weather_for("KBOS")
    assert wx.source.startswith("metar KBOS")
    assert wx.temperature_c == pytest.approx(12.0)
    assert wx.wind_kt == pytest.approx(5.0)
    assert wx.clouds == [("OVC", 600)]
    assert wx.observed_utc == "121851Z"


# --------------------------------------------------------------------------
# 2. merged simulator weather keeps observed obscuration
# --------------------------------------------------------------------------

def test_merge_weather_keeps_ifr_ceiling_present_weather_and_cb():
    sim = Weather(wind_dir=180.0, wind_kt=5.0, visibility_sm=10.0,
                  clouds=[], present="", cb=False)

    ifr = parse_metar("KJFK 121851Z 18005KT 10SM BKN006 12/08 A2992")
    real = WeatherSample(ifr, "metar", "KJFK", observed_utc=ifr.observed_utc)
    merged = merge_weather(sim, real)
    assert merged.weather.clouds == [("BKN", 600)]
    assert merged.weather.present == ""
    assert merged.weather.cb is False
    assert merged.weather.visibility_sm == pytest.approx(10.0)

    storm = parse_metar(
        "KJFK 121851Z 18005KT 10SM TSRA SCT020CB 22/18 A2992")
    real_storm = WeatherSample(storm, "metar", "KJFK",
                               observed_utc=storm.observed_utc)
    merged_storm = merge_weather(sim, real_storm)
    assert merged_storm.weather.clouds == [("SCT", 2000)]
    assert merged_storm.weather.present == "TSRA"
    assert merged_storm.weather.cb is True


# --------------------------------------------------------------------------
# 3. METAR observation time survives a simulator merge / weather_for
# --------------------------------------------------------------------------

def test_merge_and_weather_service_preserve_metar_observed_utc():
    metar = "KBOS 121851Z 18005KT 10SM OVC020 12/08 A2992"
    real = parse_metar(metar)
    sim = Weather(wind_dir=200.0, wind_kt=8.0, visibility_sm=10.0)
    merged = merge_weather(sim, WeatherSample(
        real, "metar", "KBOS", observed_utc=real.observed_utc))
    assert merged.weather.observed_utc == "121851Z"
    assert merged.observed_utc == "121851Z"

    # weather_for with a published simulator observation near the field
    # merges the sim ambient values but still carries the METAR's time.
    state = AircraftState(
        connected=True, source="xplane", unavailable=(),
        latitude=42.36, longitude=-71.0, on_ground=True,
        sea_level_pressure_hpa=1005.0, ambient_temperature_c=8.0,
        ambient_visibility_m=16000.0, ambient_wind_direction=200.0,
        ambient_wind_velocity=10.0, ambient_humidity_pct=60.0)
    service = _weather_service(state, metar)
    wx = service.weather_for("KBOS")
    assert wx.observed_utc == "121851Z"
    assert wx.clouds == [("OVC", 2000)]
    assert wx.wind_kt == pytest.approx(10.0)


# --------------------------------------------------------------------------
# 4. MSFS unavailable parity and dead track fallback
# --------------------------------------------------------------------------

def _msfs_source(values):
    source = SimConnectSource()
    source._connected = True
    source._sim = SimpleNamespace(paused=False, running=True)
    source._requests = SimpleNamespace(get=lambda name: None)
    source._fast = ()
    source._slow = ()
    source._slow_all = ()
    source._engines_polled = 4
    source._full_sweep = False
    source._batch_names = ()
    source._batch_set = frozenset()
    source._batch_raw = {}
    source._values = dict(values)
    return source


def test_msfs_unavailable_weather_track_and_optional_engine_slots():
    before = _msfs_source({"heading_true": 90.0})
    state = before.read()
    for field in ("sea_level_pressure_hpa", "ambient_temperature_c",
                  "ambient_visibility_m", "ambient_wind_direction",
                  "ambient_wind_velocity", "track_true"):
        assert field in state.unavailable
    assert weather_from_sim(state) is None
    # GPS_GROUND_TRUE_TRACK never answered: fall back to heading, and keep
    # track_true unavailable so final geometry knows it is not a real 0.
    assert state.track_true == pytest.approx(90.0)
    from meridianatc.atc.final import course_over_ground
    assert course_over_ground(state) == pytest.approx(90.0)

    after = _msfs_source({
        "sea_level_pressure_hpa": 1008.0, "ambient_temperature_c": 6.0,
        "ambient_visibility_m": 9000.0, "ambient_wind_direction": 250.0,
        "ambient_wind_velocity": 14.0, "ambient_humidity_pct": 75.0,
        "heading_true": 90.0, "track_true": 92.0,
    })
    published = after.read()
    for field in ("sea_level_pressure_hpa", "ambient_temperature_c",
                  "ambient_visibility_m", "ambient_wind_direction",
                  "ambient_wind_velocity", "track_true"):
        assert field not in published.unavailable
    assert published.track_true == pytest.approx(92.0)
    assert weather_from_sim(published) is not None

    engines = _msfs_source({
        "engine_count": 2, "eng2_fuel_pump_on": True,
        "eng3_fuel_pump_on": True, "eng3_combustion": True,
        "eng2_throttle_pct": 0.2,
    })
    engine_state = engines.read()
    assert "eng3_fuel_pump_on" in engine_state.unavailable
    assert "eng3_combustion" in engine_state.unavailable
    assert "eng2_fuel_pump_on" not in engine_state.unavailable
    assert engine_state.eng2_fuel_pump_on is True
    assert engine_state.eng3_fuel_pump_on is None
    assert engine_state.eng3_combustion is None


# --------------------------------------------------------------------------
# 5. MSFS batch-cached slow tier and toggle write idempotence
# --------------------------------------------------------------------------

def test_msfs_read_applies_all_batch_cached_slow_values_without_io():
    source = SimConnectSource()
    source._connected = True
    source._sim = SimpleNamespace(paused=False, running=True)
    calls = []
    source._requests = SimpleNamespace(
        get=lambda name: calls.append(name) or 0.0)
    source._fast = ()
    chosen = {
        "CABIN_SEATBELTS_ALERT_SWITCH": 1.0,
        "LIGHT_BEACON": 1.0,
        "LIGHT_LANDING": 1.0,
        "LIGHT_TAXI": 1.0,
        "LIGHT_NAV": 1.0,
        "LIGHT_STROBE": 1.0,
        "FUEL_TANK_SELECTOR:1": 3.0,
        "GENERAL_ENG_FUEL_PUMP_SWITCH:1": 1.0,
        "GENERAL_ENG_GENERATOR_SWITCH:1": 1.0,
        "TURB_ENG_IGNITION_SWITCH:1": 1.0,
        "AMBIENT_TEMPERATURE": 10.0,
    }
    source._slow = tuple(
        (name, attr, kind) for name, attr, kind, tier in source.REQUESTS
        if tier != "fast" and name in chosen)
    source._slow_all = source._slow
    source._engines_polled = 4
    source._full_sweep = False
    source._batch_names = ()
    source._batch_set = frozenset(chosen)
    source._batch_raw = dict(chosen)
    source._batch_retry_at = 0.0
    source._values = {"engine_count": 4}
    source._missing = set()
    source._silent = {}
    source._empty_reads = 0
    source._text_refreshed_at = {}

    state = source.read()
    assert calls == []
    assert state.seatbelt_sign is True
    assert state.beacon_light is True
    assert state.landing_light is True
    assert state.taxi_light is True
    assert state.nav_light is True
    assert state.strobe_light is True
    assert state.fuel_selector == 3
    assert state.fuel_pump_on is True
    assert state.generator_on is True
    assert state.ignition_on is True
    assert state.ambient_temperature_c == pytest.approx(10.0)


def test_msfs_toggle_write_before_refresh_is_guarded():
    source = SimConnectSource.__new__(SimConnectSource)
    source._connected = True
    source._unwritable = set()
    source._model = ""
    source._sim = object()
    source._requests = None
    source._values = {}
    source._state = AircraftState(
        connected=True, source="simconnect", fuel_pump_on=False,
        generator_on=False, ignition_on=False, seatbelt_sign=False)
    sent = []
    source._send = lambda event, data=0: sent.append(event) or True

    assert source.set_variable("GENERAL ENG FUEL PUMP SWITCH:1", 1.0)
    assert source.set_variable("GENERAL ENG FUEL PUMP SWITCH:1", 1.0)
    assert source.set_variable("GENERAL ENG FUEL PUMP SWITCH:1", 1.0)
    assert sent == [b"TOGGLE_ELECT_FUEL_PUMP1"]

    # A different switch still toggles once, and an already-on switch is a
    # no-op.
    assert source.set_variable("GENERAL ENG GENERATOR SWITCH:1", 1.0)
    assert source.set_variable("GENERAL ENG GENERATOR SWITCH:1", 1.0)
    assert source._state.fuel_pump_on is False  # state not refreshed yet
    assert sent == [b"TOGGLE_ELECT_FUEL_PUMP1", b"TOGGLE_ALTERNATOR1"]


# --------------------------------------------------------------------------
# 6. MSFS batch-stall fallback is bounded and keeps last good values
# --------------------------------------------------------------------------

def test_msfs_batch_backoff_bounds_blocking_fallback_per_read():
    source = SimConnectSource()
    source._connected = True
    source._sim = SimpleNamespace(paused=False, running=True)
    fast = tuple((n, a, k) for n, a, k, tier in source.REQUESTS
                 if tier == "fast")
    source._fast = fast
    source._slow = ()
    source._slow_all = ()
    source._engines_polled = 4
    source._full_sweep = False
    source._batch_names = ()
    source._batch_set = frozenset(n for n, _a, _k in fast)
    source._batch_raw = {}
    source._batch_retry_at = time.monotonic() + 10.0
    source._values = {"engine_count": 4}
    calls = []

    def blocking_get(name):
        calls.append(name)
        time.sleep(0.01)
        return 0.0

    source._requests = SimpleNamespace(get=blocking_get)
    source.read()
    assert 1 <= len(calls) <= source.BATCH_FALLBACK_PER_READ

    # With last good batch values present, backoff uses them without any
    # blocking per-variable request at all.
    source._fast = (("PLANE_LATITUDE", "latitude", "raw"),)
    source._batch_set = frozenset({"PLANE_LATITUDE"})
    source._batch_raw = {"PLANE_LATITUDE": 41.3}
    source._batch_retry_at = time.monotonic() + 10.0
    calls.clear()
    state = source.read()
    assert state.latitude == pytest.approx(41.3)
    assert calls == []

    # Entering backoff from a run of expired batch replies keeps the last
    # good reply instead of erasing it.
    source._batch_names = ("PLANE_LATITUDE",)
    source._batch_raw = {"PLANE_LATITUDE": 41.3}
    source._batch_retry_at = 0.0
    source._batch_fails = 0
    source._fast = ()
    source._values = {"latitude": 41.3}

    def fail_batch():
        source._batch_fails = source.BATCH_FAILURES
        return False

    source._batch_read = fail_batch
    source.read()
    assert source._batch_retry_at > time.monotonic()
    assert source._batch_raw["PLANE_LATITUDE"] == pytest.approx(41.3)


# --------------------------------------------------------------------------
# 7. model swap resets poisoned per-model write/event caches
# --------------------------------------------------------------------------

def test_msfs_model_swap_clears_alias_refusal_and_writer_caches():
    source = SimConnectSource()
    source._connected = True
    source._sim = SimpleNamespace(
        paused=False, running=True,
        new_def_id=lambda: SimpleNamespace(value=7),
        new_request_id=lambda: SimpleNamespace(value=8))
    source._requests = SimpleNamespace(
        list=[SimpleNamespace(list={})], get=lambda name: None)
    source._model = "dcd_concorde"
    source._unwritable = {
        "CABIN SEATBELTS ALERT SWITCH", "L:XMLVAR_SeatBelts"}
    source._writers = {"L:XMLVAR_SeatBelts": object()}
    source._events = {b"OLD": object()}
    source._dead_events = {b"OLD"}
    source._event_send_names = {1: b"OLD"}
    source._write_send_names = {2: "L:XMLVAR_SeatBelts"}
    source._freq_event_style = {(1, False): "hz"}
    source._switch_writes = {"CABIN SEATBELTS ALERT SWITCH": (True, 1.0)}
    source._missing = {"TITLE"}
    source._silent = {"X": 4}
    source._fast = ()
    source._slow = ()
    source._slow_all = ()
    source._engines_polled = 4
    source._full_sweep = False
    source._batch_names = ()
    source._batch_set = frozenset()
    source._batch_raw = {"PLANE_LATITUDE": 1.0}
    source._batch_at = 123.0
    source._batch_hook = None
    source._batch_fails = 0
    source._batch_retry_at = 0.0
    source._values = {"title": "Cessna Skyhawk", "seatbelt_sign": False}
    source._state = AircraftState()

    source.read()
    assert source._model == ""
    assert source._unwritable == set()
    assert source._writers == {}
    assert source._events == {}
    assert source._dead_events == set()
    assert source._event_send_names == {}
    assert source._write_send_names == {}
    assert source._freq_event_style == {}
    assert source._switch_writes == {}
    assert source._batch_raw == {}

    # The stock seatbelt switch is not refused by the old alias cache.
    source._state = AircraftState(
        connected=True, source="simconnect", seatbelt_sign=False)
    source._requests = None
    sent = []
    source._send = lambda event, data=0: sent.append(event) or True
    assert source.set_variable("CABIN SEATBELTS ALERT SWITCH", 1.0) is True
    assert sent == [b"CABIN_SEATBELTS_ALERT_SWITCH_TOGGLE"]


# --------------------------------------------------------------------------
# 8. normal no-sim open_source result emits the waiting notice once
# --------------------------------------------------------------------------

class _SimLink(SimLinkMixin):
    pass


def test_watcher_emits_simulator_not_detected_for_manual_source(monkeypatch):
    from meridianatc.config import Config

    engine = _SimLink()
    engine.config = Config()
    engine._sim_lock = threading.RLock()
    engine._sim_wanted = True
    engine._sim_source = None
    engine._sim_attempt = None
    engine._sim_waiting_said = False
    engine._next_sim_try = 0.0
    engine.state = AircraftState(source="manual", connected=True)
    engine.source = ManualSource(engine.state)
    engine.begin_session = Mock()
    engine.emit = Mock()

    monkeypatch.setattr("meridianatc.engine.sim_link.open_source",
                        lambda **kwargs: ManualSource())
    engine._watch_simulator()
    attempt = engine._sim_attempt
    assert attempt is not None
    attempt.result(timeout=2.0)
    engine._watch_simulator()
    waiting = [call for call in engine.emit.call_args_list
               if call.kwargs.get("key") == "log.sim_waiting"]
    assert len(waiting) == 1
    assert engine._sim_waiting_said is True
    assert engine._next_sim_try > 0
    assert engine._sim_attempt is None
    engine.begin_session.assert_not_called()

    # Later unanswered attempts do not repeat the notice.
    engine._next_sim_try = 0.0
    engine._watch_simulator()
    attempt = engine._sim_attempt
    attempt.result(timeout=2.0)
    engine._watch_simulator()
    assert len([call for call in engine.emit.call_args_list
                if call.kwargs.get("key") == "log.sim_waiting"]) == 1


# --------------------------------------------------------------------------
# 9. OnlineNetwork backs off after a failed initial fetch
# --------------------------------------------------------------------------

def test_online_network_poll_failure_backs_off_and_bounds_attempts():
    calls = []

    def failing_opener(request, timeout=0.0):
        calls.append(request.full_url)
        raise urllib.error.URLError("offline")

    network = OnlineNetwork(provider="vatsim", refresh_s=30.0,
                            opener=failing_opener)

    def settle(expected_calls):
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            if not network._busy and len(calls) >= expected_calls:
                return
            time.sleep(0.005)
        raise AssertionError(f"fetch did not settle ({len(calls)} calls)")

    network.poll()
    settle(1)
    assert len(calls) == 1
    assert network._failures == 1
    # Repeated situation ticks during the initial failure backoff must not
    # launch a thread (and another timeout) every tick.
    for _ in range(25):
        network.poll()
    time.sleep(0.02)
    assert len(calls) == 1

    # One backoff interval later a second attempt is allowed; the next
    # failure doubles the window.
    network._started = time.monotonic() - (network._retry_interval() + 1.0)
    network.poll()
    settle(2)
    assert len(calls) == 2
    assert network._failures == 2
    second_interval = network._retry_interval()
    assert second_interval > 30.0
    for _ in range(10):
        network.poll()
    time.sleep(0.02)
    assert len(calls) == 2


# --------------------------------------------------------------------------
# 10. partial facility frequency answers never replace published data
# --------------------------------------------------------------------------

def test_facilities_discards_incomplete_partial_frequency_answer():
    sim = facilities.SimFacilities()
    sim._dll = object()
    sim._handle = object()
    sim._failed = False
    one = facilities.Frequency(
        position="TWR", mhz=118.0, name="Test Tower", kind=6)
    sim._ask = lambda icao: ([one], False)
    assert sim.frequencies("KBOS") == []
    assert "KBOS" not in sim._cache
    assert sim._retry_at["KBOS"] > time.monotonic()

    # A complete answer still caches and returns the whole list.
    sim._retry_at.clear()
    sim._ask = lambda icao: ([one], True)
    assert sim.frequencies("KBOS") == [one]
    assert sim._cache["KBOS"] == [one]


# --------------------------------------------------------------------------
# 11. talk-copilot speaker tag never leaks into the next ordinary PTT
# --------------------------------------------------------------------------

class _FakeMic:
    def __init__(self, quiet=False, fail=False, record=True):
        self.quiet = quiet
        self.fail = fail
        self.should_record = record
        self._recording = False
        self.rate = 16000
        self.on_chunk = None

    @property
    def recording(self):
        return self._recording

    def start(self):
        if self.fail:
            raise OSError("no microphone")
        if self.should_record:
            self._recording = True

    def stop(self):
        self._recording = False
        return SimpleNamespace(
            too_quiet=self.quiet, audio=np.zeros(1600, dtype=np.float32),
            sample_rate=16000, seconds=0.5, duration_s=0.5, peak=0.2)


class _Transmission(TransmissionMixin):
    def _track_text_activity(self):
        return contextlib.nullcontext()

    def _submit_io(self, fn, *args, **kwargs):
        self.submitted.append((fn, args, kwargs))


def _transmission_engine(mic):
    engine = _Transmission()
    engine._text_lock = threading.RLock()
    engine._radio_talk = 1
    engine._talk_speaker = ""
    engine._last_error = ""
    engine._busy = threading.Lock()
    engine.microphone = mic
    engine.player = SimpleNamespace(busy=False)
    engine.recognizer = SimpleNamespace(
        start_stream=lambda rate: None, abort_stream=lambda: None)
    engine.config = SimpleNamespace(
        audio=SimpleNamespace(max_transmission_s=30.0))
    engine.session = None
    engine.station = None
    engine.state = AircraftState()
    engine.navdb = None
    engine.emit = Mock()
    engine.submitted = []
    return engine


def test_talk_copilot_quiet_transmission_does_not_leak_speaker():
    engine = _transmission_engine(_FakeMic(quiet=True))
    engine._plugin_command({"cmd": "talk_copilot", "down": True})
    assert engine._talk_speaker == "first_officer"
    engine._plugin_command({"cmd": "talk_copilot", "down": False})
    assert engine._talk_speaker == ""
    assert engine.submitted == []

    # The next ordinary PTT is the pilot, not the first officer.
    engine.microphone.quiet = False
    engine._plugin_command({"cmd": "mic_push_to_talk", "down": True})
    assert engine._talk_speaker == ""
    engine._plugin_command({"cmd": "mic_push_to_talk", "down": False})
    assert len(engine.submitted) == 1
    _fn, args, _kwargs = engine.submitted[0]
    assert args[1] == ""
    assert engine._talk_speaker == ""


def test_talk_copilot_failed_or_unrecorded_microphone_clears_speaker():
    failed = _transmission_engine(_FakeMic(fail=True))
    failed._plugin_command({"cmd": "talk_copilot", "down": True})
    assert failed._talk_speaker == ""
    assert failed.microphone.recording is False

    silent = _transmission_engine(_FakeMic(record=False))
    silent._plugin_command({"cmd": "talk_copilot", "down": True})
    assert silent._talk_speaker == ""
    assert silent.microphone.recording is False


# --------------------------------------------------------------------------
# 12. Deepgram empty-final stream falls through to REST; REST JSON validated
# --------------------------------------------------------------------------

class _FakeStreamSession:
    def __init__(self, finals=(), error=None):
        self.finals = list(finals)
        self.error = error
        self.confidence = 0.9
        self.detected = ""
        self.aborted = False

    def finish(self, timeout_s):
        return True

    def abort(self):
        self.aborted = True


def test_deepgram_empty_final_stream_falls_back_to_rest():
    rec = DeepgramRecognizer("test-key")
    session = _FakeStreamSession(finals=[])
    rec._take_stream = lambda: session
    rest = []
    rec._transcribe_cloud = (
        lambda *a, **k: rest.append(1) or Transcript(text="rest answer"))
    out = rec.transcribe(np.zeros(16000, dtype=np.float32), 16000)
    assert out.text == "rest answer"
    assert rest == [1]
    assert session.aborted

    session2 = _FakeStreamSession(finals=["good call"])
    rec._take_stream = lambda: session2
    rec._transcribe_cloud = lambda *a, **k: pytest.fail("REST should not run")
    out2 = rec.transcribe(np.zeros(16000, dtype=np.float32), 16000)
    assert out2.text == "good call"


@pytest.mark.parametrize("payload_raises,payload", [
    (False, ["not", "an", "object"]),
    (True, AttributeError("malformed json access")),
    (True, ValueError("bad json")),
])
def test_deepgram_malformed_rest_json_falls_back(monkeypatch, payload_raises,
                                                 payload):
    monkeypatch.setattr(deepgram_mod, "_wav_bytes",
                        lambda samples, sample_rate: b"wav")

    class Response:
        status_code = 200
        content = b""

        def json(self):
            if payload_raises:
                raise payload
            return payload

    fallback = SimpleNamespace(
        transcribe=lambda *a, **k: Transcript(text="offline fallback"),
        allow_download=True)
    rec = DeepgramRecognizer("test-key", fallback=fallback)
    rec._session = SimpleNamespace(post=lambda *a, **k: Response())
    out = rec.transcribe(np.zeros(16000, dtype=np.float32), 16000)
    assert out.text == "offline fallback"


# --------------------------------------------------------------------------
# 14. nav database runways keep displaced threshold distances
# --------------------------------------------------------------------------

def test_db_runways_loads_displaced_threshold_distances(tmp_path):
    from meridianatc.navdata.db import NavDB

    path = tmp_path / "nav.sqlite"
    conn = sqlite3.connect(path)
    conn.execute("""
        CREATE TABLE runways (
            ident TEXT, le_ident TEXT, he_ident TEXT,
            length_ft REAL, width_ft REAL, surface TEXT,
            lighted INTEGER, closed INTEGER,
            le_lat REAL, le_lon REAL, le_elev REAL, le_heading REAL,
            le_displaced REAL,
            he_lat REAL, he_lon REAL, he_elev REAL, he_heading REAL,
            he_displaced REAL
        )
    """)
    conn.execute(
        "INSERT INTO runways VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)",
        ("KBOS", "04L", "22R", 7864.0, 150.0, "ASP", 1, 0,
         42.36, -71.02, 20.0, 90.0, 1000.0,
         42.38, -71.00, 20.0, 270.0, 0.0))
    conn.commit()
    conn.close()

    db = NavDB(path)
    rows = db.db_runways("KBOS")
    assert len(rows) == 1
    runway = rows[0]
    assert runway.le_displaced_ft == pytest.approx(1000.0)
    assert runway.he_displaced_ft == pytest.approx(0.0)

    # The landing threshold itself must move inland from the pavement end.
    from meridianatc.atc.final import final_for
    final = final_for(db, "KBOS", "04L")
    assert final is not None
    assert final.displaced_nm == pytest.approx(1000.0 / 6076.11549)
    assert (final.lat, final.lon) != (runway.le_lat, runway.le_lon)
