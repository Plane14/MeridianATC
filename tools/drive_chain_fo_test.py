"""Chained First Officer flights, driven end-to-end with no simulator.

TEST-ONLY driver derived from tools/drive_full_fo.py: same real Engine
+ scripted Plant, but with chained flights enabled and one planned
second leg EBBR -> EBCI. Leg one flies ELLX -> EBBR; on the stand the
FO turns the aeroplane around and flies the chained leg itself, then
runs out of plans and shuts down.

The descent lines print dist / 3-degree path / vs so the continuous
descent is visible in the transcript.
"""
import argparse
import contextlib
import json
import logging
import math
import os
import queue
import sys
import tempfile
import threading
import time
from dataclasses import fields
from pathlib import Path

logging.basicConfig(level=logging.INFO,
                    format="LOG %(name)s: %(message)s")

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tests"))

from flight_plant import Plant  # noqa: E402

from meridianatc.atc import adaptation as _adaptation  # noqa: E402
from meridianatc.atc import approach_flight, auto_nav  # noqa: E402
from meridianatc.atc.autonomous._shared import AutonomousPhase  # noqa: E402
from meridianatc.config import Config  # noqa: E402
from meridianatc.engine import Engine  # noqa: E402
from meridianatc.navdata.build import haversine_nm  # noqa: E402
from meridianatc.navdata.db import NavDB  # noqa: E402
from meridianatc.sim.state import AircraftState  # noqa: E402

_ADAPTATION_TMP = tempfile.TemporaryDirectory(prefix="meridianatc-chain-")
_adaptation._store_path = lambda: (
    Path(_ADAPTATION_TMP.name) / "control_adaptations.json")

if os.environ.get("CHAIN_DEBUG_WRITES"):
    from meridianatc.atc.autonomous import phases_air as _phases_air
    _raw_climb_command = _phases_air.compute_climb_command
    _climb_debug_last = 0.0

    def _debug_climb_command(cfg, sample, state, **kwargs):
        cmd = _raw_climb_command(cfg, sample, state, **kwargs)
        global _climb_debug_last
        if sample.now - _climb_debug_last >= 4.0:
            _climb_debug_last = sample.now
            note(f"  [climb] ias={sample.ias_kt:.1f} vs={sample.vs_fpm:.0f} "
                 f"pitch={sample.pitch_deg:.1f} tgt={state.pitch_tgt_deg:.1f} "
                 f"elev={cmd.elevator:.3f} thr={cmd.throttle:.2f} "
                 f"trim={cmd.trim_delta:.4f} agl={sample.agl_ft:.0f}")
        return cmd

    _phases_air.compute_climb_command = _debug_climb_command

LOG = []


def note(*a):
    line = " ".join(str(x) for x in a)
    LOG.append(line)
    print(line, flush=True)


def sink(event):
    if event.kind in ("atc", "pilot", "info", "callout", "cue", "line",
                      "checklist", "notice", "error"):
        note(f"  [{event.kind}] {event.text}")


def aircraft_model_key(type_code: str, title: str, sim_source: str) -> str:
    """The model-adapter key the real bridge would have detected.

    Live X-Plane detection uses the .acf path as well as the title. The
    no-sim fixture has no acf file, so the stock Laminar packages are keyed
    from their type and the user-required add-ons from their titles.
    """
    text = str(title or "").lower()
    code = str(type_code or "").upper()
    if sim_source == "xplane":
        if "colimata" in text or "concorde_fxp" in text:
            return "colimata_concorde"
        if "devinci" in text or "2707" in text or code == "B273":
            return "devinci_b2707"
        return {
            "B738": "laminar_b738", "BE9L": "laminar_c90b",
            "C750": "laminar_citx", "SF50": "laminar_sf50",
            "MD82": "laminar_md82", "S76": "laminar_s76",
        }.get(code, "")
    try:
        from meridianatc.sim.models import msfs_model_key
        return msfs_model_key(title)
    except Exception:
        return ""




class VirtualPlayer:
    """Cadence-faithful audio playback without an audio device.

    The no-sim campaign validates who transmits, when, and for how long; it
    does not validate the host's sound card. A real player still serialises
    the frequency, so this one keeps the same queue/busy contract while
    sleeping out each transmission instead of writing samples through ALSA.
    """

    def __init__(self, device=None, volume=1.0, on_trouble=None):
        self.device = device
        self.volume = volume
        self.on_trouble = on_trouble
        self.ducked = False
        self._queue = queue.Queue(maxsize=32)
        self._thread = None
        self._stop = threading.Event()
        self._playing = threading.Event()
        self._start_lock = threading.Lock()
        self._current = ""
        self._stopping = False

    @property
    def busy(self):
        return self._queue.unfinished_tasks > 0 or self._playing.is_set()

    @property
    def now_playing(self):
        return self._current

    def start(self):
        with self._start_lock:
            if self._stopping or (self._thread is not None and self._thread.is_alive()):
                return
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            try:
                item = self._queue.get(timeout=0.2)
            except queue.Empty:
                continue
            if item is None:
                self._queue.task_done()
                break
            audio, rate, label, on_start, on_done = item
            self._current = label
            self._playing.set()
            try:
                if on_start is not None:
                    on_start()
                duration = max(0.05, float(len(audio)) / max(1.0, float(rate)))
                end = time.monotonic() + duration
                while not self._stop.is_set():
                    left = end - time.monotonic()
                    if left <= 0.0:
                        break
                    time.sleep(min(0.1, left))
                if on_done is not None and not self._stop.is_set():
                    on_done()
            except Exception:
                log.debug("virtual playback failed", exc_info=True)
            finally:
                self._playing.clear()
                self._current = ""
                self._queue.task_done()

    def play(self, audio, sample_rate, label="", on_start=None, on_done=None):
        self.start()
        try:
            self._queue.put_nowait((audio, sample_rate, label, on_start, on_done))
        except queue.Full:
            try:
                self._queue.get_nowait()
                self._queue.task_done()
            except queue.Empty:
                pass
            with contextlib.suppress(queue.Full):
                self._queue.put_nowait((audio, sample_rate, label, on_start, on_done))

    def wait_until_idle(self, timeout=60.0):
        deadline = time.monotonic() + timeout
        while self.busy and time.monotonic() < deadline:
            time.sleep(0.05)
        return not self.busy

    def clear(self):
        while True:
            try:
                item = self._queue.get_nowait()
                self._queue.task_done()
                if item is None:
                    break
            except queue.Empty:
                break

    def stop(self):
        with self._start_lock:
            self._stopping = True
            self._stop.set()
        self.clear()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.0)
        with self._start_lock:
            if thread is None or not thread.is_alive():
                self._stopping = False


class SimAdapter:
    """The transport boundary: answers _send/_send-like calls by moving
    the plant, and passes radio calls to the ManualSource so the tuned
    frequency and squawk read true on the next state refresh."""

    connected = True

    def __init__(self, plant, source):
        self.p = plant
        self._source = source
        self.writes = []
        self._model = aircraft_model_key(
            getattr(plant, "type_code", ""), getattr(plant, "title", ""),
            getattr(plant, "source_name", ""))
        self._values = {
            "alias:b738_starter1": 0.0,
            "alias:b738_starter2": 0.0,
        }
        self._custom_datarefs = {}

    @property
    def _state(self):
        return self.p.state()

    @staticmethod
    def _indexed(name):
        text = str(name).upper()
        if ":" in text:
            root, tail = text.rsplit(":", 1)
            try:
                return root.strip(), int(tail)
            except ValueError:
                pass
        return text, 1

    @staticmethod
    def _percent(value):
        v = float(value)
        return v * 100.0 if -1.0 <= v <= 1.0 else v

    def _engine_in_range(self, index: int) -> bool:
        count = len(getattr(self.p, "engines", []) or [])
        return bool(count and 1 <= int(index or 1) <= count)

    def _set_engine(self, root, index, value):
        p = self.p
        if not self._engine_in_range(index):
            return
        accessor = getattr(p, "engine_slot", None) or getattr(p, "engine", None)
        eng = accessor(index) if callable(accessor) else p.engines[index - 1]
        v = float(value)
        if "COMBUSTION" in root:
            eng["combustion"] = bool(v)
        elif "STARTER" in root:
            eng["starter"] = bool(v)
        elif "THROTTLE LEVER" in root:
            p.lever = max(0.0, min(1.0, v if v <= 1.0 else v / 100.0))
            eng["throttle"] = p.lever * 100.0
        elif "MIXTURE LEVER" in root or root.startswith("GENERAL ENG MIXTURE"):
            eng["mixture"] = max(0.0, min(100.0, self._percent(v)))
        elif "PROPELLER LEVER" in root:
            eng["prop"] = max(0.0, min(100.0, self._percent(v)))
        elif "COWL FLAP" in root:
            eng["cowl"] = max(0.0, min(100.0, self._percent(v)))
        elif "CONDITION LEVER" in root:
            # MSFS/X-Plane condition levers are enum detents (0 cutoff,
            # 1 low idle, 2 high idle), while the shared aircraft state is
            # percent of travel. Storing the enum directly leaves low idle
            # reading as one percent forever.
            pos = max(0, min(2, int(round(v))))
            eng["condition"] = pos * 50.0
        elif "IGNITION SWITCH" in root:
            eng["ignition"] = bool(v)
        elif "IGNITION KEY" in root:
            eng["magneto_pos"] = int(round(v))
            eng["ignition"] = int(round(v)) >= 3
        elif "MAGNETO" in root:
            if "LEFT" in root or "RIGHT" in root:
                pos = int(eng.get("magneto_pos", 0) or 0)
                bit = 1 if "LEFT" in root else 2
                pos = (pos | bit) if v else (pos & ~bit)
                eng["magneto_pos"] = pos
                eng["ignition"] = pos >= 3
            else:
                eng["magneto_pos"] = int(round(v))
                eng["ignition"] = int(round(v)) >= 3
        elif "BLEED AIR ENGINE" in root:
            eng["bleed_air"] = bool(v)
            key = "bleed_air_on" if index == 1 else f"eng{index}_bleed_air_on"
            p.systems[key] = bool(v)
        elif "FUEL VALVE" in root:
            eng["fuel_valve"] = bool(v)
        elif "FUEL PUMP" in root:
            eng["fuel_pump"] = bool(v)
            if index == 1:
                p.systems["fuel_pump_on"] = bool(v)
        elif "FUEL TANK SELECTOR" in root:
            eng["fuel_selector"] = int(round(v))
            if index == 1:
                p.systems["fuel_selector"] = int(round(v))
        elif "GENERATOR SWITCH" in root:
            eng["generator"] = bool(v)
            if index == 1:
                p.systems["generator_on"] = bool(v)
        elif "MASTER ALTERNATOR" in root:
            eng["alternator"] = bool(v)
            if index == 1:
                p.systems["alternator_on"] = bool(v)
        elif (("ANTI ICE POSITION" in root and "GENERAL ENG" in root)
              or "ENG ANTI ICE" in root or "ENGINE ANTI ICE" in root):
            if getattr(p, "propulsion", "piston") == "piston":
                eng["carb_heat"] = self._percent(v)
                if index == 1:
                    p.systems["carb_heat_pct"] = self._percent(v)
            else:
                eng["anti_ice"] = bool(v)
                if index == 1:
                    p.systems["engine_anti_ice_on"] = bool(v)

    def _set_system(self, root, value):
        p = self.p
        v = float(value)
        on = bool(v)
        pairs = (
            ("LIGHT BEACON", "beacon_light"), ("LIGHT NAV", "nav_light"),
            ("LIGHT STROBE", "strobe_light"), ("LIGHT TAXI", "taxi_light"),
            ("LIGHT LANDING", "landing_light"),
        )
        for token, key in pairs:
            if root.startswith(token):
                p.systems[key] = on
                return
        if "BATTERY" in root:
            p.systems["battery_master"] = on
        elif "AVIONICS" in root:
            p.systems["avionics_master"] = on
        elif "SEATBELT" in root:
            p.systems["seatbelt_sign"] = on
        elif "NO SMOKING" in root:
            p.systems["no_smoking_sign"] = on
        elif "PITOT HEAT" in root:
            p.systems["pitot_heat"] = on
        elif "TRANSPONDER STATE" in root:
            p.systems["transponder_state"] = int(round(v))
        elif "AUTO BRAKE" in root or "AUTOBRAKE" in root:
            p.systems["autobrake_pos"] = int(round(v))
        elif "YAW DAMPER" in root:
            p.systems["yaw_damper_on"] = on
        elif "ANTISKID" in root or "ANTI SKID" in root:
            p.systems["antiskid_on"] = on
        elif "KOHLSMAN" in root:
            p.systems["kohlsman_hpa"] = v / 16.0 if v > 2000.0 else v
        elif "EXIT" in root and "OPEN" in root:
            p.systems["exits_open_pct"] = self._percent(v)
        elif root.startswith("BRAKE LEFT"):
            p.brake_left = max(0.0, min(100.0, self._percent(v)))
            p.brake = max(float(getattr(p, "brake_left", 0.0) or 0.0),
                          float(getattr(p, "brake_right", 0.0) or 0.0)) / 100.0
        elif root.startswith("BRAKE RIGHT"):
            p.brake_right = max(0.0, min(100.0, self._percent(v)))
            p.brake = max(float(getattr(p, "brake_left", 0.0) or 0.0),
                          float(getattr(p, "brake_right", 0.0) or 0.0)) / 100.0
        elif "THRUST VECTOR" in root or "NACELLE" in root:
            ratio = v / 100.0 if v > 1.0 else v
            p.vector_ratio = max(0.0, min(1.0, ratio))
        elif "ROTOR CYCLIC FRICTION" in root:
            p.systems["rotor_cyclic_friction_ratio"] = max(0.0, min(1.0, v))
        elif "ROTOR GOV" in root or "ROTOR_GOV" in root:
            p.systems["rotor_governor_on"] = on
        elif "ROTOR CLUTCH" in root or "ROTOR_CLUTCH" in root:
            p.systems["rotor_clutch_active"] = on
        elif "ROTOR BRAKE" in root or "ROTOR_BRAKE" in root:
            p.systems["rotor_brake_active"] = on
        elif "BLEED AIR APU" in root or ("APU" in root and "BLEED" in root):
            p.systems["apu_bleed_on"] = on
        elif "OXYGEN SWITCH" in root:
            p.systems["oxygen_on"] = on
        elif "APU GENERATOR" in root:
            p.systems["apu_gen_on"] = on
        elif root == "APU SWITCH" or ("APU" in root and "SWITCH" in root):
            p.systems["apu_on"] = on
            if on:
                p.systems["apu_pct"] = max(float(p.systems.get("apu_pct", 0.0) or 0.0), 20.0)
        elif "PACK" in root:
            if "RIGHT" in root:
                p.systems["pack_right_on"] = on
            elif "LEFT" in root:
                p.systems["pack_left_on"] = on
            else:
                p.systems["pack_left_on"] = on
                p.systems["pack_right_on"] = on
        elif "SPOILERS HANDLE" in root or "SPEEDBRAKE" in root or "SPEED BRAKE" in root:
            p.systems["speedbrake_pct"] = max(0.0, min(100.0, self._percent(v)))
        elif "SPOILER" in root and "ARM" in root:
            p.systems["spoilers_armed"] = on
        elif "WINDSHIELD DEICE" in root or "WINDOW HEAT" in root:
            p.systems["window_heat_on"] = on
        elif "WIPER" in root:
            p.systems["wiper_pos"] = int(round(v))
        elif "ELECTRIC TRIM" in root:
            p.systems["elev_trim_control"] = on
        elif "HYDRAULIC SWITCH" in root or "HYDRAULIC PUMP" in root:
            p.systems["hydraulic_pump_on"] = on
            if on and p.systems.get("battery_master"):
                p.systems["hydraulic_pressure"] = max(
                    float(p.systems.get("hydraulic_pressure", 0.0) or 0.0), 1000.0)

    def _send(self, name, value):
        p = self.p
        n = name.decode() if isinstance(name, bytes) else str(name)
        self.writes.append((n, value))
        if os.environ.get("CHAIN_DEBUG_WRITES") and any(
                token in n for token in ("START", "MAGNETO", "IGNITION", "FUEL",
                                         "BATTERY", "AVIONICS", "THROTTLE",
                                         "CONDITION", "PROP", "LIGHT", "BRAKE",
                                         "ROTOR", "COLLECTIVE", "TRANSPONDER")):
            note(f"  [write] {n}={value}")
        v = float(value)
        if n.startswith("COWLFLAP") and n.endswith("_SET"):
            digits = "".join(ch for ch in n[len("COWLFLAP"):-len("_SET")] if ch.isdigit())
            index = int(digits or 1)
            if hasattr(p, "engine"):
                p.engine(index)["cowl"] = max(0.0, min(100.0, v / 16383.0 * 100.0))
        elif n in ("AP_MASTER_ON", "AUTOPILOT_ON"):
            p.ap = True
        elif n in ("AP_MASTER_OFF", "AUTOPILOT_OFF"):
            p.ap = False
        elif n == "AP_HDG_VAR_SET":
            p.hdg_bug = v
        elif n == "AP_HEADING_BUG_SET_EX1":
            p.hdg_bug = v * 360.0 / 16384.0
        elif n == "HEADING_BUG_SET":
            p.hdg_bug = v
        elif n == "AP_ALT_VAR_SET_ENGLISH":
            p.alt_bug = v
        elif n == "AP_VS_VAR_SET_ENGLISH":
            p.vs_bug = v
        elif n == "AP_VS_ON":
            p.vs_mode = True
        elif n == "AP_VS_OFF":
            p.vs_mode = False
        elif n in ("AXIS_ELEV_TRIM_SET", "ELEVATOR_TRIM_SET"):
            p.systems["elevator_trim_pct"] = max(-100.0, min(100.0, v / 16383.0 * 100.0))
        elif n in ("AXIS_AILERON_TRIM_SET", "AILERON_TRIM_SET"):
            p.systems["aileron_trim_pct"] = max(-100.0, min(100.0, v / 16383.0 * 100.0))
        elif n in ("AXIS_RUDDER_TRIM_SET", "RUDDER_TRIM_SET"):
            p.systems["rudder_trim_pct"] = max(-100.0, min(100.0, v / 16383.0 * 100.0))
        elif n == "AP_SPD_VAR_SET":
            p.spd_bug = v
        elif n == "AP_SPD_VAR_SET_EX1":
            p.spd_bug = v / 100.0
        elif n == "ELEVATOR_SET":
            p.elev_cmd = v / 16384.0
            if hasattr(p, "cyc_long"):
                p.cyc_long = v
        elif n == "AILERON_SET":
            p.aileron_cmd = v / 16384.0
            if hasattr(p, "cyc_lat"):
                p.cyc_lat = v
        elif n == "AXIS_RUDDER_SET":
            p.rudder_cmd = v / 16384.0
            if hasattr(p, "pedal"):
                p.pedal = v
        elif n in ("STEERING_SET", "AXIS_STEERING_SET"):
            p.steer_cmd = v / 16384.0
        elif n == "THROTTLE_SET":
            p.lever = max(0.0, v / 16383.0)
        elif n.startswith("AXIS_THROTTLE"):
            p.lever = max(0.0, (v + 16383.0) / 32766.0)
        elif n == "THROTTLE_FULL":
            p.lever = 1.0
        elif n in ("AXIS_LEFT_BRAKE_SET", "AXIS_RIGHT_BRAKE_SET"):
            # These are absolute axis positions, not brake-pressure increments.
            # Ratcheting them with max() makes the first stop permanent: later
            # full-release writes can never lower the plant's aggregate brake.
            pct = (v + 16383.0) / 32766.0 * 100.0
            if "LEFT" in n:
                p.brake_left = pct
            else:
                p.brake_right = pct
            p.brake = max(float(getattr(p, "brake_left", 0.0) or 0.0),
                          float(getattr(p, "brake_right", 0.0) or 0.0)) / 100.0
        elif n == "BRAKES":
            p.brake = 1.0
            p.brake_left = max(getattr(p, "brake_left", 0.0), 100.0)
            p.brake_right = max(getattr(p, "brake_right", 0.0), 100.0)
        elif n == "PARKING_BRAKE_SET":
            p.parking = v >= 0.5
        elif n in ("PARKING_BRAKES_ON", "PARKING_BRAKES_SET"):
            p.parking = True if n == "PARKING_BRAKES_ON" else v >= 0.5
        elif n == "PARKING_BRAKES_OFF":
            p.parking = False
        elif n == "FLAPS_SET":
            p.flaps = int(round(v / 16383.0 * 3.0))
            note(f"  [ctrl] flaps {v / 16383.0:.2f} -> detent {p.flaps}")
        elif n == "AXIS_FLAPS_SET":
            p.flaps = int(round((v + 16383.0) / 32766.0 * 3.0))
            note(f"  [ctrl] flaps {(v + 16383.0) / 32766.0:.2f} -> detent {p.flaps}")
        elif n in ("GEAR_DOWN",):
            p.gear = True
        elif n in ("GEAR_UP",):
            p.gear = False
        elif n == "GEAR_SET":
            p.gear = v >= 0.5
        elif n == "TOGGLE_PUSHBACK":
            p.pushing = True
        elif n == "THROTTLE_REVERSE_THRUST_TOGGLE":
            p.reverse = not getattr(p, "reverse", False)
        elif n == "APU_STARTER":
            p.systems["apu_on"] = True
            p.systems["apu_pct"] = max(float(p.systems.get("apu_pct", 0.0) or 0.0), 20.0)
        elif n in ("APU_OFF_SWITCH", "APU_OFF"):
            p.systems["apu_on"] = False
        elif n == "APU_BLEED_AIR_SOURCE_TOGGLE":
            p.systems["apu_bleed_on"] = not p.systems.get("apu_bleed_on", False)
        elif n == "PACK_LEFT_SET":
            p.systems["pack_left_on"] = bool(v)
        elif n == "PACK_RIGHT_SET":
            p.systems["pack_right_on"] = bool(v)
        elif n == "SPOILERS_SET":
            p.systems["speedbrake_pct"] = max(0.0, min(100.0, v / 16383.0 * 100.0))
        elif n == "SPOILERS_ARM_ON":
            p.systems["spoilers_armed"] = True
        elif n == "SPOILERS_ARM_OFF":
            p.systems["spoilers_armed"] = False
        elif n == "ENGINE_AUTO_SHUTDOWN":
            for eng in p.engines:
                eng.update(combustion=False, starter=False, n1=0.0,
                           n2=0.0, rpm=0.0)
        elif n == "ENGINE_AUTO_START":
            # Autostart is the simulator's own sequence. The fixture still
            # leaves a control trail: fuel, ignition and combustion come up
            # together, as the event contract says they do.
            for eng in p.engines:
                eng.update(combustion=True, starter=False, ignition=True,
                           fuel_valve=True, mixture=100.0,
                           n1=max(eng.get("n1", 0.0), 22.0),
                           n2=max(eng.get("n2", 0.0), 58.0),
                           rpm=max(eng.get("rpm", 0.0), 700.0),
                           magneto_pos=3)
        elif n.startswith("STARTER") and n.endswith("_SET"):
            try:
                index = int(n.removeprefix("STARTER").removesuffix("_SET") or 0)
            except ValueError:
                index = 0
            if index:
                if self._engine_in_range(index):
                    accessor = getattr(p, "engine_slot", None) or getattr(p, "engine", None)
                    accessor(index)["starter"] = bool(v)
            else:
                for eng in p.engines:
                    eng["starter"] = bool(v)
        elif n == "STARTER_SET":
            for eng in p.engines:
                eng["starter"] = bool(v)
        elif n.startswith("MAGNETO"):
            parts = n.split("_")
            try:
                index = int(parts[0].removeprefix("MAGNETO") or 1)
            except ValueError:
                index = 1
            action = parts[-1] if len(parts) > 1 else "SET"
            pos = {"OFF": 0, "LEFT": 1, "RIGHT": 2, "BOTH": 3,
                   "START": 4}.get(action, int(v) if action == "SET" else 3)
            if not self._engine_in_range(index):
                return True
            accessor = getattr(p, "engine_slot", None) or getattr(p, "engine", None)
            eng = accessor(index)
            eng["magneto_pos"] = pos
            eng["ignition"] = pos >= 3
            eng["starter"] = pos == 4
        elif n in ("MASTER_BATTERY_SET", "BATTERY1_SET"):
            p.systems["battery_master"] = bool(v)
        elif n == "AVIONICS_MASTER_SET":
            p.systems["avionics_master"] = bool(v)
        elif n.startswith(("BEACON_LIGHTS", "NAV_LIGHTS", "STROBES",
                           "TAXI_LIGHTS", "LANDING_LIGHTS")):
            key = ("beacon_light" if n.startswith("BEACON")
                   else "nav_light" if n.startswith("NAV")
                   else "strobe_light" if n.startswith("STROBES")
                   else "taxi_light" if n.startswith("TAXI")
                   else "landing_light")
            p.systems[key] = not n.endswith("_OFF")
        elif n == "KOHLSMAN_SET":
            p.systems["kohlsman_hpa"] = v / 16.0
        elif n == "CENTER_AILER_RUDDER":
            p.aileron_cmd = p.elev_cmd = p.rudder_cmd = p.steer_cmd = 0.0
        elif n in ("FLAPS_CONTINUOUS_SET",):
            p.flaps = int(round(max(0.0, min(1.0, v / 16383.0)) * 3.0))
        elif n == "AXIS_CYCLIC_LONGITUDINAL_SET":
            p.cyc_long = v
        elif n == "AXIS_CYCLIC_LATERAL_SET":
            p.cyc_lat = v
        elif n in ("ROTOR_AXIS_TAIL_ROTOR_SET", "AXIS_TAIL_ROTOR_SET"):
            p.pedal = v
        elif n.startswith("AXIS_COLLECTIVE") or n.startswith("HELICOPTER_COLLECTIVE"):
            # MSFS documents this axis as unipolar; X-Plane's translator
            # accepts the signed joystick axis. Negative payloads are
            # unambiguous, and the plant's declared source resolves the
            # positive half of the two wire contracts.
            xplane_axis = str(getattr(p, "source_name", "") or "").lower() == "xplane" or v < 0.0
            if xplane_axis:
                pct = (v + 16383.0) / 32766.0 * 100.0
            else:
                pct = v / 16384.0 * 100.0
            p.collective = max(0.0, min(100.0, pct))
            p.collective_used = True
            if hasattr(p, "coll"):
                p.coll = p.collective
        elif n in ("THRUST_VECTOR_SET", "NACELLE_TILT_SET",
                   "AXIS_THRUST_VECTOR_SET", "AXIS_THRUST_VECTOR_HORIZONTAL_SET"):
            ratio = v / 100.0 if v > 1.0 and v <= 100.0 else \
                ((v + 16383.0) / 32766.0 if v < 0.0 or v > 100.0 else v)
            p.vector_ratio = max(0.0, min(1.0, ratio))
        elif n in ("AXIS_HELICOPTER_THROTTLE_SET", "HELICOPTER_THROTTLE_SET"):
            fraction = max(0.0, min(1.0, v / 16384.0))
            p.lever = fraction
            for eng in getattr(p, "engines", []):
                eng["throttle"] = fraction * 100.0
        elif n == "HELICOPTER_THROTTLE_FULL":
            p.lever = 1.0
            for eng in getattr(p, "engines", []):
                eng["throttle"] = 100.0
        elif n == "HELICOPTER_THROTTLE_CUT":
            p.lever = 0.0
            for eng in getattr(p, "engines", []):
                eng["throttle"] = 0.0
                eng["combustion"] = False
        elif n in ("ROTOR_GOV_SWITCH_SET", "ROTOR_GOV_SWITCH_ON"):
            p.systems["rotor_governor_on"] = True if n.endswith("_ON") else bool(v)
        elif n == "ROTOR_GOV_SWITCH_OFF":
            p.systems["rotor_governor_on"] = False
        elif n in ("ROTOR_CLUTCH_SWITCH_SET",):
            p.systems["rotor_clutch_active"] = bool(v)
        elif n in ("ROTOR_BRAKE_ON",):
            p.systems["rotor_brake_active"] = True
        elif n == "ROTOR_BRAKE_OFF":
            p.systems["rotor_brake_active"] = False
        elif n in ("ROTOR_BRAKE_SET", "ROTOR_BRAKE"):
            p.systems["rotor_brake_active"] = v > 0.5
        elif n in ("CARB_HEAT_ON",):
            p.systems["carb_heat_pct"] = 100.0
        elif n in ("CARB_HEAT_OFF",):
            p.systems["carb_heat_pct"] = 0.0
        elif n == "CARB_HEAT_SET":
            p.systems["carb_heat_pct"] = max(0.0, min(100.0, v / 16383.0 * 100.0))
        return True

    def _command(self, name: str) -> bool:
        """Apply the small X-Plane command vocabulary model adapters use."""
        text = str(name)
        self.writes.append(("cmd:" + text, 1))
        for engine in (1, 2):
            if text == f"sim/starters/engage_starter_{engine}":
                if self._engine_in_range(engine):
                    self.p.engines[engine - 1]["starter"] = True
                    self._values[f"alias:b738_starter{engine}"] = -1.0
                return True
            if text == f"laminar/B738/knob/starter{engine}_up":
                if self._engine_in_range(engine):
                    self.p.engines[engine - 1]["starter"] = False
                    self._values[f"alias:b738_starter{engine}"] = 0.0
                return True
        return True

    def _dref(self, path: str, value: float) -> bool:
        text = str(path)
        self.writes.append(("dref:" + text, value))
        self._custom_datarefs[text] = float(value)
        for engine in (1, 2):
            if text == f"laminar/B738/spring_knob/starter_{engine}":
                self._values[f"alias:b738_starter{engine}"] = float(value)
                if self._engine_in_range(engine):
                    self.p.engines[engine - 1]["starter"] = float(value) == -1.0
        return True

    def value(self, key, default=None):
        """Control-status readback with X-Plane's numeric capture semantics.

        ``__getattr__`` intentionally accepts unknown calls as writes, but a
        missing ``value`` must not make every status read True: boolean True
        converts to X-Plane mode 1 (armed) and a level capture then waits
        forever for mode 2.
        """
        text = str(key)
        if text == "control:altitude_hold_status":
            if not getattr(self.p, "ap", False):
                return 0.0
            target = getattr(self.p, "alt_bug", None)
            if target is None:
                return 0.0
            err = abs(float(target) - float(getattr(self.p, "alt", 0.0) or 0.0))
            rate = abs(float(getattr(self.p, "vs", 0.0) or 0.0))
            return 2.0 if err <= 50.0 and rate <= 100.0 else 1.0
        if text == "control:heading_status":
            return 1.0 if getattr(self.p, "ap", False) else 0.0
        if text == "control:vvi_status":
            return 1.0 if getattr(self.p, "ap", False) and getattr(self.p, "vs_mode", False) else 0.0
        if text == "control:speed_status":
            return 1.0 if getattr(self.p, "ap", False) else 0.0
        if text == "control:ap_on" or text == "fd_mode":
            return 1.0 if getattr(self.p, "ap", False) else 0.0
        return default

    def set_variable(self, name, value, *a, **k):
        self.writes.append(("var:" + str(name), value))
        if os.environ.get("CHAIN_DEBUG_WRITES") and any(
                token in str(name).upper() for token in (
                    "START", "MAGNETO", "IGNITION", "FUEL", "BATTERY",
                    "AVIONICS", "THROTTLE", "CONDITION", "PROP", "LIGHT",
                    "BRAKE", "ROTOR", "COLLECTIVE", "TRANSPONDER")):
            note(f"  [write] var:{name}={value}")
        try:
            root, index = self._indexed(name)
            v = float(value)
            if str(name) == "FLAPS HANDLE INDEX":
                self.p.flaps = int(round(v))
                note(f"  [ctrl] flap handle index {self.p.flaps}")
            elif "GEAR" in root and "POSITION" in root:
                self.p.gear = v >= 0.5
            self._set_engine(root, index, v)
            self._set_system(root, v)
        except (TypeError, ValueError):
            pass
        return True

    def set_com(self, mhz, radio=1, standby=False):
        return self._source.set_com(mhz, radio=radio, standby=standby)

    def swap_com(self, radio=1):
        return self._source.swap_com(radio)

    def set_squawk(self, code):
        return self._source.set_squawk(code)

    def _command(self, name):
        # Add-on adapters probe this before falling back to stock starter
        # and ignition events. The generic __getattr__ otherwise answers
        # success for an imaginary command and the real start never happens.
        return False

    def _dref(self, path, value):
        return False

    def set_nav(self, mhz, radio=1):
        return self._source.set_nav(mhz, radio=radio)

    @property
    def connected(self):
        return True

    def set_fuel(self, gallons):
        capacity = float(getattr(self.p, "fuel_capacity_gal", 0.0) or 0.0)
        value = max(0.0, float(gallons or 0.0))
        self.p.fuel_total_gal = min(value, capacity) if capacity else value
        return True

    def pushback(self):
        self.p.pushing = True
        return True

    def load_fms_plan(self, plan):
        self.writes.append(("fms", str(plan)[:60]))
        return True

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        def _log(*a, **k):
            self.writes.append(("call:" + name, (a, k)))
            return True
        return _log


def _runway_frames(navdb, ident: str, airport):
    """Simple runway rectangles used only to avoid spawning on pavement."""
    try:
        rows = navdb.runways(ident)
    except Exception:
        rows = []
    frames = []
    for row in rows or []:
        try:
            length_m = float(row.length_ft or 0.0) * 0.3048
            width_m = float(row.width_ft or 100.0) * 0.3048
        except Exception:
            continue
        if length_m <= 0.0:
            continue
        le_lat, le_lon = getattr(row, "le_lat", None), getattr(row, "le_lon", None)
        he_lat, he_lon = getattr(row, "he_lat", None), getattr(row, "he_lon", None)
        course = None
        if le_lat is not None and le_lon is not None \
                and he_lat is not None and he_lon is not None:
            from meridianatc.navdata.build import bearing_deg
            course = bearing_deg(float(le_lat), float(le_lon),
                                 float(he_lat), float(he_lon))
            start = (float(le_lat), float(le_lon))
        else:
            course = getattr(row, "le_heading", None) \
                or getattr(row, "he_heading", None)
            if course is None:
                continue
            from meridianatc.navdata.build import project
            # Endpoint coordinates are absent for many small fields. Their
            # database row is still centred on the airport reference, so
            # synthesise the low-end threshold from the published length.
            start = project(float(getattr(airport, "lat", 0.0) or 0.0),
                            float(getattr(airport, "lon", 0.0) or 0.0),
                            (float(course) + 180.0) % 360.0,
                            length_m / 2.0 / 1852.0)
        frames.append((start[0], start[1], float(course),
                       length_m, width_m))
    return frames


def _runway_lateral_margin(lat: float, lon: float, frames,
                           edge_pad_m: float = 60.0,
                           end_pad_m: float = 100.0) -> float:
    """Metres beyond the padded edge of the most constraining runway."""
    from meridianatc.atc import auto_nav
    margin = float("inf")
    for rwy_lat, rwy_lon, course, length_m, width_m in frames:
        frame = auto_nav.align(lat, lon, rwy_lat, rwy_lon, course)
        if -end_pad_m <= frame["along_m"] <= length_m + end_pad_m:
            margin = min(margin, abs(frame["offset_m"])
                         - (width_m * 0.5 + edge_pad_m))
    return margin


def _inside_runway(lat: float, lon: float, frames,
                   edge_pad_m: float = 60.0,
                   end_pad_m: float = 100.0) -> bool:
    return _runway_lateral_margin(
        lat, lon, frames, edge_pad_m, end_pad_m) <= 0.0


def _off_pavement_start(navdb, airport, lat: float, lon: float):
    """Move a ramp-less spawn off any runway rectangle it happens to occupy.

    OurAirports' reference point is the centre of the field, which at many
    airports is literally between or on parallel runways. Starting the
    scripted aircraft there manufactures a runway incursion before the first
    taxi write. Real stand coordinates come from simulator ground data when
    available; this geometric fallback is only the no-sim ramp substitute.
    """
    frames = _runway_frames(navdb, getattr(airport, "ident", ""), airport)
    if not frames or not _inside_runway(lat, lon, frames):
        return lat, lon, False
    from meridianatc.navdata.build import project
    best = None
    for dist_m in (100.0, 150.0, 220.0, 320.0, 450.0, 650.0):
        for bearing in range(0, 360, 15):
            cand_lat, cand_lon = project(lat, lon, float(bearing),
                                         dist_m / 1852.0)
            if _inside_runway(cand_lat, cand_lon, frames):
                continue
            # Prefer lateral margin, then nearness. The bearing itself is
            # irrelevant; real apron side information is unavailable here.
            margin = _runway_lateral_margin(cand_lat, cand_lon, frames)
            score = min(120.0, margin) * 4.0 - dist_m
            if best is None or score > best[0]:
                best = (score, cand_lat, cand_lon)
        if best is not None:
            return best[1], best[2], True
    return lat, lon, False


def sync_state(source, p, engines: int = 2):
    st = p.state()
    values = {field.name: getattr(st, field.name)
              for field in fields(AircraftState)}
    # The scripted plant has no tunable radio stack or squawk-code panel.
    # Those controls live in the source itself: copying the plant's default
    # AircraftState over them every physics tick otherwise undoes every
    # COM/NAV/squawk write before the next read. The transponder mode and
    # altimeter setting are plant systems and deliberately are not in this
    # preservation list.
    current = source.read()
    for key in (
            "com1_active", "com1_standby", "com2_active", "com2_standby",
            "com1_receive", "com1_transmit", "com2_receive",
            "transponder_code", "transponder_mode",
            "nav1_freq", "adf1_freq_khz"):
        if hasattr(current, key):
            values[key] = getattr(current, key)
    values.update(engine_count=engines)
    source.update(**values)


def parse_legs(text: str) -> list[dict]:
    """origin:destination:cruise-ft[:ifr|vfr], comma-separated."""
    legs = []
    for raw in (text or "").split(","):
        parts = [piece.strip() for piece in raw.split(":") if piece.strip()]
        if len(parts) < 2:
            raise ValueError(f"bad leg {raw!r}; want ORIGIN:DEST[:CRUISE][:ifr|vfr]")
        rules = parts[3].lower() if len(parts) > 3 else "ifr"
        legs.append({
            "origin": parts[0].upper(), "destination": parts[1].upper(),
            "cruise_altitude_ft": float(parts[2]) if len(parts) > 2 else 6000.0,
            "ifr": rules not in ("vfr", "0", "false"),
        })
    if not legs:
        raise ValueError("at least one leg is required")
    return legs


# Stall/rotation and approach figures good enough for the scripted plant;
# the ATC code still uses its own type table. Fuel is only a fixture so the
# turnaround check has enough for the leg.
TYPE_FIXTURES = {
    "C152": (42.0, 60.0, 300.0), "C172": (48.0, 65.0, 400.0),
    "PA28": (50.0, 66.0, 400.0), "SR22": (60.0, 80.0, 700.0),
    "TBM9": (75.0, 85.0, 1200.0), "PC12": (75.0, 90.0, 1500.0),
    "C25C": (90.0, 110.0, 2500.0), "C700": (100.0, 125.0, 3500.0),
    "A320": (115.0, 145.0, 6400.0), "B738": (115.0, 145.0, 6400.0),
    "B2707": (150.0, 165.0, 30000.0),
    "V22": (50.0, 70.0, 2000.0), "HAR": (90.0, 135.0, 2500.0),
}


def fixture_for(type_code: str) -> tuple[float, float, float]:
    return TYPE_FIXTURES.get((type_code or "").upper(),
                             TYPE_FIXTURES["A320"])


def powerplant_for(type_code: str) -> tuple[int, str]:
    """Engine count and broad propulsion from ICAO Doc 8643 where known."""
    from meridianatc.atc import aircraft_class as ac
    code = (type_code or "").upper()
    desc = ac.DOC_8643.get(code, "") or ""
    count = 1
    if len(desc) >= 3 and desc[1].isdigit():
        count = max(1, int(desc[1]))
    elif code in ("A320", "A321", "A332", "A333", "B738", "B748",
                  "C750", "SF50", "MD82", "F14", "F4"):
        count = 2
    elif code in ("CONC", "B273", "B2707"):
        count = 4
    kind = desc[-1:] if desc else ""
    if kind == "P":
        propulsion = "piston"
    elif kind == "T":
        propulsion = "turboprop"
    elif kind == "J":
        propulsion = "jet"
    elif code in ("ALIA", "A250", "JAS4", "MDNT", "JBY4", "AMID",
                  "ES30", "VOL", "VOLO", "JET1"):
        propulsion = "electric"
    elif code in ("ASK21", "AS21", "LS8", "DG1T", "DG10", "S12G"):
        propulsion = "glider"
    else:
        propulsion = "jet" if count >= 2 else "piston"
    return count, propulsion


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--legs", default="ELLX:EBBR:9000:ifr,EBBR:EBCI:6000:vfr",
        help="comma-separated ORIGIN:DEST[:CRUISE_FT][:ifr|vfr] legs")
    parser.add_argument("--callsign", default="BEL8KA")
    parser.add_argument("--aircraft-type", default="A320")
    parser.add_argument("--title", default="",
                        help="simulator aircraft title used for exact stock/add-on checklist matching")
    parser.add_argument("--timeout", type=float, default=3600.0)
    parser.add_argument("--label", default="")
    parser.add_argument("--start-offset-nm", type=float, default=0.0,
                        help="place the no-sim stand this far northeast of the airport reference")
    parser.add_argument("--live-traffic", action="store_true",
                        help="keep online/simulator-observed traffic enabled")
    parser.add_argument("--speed-restriction", type=float, default=0.0,
                        help="assign this speed (kt) when each approach phase "
                             "begins, reproducing an ATC speed restriction")
    parser.add_argument("--hot-start", action="store_true",
                        help="begin with engines running instead of a cold cockpit")
    parser.add_argument("--sim-source", choices=("simconnect", "xplane"),
                        default="simconnect",
                        help="which simulator control dialect the scripted source reports")
    parser.add_argument("--stall-kt", type=float, default=0.0)
    parser.add_argument("--vref-kt", type=float, default=0.0)
    parser.add_argument("--cruise-kt", type=float, default=0.0)
    parser.add_argument("--fuel-gal", type=float, default=0.0)
    parser.add_argument("--fuel-flow-pph", type=float, default=0.0)
    parser.add_argument("--engine-count", type=int, default=0)
    parser.add_argument("--propulsion", default="",
                        choices=("", "piston", "turboprop", "jet", "electric",
                                 "glider", "turboshaft"))
    parser.add_argument("--plant", choices=("auto", "fixed", "heli"), default="auto")
    parser.add_argument("--no-real-weather", action="store_true",
                        help="keep the deterministic calm-air sky instead of "
                             "injecting live METAR winds")
    return parser.parse_args()


def main():
    args = arguments()
    legs = parse_legs(args.legs)
    first = legs[0]
    type_code = args.aircraft_type.upper()
    stall_kt, vref_kt, fuel_gal = fixture_for(type_code)
    stall_kt = args.stall_kt or stall_kt
    vref_kt = args.vref_kt or vref_kt
    fuel_gal = args.fuel_gal or fuel_gal

    from meridianatc.atc.aircraft_catalog import profile_for
    catalog_profile = profile_for(type_code, "", state=None)
    config = Config.load(str(ROOT / "config.test.yaml"))
    # the scripted plant answers explicit bug writes (hdg/vs/alt/spd),
    # not managed AP modes like NAV/FLCH it cannot emulate.
    config.immersion.autonomous_ap_mode = "direct"
    config.immersion.autonomous_chained_flights = True
    config.immersion.autonomous_chain_delay_s = 30.0
    # The campaign validates aircraft operation, checklists, ATC and
    # navigation. Passenger-cabin entertainment is outside that contract and
    # Supertonic's multi-core synthesis would otherwise make every real-time
    # worker cost several cores while the aeroplane is only being serviced.
    # Keep voice radio/checklist speech on the cheap local Piper path.
    config.voice.engine = "piper"
    # No-sim weather is clear and deterministic. Fetching live METARs or
    # external convective hazards would make the scripted leg react to a sky
    # the plant has no cloud, visibility or wind model to match.
    config.weather.online = False
    config.immersion.autonomous_weather = False
    config.immersion.cabin = False
    config.immersion.briefings = False
    config.immersion.announcements = False
    config.immersion.service = False
    config.immersion.chimes = False
    config.immersion.boarding_music = False
    config.immersion.applause = False
    if not args.live_traffic:
        # A no-sim run has no simulator objects, and online ADS-B weather/
        # traffic makes a deterministic audit depend on whoever happens to
        # be overhead. The radio path under test is MeridianATC's own.
        config.traffic.from_simulator = False
        config.traffic.in_simulator = False
        config.traffic.live.enabled = False
    config.flight.callsign = args.callsign
    config.flight.aircraft_type = type_code
    config.flight.departure = first["origin"]
    config.flight.destination = first["destination"]
    config.flight.cruise_altitude_ft = first["cruise_altitude_ft"]
    config.flight.ifr = first["ifr"]
    if catalog_profile.flight_mode == "rotorcraft":
        config.flight.profile = "helicopter"
    elif catalog_profile.aircraft_class == "airliner":
        config.flight.profile = "airliner"
    else:
        config.flight.profile = "general_aviation"
    navdb = NavDB()
    if os.environ.get("CHAIN_REAL_TTS") != "1":
        # Replace the device-backed players before Engine constructs them.
        # The silence waveform above carries the same duration, but writing
        # it through dozens of ALSA streams is wasted CPU and has crashed
        # workers; the virtual player keeps the radio cadence without a
        # sound device.
        import meridianatc.engine.core as engine_core
        engine_core.RadioPlayer = VirtualPlayer
        engine_core.CabinPlayer = VirtualPlayer
    engine = Engine(config, navdb, sink)
    if os.environ.get("CHAIN_REAL_TTS") != "1":
        # The campaign validates phraseology, timing and control, not neural
        # audio rendering. Replace only the backend waveform render with
        # correctly sized silence: radio cadence and transmission duration
        # stay real-time while each worker avoids the Piper CPU cost.
        import numpy as np

        def silent_speech(text, assignment, seed=0, shaped=True):
            words = max(1, len(str(text).split()))
            duration = min(24.0, 0.55 + words / 2.35)
            rate = 8000
            return np.zeros(max(1, int(duration * rate)), dtype=np.float32), rate

        engine.synth._synthesize = silent_speech
        engine.synth._cache_size = 32
    engine.warm()
    engine.start(connect_sim=False)
    time.sleep(1.5)

    # No-sim has no simulator ground service, but the validation install's
    # apt.dat is on disk. Preload the fields in the scenario so complex
    # airports exercise the same taxi routing the live X-Plane path uses
    # instead of the runway-centroid fallback.
    ground_layouts = {}
    try:
        from meridianatc.integrations.xpground import XPlaneGround
        ground = XPlaneGround()
        for leg in legs:
            for ident in (leg["origin"], leg["destination"]):
                if ident in engine._ground_ready:
                    continue
                layout = ground.layout(ident)
                if layout is not None:
                    engine._ground_ready[ident] = layout
                    ground_layouts[ident] = layout
                    note(f"ground layout {ident}: {len(layout.stands)} stands, "
                         f"{len(layout.xy)} taxi nodes")
    except Exception as exc:
        note(f"ground layouts unavailable: {exc}")

    airport = navdb.airport(first["origin"])
    if airport is None:
        note(f"unknown departure {first['origin']}")
        return 2
    start_lat = float(getattr(airport, "lat", 0.0) or 0.0)
    start_lon = float(getattr(airport, "lon", 0.0) or 0.0)
    start_elev = float(getattr(airport, "elev_ft", 0.0) or 0.0)
    start_heading = 0.0
    start_layout = ground_layouts.get(first["origin"])
    if catalog_profile.flight_mode == "powered_lift":
        # VTOL ground taxi is not modelled: a stand spawn at a towered
        # field deadlocks the departure behind an unanswerable taxi
        # instruction, so the chain starts where a positioned VTOL
        # aircraft would -- clear of the pavement, near the field.
        start_layout = None
    if start_layout is not None and start_layout.stands:
        # The airport reference point is often grass or a runway at a large
        # field. A validation departure starts where the live simulator
        # would put it: on a stand connected to the taxi graph.
        stand = start_layout.stands[0]
        start_lat, start_lon = start_layout.to_latlon(stand.x, stand.z)
        start_heading = stand.heading
        note(f"start stand {stand.number or stand.index}: "
             f"{start_lat:.5f},{start_lon:.5f} heading {start_heading:.0f}")
    elif args.start_offset_nm:
        from meridianatc.navdata.build import project
        start_lat, start_lon = project(start_lat, start_lon, 45.0,
                                       args.start_offset_nm)
    else:
        start_lat, start_lon, moved = _off_pavement_start(
            navdb, airport, start_lat, start_lon)
        if moved:
            note(f"airport reference is runway pavement; start moved clear "
                 f"to {start_lat:.5f},{start_lon:.5f}")
    engine_count, propulsion = powerplant_for(type_code)
    engine_count = args.engine_count or engine_count
    propulsion = args.propulsion or propulsion
    catalog_mode = catalog_profile.flight_mode
    is_heli = args.plant == "heli" or (
        args.plant == "auto" and catalog_mode == "rotorcraft")
    if is_heli:
        from heli_chain_plant import HeliChainPlant
        p = HeliChainPlant(start_lat, start_lon, 0.0, start_heading, 0.0,
                           field_elev_ft=start_elev,
                           engine_count=engine_count, propulsion=propulsion,
                           source_name=args.sim_source)
        p.coll = 5.0
        p.rpm = 0.0
    else:
        p = Plant(start_lat, start_lon, start_elev, start_heading, 0.0,
                  field_elev_ft=start_elev, stall_kt=stall_kt, autothrottle=True)
        p.configure_powerplant(engine_count, propulsion)
        p.powered_lift = catalog_mode == "powered_lift"
        p.vector_ratio = 1.0 if p.powered_lift else 0.0
    p.vref = vref_kt
    p.fuel_total_gal = max(0.0, float(fuel_gal or 0.0))
    p.fuel_capacity_gal = max(0.0, float(fuel_gal or 0.0))
    p.fuel_flow_pph = max(0.0, float(args.fuel_flow_pph or 0.0))
    p.fuel_density_lb_per_gal = 6.0 if propulsion == "piston" else 6.7
    if args.cruise_kt > 0.0 and vref_kt > 0.0:
        # Calibrate the point mass against the type's documented cruise.
        # The drag side of the plant is normalised to approach speed, so a
        # jet whose cruise is three times Vref needs several times the light
        # aircraft's power merely to hold that speed. This is still a test
        # rig calibration, not a claim about installed thrust.
        ratio = float(args.cruise_kt) / max(1.0, float(vref_kt))
        p.power_scale = max(0.65, min(20.0, 0.45 * ratio * ratio))
    else:
        p.power_scale = 1.0
    real_wx = not args.no_real_weather
    wx_state = {"leg": -1, "dest_leg": -1}

    def apply_real_weather(ident: str, tag: str) -> None:
        """Put the live METAR wind on the plant for this aerodrome.

        The scripted plant has no cloud, visibility, gust or pressure
        model, so the honest scope of "real weather" here is the wind
        field the METAR reports: drift, groundspeed and headwind on
        final are real, the sky stays clear. Stations without their own
        METAR fall back to the nearest reporting one.
        """
        if not real_wx:
            return
        try:
            ap = navdb.airport(ident)
            lat = float(getattr(ap, "lat", 0.0) or 0.0)
            lon = float(getattr(ap, "lon", 0.0) or 0.0)
            import sys as _sys
            if str(ROOT / "tools") not in _sys.path:
                _sys.path.insert(0, str(ROOT / "tools"))
            import real_weather
            wx = real_weather.metar_for(ident, lat, lon)
            if wx is None:
                note(f"weather: no METAR within reach of {ident}; calm")
                return
            p.wind_from = float(wx["wind_from"])
            p.wind_kt = float(wx["wind_kt"])
            note(f"weather ({tag}): {ident} wind "
                 f"{wx['wind_from']:.0f}/{wx['wind_kt']:.0f} kt "
                 f"from {wx['station']} ({wx['dist_nm']} nm) -- "
                 f"{wx['raw'][:80]}")
        except Exception as exc:
            note(f"weather: METAR fetch for {ident} failed: {exc}")

    p.on_ground = True
    p.type_code = type_code
    apply_real_weather(first["origin"], "departure")
    if is_heli:
        try:
            from meridianatc.atc.powerplant import limits_for
            lim = limits_for(type_code)
            if lim.nr_min_pct and lim.nr_max_pct:
                # The scripted drivetrain is governed to the type's own Nr
                # green-band midpoint. A single 102% fixture is right for an
                # R22 but sits above the Cabri's published 101.9% maximum.
                p.governed_rotor_pct = (lim.nr_min_pct + lim.nr_max_pct) / 2.0
        except Exception:
            pass
    p.title = args.title
    p.pushing = False
    p.parking = True
    p.aileron_cmd = 0.0
    p.lever = 0.0
    p.source_name = args.sim_source

    if args.hot_start:
        for eng in p.engines:
            eng.update(combustion=True, ignition=True, fuel_valve=True,
                       mixture=100.0, magneto_pos=3,
                       n1=22.0 if propulsion == "jet" else 35.0,
                       n2=58.0 if propulsion == "jet" else 35.0,
                       rpm=700.0)
        p.systems.update(battery_master=True, avionics_master=True,
                         beacon_light=True, nav_light=True)
    engine.source.update(source=args.sim_source,
                         engines_running=args.hot_start,
                         engine_count=engine_count, type_code=type_code)
    sync_state(engine.source, p, engines=engine_count)
    engine.refresh_state()
    engine.begin_session()

    fo = engine.autonomous_flight
    # Bridge the campaign inventory into the FO's performance model. The
    # scripted plant publishes the momentary needle, which is idle flow on
    # the ramp; dispatch pricing must use the type's cruise figure instead
    # of the generic business-jet/airliner fallback.
    try:
        overrides = {}
        if args.cruise_kt > 0.0:
            overrides["cruise_kt"] = float(args.cruise_kt)
        if args.fuel_flow_pph > 0.0:
            overrides["cruise_fuel_pph"] = float(args.fuel_flow_pph)
        if overrides:
            fo._performance_overrides = overrides
            fo._perf = None
            fo.performance
    except Exception:
        pass
    # the live ADS-B feed put a real aircraft on the departure runway,
    # and the FO correctly held for it. for the scripted arc emulate a
    # quiet airport: nobody in the surface picture to yield to.
    fo._surface_contacts = lambda: []
    # the tower keeps its own picture: live ADS-B arrivals at ELLX hold
    # our departure for the gaps between them, and a quiet circuit is
    # what the scripted arc wants to fly.
    engine.brain.contacts = lambda: []
    adapter = SimAdapter(p, engine.source)
    fo.sim = adapter
    if os.environ.get("CHAIN_DEBUG_WRITES"):
        try:
            runner = fo.crew.checklists
            orig_fo_answer = runner.fo_answer
            orig_answer = runner._answer
            orig_advance = runner._advance

            def debug_fo_answer(value=None):
                item, run_state = runner.pending()
                note(f"  [chk] fo_answer state={run_state} item={getattr(item, 'challenge', '')}")
                return orig_fo_answer(value)

            def debug_answer(run, said, now):
                item = getattr(run, "item", None)
                note(f"  [chk] answer idx={getattr(run, 'index', '?')} "
                     f"state={getattr(run, 'state', '?')} item={getattr(item, 'challenge', '')}")
                return orig_answer(run, said, now)

            def debug_advance(run, now):
                old = getattr(run, "index", "?")
                result = orig_advance(run, now)
                note(f"  [chk] advance {old}->{getattr(run, 'index', '?')} "
                     f"done={sorted(getattr(runner, 'done', set()))}")
                return result

            runner.fo_answer = debug_fo_answer
            runner._answer = debug_answer
            runner._advance = debug_advance
        except Exception as exc:
            note(f"  [chk] debug patch failed: {exc}")

    # Engine startup may apply a persisted route before the no-sim scenario
    # is installed. The leg list is the contract here: pin both the config
    # and the live session to the first scripted leg rather than whatever
    # route the application happened to restore.
    engine.config.flight.ifr = bool(first["ifr"])
    if engine.session is not None:
        engine.session.ifr = bool(first["ifr"])
        engine.session.ifr_setting = bool(first["ifr"])
    note(f"rules first={'ifr' if first['ifr'] else 'vfr'} "
         f"config={'ifr' if engine.config.flight.ifr else 'vfr'} "
         f"session={'ifr' if getattr(engine.session, 'ifr', False) else 'vfr'}")
    ok, msg = engine.engage_autonomous()
    note("engage:", ok, msg or "(ok)")
    if not ok:
        return 2
    if os.environ.get("CHAIN_DEBUG_WRITES"):
        try:
            fo = engine.autonomous_flight
            raw_ifr_required = fo._ifr_required

            def debug_ifr_required(state):
                result = raw_ifr_required(state)
                try:
                    from meridianatc.atc import aircraft_class as ac
                    cls = getattr(fo, "_aircraft_class", "") or ac.AIRLINER
                    note("  [rules] ifr_required="
                         f"{result} cls={cls} session_ifr={fo.session.ifr} "
                         f"setting={fo.session.ifr_setting} "
                         f"vmc={fo._vmc_for_vfr(state)}")
                except Exception:
                    note(f"  [rules] ifr_required={result}")
                return result

            fo._ifr_required = debug_ifr_required
        except Exception as exc:
            note(f"  [rules] debug patch failed: {exc}")

    # Later legs are planned, not picked. After the supplied list the chain
    # runs out -- the picker is stubbed so "no destination" ends the day
    # rather than launching a random extra leg.
    chain = []
    for leg in legs[1:]:
        origin = navdb.airport(leg["origin"])
        destination = navdb.airport(leg["destination"])
        chain.append({
            "origin": leg["origin"], "destination": leg["destination"],
            "origin_name": getattr(origin, "name", leg["origin"]),
            "destination_name": getattr(destination, "name", leg["destination"]),
            "cruise_altitude_ft": leg["cruise_altitude_ft"],
            "ifr": leg["ifr"], "aircraft_type": type_code,
        })
    fo.set_chain_flights(chain)
    fo._select_next_destination = lambda: None
    note(f"scenario={args.label or 'manual'} aircraft={type_code} "
         f"legs={args.legs}")

    last_phase = None
    last_leg = 0
    t0 = time.monotonic()
    leg_started_at = t0
    leg_start_writes = 0
    emitted_leg_results: list[dict] = []
    emitted_leg_indexes: set[int] = set()
    touchdown_by_leg: dict[int, dict] = {}

    def checklist_evidence() -> dict:
        runner = getattr(getattr(fo, "crew", None), "checklists", None)
        open_items = getattr(runner, "open_items", {}) if runner is not None else {}
        if not isinstance(open_items, dict):
            open_items = {}
        return {
            "done": sorted(getattr(runner, "done", set()) or set()) if runner is not None else [],
            "open": {str(card): [str(label) for label in labels]
                     for card, labels in open_items.items() if labels},
        }

    def emit_leg_result(index: int, when: float) -> None:
        if index in emitted_leg_indexes or not (0 <= index < len(legs)):
            return
        spec = legs[index]
        evidence = checklist_evidence()
        leg_result = {
            "checklists_done": evidence["done"],
            "checklists_open": evidence["open"],
            "index": index,
            "origin": spec["origin"],
            "destination": spec["destination"],
            "status": "done",
            "seconds": round(when - leg_started_at, 3),
            "writes": len(adapter.writes) - leg_start_writes,
            "touchdown": touchdown_by_leg.get(index),
        }
        emitted_leg_indexes.add(index)
        emitted_leg_results.append(leg_result)
        note("LEG_JSON " + json.dumps(leg_result, sort_keys=True))

    timeout = args.timeout
    last_motion_at = time.monotonic()
    progress_at = time.monotonic()
    progress_signature = None
    next_status_at = time.monotonic() + 5.0
    abort_reason = ""
    try:
        while time.monotonic() - t0 < timeout:
            now_motion = time.monotonic()
            motion_dt = max(0.001, min(1.0, now_motion - last_motion_at))
            last_motion_at = now_motion
            phase = fo.state.phase
            leg = fo.state.chain_flight_index
            try:
                runner = getattr(getattr(fo, "crew", None), "checklists", None)
                run_obj = getattr(runner, "_run", None) if runner else None
                pending_item = None
                if runner:
                    try:
                        pending_item, _run_state = runner.pending()
                    except Exception:
                        pending_item = None
                heli = getattr(fo, "_heli", None)
                heli_state = getattr(heli, "state", None)
                controls = ""
                if p.ias < 2.0:
                    controls = tuple(round(float(v), 2) for v in (
                        getattr(p, "elev_cmd", 0.0), getattr(p, "aileron_cmd", 0.0),
                        getattr(p, "rudder_cmd", 0.0), getattr(p, "steer_cmd", 0.0),
                        getattr(p, "collective", 0.0) if hasattr(p, "collective") else 0.0))
                last_radio_at = float(getattr(fo.state, "last_radio_at", 0.0) or 0.0)
                radio_mark = int(last_radio_at) if math.isfinite(last_radio_at) else -1
                signature = (
                    str(phase), str(getattr(fo.state, "sub", "")), int(leg),
                    round(p.lat, 5), round(p.lon, 5),
                    round(p.alt / 20.0), round(p.ias / 2.0), round(p.vs / 100.0),
                    round(p.hdg / 10.0) if p.ias >= 2.0 else 0,
                    bool(getattr(p, "parking", False)), bool(getattr(p, "pushing", False)),
                    tuple(bool(eng.get("combustion")) for eng in getattr(p, "engines", []) or []),
                    getattr(heli_state, "stage", ""),
                    getattr(runner, "running", "") if runner else "",
                    getattr(run_obj, "index", None),
                    getattr(pending_item, "challenge", ""),
                    tuple(sorted(getattr(runner, "done", set()) or ())) if runner else (),
                    tuple(sorted((str(k), repr(v)) for k, v in (getattr(runner, "open_items", {}) or {}).items())) if runner else (),
                    controls,
                    radio_mark,
                    bool(getattr(fo.session, "cleared_takeoff", False)),
                    bool(getattr(fo.session, "cleared_landing", False)),
                )
                if signature != progress_signature:
                    progress_signature = signature
                    progress_at = now_motion
                elif now_motion - progress_at > 1200.0:
                    abort_reason = (
                        f"no meaningful no-sim progress for "
                        f"{now_motion - progress_at:.0f}s in {phase}/{fo.state.sub}")
                    note("STALL_WATCHDOG " + abort_reason)
                    break
            except Exception as exc:
                logging.debug("chain progress watchdog failed", exc_info=True)
            if args.speed_restriction > 0.0 \
                    and phase == AutonomousPhase.APPROACH \
                    and getattr(fo.session, "_nosim_speed_leg", None) != leg:
                # The restriction arrives with the approach clearance the
                # way the live controller's does: latched on the session,
                # flown by the same schedule the real one uses.
                fo.session.assigned_speed_kt = args.speed_restriction
                fo.session._nosim_speed_leg = leg
                note(f"=== speed restriction {args.speed_restriction:.0f} kt "
                     f"assigned on leg {leg}")
            if leg != last_leg:
                note(f"=== CHAIN leg index {leg} "
                     f"t={time.monotonic()-t0:.0f}s")
                if 0 <= leg < len(legs) and wx_state.get("leg") != leg:
                    wx_state["leg"] = leg
                    apply_real_weather(legs[leg]["origin"], "departure")
                now_mono = time.monotonic()
                for completed_index in range(last_leg, min(leg, len(legs))):
                    emit_leg_result(completed_index, now_mono)
                leg_started_at = now_mono
                leg_start_writes = len(adapter.writes)
                last_leg = leg
                # Per-leg plant fixtures: the tug walk and the field
                # elevation the AGL is measured against belong to the
                # aerodrome the leg is at.
                p.pushing = False
                p.push_delay = 0
                p.push_count = 0
                p.pushed_done = False
                # The no-sim ramp has no fuel truck object, but a chained
                # turnaround does include fueling where the next leg needs
                # it. Campaign leg planning is built around departing with
                # usable tanks, so the turnaround fixture replenishes them
                # while the aircraft is shut down rather than silently
                # validating multi-leg chains with no servicing model.
                if float(getattr(p, "fuel_capacity_gal", 0.0) or 0.0) > 0.0:
                    p.fuel_total_gal = float(p.fuel_capacity_gal)
            if phase != last_phase and phase == AutonomousPhase.CHAIN_NEXT:
                # Blocks-in is leg completion evidence even while the stand
                # turnaround and next-leg load are still ahead.
                emit_leg_result(int(leg), time.monotonic())
            if phase != last_phase:
                note(f"=== phase {phase} sub={fo.state.sub} "
                     f"t={time.monotonic()-t0:.0f}s pos={p.lat:.4f},{p.lon:.4f} "
                     f"alt={p.alt:.0f} ias={p.ias:.0f} hdg={p.hdg:.0f}")
                last_phase = phase
            if now_motion >= next_status_at:
                next_status_at = now_motion + 15.0
                s = fo.state
                try:
                    blk = fo._runway_blocked()
                    inb = fo._runway_inbound()
                    ncon = len(fo._surface_contacts())
                    ses = fo.session
                    try:
                        _runner = getattr(getattr(fo, "crew", None), "checklists", None)
                        _open = getattr(_runner, "open_items", {}) or {}
                        _open_txt = ",".join(
                            f"{k}:{len(v)}" for k, v in list(_open.items())[:3]
                            if v) or "-"
                        chk_state = (f" card={getattr(_runner, 'running', '') or '-'}"
                                     f" open={_open_txt}"
                                     f" defr={len(getattr(fo.state, 'checklist_deferred', []) or [])}"
                                     f" act={getattr(fo, '_checklist_active', '') or '-'}")
                    except Exception:
                        chk_state = ""
                    extra = (f"cto={ses.cleared_takeoff} rej={fo.state.rejected} "
                             f"sph={ses.phase} aligned={fo.state.aligned} "
                             f"eng={p.engines_running} "
                             f"pend={getattr(getattr(ses,'pending',None),'readback_required',None)}/"
                             f"{getattr(getattr(ses,'pending',None),'read_back',None)} "
                             f"elev={getattr(p, 'elev_cmd', 0.0):.2f} "
                             f"pitch={getattr(p.state(), 'pitch_deg', 0.0):.1f}"
                             f"{chk_state}")
                    if phase in (AutonomousPhase.DESCENT,):
                        dist = fo._distance_to_destination_nm(p.state())
                        elev = fo._field_elevation(s)
                        path = (elev + approach_flight.TCH_FT
                                + (dist or 0.0) * approach_flight.FT_PER_NM)
                        extra += (f" CDA dist={dist and f'{dist:.1f}'}"
                                  f" path={path:.0f}")
                    if phase in (AutonomousPhase.APPROACH,
                                 AutonomousPhase.LANDING):
                        aircraft_state = p.state()
                        fostate = fo.state
                        try:
                            off = fo._centreline_offset_m(aircraft_state)
                        except Exception:
                            off = "?"
                        try:
                            vapp = f"{fo._vapp(aircraft_state):.0f}"
                        except Exception:
                            vapp = "?"
                        try:
                            to_go = math.hypot(
                                (fostate.runway_lat - p.lat) * 111320.0,
                                (fostate.runway_lon - p.lon) * 111320.0
                                * math.cos(math.radians(p.lat)))
                        except Exception:
                            to_go = -1.0
                        print(
                            f"    STAB ias={p.ias:.0f} "
                            f"vapp={vapp} vs={p.vs:.0f} "
                            f"agl={(p.alt - p.elev):.0f} off={off} "
                            f"to_go={to_go:.0f} stab={fostate.stabilized} "
                            f"hdg={p.hdg % 360.0:.0f} "
                            f"rhdg={fostate.runway_heading:.0f} "
                            f"dest={getattr(getattr(ses, 'destination', None), 'ident', ses.destination)} "
                            f"arr={getattr(ses, 'arrival_runway', '?')}", flush=True)
                except Exception as e:
                    blk = inb = ncon = extra = f"?{e}"
                if phase == AutonomousPhase.LANDING and s.sub == "rollout":
                    try:
                        roll = auto_nav.align(
                            p.lat, p.lon, fo.state.runway_lat,
                            fo.state.runway_lon, fo.state.runway_heading)
                        extra = (f"{extra} roll_off={roll['offset_m']:.0f}"
                                 f" roll_along={roll['along_m']:.0f}"
                                 f" rud={getattr(p, 'rudder_cmd', 0.0):+.2f}"
                                 f" nws={getattr(p, 'steer_cmd', 0.0):+.2f}"
                                 f" flip={getattr(fo, '_pedal_flip', False)}"
                                 f" auth={getattr(fo, '_yaw_authority', 0.0):.1f}")
                    except Exception:
                        pass
                chk = ""
                try:
                    runner = fo.crew.checklists
                    item, run_state = runner.pending()
                    run_obj = getattr(runner, "_run", None)
                    chk = (f" chk={getattr(runner, 'running', '')}/"
                           f"{getattr(fo, '_checklist_active', '')}/{run_state}:"
                           f"{getattr(item, 'challenge', '') if item else '-'} "
                           f"idx={getattr(run_obj, 'index', '?')} "
                           f"obj={getattr(run_obj, 'objected', '?')}/"
                           f"{getattr(run_obj, 'disagreed', '?')} "
                           f"since={time.monotonic()-float(getattr(fo, '_checklist_item_since', time.monotonic()) or time.monotonic()):.1f}/"
                           f"{time.monotonic()-float(getattr(fo, '_checklist_perform_since', time.monotonic()) or time.monotonic()):.1f} "
                           f"done={sorted(getattr(runner, 'done', set()))} "
                           f"open={dict(getattr(runner, 'open_items', {}))}")
                except Exception:
                    pass
                internals = ""
                try:
                    st_now = engine.source._state
                    eo = fo._engines_out(st_now)
                    def pct(value):
                        return -1.0 if value is None else float(value)
                    internals = (f" eo={eo} cls={getattr(fo, '_aircraft_class', '')} "
                                 f"proc={getattr(fo, '_engine_start_procedure', None)} "
                                 f"defd={list(getattr(s, 'checklist_deferred', []))} "
                                 f"e1=({st_now.engines_running},{pct(st_now.eng_n1_pct):.1f},{pct(st_now.eng_n2_pct):.1f}) "
                                 f"e2=({st_now.eng2_combustion},{pct(st_now.eng2_n1_pct):.1f},{pct(st_now.eng2_n2_pct):.1f}) "
                                 f"xpdr={st_now.transponder_state}")
                    if phase == AutonomousPhase.TAXI_OUT:
                        try:
                            stand_clear, stand_why = fo._stand_clear()
                        except Exception:
                            stand_clear, stand_why = "?", "?"
                        internals += (
                            f" ctc={fo._cleared_to_taxi()} subage={fo._sub_age():.0f}"
                            f" rwy=({getattr(s, 'runway_lat', None)},{getattr(s, 'runway_lon', None)},{getattr(s, 'runway_heading', 0.0):.0f})"
                            f" layoutpend={fo._layout_still_coming()}"
                            f" stand=({stand_clear},{stand_why})"
                            f" issue={getattr(fo._taxi_issuing_position(), 'position', None)}")
                    if is_heli:
                        heli = getattr(fo, "_heli", None)
                        heli_state = getattr(heli, "state", None)
                        internals += (f" rotor={pct(st_now.rotor_rpm_pct):.1f} coll={pct(st_now.collective_position):.1f}"
                                      f" cyc=({pct(st_now.control_pitch_ratio):.2f},{pct(st_now.control_roll_ratio):.2f})"
                                      f" ped={pct(st_now.control_yaw_ratio):.2f}"
                                      f" stage={getattr(heli_state, 'stage', getattr(heli, 'stage', ''))}"
                                      f" trim={float(getattr(heli_state, 'coll_trim', 0.0) or 0.0):.1f}"
                                      f" deprel={bool(getattr(heli, '_departure_release', False))}")
                except Exception as exc:
                    internals = f" internals-error={exc}"
                note(f"  .. {phase}/{s.sub} pos={p.lat:.4f},{p.lon:.4f} "
                     f"ias={p.ias:.0f} alt={p.alt:.0f} vs={p.vs:.0f} "
                     f"hdg={p.hdg:.0f} "
                     f"lever={p.lever:.2f} brake={p.brake:.2f} park={p.parking} "
                     f"blk={blk} inb={inb} contacts={ncon} {extra} "
                     f"writes={len(adapter.writes)}{chk}{internals}")
            if phase in (AutonomousPhase.COMPLETE, AutonomousPhase.ERROR):
                break
            # The plant has one flat ground plane, so it cannot follow the
            # destination's elevation for the whole descent: a short hop is
            # still climbing away when the expect-approach radius arrives,
            # and switching then lands it in mid-air thirty miles out.
            # Switch only where the destination's ground is the ground the
            # aeroplane can actually reach.
            if phase in (AutonomousPhase.DESCENT, AutonomousPhase.APPROACH,
                         AutonomousPhase.LANDING):
                dest = getattr(fo.session, "destination", None)
                ident = getattr(dest, "ident", None) or first["destination"]
                airport = engine.navdb.airport(ident)
                dist = haversine_nm(p.lat, p.lon,
                                    float(getattr(airport, "lat", 0.0) or 0.0),
                                    float(getattr(airport, "lon", 0.0) or 0.0))
                close = (phase in (AutonomousPhase.APPROACH,
                                   AutonomousPhase.LANDING)
                         or dist <= 10.0)
                if dist <= 40.0 and wx_state.get("dest_leg") != leg:
                    # The wind the aeroplane meets on the way in is the
                    # destination's, not the departure field's it left
                    # hours ago.
                    wx_state["dest_leg"] = leg
                    apply_real_weather(ident, "arrival")
                runway = getattr(fo.session, "arrival_runway", "") or ""
                if close and getattr(p, "elev_dest", None) != f"{ident}/{runway}":
                    # The flare measures height above the landing runway's
                    # threshold, so the flat ground plane must be that
                    # threshold's elevation, not the airport reference:
                    # at ETAD the pair are 69 ft apart, enough to keep the
                    # flare window shut all the way into the runway.
                    ground = float(getattr(airport, "elev_ft", 175.0)
                                   or 175.0)
                    if runway:
                        try:
                            from meridianatc.atc.final import (
                                threshold_elevation_ft)
                            thr = threshold_elevation_ft(
                                engine.navdb, ident, runway)
                            if thr is not None:
                                ground = float(thr)
                        except Exception:
                            pass
                    p.elev = ground
                    p.elev_dest = f"{ident}/{runway}"
            if getattr(fo.session, "held_for_landing", ""):
                fo.session.held_for_landing = ""
            # the ramp approved the push but in no-sim nothing moves us:
            # emulate the tug ourselves a beat after the request lands
            if fo.state.push_requested and not p.pushing \
                    and not getattr(p, "pushed_done", False):
                p.push_delay = getattr(p, "push_delay", 0) + 1
                if p.push_delay > 20:          # ~2.4 s for the tug to attach
                    p.pushing = True
            was_airborne = not p.on_ground
            if is_heli:
                p.step(motion_dt)
            elif p.pushing:
                # a tug's 2 kt backward walk, ~10 s of it. the plant's
                # ground speed is ias on wheels -- the FO reads >0.8 kt
                # as "the tug is walking us".
                p.ias = 2.0
                from meridianatc.navdata.build import project
                p.lat, p.lon = project(p.lat, p.lon,
                                       (p.hdg + 180.0) % 360.0,
                                       2.0 * motion_dt / 3600.0)
                p.push_count = getattr(p, "push_count", 0.0) + motion_dt
                if p.push_count > 10.0:
                    p.pushing = False
                    p.pushed_done = True
                    p.ias = 0.0
            elif p.on_ground:
                if phase == AutonomousPhase.TAKEOFF:
                    # The one-landing latch is for the landing rollout
                    # only. A chained departure must rotate again.
                    p.landed_once = False
                # the plant's ground model is a bare integrator (no
                # drag): the FO's speed loop surges then stomps the
                # brakes and creeps. give it car-like dynamics instead:
                # lever pulls, drag bites, brakes bite harder.
                dt = motion_dt
                thrust = -p.lever if getattr(p, "reverse", False) else p.lever
                thrust *= p.power_ratio()
                if getattr(p, "powered_lift", False):
                    thrust *= max(0.0, 1.0 - float(
                        getattr(p, "vector_ratio", 0.0) or 0.0))
                spoiler_drag = float(getattr(p, "systems", {}).get("speedbrake_pct", 0.0) or 0.0) / 100.0
                accel = 0.0 if p.parking else (
                    thrust * 10.0 - 0.05 * p.ias - p.brake * 8.0
                    - spoiler_drag * 4.0)
                p.ias = max(0.0, p.ias + accel * dt)
                # track the heading the FO's steering law is asking
                # for -- a synthetic nosewheel servo kept hunting into
                # limit cycles; the FO still picks the target. On the
                # takeoff and landing rolls the FO steers with the pedal
                # -- _steer_want holds its last taxi value there -- so
                # past taxi speed the rudder command is what moves the
                # nose, at an authority that decays with groundspeed
                # like a real nosewheel's.
                want_hdg = getattr(fo, "_steer_want", None)
                rolling = phase in (AutonomousPhase.TAKEOFF,
                                    AutonomousPhase.LANDING)
                if want_hdg is not None and p.ias > 0.5 and not rolling:
                    herr = (want_hdg - p.hdg + 540.0) % 360.0 - 180.0
                    rate = min(12.0, abs(herr) * 0.5)
                    p.hdg += max(-rate, min(rate, herr)) * dt
                else:
                    # Nosewheel steering dominant at taxi speed, rudder
                    # authority fading in with airflow the way the FO's
                    # split writes mean it.
                    nws = getattr(p, "steer_cmd", 0.0) * 18.0 \
                        * min(1.0, p.ias / 10.0)
                    rud = p.rudder_cmd * 4.0 \
                        * min(1.0, p.ias / 60.0)
                    p.hdg += (nws + rud) * dt
                p.vs = 0.0
                import math as _m
                trk = _m.degrees(_m.atan2(p.ias * _m.sin(_m.radians(p.hdg)),
                                        p.ias * _m.cos(_m.radians(p.hdg)))) % 360.0
                if p.ias > 0.01:
                    from meridianatc.navdata.build import project
                    p.lat, p.lon = project(p.lat, p.lon, trk,
                                           p.ias * dt / 3600.0)
                # the wheels come unstuck the way they do: back pressure
                # at flying speed. the FO's rotate writes the elevator;
                # past Vr it answers.
                vr = getattr(fo.state, "rotate_speed_kt", None) \
                    or getattr(fo.state, "vr_kt", None) or 135.0
                vertical_liftoff = False
                if getattr(p, "powered_lift", False):
                    coll = float(getattr(p, "collective", 0.0) or 0.0)
                    if not getattr(p, "collective_used", False):
                        coll = float(getattr(p, "lever", 0.0) or 0.0) * 100.0
                    vector = float(getattr(p, "vector_ratio", 0.0) or 0.0)
                    vertical_liftoff = vector >= 0.60 and coll >= 48.0 \
                        and p.power_ratio() > 0.0
                if (p.ias >= vr and p.elev_cmd > 0.02 or vertical_liftoff) \
                        and not getattr(p, "landed_once", False):
                    p.on_ground = False
                    p.landed_once = False
                    if vertical_liftoff and p.ias < vr:
                        coll = float(getattr(p, "collective", 0.0) or 0.0)
                        if not getattr(p, "collective_used", False):
                            coll = float(getattr(p, "lever", 0.0) or 0.0) * 100.0
                        p.vs = max(150.0, min(900.0, (coll / 100.0 - 0.48)
                                               * 3200.0))
                    else:
                        p.vs = 500.0
            else:
                p.step(motion_dt)
            if was_airborne and p.on_ground:
                # The scripted plant has no weight-on-wheels, lift or
                # bounce model. Once the landing is first made, keep it
                # made: otherwise one wall-clock control tick of stale
                # flare elevator is stretched into seconds of accelerated
                # sim time and the aeroplane porpoises across the runway
                # without ever letting the rollout logic engage. That is
                # a harness time-scale artifact, not directional-control
                # evidence.
                p.landed_once = True
                touchdown_by_leg[int(leg)] = {
                    "fpm": p.touchdown_fpm,
                    "ias_kt": p.ias,
                    "lat": p.lat,
                    "lon": p.lon,
                    "seconds": round(time.monotonic() - leg_started_at, 3),
                }
                try:
                    touch = auto_nav.align(
                        p.lat, p.lon, fo.state.runway_lat,
                        fo.state.runway_lon, fo.state.runway_heading)
                    note(f"  [info] touchdown off={touch['offset_m']:.0f} m "
                         f"along={touch['along_m']:.0f} m "
                         f"hdg={p.hdg % 360.0:.0f} "
                         f"rhdg={fo.state.runway_heading:.0f} "
                         f"ias={p.ias:.0f} vs={p.touchdown_fpm:.0f}")
                except Exception:
                    pass
            if is_heli or p.on_ground:
                # HeliPlant's flight step predates the cold-start fixture and
                # does not integrate engine/rotor systems itself. Fixed-wing
                # ground physics are the driver's custom branch rather than
                # Plant.step, so the powerplant must be advanced explicitly
                # there; airborne fixed-wing Plant.step already integrates it.
                p.step_powerplant(motion_dt)
            p.brake = max(0.0, p.brake - 0.5 * motion_dt)   # brakes bleed off
            if hasattr(p, "brake_left"):
                p.brake_left = max(0.0, p.brake_left - 50.0 * motion_dt)
                p.brake_right = max(0.0, p.brake_right - 50.0 * motion_dt)
            if not p.pushing and p.parking:
                p.ias = 0.0
            sync_state(engine.source, p, engines=engine_count)
            time.sleep(0.12)
    finally:
        engine.disengage_autonomous()
        engine.stop()

    note(f"\nDONE t={time.monotonic()-t0:.0f}s phase={fo.state.phase} "
         f"leg={fo.state.chain_flight_index} "
         f"pos={p.lat:.4f},{p.lon:.4f} alt={p.alt:.0f} "
         f"td_fpm={p.touchdown_fpm} writes={len(adapter.writes)}")
    if fo.state.phase == AutonomousPhase.COMPLETE:
        final_index = min(int(fo.state.chain_flight_index), len(legs) - 1)
        emit_leg_result(final_index, time.monotonic())
    final_checklists = checklist_evidence()
    complete = fo.state.phase == AutonomousPhase.COMPLETE
    result = {
        "ok": complete and not final_checklists["open"],
        "complete": complete,
        "error": abort_reason,
        "checklists_done": final_checklists["done"],
        "checklists_open": final_checklists["open"],
        "phase": str(fo.state.phase),
        "leg_index": int(fo.state.chain_flight_index),
        "leg_count": len(legs),
        "seconds": round(time.monotonic() - t0, 3),
        "lat": p.lat, "lon": p.lon, "altitude_ft": p.alt,
        "touchdown_fpm": p.touchdown_fpm,
        "writes": len(adapter.writes),
        "legs": emitted_leg_results,
    }
    note("RESULT_JSON " + json.dumps(result, sort_keys=True))
    return 0 if result["ok"] else 3


if __name__ == "__main__":
    sys.exit(main())
