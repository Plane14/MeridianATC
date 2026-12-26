"""Regression tests for live MSFS 2024 log issues and XP12/MSFS fleet FO compatibility."""

from __future__ import annotations

import json
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

from meridianatc.atc import aircraft_catalog, checklist_files, tailwheel
from meridianatc.atc import aircraft_class as ac
from meridianatc.atc.autonomous.engines import EnginesMixin
from meridianatc.atc.envelope_model import is_pressurized_type
from meridianatc.integrations.servicepoints import SimServicePoints
from meridianatc.sim.source import SimConnectSource
from meridianatc.sim.state import AircraftState


def test_simconnect_requests_exclude_invalid_msfs_vtol_simvars():
    names = {n for n, _a, _k, _t in SimConnectSource.REQUESTS}
    assert "IS_VTOL" not in names
    assert "THRUST_VECTOR_RATIO" not in names


def test_simconnect_batch_backoff_bypasses_cache_and_never_retires_fast_vars():
    src = SimConnectSource.__new__(SimConnectSource)
    src._missing = set()
    src._silent = {}
    src._values = {"title": "King Air C90 GTX Passengers"}
    src._batch_set = frozenset({"PLANE_LATITUDE"})
    src._batch_raw = {}
    src._batch_retry_at = time.monotonic() + 10.0
    src._fast = (("PLANE_LATITUDE", "latitude", "raw"),)
    src._requests = Mock()
    src._requests.get.return_value = 41.308

    assert src._get("PLANE_LATITUDE") == 41.308
    src._requests.get.return_value = None
    for _ in range(10):
        src._fetch("PLANE_LATITUDE", "latitude", "raw")
    assert "PLANE_LATITUDE" not in src._missing


def test_simconnect_key_event_routing_for_readonly_switches():
    src = SimConnectSource.__new__(SimConnectSource)
    src._connected = True
    src._unwritable = set()
    src._model = ""
    src._sim = object()
    src._values = {}
    src._state = AircraftState(
        connected=True,
        source="simconnect",
        seatbelt_sign=False,
        generator_on=False,
        fuel_pump_on=True,
        ignition_on=False,
    )
    sent: list[tuple[bytes, int]] = []
    src._send = lambda ev, val=0: sent.append((ev, val)) or True

    assert src.set_variable("GENERAL ENG GENERATOR SWITCH:1", 1.0) is True
    assert src.set_variable("GENERAL ENG FUEL PUMP SWITCH:1", 1.0) is True  # already True, no toggle
    assert src.set_variable("FUEL TANK SELECTOR:2", 1.0) is True
    assert src.set_variable("CABIN SEATBELTS ALERT SWITCH", 1.0) is True
    assert src.set_variable("TURB ENG IGNITION SWITCH:1", 1.0) is True
    assert src.set_variable("EXTERNAL POWER ON:1", 1.0) is True
    assert sent == [
        (b"TOGGLE_ALTERNATOR1", 0),
        (b"FUEL_SELECTOR_2_SET", 1),
        (b"CABIN_SEATBELTS_ALERT_SWITCH_TOGGLE", 0),
        (b"TURBINE_IGNITION_SWITCH_TOGGLE", 0),
        (b"SET_EXTERNAL_POWER", 1),
    ]


def test_simconnect_async_heading_refusal_keeps_the_owned_push_alive():
    src = SimConnectSource.__new__(SimConnectSource)
    src._batch_lock = threading.Lock()
    src._batch_send_names = {}
    src._batch_names = ()
    src._batch_set = frozenset()
    src._write_send_names = {}
    src._event_send_names = {99: b"KEY_TUG_HEADING"}
    src._dead_events = set()
    src._events = {b"KEY_TUG_HEADING": object()}
    src._push_sent_at = time.monotonic()
    src._push_mode = "guided"
    src._early_batch_refused = set()

    import ctypes

    from meridianatc.sim.source import _ExcHeader

    hdr = _ExcHeader()
    hdr.dwSize = ctypes.sizeof(hdr)
    hdr.dwID = 1
    hdr.dwException = 3
    hdr.UNKNOWN_SENDID = 99
    ptr = ctypes.pointer(hdr)
    assert src._batch_heard(ptr) is False
    assert b"KEY_TUG_HEADING" in src._dead_events
    # The stock toggle, not the heading event, owns the motion now. Losing
    # one steering spelling must neither cool the ownership down nor invite
    # a second toggle that would cancel the push.
    assert src._push_sent_at != float("-inf")
    assert src._push_mode == "guided"


def test_servicepoints_ignores_blacklisted_object_id():
    sp = SimServicePoints()
    sp._ready = True
    sp._dll = Mock()
    sp._handle = 1
    sp._bad_objects.add(42)
    sp.ask(42, "FSLTL A320 EJU", now=10.0)
    sp._dll.RequestDataOnSimObject.assert_not_called()


def test_manage_fuel_transfer_skips_msfs_and_avoids_duplicate_probe():
    class Dummy(EnginesMixin):
        pass

    fo = Dummy()
    fo.director = Mock()
    fo.director.write.return_value = True
    fo._emit = Mock()

    fo._manage_fuel_transfer(SimpleNamespace(source="simconnect", engine_count=2, fuel_total_gal=160.0))
    fo.director.write.assert_not_called()

    fo._manage_fuel_transfer(SimpleNamespace(source="xplane", engine_count=2, fuel_total_gal=160.0))
    assert fo.director.write.call_count == 2
    assert [c.args[0] for c in fo.director.write.call_args_list] == [
        "FUEL TRANSFER PUMP LEFT",
        "FUEL TRANSFER PUMP RIGHT",
    ]


def test_powered_lift_checklists_use_correct_thrust_vector_convention():
    root = Path(__file__).resolve().parents[1] / "meridianatc" / "atc" / "checklists"
    pl = json.loads((root / "powered_lift.json").read_text(encoding="utf-8"))
    conv = [i for i in pl["checklists"]["after_takeoff"]["items"] if i["challenge"] == "Conversion sequence"][0]
    assert conv["check"] == {"var": "thrust_vector_ratio", "op": "max", "value": 0.1}

    v22 = json.loads((root / "types" / "v22-osprey.json").read_text(encoding="utf-8"))
    assert "simulator" not in v22
    assert v22["checklists"]["before_start"]["items"][1]["check"] == {
        "var": "thrust_vector_ratio", "op": "min", "value": 0.9,
    }
    assert v22["checklists"]["after_takeoff"]["items"][1]["check"] == {
        "var": "thrust_vector_ratio", "op": "max", "value": 0.1,
    }
    assert v22["checklists"]["before_landing"]["items"][0]["check"] == {
        "var": "thrust_vector_ratio", "op": "min", "value": 0.75,
    }
    assert "v22-osprey.json" in {p.name for p in checklist_files._add_ons("V-22 Osprey", "V22", "xplane")}


def test_rotorcraft_checklist_match_tokens_do_not_collide():
    assert "bell-407.json" not in {p.name for p in checklist_files._add_ons("Bell 206 JetRanger", "B06", "xplane")}
    assert "bell-uh-1h-huey.json" not in {p.name for p in checklist_files._add_ons("Bell 407", "B407", "simconnect")}
    assert "h125.json" not in {p.name for p in checklist_files._add_ons("Airbus A320neo", "A20N", "simconnect")}


def test_fleet_catalog_classifications_gear_and_pressurization():
    assert aircraft_catalog.profile_for("ES30", "Heart Aerospace ES-30").propulsion == "electric"
    assert aircraft_catalog.profile_for("LS8", "LS8 Sailplane").propulsion == "glider"
    assert aircraft_catalog.profile_for("DG1T", "DG-1001e").propulsion == "glider"
    assert aircraft_catalog.profile_for("A5", "Icon A5").retractable_gear is True
    assert aircraft_catalog.profile_for("LAKE", "Lake LA-4").retractable_gear is True
    assert aircraft_catalog.profile_for("DHC6", "Twin Otter").retractable_gear is False
    assert aircraft_catalog.profile_for("C408", "Cessna 408 SkyCourier").retractable_gear is False
    assert aircraft_catalog.profile_for("C172", "Cessna 172SP", state=AircraftState(type_code="C172", retractable_gear=False)).retractable_gear is False
    assert aircraft_catalog.profile_for("CH53", "CH-53E").gear_kind == "wheeled_retract"
    assert aircraft_catalog.profile_for("H225", "Airbus H225").gear_kind == "wheeled_fixed"
    assert ac.powered_lift_type("", "V-44 Twin Osprey") is True
    assert ac.powered_lift_type("", "Royal Navy Sea Harrier") is True
    assert is_pressurized_type("C408") is False
    assert is_pressurized_type("P750") is False
    assert is_pressurized_type("BT67") is False
    assert tailwheel.is_tailwheel(SimpleNamespace(type_code="C188", title="Cessna 188 AGtruck")) is True
    assert tailwheel.is_tailwheel(SimpleNamespace(type_code="F5AT", title="Ford Trimotor")) is True
    assert tailwheel.is_tailwheel(SimpleNamespace(type_code="", title="awxdc3")) is True
    assert ac.min_runway_ft("A310") == 9000
    assert ac.min_runway_ft("A225") == 9000


def test_custom_addon_adapters_and_models_verified_fixes():
    from meridianatc.atc import colimata
    from meridianatc.sim import models
    from meridianatc.sim.adapters import adapter_for

    # FBW A380X inverted seatbelt 3-pos enum (0=ON, 2=OFF) and power-up L-vars.
    assert "CABIN SEATBELTS ALERT SWITCH" not in models.MSFS_ALIASES["fbw_a380x"]
    d_fbw = Mock()
    d_fbw.write.return_value = True
    fbw = adapter_for("fbw_a380x", d_fbw)
    assert fbw.seatbelts(True) is True
    d_fbw.write.assert_called_with("L:XMLVAR_SWITCH_OVHD_INTLT_SEATBELT_Position", 0.0)
    assert fbw.seatbelts(False) is True
    d_fbw.write.assert_called_with("L:XMLVAR_SWITCH_OVHD_INTLT_SEATBELT_Position", 2.0)

    # DC Designs Concorde: derived bleed gauges removed, real VS L-var used.
    assert "BLEED AIR ENGINE:1" not in models.MSFS_ALIASES["dcd_concorde"]
    d_dcd = Mock()
    dcd = adapter_for("dcd_concorde", d_dcd)
    dcd.vertical_speed(-1200.0)
    d_dcd.write.assert_called_with("L:AP_VS_SEL_VALUE", -1200.0)

    # Zibo 737-800X: real DH dataref, not FMOD sound trigger.
    assert models._ZIBO_READ["minimums_ft"][0] == "laminar/B738/pfd/dh_pilot"

    # Colimata Concorde: con_battery2 subscribed, reheat reads all 4 lamps, trim cached.
    assert "con_battery2" in models._COLIMATA_READ
    d_con = Mock()
    d_con.sim = SimpleNamespace(_command=Mock(return_value=True))
    d_con._colimata_sent = {}
    d_con._xp_alias = lambda a: 1.0 if a == "con_reheat3" else (0.0 if a.startswith("con_reheat") else None)
    assert colimata.reheat(d_con, True) is True
    d_con.sim._command.assert_not_called()
    assert colimata.trim_for_phase(d_con, "cruise") is True
    assert colimata.trim_for_phase(d_con, "cruise") is True
    assert d_con.sim._command.call_count == 1

    # Devinci B2707 adapter registered using verified non-toggle commands.
    d_b27 = Mock()
    d_b27.sim = SimpleNamespace(_command=Mock(return_value=True))
    b27 = adapter_for("devinci_b2707", d_b27)
    assert b27 is not None
    assert b27.gear(False) is True
    d_b27.sim._command.assert_called_with("b2707/commands/gear/up")
    assert b27.autopilot(True) is True
    d_b27.sim._command.assert_called_with("b2707/commands/avionics/ap/2/on")


def test_water_gear_refusal_spoilers_gate_and_motion_budget():
    from meridianatc.atc.autonomous.envelope import EnvelopeMixin
    from meridianatc.integrations import motion
    from meridianatc.sim.xpcontrols import XPlaneControls

    class DummyEnv(EnvelopeMixin):
        pass

    env = DummyEnv()
    env.state = SimpleNamespace(gear_gate_warned=False)
    env._limits = lambda _s: {"gear_max_kt": 200.0}
    env._emit = Mock()
    assert env._gear_allowed(AircraftState(surface_type=2, indicated_airspeed_kt=80.0)) is False
    assert env._gear_allowed(AircraftState(surface_type=0, indicated_airspeed_kt=80.0)) is True

    # Motion throttling keeps unknown-viewer fallback moderate and caps per-frame writes.
    assert motion.rate_for(None) == motion.UNKNOWN_VIEWER_HZ
    assert motion.WRITES_PER_FRAME <= 20
    assert motion.MAX_WRITES_PER_S <= 100

    # XP12 fuel selector: 16 (BOTH) maps to all, twin uses per-side commands, OFF reads control: key.
    cmds: list[str] = []
    xp_src = SimpleNamespace(
        _lock=threading.Lock(),
        _values={"control:fuel_selector_left": 0, "control:fuel_selector_right": 1, "engine_count": 2},
        _command=lambda c: cmds.append(c) or True,
        _dref=lambda p, v: True,
    )
    ctl = XPlaneControls(xp_src)
    assert ctl.set_variable("FUEL TANK SELECTOR:1", 16.0) is True
    assert ctl.set_variable("FUEL TANK SELECTOR:2", 0.0) is True
    assert cmds == [
        "sim/fuel/left_fuel_selector_lft",
        "sim/fuel/left_fuel_selector_all",
        "sim/fuel/right_fuel_selector_none",
    ]

