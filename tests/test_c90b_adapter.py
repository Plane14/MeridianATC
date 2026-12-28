"""Tests for the Laminar Research King Air C90B adapter and XP AP/FD fixes."""

from __future__ import annotations

import threading
import time

from meridianatc.atc.ap import FlightDirector
from meridianatc.sim import models
from meridianatc.sim.adapters import KingAirC90BAdapter, adapter_for
from meridianatc.sim.xpcontrols import COMMANDS, MODES, XPlaneControls
from meridianatc.sim.xplane import XPlaneSource


class _FakeXPlaneSim:
    def __init__(self, model: str = "laminar_c90b") -> None:
        self.source = "xplane"
        self.connected = True
        self._model = model
        self._lock = threading.Lock()
        self._values: dict[str, float] = {}
        self.commands: list[str] = []
        self.drefs: list[tuple[str, float]] = []
        self.events: list[tuple[bytes, int]] = []
        self._controls = XPlaneControls(self)

    def value(self, key: str):
        with self._lock:
            return self._values.get(key)

    def _command(self, name: str) -> bool:
        self.commands.append(name)
        return True

    def _dref(self, path: str, value: float) -> bool:
        self.drefs.append((path, value))
        return True

    def _send(self, name: bytes, value: int = 0) -> bool:
        self.events.append((name, value))
        return self._controls.send(name, value)

    def set_variable(self, name: str, value: float, unit: str | None = None) -> bool:
        return self._controls.set_variable(name, value, unit=unit)


class _RejectingSim:
    def __init__(self, *, source: str) -> None:
        self.source = source
        self.connected = True
        self._model = ""
        self.events: list[tuple[bytes, int]] = []
        self.writes: list[tuple[str, float]] = []

    def _send(self, name: bytes, value: int = 0) -> bool:
        self.events.append((name, value))
        return False

    def set_variable(self, name: str, value: float, unit: str | None = None) -> bool:
        self.writes.append((name, value))
        return False


def test_xp_model_key_matches_laminar_c90b_with_windows_and_posix_paths():
    assert models.xp_model_key(
        "Aircraft/Laminar Research/Beechcraft King Air C90B/C90B.acf",
        "Beechcraft King Air C90B",
    ) == "laminar_c90b"
    assert models.xp_model_key(
        r"Aircraft\Laminar Research\Beechcraft King Air C90B\C90B.acf",
        "King Air C90B",
    ) == "laminar_c90b"
    # Third-party C90B add-ons must not be misclassified as Laminar's C90B.
    assert models.xp_model_key(
        "Aircraft/ThirdParty/Beechcraft King Air C90B/C90B.acf",
        "Beechcraft King Air C90B",
    ) == ""
    assert models.xp_model_key(
        r"Aircraft\Carenado\C90B\C90B.acf",
        "C90B King Air",
    ) == ""
    assert models.XP_READ_ALIASES["laminar_c90b"] == {
        "c90_fd_switch": ("laminar/c90/avionics/EFIS/switch_pos/fd", 1),
        "c90_inverter_pos": ("laminar/c90/electrical/switch/inverter_pos", 1),
        "c90_inverter_0": ("sim/cockpit2/electrical/inverter_on[0]", 1),
        "c90_inverter_1": ("sim/cockpit2/electrical/inverter_on[1]", 1),
        "ignition_on": ("laminar/c90/powerplant/switch/ign_start_pos_L", 1),
        "eng2_ignition_on": ("laminar/c90/powerplant/switch/ign_start_pos_R", 1),
        "generator_on": ("laminar/c90/electrical/switch/gen1_switch_pos", 1),
        "eng2_generator_on": ("laminar/c90/electrical/switch/gen2_switch_pos", 1),
        "elev_trim_control": ("laminar/c90/fltctrl/switch_pos/elev_trim_control", 1),
    }
    assert "laminar_c90b" not in models.XP_WRITE_ALIASES


def test_xp_model_key_matches_b1900d_c90_xlua_derivative():
    assert models.xp_model_key(
        "Aircraft/Extra Aircraft/B1900d/B1900d.acf", "Beechcraft 1900D"
    ) == "laminar_c90b"


def test_adapter_for_registers_laminar_c90b():
    sim = _FakeXPlaneSim()
    director = FlightDirector(sim)
    adapter = adapter_for("laminar_c90b", director)
    assert isinstance(adapter, KingAirC90BAdapter)


def test_c90b_alias_subscription_is_read_only():
    link = XPlaneSource()
    link._subscribe = lambda index, path, frequency: None
    link._model = "laminar_c90b"
    link._subscribe_model_aliases()
    subscribed = dict(link._subscriptions)
    assert subscribed["alias:c90_fd_switch"] == "laminar/c90/avionics/EFIS/switch_pos/fd"
    assert subscribed["alias:c90_inverter_pos"] == "laminar/c90/electrical/switch/inverter_pos"
    assert subscribed["alias:c90_inverter_0"] == "sim/cockpit2/electrical/inverter_on[0]"
    assert subscribed["alias:c90_inverter_1"] == "sim/cockpit2/electrical/inverter_on[1]"
    assert subscribed["alias:ignition_on"] == "laminar/c90/powerplant/switch/ign_start_pos_L"
    assert subscribed["alias:eng2_ignition_on"] == "laminar/c90/powerplant/switch/ign_start_pos_R"
    assert subscribed["alias:generator_on"] == "laminar/c90/electrical/switch/gen1_switch_pos"
    assert subscribed["alias:eng2_generator_on"] == "laminar/c90/electrical/switch/gen2_switch_pos"
    assert subscribed["alias:elev_trim_control"] == "laminar/c90/fltctrl/switch_pos/elev_trim_control"


def test_c90b_inverter_activation_on_fd_avionics_and_phases(monkeypatch):
    from types import SimpleNamespace

    clock = [300.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])

    sim = _FakeXPlaneSim()
    sim._values = {
        "alias:c90_fd_switch": 1.0,
        "alias:c90_inverter_pos": 0.0,
        "alias:c90_inverter_0": 0.0,
        "alias:c90_inverter_1": 0.0,
        "fd_mode": 0.0,
        "autopilot_mode": 0.0,
    }
    director = FlightDirector(sim)
    adapter = director._adapter

    # With inverters off, flight_director(True) turns inverter 1 on first (debounced).
    assert director.flight_director(True) is True
    assert sim.commands == ["laminar/c90/electrical/switch/inverter_selector_up"]
    clock[0] = 300.4
    assert director.flight_director(True) is True
    assert sim.commands == ["laminar/c90/electrical/switch/inverter_selector_up"]

    # Once inverter 1 is on and fd_sw == 1 with fd_mode == 0, sends fdir_on directly.
    sim._values["alias:c90_inverter_pos"] = 1.0
    sim._values["alias:c90_inverter_0"] = 1.0
    clock[0] = 301.2
    assert director.flight_director(True) is True
    assert sim.commands == [
        "laminar/c90/electrical/switch/inverter_selector_up",
        "sim/autopilot/fdir_on",
    ]

    # Inverter 2 selected (-1) must not be touched.
    sim.commands.clear()
    sim._values["alias:c90_inverter_pos"] = -1.0
    sim._values["alias:c90_inverter_0"] = 0.0
    sim._values["alias:c90_inverter_1"] = 1.0
    assert adapter.avionics(True) is None
    assert sim.commands == []

    # Checklist avionics(True) supplements with inverter activation while still
    # executing the stock AVIONICS_MASTER_SET event.
    sim._values["alias:c90_inverter_pos"] = 0.0
    sim._values["alias:c90_inverter_0"] = 0.0
    sim._values["alias:c90_inverter_1"] = 0.0
    clock[0] = 303.0
    director.avionics(True)
    assert sim.commands == ["laminar/c90/electrical/switch/inverter_selector_up"]
    assert sim.events == [(b"AVIONICS_MASTER_SET", 1)]

    # on_phase activates only during powered flight phases, not PARKED.
    sim.commands.clear()
    clock[0] = 305.0
    adapter.on_phase("PARKED", state=SimpleNamespace(battery_master=True, avionics_master=True))
    assert sim.commands == []
    adapter.on_phase("TAXI_OUT", state=SimpleNamespace(battery_master=False, avionics_master=False))
    assert sim.commands == []
    adapter.on_phase("TAXI_OUT", state=SimpleNamespace(battery_master=True, avionics_master=False))
    assert sim.commands == ["laminar/c90/electrical/switch/inverter_selector_up"]


def test_c90b_elevator_trim_control_is_ensured_and_checklist_writable(monkeypatch):
    clock = [400.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])

    sim = _FakeXPlaneSim()
    sim._values = {
        "alias:elev_trim_control": 0.0,
        "alias:c90_fd_switch": 1.0,
        "fd_mode": 1.0,
        "autopilot_mode": 0.0,
    }
    director = FlightDirector(sim)

    assert director.write("AUTOPILOT ELECTRIC TRIM", 1.0) is True
    assert sim.commands == ["laminar/c90/fltctrl/switch/elev_trim_control_up"]

    # The command is debounced until the custom switch readback moves.
    clock[0] = 400.4
    assert director.write("AUTOPILOT ELECTRIC TRIM", 1.0) is True
    assert sim.commands == ["laminar/c90/fltctrl/switch/elev_trim_control_up"]

    # Once on, autopilot engagement does not press it again.
    sim._values["alias:elev_trim_control"] = 1.0
    sim.commands.clear()
    clock[0] = 401.2
    assert director.autopilot(True) is True
    assert "laminar/c90/fltctrl/switch/elev_trim_control_up" not in sim.commands


def test_c90b_ignition_writes_move_xlua_switch_detents(monkeypatch):
    clock = [500.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])

    sim = _FakeXPlaneSim()
    sim._values = {
        "alias:ignition_on": 0.0,
        "alias:eng2_ignition_on": 0.0,
    }
    director = FlightDirector(sim)

    # OFF -> ON is one up command: XLua selects ignition + starter at detent 1.
    assert director.write("TURB ENG IGNITION SWITCH:1", 1.0) is True
    assert sim.commands == ["laminar/c90/powerplant/switch/ign_start_up_L"]
    sim._values["alias:ignition_on"] = 1.0

    # ON -> OFF is one down command, which also stops igniter and starter.
    clock[0] = 501.0
    assert director.write("TURB ENG IGNITION SWITCH:1", 0.0) is True
    assert sim.commands[-1] == "laminar/c90/powerplant/switch/ign_start_dn_L"

    # The momentary starter-only detent (-1) needs UP to OFF then UP to ON.
    sim._values["alias:eng2_ignition_on"] = -1.0
    clock[0] = 502.0
    assert director.write("TURB ENG IGNITION SWITCH:2", 1.0) is True
    assert sim.commands[-2:] == [
        "laminar/c90/powerplant/switch/ign_start_up_R",
        "laminar/c90/powerplant/switch/ign_start_up_R",
    ]

    # Non-C90 engine slots and nonboolean values are rejected instead of
    # falling through to the wrong stock turbine ignition channel.
    assert director.write("TURB ENG IGNITION SWITCH:3", 1.0) is False
    assert director.write("TURB ENG IGNITION SWITCH:1", 2.0) is False


def test_c90b_starter_cut_returns_combined_switch_off(monkeypatch):
    clock = [550.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    sim = _FakeXPlaneSim()
    sim._values = {"alias:eng2_ignition_on": 1.0}
    director = FlightDirector(sim)

    # Engagement remains generic: a starter-only call must not select the
    # C90B's combined ignition+start detent by itself.
    assert director.starter(True, 2) is True
    assert sim.events == [(b"STARTER2_SET", 1)]
    assert sim.commands == ["sim/starters/engage_starter_2"]

    # Cutting it does own the physical combined switch: XLua stops its
    # sustained starter only when that detent returns to OFF.
    sim.events.clear()
    sim.commands.clear()
    assert director.starter(False, 2) is True
    assert sim.commands == ["laminar/c90/powerplant/switch/ign_start_dn_R"]
    assert sim.events == []


def test_c90b_generator_writes_move_physical_three_detent_switches(monkeypatch):
    clock = [600.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    sim = _FakeXPlaneSim()
    sim._values = {
        "alias:generator_on": -1.0,
        "alias:eng2_generator_on": 0.0,
    }
    director = FlightDirector(sim)

    assert director.write("GENERAL ENG GENERATOR SWITCH:1", 1.0) is True
    assert sim.commands == ["laminar/c90/electrical/switch/generator1_up"]

    clock[0] = 601.0
    assert director.write("GENERAL ENG GENERATOR SWITCH:2", 0.0) is True
    assert sim.commands[-1] == "laminar/c90/electrical/switch/generator2_dn"

    # From momentary RESET, two down presses are needed: RESET -> ON -> OFF.
    sim._values["alias:eng2_generator_on"] = 1.0
    clock[0] = 602.0
    assert director.write("GENERAL ENG GENERATOR SWITCH:2", 0.0) is True
    assert sim.commands[-2:] == [
        "laminar/c90/electrical/switch/generator2_dn",
        "laminar/c90/electrical/switch/generator2_dn",
    ]


def test_xplane_altitude_arm_is_guarded_by_vertical_status():
    sim = _FakeXPlaneSim(model="")
    controls = sim._controls

    # No status yet: never press a potentially toggling panel button blind.
    assert controls.send("AP_ALT_HOLD_ARM", 0) is False
    assert sim.commands == []

    sim._values["control:altitude_hold_status"] = 0.0
    assert controls.send("AP_ALT_HOLD_ARM", 0) is True
    assert sim.commands == ["sim/autopilot/altitude_arm"]

    # Armed or captured states are already the wanted end state.
    sim._controls.pending.clear()
    sim._values["control:altitude_hold_status"] = 1.0
    assert controls.send("AP_ALT_HOLD_ARM", 0) is True
    sim._values["control:altitude_hold_status"] = 2.0
    assert controls.send("AP_ALT_HOLD_ARM", 0) is True
    assert sim.commands == ["sim/autopilot/altitude_arm"]


def test_c90b_autopilot_waits_for_fd_switch_and_mode_with_debounce(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])

    sim = _FakeXPlaneSim()
    sim._values = {"alias:c90_fd_switch": 0.0, "fd_mode": 0.0, "autopilot_mode": 0.0}
    director = FlightDirector(sim)

    # Switch down, mode 0: sends fd_up only, never AUTOPILOT_ON or AP_MASTER.
    assert director.autopilot(True) is True
    assert sim.commands == ["laminar/c90/avionics/switch/fd_up"]
    assert sim.events == []

    # Inside the 1.0 s debounce window: fd_up is not repeated.
    clock[0] = 100.4
    assert director.autopilot(True) is True
    assert sim.commands == ["laminar/c90/avionics/switch/fd_up"]
    assert sim.events == []

    # After debounce expires while switch still reads 0: fd_up retries, AP still held.
    clock[0] = 101.1
    assert director.autopilot(True) is True
    assert sim.commands == [
        "laminar/c90/avionics/switch/fd_up",
        "laminar/c90/avionics/switch/fd_up",
    ]
    assert sim.events == []

    # Switch raised but fd_mode still 0: still refuses AUTOPILOT_ON.
    sim._values["alias:c90_fd_switch"] = 1.0
    sim._values["fd_mode"] = 0.0
    clock[0] = 102.2
    assert director.autopilot(True) is True
    assert sim.events == []
    assert len(sim.commands) == 3

    # fd_mode == 1 but switch still 0: still refuses AUTOPILOT_ON.
    sim._values["alias:c90_fd_switch"] = 0.0
    sim._values["fd_mode"] = 1.0
    clock[0] = 103.3
    assert director.autopilot(True) is True
    assert sim.events == []
    assert len(sim.commands) == 4

    # Both switch == 1 and fd_mode == 1: sends AUTOPILOT_ON once, debounced 1.0 s.
    sim._values["alias:c90_fd_switch"] = 1.0
    sim._values["fd_mode"] = 1.0
    clock[0] = 103.5
    assert director.autopilot(True) is True
    assert sim.events == [(b"AUTOPILOT_ON", 0)]
    assert len(sim.commands) == 5  # servos_on
    assert sim.commands[-1] == COMMANDS["AUTOPILOT_ON"]

    clock[0] = 103.8
    assert director.autopilot(True) is True
    assert sim.events == [(b"AUTOPILOT_ON", 0)]

    # Mode 2 with switch == 1 also allows AUTOPILOT_ON after reset/disconnect.
    director.reset()
    sim._controls.clear()
    sim._values["fd_mode"] = 2.0
    assert director.autopilot(True) is True
    assert sim.events == [(b"AUTOPILOT_ON", 0), (b"AUTOPILOT_ON", 0)]


def test_c90b_flight_director_off_sends_fd_dn_and_servos_fdir_off():
    sim = _FakeXPlaneSim()
    sim._values = {"alias:c90_fd_switch": 1.0, "fd_mode": 2.0, "autopilot_mode": 1.0}
    director = FlightDirector(sim)
    sim._controls.pending["servos"] = (True, time.monotonic() + 1.0)
    sim._controls.pending["fd_mode"] = (True, time.monotonic() + 1.0)
    sim._controls._vs_dial_written = 700.0

    assert director.flight_director(False) is True
    assert sim.commands == [
        "laminar/c90/avionics/switch/fd_dn",
        "sim/autopilot/servos_fdir_off",
    ]
    assert "servos" not in sim._controls.pending
    assert "fd_mode" not in sim._controls.pending
    assert sim._controls._vs_dial_written is None


def test_c90b_autopilot_off_sends_explicit_off_and_clears_debounce(monkeypatch):
    clock = [200.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])

    sim = _FakeXPlaneSim()
    sim._values = {"alias:c90_fd_switch": 1.0, "fd_mode": 1.0, "autopilot_mode": 0.0}
    director = FlightDirector(sim)

    assert director.autopilot(True) is True
    assert sim.events == [(b"AUTOPILOT_ON", 0)]

    clock[0] = 200.2
    assert director.autopilot(False) is True
    assert sim.events[-1] == (b"AUTOPILOT_OFF", 0)
    assert sim.commands[-1] == COMMANDS["AUTOPILOT_OFF"]
    assert "servos" not in sim._controls.pending

    # Re-engage within 1.0 s is not swallowed by stale adapter or controls state.
    clock[0] = 200.3
    assert director.autopilot(True) is True
    assert sim.events == [
        (b"AUTOPILOT_ON", 0),
        (b"AUTOPILOT_OFF", 0),
        (b"AUTOPILOT_ON", 0),
    ]
    assert sim.commands.count(COMMANDS["AUTOPILOT_ON"]) == 2


def test_xpcontrols_flight_director_on_returns_false_when_fd_mode_is_none():
    sim = _FakeXPlaneSim(model="")
    # fd_mode intentionally absent from sim._values.
    director = FlightDirector(sim)
    assert sim._controls._flight_director_on() is False
    assert director.flight_director(True) is False
    assert sim.commands == []
    assert sim.events == []

    # Once RREF populates fd_mode == 0, fdir_on fires normally.
    sim._values["fd_mode"] = 0.0
    assert director.flight_director(True) is True
    assert sim.commands == ["sim/autopilot/fdir_on"]


def test_xpcontrols_disconnect_paths_clear_pending_and_vs_dial():
    sim = _FakeXPlaneSim(model="")
    controls = sim._controls
    deadline = time.monotonic() + 10.0

    def seed_pending() -> None:
        controls.pending["servos"] = (True, deadline)
        controls.pending["fd_mode"] = (True, deadline)
        for status, _engage, _disengage, _axis, _threshold in MODES.values():
            controls.pending[status] = (True, deadline)
        controls._vs_dial_written = 800.0

    seed_pending()
    assert controls._autopilot_master(False) is True
    assert sim.commands == [COMMANDS["AUTOPILOT_OFF"]]
    assert controls.pending == {}
    assert controls._vs_dial_written is None

    # Immediate re-engage inside 1.0 s is allowed after disconnect.
    sim._values["autopilot_mode"] = 0.0
    assert controls._autopilot_master(True) is True
    assert sim.commands[-1] == COMMANDS["AUTOPILOT_ON"]

    # AUTOPILOT FLIGHT DIRECTOR ACTIVE = 0 uses servos_fdir_off, not ignored dref.
    sim.commands.clear()
    sim.drefs.clear()
    seed_pending()
    assert controls.set_variable("AUTOPILOT FLIGHT DIRECTOR ACTIVE", 0) is True
    assert sim.commands == [COMMANDS["AUTOPILOT_OFF"]]
    assert sim.drefs == []
    assert controls.pending == {}
    assert controls._vs_dial_written is None


def test_flight_director_skips_blind_toggle_fallbacks_on_xplane_only():
    xp_sim = _RejectingSim(source="xplane")
    xp_dir = FlightDirector(xp_sim)
    assert xp_dir.autopilot(True) is False
    assert (b"AP_MASTER", 0) not in xp_sim.events
    assert (b"TOGGLE_FLIGHT_DIRECTOR", 0) not in xp_sim.events

    other_sim = _RejectingSim(source="simconnect")
    other_dir = FlightDirector(other_sim)
    assert other_dir.autopilot(True) is False
    assert (b"TOGGLE_FLIGHT_DIRECTOR", 0) in other_sim.events
    assert (b"AP_MASTER", 0) in other_sim.events


def test_c90b_gear_writes_the_xlua_owning_handle():
    sim = _FakeXPlaneSim()
    director = FlightDirector(sim)

    assert director.gear(True) is True
    assert sim.drefs == [("laminar/c90/gear/handle", 1.0)]
    assert sim.events == []

    assert director.gear(False) is True
    assert sim.drefs[-1] == ("laminar/c90/gear/handle", 0.0)
    assert sim.events == []
