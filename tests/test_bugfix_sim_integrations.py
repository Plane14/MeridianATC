"""Regression tests for Batch 4 (Sim & Integrations) bug fixes."""

from __future__ import annotations

import ctypes
import struct
import threading
import time
from types import SimpleNamespace

import pytest

from meridianatc.atc import handling
from meridianatc.integrations import groundvehicles as gv
from meridianatc.integrations import lvars
from meridianatc.integrations import simaircraft as sa
from meridianatc.integrations.xpnative import XPNativeTraffic
from meridianatc.sim import serial
from meridianatc.sim.adapters.rotorcraft import (
    RotorcraftAdapter,
    collective_signed_value,
    collective_unipolar_value,
    send_collective,
    source_is_xplane,
)
from meridianatc.sim.source import (
    SimConnectSource,
    _BatchHeader,
    _ExcHeader,
    _exception_id,
    _objectdata_ids,
    encode_bcd32,
)
from meridianatc.sim.xpcontrols import TRIMS, XPlaneControls
from meridianatc.sim.xplane import (
    _STATE_BOOL_FIELDS,
    _STATE_INT_FIELDS,
    DATAREFS,
    EXTRA,
    WRITABLE,
    XPlaneSource,
)
from meridianatc.sim.xpweb import XPlaneWebSource


def _is_serial_locked() -> bool:
    """True when ``serial.LOCK`` is currently held by the calling thread."""
    held: list[bool] = []

    def probe() -> None:
        acquired = serial.LOCK.acquire(blocking=False)
        if acquired:
            serial.LOCK.release()
        held.append(not acquired)

    thread = threading.Thread(target=probe)
    thread.start()
    thread.join(timeout=1.0)
    return bool(held and held[0])


def test_encode_bcd32_and_set_adf_use_tenths_of_hz():
    assert encode_bcd32(356.5 * 10000.0) == 0x03565000
    assert encode_bcd32(1234.5 * 10000.0) == 0x12345000

    sent: list[tuple[bytes, int]] = []
    src = SimConnectSource()
    src._connected = True
    src._send = lambda event, value: sent.append((event, value)) or True

    assert src.set_adf(356.5, 1) is True
    assert src.set_adf(1234.5, 1) is True
    assert sent == [
        (b"ADF_COMPLETE_SET", 0x03565000),
        (b"ADF_COMPLETE_SET", 0x12345000),
    ]


def test_batch_heard_queues_pushback_refusal_and_close_handles_none_sim():
    sent: list[tuple[bytes, int]] = []
    src = SimConnectSource()
    src._connected = True
    src._send = lambda event, value: sent.append((event, value)) or True

    ctl = src._pushback_controller()
    ctl.mode = "toggle"
    ctl.sent_at = time.monotonic()
    src._sync_pushback_controller(ctl)

    src._event_send_names[77] = b"TOGGLE_PUSHBACK"
    exc = _ExcHeader(
        dwSize=ctypes.sizeof(_ExcHeader),
        dwVersion=1,
        dwID=_exception_id(),
        dwException=3,
        UNKNOWN_SENDID=77,
        UNKNOWN_INDEX=0,
    )
    assert src._batch_heard(ctypes.pointer(exc)) is False
    # Never send from inside the dispatch callback.
    assert sent == []
    assert b"TOGGLE_PUSHBACK" in src._dead_events
    assert src._pending_pushback_refusals == [b"TOGGLE_PUSHBACK"]

    src._drain_pushback_refusals()
    assert sent == [(b"KEY_PUSHBACK_SET", 0)]
    assert src._pending_pushback_refusals == []

    # close() must tolerate _sim already being None even with a batch hook set.
    src._sim = None
    src._batch_hook = ("fake", lambda _data: False)
    src._events[b"X"] = 1
    src._writers["A"] = object()
    src._write_send_names[2] = "A"
    src._unwritable.add("B")
    src._pending_pushback_refusals.append(b"TOGGLE_PUSHBACK")
    src.close()
    assert src._batch_hook is None
    assert src._events == {}
    assert src._writers == {}
    assert src._write_send_names == {}
    assert src._unwritable == set()
    assert src._pending_pushback_refusals == []


def test_simconnect_batch_and_exc_dwsize_validation():
    assert ctypes.sizeof(_ExcHeader) == 24

    src = SimConnectSource()
    src._event_send_names[91] = b"TOGGLE_PUSHBACK"
    short_exc = _ExcHeader(
        dwSize=ctypes.sizeof(_ExcHeader) - 1,
        dwVersion=1,
        dwID=_exception_id(),
        dwException=3,
        UNKNOWN_SENDID=91,
        UNKNOWN_INDEX=0,
    )
    assert src._batch_heard(ctypes.pointer(short_exc)) is False
    assert 91 in src._event_send_names

    obj_id = next(iter(_objectdata_ids()))
    header_size = ctypes.sizeof(_BatchHeader)
    src._batch_req_id = SimpleNamespace(value=10)
    src._batch_names = ("LAT",)
    src._batch_at = 5.0
    src._batch_raw = {"OLD": 1.0}

    short_hdr = _BatchHeader(
        dwSize=header_size - 1,
        dwVersion=1,
        dwID=obj_id,
        dwRequestID=10,
        dwObjectID=1,
        dwDefineID=1,
        dwFlags=0,
        dwentrynumber=1,
        dwoutof=1,
        dwDefineCount=1,
    )
    assert src._batch_heard(ctypes.pointer(short_hdr)) is False
    assert src._batch_raw == {"OLD": 1.0}

    buf = (ctypes.c_ubyte * (header_size + 8))()
    hdr = _BatchHeader.from_buffer(buf)
    hdr.dwSize = header_size + 7
    hdr.dwVersion = 1
    hdr.dwID = obj_id
    hdr.dwRequestID = 10
    hdr.dwDefineCount = 1
    ctypes.c_double.from_buffer(buf, header_size).value = 48.5
    ptr = ctypes.cast(buf, ctypes.POINTER(_BatchHeader))
    assert src._batch_heard(ptr) is True
    assert src._batch_at == 0.0
    assert src._batch_raw == {"OLD": 1.0}

    hdr.dwSize = header_size + 8
    assert src._batch_heard(ptr) is True
    assert src._batch_raw == {"LAT": pytest.approx(48.5)}
    assert src._batch_at > 0.0


def test_groundvehicles_dwsize_validation(monkeypatch):
    captured = []
    monkeypatch.setattr(
        gv, "install_dispatch", lambda _sim, handler: captured.append(handler) or ("k", handler)
    )
    veh = gv.SimVehicles(discover=False)
    assert veh._listen(object()) is True
    heard = captured[0]

    pose_calls: list[tuple[int, list[float]]] = []
    veh.on_pose_read = lambda req, vals: pose_calls.append((req, vals))
    veh._pose_reads[1] = ("veh1", handling.FUEL, [100.0])

    obj_header = ctypes.sizeof(gv._ObjectData)
    pose_buf = (ctypes.c_ubyte * (obj_header + 8))()
    pose = gv._ObjectData.from_buffer(pose_buf)
    pose.dwSize = obj_header + 7
    pose.dwVersion = 1
    pose.dwID = gv._RECV_SIMOBJECT_DATA
    pose.dwRequestID = 1
    ctypes.c_double.from_buffer(pose_buf, obj_header).value = 100.0
    pose_ptr = ctypes.cast(pose_buf, ctypes.POINTER(gv._Received))
    assert heard(pose_ptr) is False
    assert pose_calls == []

    pose.dwSize = obj_header + 8
    assert heard(pose_ptr) is True
    assert pose_calls == [(1, [100.0])]

    veh._probes[2] = "bus1"
    probe_buf = (ctypes.c_ubyte * (obj_header + 32))()
    probe = gv._ObjectData.from_buffer(probe_buf)
    probe.dwSize = obj_header + 31
    probe.dwVersion = 1
    probe.dwID = gv._RECV_SIMOBJECT_DATA
    probe.dwRequestID = 2
    assert heard(ctypes.cast(probe_buf, ctypes.POINTER(gv._Received))) is False
    assert 2 in veh._probes

    veh._pending[3] = "veh2"
    assigned_buf = (ctypes.c_ubyte * ctypes.sizeof(gv._AssignedObjectId))()
    assigned = gv._AssignedObjectId.from_buffer(assigned_buf)
    assigned.dwSize = ctypes.sizeof(gv._AssignedObjectId) - 1
    assigned.dwVersion = 1
    assigned.dwID = gv._assigned_message_id()
    assigned.dwRequestID = 3
    assert heard(ctypes.cast(assigned_buf, ctypes.POINTER(gv._Received))) is False
    assert 3 in veh._pending

    veh._packets[4] = 3
    exc_buf = (ctypes.c_ubyte * ctypes.sizeof(gv._Exception))()
    exc = gv._Exception.from_buffer(exc_buf)
    exc.dwSize = ctypes.sizeof(gv._Exception) - 1
    exc.dwVersion = 1
    exc.dwID = gv._exception_message_id()
    exc.dwSendID = 4
    assert heard(ctypes.cast(exc_buf, ctypes.POINTER(gv._Received))) is False
    assert 4 in veh._packets


def test_simaircraft_dwsize_validation(monkeypatch):
    captured = []
    monkeypatch.setattr(
        sa, "install_dispatch", lambda _sim, handler: captured.append(handler) or ("k", handler)
    )
    fake_sim = SimpleNamespace(
        hSimConnect=object(),
        dll=SimpleNamespace(AddToDataDefinition=lambda *_args: 0),
    )
    watcher = sa.SimAircraft()
    assert watcher.attach(fake_sim) is True
    heard = captured[0]

    seen_calls = []
    watcher.on_aircraft = lambda reply: seen_calls.append(reply.dwRequestID)

    msg_size = ctypes.sizeof(sa._ByTypeMessage)
    buf = (ctypes.c_ubyte * msg_size)()
    msg = sa._ByTypeMessage.from_buffer(buf)
    msg.dwSize = msg_size - 1
    msg.dwVersion = 1
    msg.dwID = sa._bytype_message_id()
    msg.dwRequestID = sa._REQ_SEEN
    ptr = ctypes.cast(buf, ctypes.POINTER(sa._Header))

    assert heard(ptr) is None
    assert seen_calls == []

    msg.dwSize = msg_size
    assert heard(ptr) is True
    assert seen_calls == [sa._REQ_SEEN]


def test_xplane_read_coerces_optional_bool_and_int_fields():
    assert "hydraulic_pump_on" in _STATE_BOOL_FIELDS
    assert "starter_active" in _STATE_BOOL_FIELDS
    assert "apu_on" in _STATE_BOOL_FIELDS
    assert "autobrake_pos" in _STATE_INT_FIELDS
    assert "wiper_pos" in _STATE_INT_FIELDS

    src = XPlaneSource(discovery_s=0)
    try:
        src._model = "colimata_concorde"
        src._alias_factors = {"hydraulic_pump_on": 1.0}
        acf = "Aircraft/CONCORDE_FXP/CONCORDE_FXP.acf"
        src._values = {f"acf_path:{i}": float(ord(ch)) for i, ch in enumerate(acf)}
        # Colimata hydraulic_pump_on uses 2=ON, 0=OFF.
        src._values.update({
            "alias:hydraulic_pump_on": 0.0,
            "starter_active": 1.0,
            "apu_on": 0.0,
            "autobrake_pos": 2.6,
            "wiper_pos": 1.2,
        })
        state = src.read()
        assert state.hydraulic_pump_on is False
        assert state.starter_active is True
        assert state.apu_on is False
        assert state.autobrake_pos == 3 and type(state.autobrake_pos) is int
        assert state.wiper_pos == 1 and type(state.wiper_pos) is int

        src._values["alias:hydraulic_pump_on"] = 2.0
        assert src.read().hydraulic_pump_on is True
    finally:
        src._http.close()

    stock = XPlaneSource(discovery_s=0)
    try:
        stock._values = {"hydraulic_pump_on": 1.0}
        assert stock.read().hydraulic_pump_on is True
    finally:
        stock._http.close()


def test_xplane_subscribes_artstability_datarefs_in_extra():
    expected = {
        "acf_ASp_lo_rate": "sim/aircraft/artstability/acf_ASp_lo_rate",
        "acf_ASr_lo_rate": "sim/aircraft/artstability/acf_ASr_lo_rate",
        "acf_ASh_lo_rate": "sim/aircraft/artstability/acf_ASh_lo_rate",
        "acf_ASmaxp_lo": "sim/aircraft/artstability/acf_ASmaxp_lo",
        "acf_ASmaxr_lo": "sim/aircraft/artstability/acf_ASmaxr_lo",
        "acf_ASmaxh_lo": "sim/aircraft/artstability/acf_ASmaxh_lo",
        "acf_ASloV": "sim/aircraft/artstability/acf_ASloV",
        "acf_AShiV": "sim/aircraft/artstability/acf_AShiV",
        "art_stab_on": "sim/cockpit/switches/art_stab_on",
    }
    src = XPlaneSource(discovery_s=0)
    try:
        subs = dict(src._subscriptions)
        for key, path in expected.items():
            assert EXTRA[key] == path
            assert key not in DATAREFS
            assert subs[key] == path
            src._values[key] = 0.5
        # Reading state must not fail with AttributeError for EXTRA keys.
        assert src.read() is not None
    finally:
        src._http.close()


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_rotorcraft_adapter_rejects_non_finite_values(bad):
    with pytest.raises(ValueError):
        collective_unipolar_value(bad)
    with pytest.raises(ValueError):
        collective_signed_value(bad)

    sent = []
    assert send_collective(lambda ev, val: sent.append((ev, val)) or True, bad) is False
    assert sent == []

    writes = []
    director = SimpleNamespace(
        sim=SimpleNamespace(source="xplane"),
        write=lambda name, val: writes.append((name, val)) or True,
        send=lambda ev, val: sent.append((ev, val)) or True,
    )
    adapter = RotorcraftAdapter(director)
    assert adapter.thrust_vector(bad) is False
    assert writes == []
    assert sent == []


def test_source_is_xplane_checks_sim_source_attribute():
    assert source_is_xplane(SimpleNamespace(sim=SimpleNamespace(source="xplane"))) is True
    assert source_is_xplane(SimpleNamespace(sim=SimpleNamespace(source="simconnect"))) is False
    assert source_is_xplane(SimpleNamespace(sim=SimpleNamespace(), source="xplane")) is True
    assert source_is_xplane(SimpleNamespace(source="xplane")) is True


def test_xpnative_rolls_back_failed_roster_and_protects_assigned_slots():
    link = XPNativeTraffic(source=None)
    link._socket = object()
    link.on_frame = lambda: None
    link._send = lambda _pkt: False

    pos_a = {
        "callsign": "AAA",
        "type": "C172",
        "lat": 48.0,
        "lon": 11.0,
        "altitude_ft": 1500.0,
        "heading": 90.0,
    }
    pos_b = {
        "callsign": "BBB",
        "type": "C172",
        "lat": 48.1,
        "lon": 11.1,
        "altitude_ft": 1500.0,
        "heading": 90.0,
    }

    link.sync([pos_a])
    assert link._slots == {}
    assert link._assigned_at == {}
    assert link._roster == ()
    assert "_slot" not in pos_a

    # Existing _slots entries must stay reserved even if _roster is empty.
    link._slots["AAA"] = 1
    link._assigned_at["AAA"] = time.monotonic()
    link._send = lambda _pkt: True
    link.sync([pos_a, pos_b])
    assert link._slots["AAA"] == 1
    assert link._slots["BBB"] != 1


def test_xpweb_add_path_removes_stale_alias_mapping():
    src = XPlaneWebSource()
    try:
        src._dataref_ids = {"old/path/brake": 10, "new/path/brake": 20}
        src._web_add_path(5, "alias:parking_brake", "old/path/brake")
        assert src._web_paths["old/path/brake"] == [(5, "alias:parking_brake", None)]
        assert src._web_bases_by_id[10] == ["old/path/brake"]

        src._web_add_path(5, "alias:parking_brake", "new/path/brake")
        assert "old/path/brake" not in src._web_paths
        assert 10 not in src._web_bases_by_id
        assert src._web_paths["new/path/brake"] == [(5, "alias:parking_brake", None)]
        assert src._web_bases_by_id[20] == ["new/path/brake"]

        # Shared base keeps unrelated indices while dropping the reassigned index.
        src._web_add_path(6, "other", "new/path/brake")
        src._web_add_path(5, "alias:parking_brake", "old/path/brake")
        assert src._web_paths["new/path/brake"] == [(6, "other", None)]
        assert 20 in src._web_bases_by_id
        assert src._web_paths["old/path/brake"] == [(5, "alias:parking_brake", None)]
    finally:
        src._http.close()


def test_xpcontrols_anti_ice_scale_and_bipolar_elevator_trim():
    assert "GENERAL ENG ANTI ICE POSITION:1" not in WRITABLE
    assert TRIMS["ELEVATOR_TRIM_SET"] == (
        "sim/cockpit2/controls/elevator_trim", -16383.0, 16383.0
    )

    writes: list[tuple[str, float]] = []
    fake = SimpleNamespace(
        connected=True,
        _lock=threading.Lock(),
        _values={},
        _dref=lambda path, value: writes.append((path, value)) or True,
        _command=lambda _cmd: True,
    )
    controls = XPlaneControls(fake)

    assert controls.set_variable("GENERAL ENG ANTI ICE POSITION:1", 100.0, unit="percent")
    assert writes[-3] == ("sim/cockpit2/engine/actuators/carb_heat_ratio[0]", pytest.approx(1.0))
    assert controls.set_variable("GENERAL ENG ANTI ICE POSITION:1", 50.0, unit="percent")
    assert writes[-3] == ("sim/cockpit2/engine/actuators/carb_heat_ratio[0]", pytest.approx(0.5))
    assert controls.set_variable("GENERAL ENG ANTI ICE POSITION:1", 1.0, unit="percent")
    assert writes[-3] == ("sim/cockpit2/engine/actuators/carb_heat_ratio[0]", pytest.approx(0.01))
    assert controls.set_variable("GENERAL ENG ANTI ICE POSITION:1", 1.0, unit="bool")
    assert writes[-3] == ("sim/cockpit2/engine/actuators/carb_heat_ratio[0]", pytest.approx(1.0))
    assert controls.set_variable("GENERAL ENG ANTI ICE POSITION:1", 1.0)
    assert writes[-3] == ("sim/cockpit2/engine/actuators/carb_heat_ratio[0]", pytest.approx(1.0))
    assert controls.set_variable("GENERAL ENG ANTI ICE POSITION:1", 50.0)
    assert writes[-3] == ("sim/cockpit2/engine/actuators/carb_heat_ratio[0]", pytest.approx(0.5))

    assert not controls.set_variable("GENERAL ENG ANTI ICE POSITION:1", 2.0, unit="bool")
    assert not controls.set_variable("GENERAL ENG ANTI ICE POSITION:1", 101.0)
    assert not controls.set_variable("GENERAL ENG ANTI ICE POSITION:1", -1.0)

    writes.clear()
    assert controls.send(b"ELEVATOR_TRIM_SET", -16383)
    assert writes[-1] == ("sim/cockpit2/controls/elevator_trim", pytest.approx(-1.0))
    assert controls.send(b"ELEVATOR_TRIM_SET", 0)
    assert writes[-1] == ("sim/cockpit2/controls/elevator_trim", pytest.approx(0.0))
    assert controls.send(b"ELEVATOR_TRIM_SET", 16383)
    assert writes[-1] == ("sim/cockpit2/controls/elevator_trim", pytest.approx(1.0))
    assert controls.send(b"ELEVATOR_TRIM_SET", 8191)
    assert writes[-1] == ("sim/cockpit2/controls/elevator_trim", pytest.approx(8191.0 / 16383.0))


def test_mobiflight_register_keeps_monotonic_slot_indices_on_send_failure():
    fake_dll = SimpleNamespace(
        SimConnect_AddToClientDataDefinition=lambda *_args: 0,
        SimConnect_RequestClientData=lambda *_args: 0,
    )
    bridge = lvars.MobiFlightBridge(dll=fake_dll, handle=object())
    bridge._ready = True
    bridge._send = lambda cmd: "L:B)" not in cmd

    assert bridge.register(["A", "B", "C"]) is False
    assert bridge._registered == ["A", "B", "C"]

    assert bridge.register(["C", "D"]) is True
    assert bridge._registered == ["A", "B", "C", "D"]

    for slot, expected in ((2, 3.5), (3, 7.25)):
        msg = lvars._ClientData()
        msg.dwSize = lvars._PAYLOAD_AT + lvars.VALUE_SIZE
        msg.dwRequestID = lvars._REQ_LVAR_BASE + slot
        payload = struct.pack("<f", expected)
        for i, byte in enumerate(payload):
            msg.data[i] = byte
        bridge._heard(msg)

    assert bridge._values["C"] == pytest.approx(3.5)
    assert bridge._values["D"] == pytest.approx(7.25)
    assert "B" not in bridge._values


def test_groundvehicles_holds_serial_lock_across_send_and_last_packet():
    lock_states: list[tuple[str, bool]] = []
    packet_counter = [100]

    def create_obj(*_args):
        lock_states.append(("create", _is_serial_locked()))
        return 0

    def set_data(*_args):
        lock_states.append(("pose", _is_serial_locked()))
        return 0

    def last_packet(_handle, out_ptr):
        lock_states.append(("packet", _is_serial_locked()))
        packet_counter[0] += 1
        ctypes.cast(out_ptr, ctypes.POINTER(ctypes.c_uint32)).contents.value = packet_counter[0]
        return 0

    veh = gv.SimVehicles(discover=False)
    veh._dll = SimpleNamespace(
        AICreateSimulatedObject=create_obj,
        SetDataOnSimObject=set_data,
        GetLastSentPacketID=last_packet,
    )
    veh._handle = object()
    veh._listed = ["ASO_FuelTruck01_White"]
    veh.titles = {handling.FUEL: ("ASO_FuelTruck01_White",)}

    veh._create(
        {"id": "f1", "kind": handling.FUEL, "lat": 48.0, "lon": 11.0, "heading": 90.0},
        now=1.0,
    )
    assert veh._packets[101] == veh._next_request

    veh._pose_ready = True
    veh._objects["f1"] = 42
    veh._pose("f1", {"kind": handling.FUEL, "pose": {"FUELTRUCK HOSE DEPLOYED": 100.0}}, now=2.0)
    assert veh._pose_packets[102] == "f1"

    assert lock_states == [
        ("create", True),
        ("packet", True),
        ("pose", True),
        ("packet", True),
    ]
