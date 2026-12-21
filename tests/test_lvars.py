"""Tests for MeridianWasmBridge seq/PING framing, InputEventBridge, and setup wiring."""

from __future__ import annotations

import struct
from types import SimpleNamespace
from unittest.mock import Mock

from meridianatc.integrations.lvars import (
    MESSAGE_SIZE,
    InputEventBridge,
    MeridianWasmBridge,
)
from meridianatc.sim.source import SimConnectSource
from meridianatc.sim.state import AircraftState


def test_wasm_bridge_pack_unpack_seq_framing():
    packed = MeridianWasmBridge.pack_command(42, b"RPN:1 (>L:FOO)")
    assert len(packed) == MESSAGE_SIZE
    assert struct.unpack_from("<I", packed, 0)[0] == 42
    assert packed[4:].startswith(b"RPN:1 (>L:FOO)")

    resp = struct.pack("<I", 42) + b"PONG:0.4.0\x00extra"
    resp = resp.ljust(MESSAGE_SIZE, b"\x00")
    seq, text = MeridianWasmBridge.unpack_response(resp)
    assert seq == 42
    assert text == "PONG:0.4.0"


def test_wasm_bridge_ping_and_rpn_wait_reply():
    bridge = MeridianWasmBridge()
    bridge._ready = True
    sent_packets: list[bytes] = []

    def fake_send_packet(payload: bytes):
        bridge._seq += 1
        seq = bridge._seq
        sent_packets.append(bridge.pack_command(seq, payload))
        if payload == b"PING":
            bridge._responses[seq] = "PONG:0.4.0"
        elif payload.startswith(b"RPN:"):
            bridge._responses[seq] = "OK:1"
        return True, seq

    bridge._send_packet = fake_send_packet
    assert bridge.ping(timeout=0.05) is True
    assert bridge.execute_rpn("1 (>L:TEST_SW)", wait_reply=True, timeout=0.05) is True
    assert b"RPN:1 (>L:TEST_SW)" in sent_packets[1]


def test_input_event_bridge_enum_get_and_set():
    bridge = InputEventBridge()
    bridge._ready = True
    bridge._dll = Mock()
    bridge._dll.SimConnect_SetInputEvent.return_value = 0
    bridge._handle = object()

    # Enum body: dwRequestID(4), dwArraySize(4), dwEntryNumber(4), dwOutOf(4) + entry: Name(64), Hash(8), eType(4)
    entry_name = b"AS1000_PFD_RANGE_INC".ljust(64, b"\x00")
    entry = entry_name + struct.pack("<QI", 0xDEADBEEF12345678, 0)
    body = struct.pack("<IIII", 1, 1, 0, 1) + entry
    bridge._handle_enum(body)

    assert bridge._hashes["AS1000_PFD_RANGE_INC"] == 0xDEADBEEF12345678
    assert bridge.write("B:AS1000_PFD_RANGE_INC", 1.0) is True
    assert bridge.write("AS1000_PFD_RANGE_INC", 1.0) is True
    bridge._dll.SimConnect_SetInputEvent.assert_called()

    # Subscribe update sets float cache
    sub_body = struct.pack("<QI", 0xDEADBEEF12345678, 0) + struct.pack("<d", 42.5)
    bridge._handle_subscribe(sub_body)
    assert bridge.read(["AS1000_PFD_RANGE_INC"]) == {"AS1000_PFD_RANGE_INC": 42.5}


def test_simconnect_source_alias_resolution_and_rpn_routing():
    src = SimConnectSource()
    src._connected = True
    src._model = "fenix_a320"
    wasm = Mock()
    wasm.available = True
    wasm.can_write = True
    wasm.execute_rpn.return_value = True
    wasm.write.return_value = True
    src.set_wasm_bridge(wasm)

    iev = Mock()
    iev.available = True
    iev.can_write = True
    iev.write.return_value = True
    src.set_input_event_bridge(iev)

    assert src.execute_rpn("1 (>H:Test)") is True
    wasm.execute_rpn.assert_called_with("1 (>H:Test)")

    assert src.set_variable("B:LIGHTING_LANDING_1", 1.0) is True
    iev.write.assert_called_with("B:LIGHTING_LANDING_1", 1.0)
    assert isinstance(src._unwritable, set)


def test_engine_attach_msfs_bridges_wires_wasm_and_input_events(monkeypatch):
    from meridianatc.engine import Engine

    eng = Engine.__new__(Engine)
    eng.config = SimpleNamespace(sim=SimpleNamespace(simulator="msfs", simconnect_dll=""))
    eng.state = AircraftState(connected=True, source="simconnect")
    eng.source = SimConnectSource()
    wasm = SimpleNamespace(available=True, can_write=True, set_com_standby_hz=Mock())
    iev = SimpleNamespace(available=True, can_write=True)
    monkeypatch.setattr("meridianatc.integrations.lvars.open_wasm_bridge", lambda *a, **k: wasm)
    monkeypatch.setattr("meridianatc.integrations.lvars.open_input_event_bridge", lambda *a, **k: iev)

    eng.attach_msfs_bridges()
    assert eng.source._wasm_bridge is wasm
    assert eng.source._input_event_bridge is iev


def test_route_command_send_does_not_deadlock_on_the_shared_condition_lock():
    import threading

    class FakeDll:
        def SimConnect_SetClientData(self, *args):
            return 0

    bridge = MeridianWasmBridge(dll=FakeDll(), handle=object())
    bridge._ready = True
    bridge._route_ready = True
    got = []
    worker = threading.Thread(
        target=lambda: got.append(bridge._send_route_packet(b"ROUTE")),
        daemon=True)
    worker.start()
    worker.join(timeout=1.0)
    assert not worker.is_alive()
    assert got and got[0][0] is True


def test_planned_route_reply_is_matched_to_the_request_and_consumed_once():
    bridge = MeridianWasmBridge()
    packet = b"packet"

    def fake_send(payload: bytes):
        bridge._seq += 1
        return True, bridge._seq

    bridge._send_route_packet = fake_send
    assert bridge.request_planned_route() is True
    assert bridge.planned_route_reply() is None
    bridge._route_packets[1] = packet
    assert bridge.planned_route_reply() == packet
    assert bridge.planned_route_reply() is None
