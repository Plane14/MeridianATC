"""Contract tests for MSFS radio decoding, B: routing, WASM bounds, and panel/EFB APIs."""

from __future__ import annotations

import ctypes
from pathlib import Path

import pytest

from meridianatc.integrations.lvars import (
    _PAYLOAD_AT,
    _RECV_CLIENT_DATA,
    _REQ_WASM_RESP,
    MeridianWasmBridge,
)
from meridianatc.sim.source import SimConnectSource, decode_nav_frequency

ROOT = Path(__file__).resolve().parents[1]


def test_decode_nav_frequency_separates_ndb_khz_and_decodes_vor_bcd16():
    assert decode_nav_frequency(120.0) == pytest.approx(0.12)
    assert decode_nav_frequency(112.4) == pytest.approx(112.4)
    assert decode_nav_frequency(112400.0) == pytest.approx(112.4)
    assert decode_nav_frequency(112_400_000.0) == pytest.approx(112.4)
    assert decode_nav_frequency(0x0800) == pytest.approx(108.0)
    assert decode_nav_frequency(0x1795) == pytest.approx(117.95)


def test_com_tolerance_distinguishes_adjacent_833_channels():
    src = SimConnectSource()
    src._COM_VARIABLES = {(1, False): "COM_ACTIVE_FREQUENCY:1"}
    src._get_live = lambda _name: 119.115
    assert not src._reads((1, False), 119.105)
    assert src._reads((1, False), 119.115)


def test_b_var_never_falls_through_to_simconnect_request():
    src = SimConnectSource()
    src._connected = True
    src._sim = object()  # Would fail if Request() were attempted.

    class StubInputEvents:
        available = True

        def __init__(self):
            self.writes = []

        def write(self, name, value):
            self.writes.append((name, value))
            return True

    ie = StubInputEvents()
    src.set_input_event_bridge(ie)
    assert src.set_variable("B:LIGHTING_LANDING_1", 1.0)
    assert ie.writes == [("B:LIGHTING_LANDING_1", 1.0)]
    assert "B:LIGHTING_LANDING_1" not in src._unwritable


def test_wasm_pump_respects_short_dwsize():
    class ShortMsg(ctypes.Structure):
        _pack_ = 1
        _fields_ = [
            ("dwSize", ctypes.c_uint32),
            ("dwVersion", ctypes.c_uint32),
            ("dwID", ctypes.c_uint32),
            ("dwRequestID", ctypes.c_uint32),
            ("dwObjectID", ctypes.c_uint32),
            ("dwDefineID", ctypes.c_uint32),
            ("dwFlags", ctypes.c_uint32),
            ("dwentrynumber", ctypes.c_uint32),
            ("dwoutof", ctypes.c_uint32),
            ("dwDefineCount", ctypes.c_uint32),
            ("data", ctypes.c_ubyte * 16),
        ]

    msg = ShortMsg()
    msg.dwSize = _PAYLOAD_AT + 2  # Shorter than 4-byte sequence header.
    msg.dwID = _RECV_CLIENT_DATA
    msg.dwRequestID = _REQ_WASM_RESP

    class FakeDll:
        def __init__(self):
            self.done = False

        def SimConnect_GetNextDispatch(self, _h, data_ptr, size_ptr):
            if self.done:
                return 1
            self.done = True
            addr = ctypes.addressof(msg)
            ctypes.memmove(data_ptr, ctypes.byref(ctypes.c_void_p(addr)), ctypes.sizeof(ctypes.c_void_p))
            ctypes.cast(size_ptr, ctypes.POINTER(ctypes.c_uint32)).contents.value = msg.dwSize
            return 0

    bridge = MeridianWasmBridge(dll=FakeDll(), handle=ctypes.c_void_p(1))
    assert bridge.pump_once()
    assert bridge._responses == {}


def test_panel_and_efb_api_contracts_match_server():
    panel_js = (ROOT / "msfs/package/html_ui/InGamePanels/WilcoATC/WilcoATC.js").read_text(encoding="utf-8")
    efb_js = (ROOT / "msfs/package/html_ui/efb_ui/efb_apps/MeridianATC/MeridianATC.js").read_text(encoding="utf-8")
    for text in (panel_js, efb_js):
        assert "{ answer:" in text
        assert "{ response:" not in text
    assert "/api/frequencies?ident=" in efb_js
    assert "data.stations" in efb_js
    assert "standby: true, radio: 1" in efb_js
    assert "window.EFB_API.use(" in efb_js
    assert "EFB_API.registerApp" not in efb_js
    assert "coui://html_ui/icons/toolbar/ICON_TOOLBAR_MERIDIANATC.svg" in efb_js
