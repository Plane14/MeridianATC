"""Tests for MeridianATC-XP v0.3.0 (protocol v2, chunking, TCAS observer, bridge fast paths)."""

from __future__ import annotations

import json
import time

from test_xptraffic import FakePlugin, eventually

from meridianatc.integrations.xpobserved import parse_tcas_packet
from meridianatc.integrations.xptraffic import XPlaneTraffic
from meridianatc.sim.xplane import XPlaneSource


def test_parse_tcas_packet_filters_invalid_and_normalizes():
    pkt = {
        "v": 2, "t": "tcas",
        "ac": [
            {"slot": 1, "mode_s": 0x400123, "id": "BAW123", "type": "a320",
             "lat": 51.47, "lon": -0.45, "alt_ft": 3500.0, "hdg": 450.0,
             "gs_kt": 210.0, "vs_fpm": -700.0, "gnd": False},
            {"slot": 0, "mode_s": 0x111111, "lat": 51.0, "lon": 0.0, "alt_ft": 0},  # ownship skipped
            {"slot": 2, "mode_s": 0x400456, "lat": 95.0, "lon": 0.0, "alt_ft": 1000},  # bad lat skipped
        ],
    }
    obs = parse_tcas_packet(pkt, received_at=100.0)
    assert len(obs) == 1
    assert obs[0].callsign == "BAW123"
    assert obs[0].type == "A320"
    assert obs[0].heading == 90.0
    rec = obs[0].to_record()
    assert rec["source"] == "tcas" and rec["mode_s"] == 0x400123


def test_v2_capability_chunking_and_inbound_packets():
    peer = FakePlugin()
    link = XPlaneTraffic(port=peer.port)
    try:
        assert link.attach()
        peer.status(protocol=2, capabilities=["telemetry", "tcas", "fms_load", "weather_at", "ground_op", "overlay", "chunk"])
        eventually(lambda: link.supports_v2)

        assert link.send_dref("sim/cockpit2/radios/actuators/com1_frequency_hz_833", 118100, kind="int")
        assert link.send_command("sim/radios/com1_standy_flip")
        assert link.send_ground_op("pushback_plan")
        assert link.send_overlay(show=True, freq="118.100", station="Tower", status="Ready", lines=["Line 1"], actions=["Ready"])
        qid = link.request_weather_at(48.35, 11.78, 453.0)
        assert qid == 1

        # Large fms_load > 8192 bytes automatically sends chunk packets
        big_fms = "I\n1100 Version\n" + ("11 ABCDE 0 48.1 11.2\n" * 500)
        assert len(big_fms) > 8192
        assert link.send_fms_load(big_fms, device=0)
        eventually(lambda: any(m.get("t") == "chunk" for m in peer.messages))

        # Reassemble inbound v2 chunked tcas packet + telemetry + overlay_action + weather_at
        tcas_wire = json.dumps({
            "v": 2, "t": "tcas",
            "ac": [{"slot": 1, "mode_s": 123456, "id": "DLH1", "type": "A20N",
                    "lat": 48.35, "lon": 11.78, "alt_ft": 1500.0, "hdg": 260.0,
                    "gs_kt": 140.0, "vs_fpm": -600.0, "gnd": False}],
        })
        mid = len(tcas_wire) // 2
        peer.socket.sendto(json.dumps({"v": 2, "t": "chunk", "id": 9, "i": 1, "n": 2, "d": tcas_wire[mid:]}).encode(), peer.peer)
        peer.socket.sendto(json.dumps({"v": 2, "t": "chunk", "id": 9, "i": 0, "n": 2, "d": tcas_wire[:mid]}).encode(), peer.peer)
        peer.socket.sendto(json.dumps({"v": 2, "t": "telemetry", "lat": 48.35, "lon": 11.78, "alt_ft": 1486.0}).encode(), peer.peer)
        peer.socket.sendto(json.dumps({"v": 2, "t": "weather_at", "id": qid, "ok": True, "vis_m": 9999.0}).encode(), peer.peer)
        peer.socket.sendto(json.dumps({"v": 2, "t": "overlay_action", "action": "Ready"}).encode(), peer.peer)

        eventually(lambda: len(link.observed_tcas()) == 1)
        assert link.latest_telemetry()["alt_ft"] == 1486.0
        assert link.weather_at(qid)["vis_m"] == 9999.0
        assert link.pop_overlay_actions() == ["Ready"]
    finally:
        link.detach()
        peer.close()


def test_xplane_source_prefers_v2_plugin_bridge_and_falls_back():
    src = XPlaneSource()
    src._socket = object()
    src._peer = ("127.0.0.1", 49000)
    src._answered.set()
    src._last_packet = time.monotonic()

    class StubBridge:
        supports_v2 = True
        def __init__(self):
            self.calls = []
        def send_dref(self, path, val):
            self.calls.append(("dref", path, val))
            return True
        def send_command(self, cmd):
            self.calls.append(("cmd", cmd))
            return True
        def send_ground_op(self, op, direction="", heading=None, confirm=False):
            self.calls.append(("ground", op, direction, heading, confirm))
            return True
        def send_fms_load(self, text, device=0):
            self.calls.append(("fms", device, len(text) > 0))
            return True

    bridge = StubBridge()
    src.set_plugin_bridge(bridge)
    assert src._dref("sim/test", 1.0)
    assert src._command("sim/cmd")
    assert src.pushback()
    assert ("dref", "sim/test", 1.0) in bridge.calls
    assert ("cmd", "sim/cmd") in bridge.calls
    assert ("ground", "pushback_start", "", None, True) in bridge.calls
