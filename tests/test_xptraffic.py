"""Traffic sender contract exercised against a real localhost UDP peer."""

from __future__ import annotations

import json
import socket
import threading
import time
from unittest.mock import Mock

import pytest

from meridianatc import xplane_plugin
from meridianatc.config import Config
from meridianatc.integrations.xptraffic import XPlaneTraffic, aircraft_packet
from meridianatc.sim.state import AircraftState


def eventually(predicate, timeout=2):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        threading.Event().wait(.005)
    assert predicate()


class FakePlugin:
    def __init__(self):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(("127.0.0.1", 0))
        self.socket.settimeout(.02)
        self.port = self.socket.getsockname()[1]
        self.messages = []
        self.drawn = []
        self.unmatched = []
        self.models = 100
        self.reply = True
        self.peer = None
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def status(self, **overrides):
        status = {"v": 1, "t": "status", "plugin": "MeridianATC-XP", "version": "0.1.0",
                  "xpmp2": "3.7.0", "xplane": 120400, "csl_models": self.models,
                  "aircraft": len(self.drawn) + len(self.unmatched),
                  "drawn": list(self.drawn), "unmatched": list(self.unmatched)}
        status.update(overrides)
        if self.peer:
            self.socket.sendto(json.dumps(status).encode(), self.peer)

    def run(self):
        while not self.stop.is_set():
            try:
                wire, self.peer = self.socket.recvfrom(65536)
                packet = json.loads(wire)
                self.messages.append(packet)
                if self.reply and packet["t"] in ("hello", "traffic"):
                    self.status()
            except TimeoutError:
                continue
            except OSError:
                break

    def close(self):
        self.stop.set()
        self.thread.join(1)
        self.socket.close()


@pytest.fixture
def plugin():
    peer = FakePlugin()
    try:
        yield peer
    finally:
        peer.close()


@pytest.fixture
def link(plugin):
    sender = XPlaneTraffic(port=plugin.port)
    try:
        assert sender.attach()
        yield sender
    finally:
        sender.detach()


def position(callsign="DLH4AB", **extra):
    return dict(callsign=callsign, type="A320", operator="DLH", registration="D-AIAB",
                lat=48.1, lon=11.7, altitude_ft=12000, heading=359,
                ground_speed_kt=250, vertical_rate_fpm=600, on_ground=False,
                phase="departed", **extra)


def snapshots(plugin):
    return [p for p in plugin.messages if p["t"] == "traffic"]


def test_snapshot_and_confirmation(plugin, link):
    assert link.available and link.drawing and link.count == 0
    link.sync([position(pitch=2, roll=3, squawk="4321", gear=.2, flaps=.1,
                        lights={"taxi": 1, "land": 0})])
    eventually(lambda: len(snapshots(plugin)) == 1)
    packet = snapshots(plugin)[0]
    assert packet["v"] == 1 and packet["seq"] == 0
    assert packet["ac"] == [{"id": "DLH4AB", "type": "A320", "op": "DLH", "livery": "",
        "reg": "D-AIAB", "lat": 48.1, "lon": 11.7, "alt_ft": 12000, "hdg": 359,
        "pitch": 2, "roll": 3, "gs_kt": 250, "vs_fpm": 600, "gnd": False,
        "gear": .2, "flaps": .1, "lights": {"taxi": 1, "land": 0, "bcn": 1, "strb": 1, "nav": 1},
        "squawk": "4321", "phase": "departed", "rollout": False,
        "spoilers": 0.0, "reversers": False}]
    assert not link.has("DLH4AB") and not link.failed("DLH4AB")
    plugin.drawn = ["DLH4AB", "NOTOURS"]
    plugin.status()
    eventually(lambda: link.has("DLH4AB"))
    assert link.count == 1 and not link.has("NOTOURS") and not link.failed("DLH4AB")
    link.sync([])
    eventually(lambda: len(snapshots(plugin)) == 2)
    assert snapshots(plugin)[-1]["ac"] == [] and snapshots(plugin)[-1]["seq"] == 1
    assert not link.has("DLH4AB") and not link.failed("DLH4AB") and link.count == 0


def test_snapshot_carries_track_when_it_differs_from_the_nose():
    """A pushback moves tail-first and an aeroplane in a crosswind moves
    off its nose. The renderer needs the ground track beside the heading,
    or its extrapolation drives along the nose."""
    pushing = position()
    pushing.update(ground_speed_kt=5, on_ground=True, heading=90, track=270)
    packet = aircraft_packet(pushing)
    assert packet["trk"] == 270
    forward = position()
    forward.update(ground_speed_kt=5, on_ground=True, heading=90, track=90)
    nose = aircraft_packet(forward)
    assert "trk" not in nose


def test_limit_and_datagram_bound(plugin, link):
    link.limit = 2
    link.sync([position("ONE"), position("TWO"), position("THREE")])
    eventually(lambda: len(snapshots(plugin)) == 1)
    assert [a["id"] for a in snapshots(plugin)[0]["ac"]] == ["ONE", "TWO"]
    link.limit = 0
    link.sync([position()])
    eventually(lambda: len(snapshots(plugin)) == 2)
    assert snapshots(plugin)[-1]["ac"] == []
    link.limit = 512
    link.sync([position(str(i), livery="X" * 128) for i in range(512)])
    eventually(lambda: len(snapshots(plugin)) == 3)
    assert 0 < len(snapshots(plugin)[-1]["ac"]) < 512
    assert len(json.dumps(snapshots(plugin)[-1], separators=(",", ":")).encode()) <= 65507


def test_unmatched_timeout_and_recovery(plugin, link):
    link.sync([position("BAD"), position("LATE")])
    eventually(lambda: len(snapshots(plugin)) == 1)
    plugin.unmatched = ["BAD"]
    plugin.status()
    eventually(lambda: link.failed("BAD"))
    assert not link.failed("LATE") and not link.has("BAD")
    link._wanted["LATE"] -= link.ANSWER_WITHIN_S + 1
    assert link.failed("LATE")
    plugin.drawn = ["LATE"]
    plugin.status()
    eventually(lambda: link.has("LATE"))
    assert not link.failed("LATE")
    link._last_status -= link.STATUS_WITHIN_S + 1
    assert not link.available and not link.drawing and not link.has("LATE")
    assert link.refused and link.count == 0
    plugin.status()
    eventually(lambda: link.available)


def test_hello_detach_and_compatibility(plugin, link):
    assert plugin.messages[0] == {"v": 1, "t": "hello"}
    link._last_hello -= link.HELLO_EVERY_S + 1
    link.on_frame()
    eventually(lambda: len([p for p in plugin.messages if p["t"] == "hello"]) == 2)
    assert link.object_id("X") is None and link.objects_of("X") == []
    assert link.read_position("X") is None and link.height_above_ground("X") is None
    assert link.resting_pitch("X") == 0 and link.title_of("X") == link.livery_of("X") == ""
    assert link.level_of("X") == link.target_level("X") == ""
    assert not link.swapping("X")
    # Unanswered match questions are not yet a mismatch.
    assert link.has_detailed("A320", "DLH")
    assert link.livery_matches("A320", "DLH", "X")
    assert "CSL models" in link.describe()
    link.detach()
    eventually(lambda: plugin.messages[-1]["t"] == "clear")
    assert not link.available and not link.drawing and not link.refused and link.count == 0
    assert not link.has("X") and not link.failed("X")
    link.detach()


def test_no_plugin_and_disabled(plugin):
    plugin.reply = False
    sender = XPlaneTraffic(port=plugin.port, timeout_s=.02)
    try:
        assert not sender.available and not sender.drawing and not sender.attach()
        assert not sender.refused
        sender._attached_at -= sender.STATUS_WITHIN_S + 1
        assert sender.refused
        sender.sync([position()])
        sender._wanted["DLH4AB"] -= sender.ANSWER_WITHIN_S + 1
        assert sender.failed("DLH4AB") and not sender.has("DLH4AB")
    finally:
        sender.detach()
    disabled = XPlaneTraffic(enabled=False, port=plugin.port)
    assert not disabled.attach() and not disabled.refused and "off" in disabled.describe()
    remote = XPlaneTraffic(host="192.0.2.1", timeout_s=0)
    assert not remote.attach() and not remote.available
    remote.detach()


def test_invalid_status_is_ignored(plugin, link):
    plugin.reply = False
    link.on_frame()
    link._last_status = float("-inf")
    for bad in ({"v": 2}, {"v": True}, {"plugin": "other"}, {"drawn": "X"},
                {"unmatched": [None]}, {"csl_models": -1}, {"aircraft": True}, {"version": 1}):
        plugin.status(**bad)
    plugin.socket.sendto(b"not json", plugin.peer)
    alien = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        alien.sendto(json.dumps({"v": 1, "t": "status", "plugin": "MeridianATC-XP",
            "version": "0.1.0", "xpmp2": "3.7.0", "xplane": 120400,
            "csl_models": 100, "aircraft": 0, "drawn": [], "unmatched": []}).encode(), plugin.peer)
    finally:
        alien.close()
    threading.Event().wait(.02)
    link.on_frame()
    assert not link.available
    plugin.status()
    eventually(lambda: link.available)
    plugin.models = 0
    plugin.status()
    eventually(lambda: link.refused)
    assert link.available and not link.drawing


def test_motion_and_phase_defaults():
    p = position(motion={"lat": 48.12345678, "lon": 11.7654321, "alt": 4500.2,
                         "heading": 361, "gs": 180.4, "vs": -800.2, "on_ground": False})
    p["phase"] = "final"
    a = aircraft_packet(p)
    assert (a["lat"], a["lon"], a["alt_ft"], a["hdg"], a["gs_kt"], a["vs_fpm"]) == (
        48.12345678, 11.7654321, 4500.2, 1, 180.4, -800.2)
    assert a["gear"] == 1 and a["flaps"] == 1 and a["lights"]["land"] == 1
    p = position()
    p.update(phase="parked", on_ground=True, ground_speed_kt=0)
    a = aircraft_packet(p)
    assert a["gnd"] and a["gear"] == 1 and not any(a["lights"].values())
    p.update(phase="taxi", ground_speed_kt=15)
    assert aircraft_packet(p)["lights"]["taxi"] == 1


@pytest.mark.parametrize("extra", [{"lat": float("nan")}, {"type": "TOOLONG"},
    {"squawk": "8888"}, {"lights": {"taxi": .5}}, {"gear": 2}, {"callsign": ""},
    {"lights": "bad"}, {"motion": "bad"}])
def test_invalid_positions(extra, plugin, link):
    p = position()
    p.update(extra)
    with pytest.raises(ValueError):
        aircraft_packet(p)
    link.sync([p])
    eventually(lambda: len(snapshots(plugin)) == 1)
    assert snapshots(plugin)[0]["ac"] == []


def test_route_overlay(plugin, link):
    assert link.route([(48.1, 11.2), (48.2, 11.3)])
    eventually(lambda: any(p["t"] == "route" for p in plugin.messages))
    packet = [p for p in plugin.messages if p["t"] == "route"][-1]
    assert packet == {"v": 1, "t": "route", "on": 1,
                      "pts": [[48.1, 11.2], [48.2, 11.3]]}
    assert link.route([], on=False)
    eventually(lambda: any(p["t"] == "route" and not p["on"]
                           for p in plugin.messages))
    # Invalid coordinates are refused, never sent.
    assert not link.route([(91.0, 0.0)])
    assert not link.route([(48.0, float("nan"))])


def test_metar_request_and_answer(plugin, link):
    assert link.metar("LPPR") is None        # asked, no answer yet
    eventually(lambda: any(p["t"] == "metar" and p["icao"] == "LPPR"
                           for p in plugin.messages))
    plugin.socket.sendto(json.dumps(
        {"v": 1, "t": "metar", "icao": "LPPR",
         "metar": "LPPR 010000Z 00000KT CAVOK 18/12 Q1020"}).encode(),
        plugin.peer)
    eventually(lambda: link.metar("LPPR") is not None)
    assert link.metar("LPPR") == "LPPR 010000Z 00000KT CAVOK 18/12 Q1020"
    # An empty answer -- the sim not in real-weather mode -- is a real
    # answer too, read as no text and not re-asked inside the clock.
    plugin.socket.sendto(json.dumps(
        {"v": 1, "t": "metar", "icao": "EGLL", "metar": ""}).encode(),
        plugin.peer)
    # The reply is only recorded once a call drains the socket.
    eventually(lambda: link.metar("EGLL") is None and "EGLL" in link._metars)
    # Malformed replies are ignored.
    plugin.socket.sendto(json.dumps(
        {"v": 1, "t": "metar", "icao": 5, "metar": "x"}).encode(),
        plugin.peer)
    plugin.socket.sendto(b"not json", plugin.peer)
    threading.Event().wait(.05)
    link.on_frame()
    assert link.metar("LPPR") == "LPPR 010000Z 00000KT CAVOK 18/12 Q1020"
    assert link.metar("") is None


def test_taxi_route_overlay_and_plugin_metar(plugin, link):
    pytest.importorskip("scipy")
    from types import SimpleNamespace

    from meridianatc import engine as module
    from meridianatc.atc.session import Phase

    engine = module.Engine.__new__(module.Engine)
    engine.simtraffic = link
    engine.session = SimpleNamespace(
        phase=Phase.TAXI_OUT, taxi_path=[(48.0, 11.0), (48.1, 11.1)])
    engine._taxi_route_overlay()
    eventually(lambda: any(p["t"] == "route" for p in plugin.messages))
    # The same route is not re-sent inside the keep-alive clock.
    engine._taxi_route_overlay()
    assert len([p for p in plugin.messages if p["t"] == "route"]) == 1
    # A changed route goes at once; out of taxi it is withdrawn.
    engine.session.taxi_path = [(48.0, 11.0), (48.2, 11.2)]
    engine._taxi_route_overlay()
    eventually(lambda: len([p for p in plugin.messages
                            if p["t"] == "route"]) == 2)
    engine.session.phase = Phase.ENROUTE
    engine._taxi_route_overlay()
    eventually(lambda: any(p["t"] == "route" and not p["on"]
                           for p in plugin.messages))

    # The plugin's own METAR, for the ATIS: asked, then answered.
    assert engine._plugin_metar("LPPR") is None
    eventually(lambda: any(p["t"] == "metar" and p["icao"] == "LPPR"
                           for p in plugin.messages))
    plugin.socket.sendto(json.dumps(
        {"v": 1, "t": "metar", "icao": "LPPR",
         "metar": "LPPR 010000Z 00000KT CAVOK 18/12 Q1020"}).encode(),
        plugin.peer)
    eventually(lambda: link.metar("LPPR") is not None)
    sample = engine._plugin_metar("LPPR")
    assert sample.source == "metar" and sample.station == "LPPR"
    assert sample.weather.qnh_hpa == 1020
    # Not an X-Plane backend: nothing is even asked.
    engine.simtraffic = Mock()
    assert engine._plugin_metar("LPPR") is None


def test_engine_backend_selection_and_single_notice(monkeypatch, plugin):
    pytest.importorskip("scipy")
    from meridianatc import engine as module

    monkeypatch.setattr(xplane_plugin, "plugin_ports", lambda: [])
    engine = module.Engine.__new__(module.Engine)
    engine.config = Config()
    engine.config.traffic.xplane_plugin_port = plugin.port
    engine.config.traffic.in_simulator_limit = 5
    engine.config.traffic.parked = 2
    engine.state = AircraftState(source="xplane", connected=True)
    engine.source = Mock(spec=[])
    engine.simtraffic = old = module.SimTraffic()
    engine.traffic = Mock()
    engine.emit = Mock()
    engine.simwatch = Mock()
    assert engine.attach_simulator_traffic()
    assert isinstance(engine.simtraffic, XPlaneTraffic)
    assert engine.simtraffic.limit == 7 and engine.simtraffic.port == plugin.port
    assert not old.available and not engine.traffic.await_observed
    engine.simwatch.attach.assert_not_called()
    engine._choose_models([position()], time.monotonic())  # No MSFS LOD/config access.
    xp = engine.simtraffic
    xp.detach()
    plugin.reply = False
    xp.timeout_s = .01
    assert not engine.attach_simulator_traffic()
    assert not engine.attach_simulator_traffic()
    unavailable = [call for call in engine.emit.call_args_list
                   if call.kwargs.get("key") == "log.xplane_traffic_unavailable"]
    assert len(unavailable) == 1
    assert "xplane/README.md" in unavailable[0].args[1]
    engine.state = AircraftState(source="simconnect", connected=True)
    engine.source = Mock(_sim=object())
    for name in ("simvehicles", "simdoors", "simsystems", "servicepoints"):
        setattr(engine, name, Mock())
    engine.use_fsltl_liveries = Mock()
    engine._read_ai_liveries = Mock()
    monkeypatch.setattr(module.SimTraffic, "attach", Mock(return_value=True))
    assert engine.attach_simulator_traffic()
    assert isinstance(engine.simtraffic, module.SimTraffic)
    assert not xp.available and xp._socket is None
    assert engine.simtraffic.limit == 7
    engine.simwatch.attach.assert_called_once_with(engine.source._sim)
    assert (Config().traffic.xplane_plugin_host, Config().traffic.xplane_plugin_port) == ("127.0.0.1", 49020)


def test_fms_plan_stored_and_filtered(plugin, link):
    """The plugin's FMS entries land as route corroboration: waypoint
    types only, in leg order, approach hardware left out."""
    plan = [
        {"i": 0, "t": 1, "id": "KSEA", "alt": 0, "lat": 47.4, "lon": -122.3},
        {"i": 1, "t": 512, "id": "KENT", "alt": 8000, "lat": 47.2, "lon": -122.1},
        {"i": 2, "t": 8, "id": "ISEA", "alt": 0, "lat": 47.45, "lon": -122.3},
        {"i": 3, "t": 512, "id": "PAE", "alt": 0, "lat": 47.9, "lon": -122.28},
    ]
    plugin.status(fms=plan)
    eventually(lambda: link.available and link.fms)
    assert link.fms == plan
    # Airport, fixes -- the ILS localizer entry (type 8) is not a waypoint.
    assert link.fms_idents() == ("KSEA", "KENT", "PAE")

    # A malformed fms block leaves the previous one standing.
    plugin.status(fms=[{"t": "fix", "id": 5}])
    threading.Event().wait(.05)
    link.on_frame()
    assert link.fms == plan and link.fms_idents() == ("KSEA", "KENT", "PAE")

    # So does one whose constraint altitude is not the number the
    # plugin contract sends: a bad read must not become a cruise level.
    bad_alt = [dict(row) for row in plan]
    bad_alt[1]["alt"] = "8000"
    plugin.status(fms=bad_alt)
    threading.Event().wait(.05)
    link.on_frame()
    assert link.fms == plan and link.fms_idents() == ("KSEA", "KENT", "PAE")


def test_match_query_and_drawn_models(plugin, link):
    """The plugin's own matcher answers what CSL can draw: asked once,
    cached, and the drawn models read back through the status."""
    # Asked, sent, still unanswered -- not yet a mismatch.
    assert link.has_detailed("A321", "JBU")
    assert link.livery_matches("A321", "JBU", "JBU1234")
    eventually(lambda: len([p for p in plugin.messages if p["t"] == "match"]) == 2)
    sent = [p for p in plugin.messages if p["t"] == "match"]
    assert sent[0]["type"] == "A321" and sent[0]["op"] == "JBU"
    # The question does not re-ask inside its answer's lifetime.
    link.has_detailed("A321", "JBU")
    threading.Event().wait(.05)
    assert len([p for p in plugin.messages if p["t"] == "match"]) == 2
    # Exact type + airline paint: quality 1 -- every bit clear.
    plugin.socket.sendto(json.dumps(
        {"v": 1, "t": "match", "q": sent[0]["q"], "quality": 1}).encode(),
        plugin.peer)
    # Wrong paint on the right family: airline bit set, related clear.
    plugin.socket.sendto(json.dumps(
        {"v": 1, "t": "match", "q": sent[1]["q"],
         "quality": 1 + (1 << 1)}).encode(), plugin.peer)
    # The replies land only once something drains the socket.
    eventually(lambda: link.on_frame() or (
        link._match.get(("A321", "JBU", "")) is not None
        and link._match.get(("A321", "JBU", "JBU1234")) is not None))
    assert link.has_detailed("A321", "JBU")
    assert not link.livery_matches("A321", "JBU", "JBU1234")
    # A GA flight with no operator asked has nothing to mismatch.
    assert link.livery_matches("C172", "", "")
    # No CSL for it at all: the random-model answer is not detailed.
    link._match[("B77W", "", "")] = 1 + (1 << 3) + (1 << 6)
    assert not link.has_detailed("B77W")

    # What was actually drawn lands through the status's models map.
    link.sync([position("JBU1234")])
    eventually(lambda: len(snapshots(plugin)) == 1)
    plugin.drawn = ["JBU1234"]
    plugin.status(models={"JBU1234": {"m": "A21N JBU", "q": 1},
                          "NOTOURS": {"m": "A320", "q": 9}})
    eventually(lambda: link.has("JBU1234") and link._models.get("JBU1234"))
    assert link.title_of("JBU1234") == "A21N JBU"
    assert link.livery_of("JBU1234") == "A21N JBU"
    assert link.level_of("JBU1234") == "detailed"
    # Only our own flights are kept; a stranger's entry is dropped.
    assert "NOTOURS" not in link._models
    # A bad models block leaves the previous status standing.
    plugin.status(models={"JBU1234": {"m": 5, "q": "x"}})
    threading.Event().wait(.05)
    link.on_frame()
    assert link.title_of("JBU1234") == "A21N JBU"


def test_cdu_cruise_parser_reads_default_fms_values():
    from meridianatc.integrations.xptraffic import parse_cdu_cruise

    assert parse_cdu_cruise(["VNAV CRUISE 2/3", "CRZ ALT FL280"]) == 28000
    assert parse_cdu_cruise(["VNAV CRUISE 2/3", "CRZ ALT", "FL170"]) == 17000
    assert parse_cdu_cruise(["VNAV CRUISE 2/3", "CRZ ALT", "17000"]) == 17000
    assert parse_cdu_cruise(["FPLN", "LECO"]) == 0


def test_fms_entries_carry_the_exact_cdu_cruise_probe():
    link = XPlaneTraffic(enabled=False)
    link.fms = [{"t": 1, "id": "LECO", "lat": 43.3, "lon": -8.3, "alt": 327}]
    assert "cruise_ft" not in link.fms_entries()[0]
    link.fms_cruise_ft = 17000
    assert link.fms_entries()[0]["cruise_ft"] == 17000


def test_nav_cycle_reads_xplanes_installed_custom_data(tmp_path):
    import json

    custom = tmp_path / "Custom Data"
    custom.mkdir()
    (custom / "cycle.json").write_text(json.dumps({"cycle": "2611"}))
    link = XPlaneTraffic(enabled=False)
    link.sysroot = str(tmp_path)
    assert link.nav_cycle() == "2611"
    (custom / "cycle.json").write_text(json.dumps({"cycle": "junk"}))
    assert link.nav_cycle() == ""


def test_an_unsuccessful_cruise_probe_backs_off_and_can_retry(monkeypatch):
    """At engine start the CDU can still be blank. That failed probe must
    not mark the flight plan as read forever; it waits, then tries again."""
    import meridianatc.integrations.xptraffic as xp

    started = []

    class Worker:
        def __init__(self, target, daemon):
            self.target = target
            self.daemon = daemon

        def start(self):
            started.append(self.target)

    monkeypatch.setattr(xp.threading, "Thread", Worker)
    link = XPlaneTraffic(enabled=False)
    link.fms = [{"t": 1, "id": "LECO", "lat": 43.3, "lon": -8.3, "alt": 327}]
    link.request_cruise_probe()
    assert len(started) == 1

    # The attempt ends without a cruise value: immediate polls do not keep
    # flicking the CDU, but the plan is eligible again after the backoff.
    link._cruise_probe_running = False
    link.request_cruise_probe()
    assert len(started) == 1
    link._cruise_probe_next_at = 0.0
    link.request_cruise_probe()
    assert len(started) == 2


def test_gps_class_cruise_probe_uses_the_flight_plan_target_altitude():
    """GNS/G1000 units expose no CDU text rows. Before departure their
    FMS target-altitude dataref carries the vertical profile's level."""
    link = XPlaneTraffic(enabled=False)
    link.fms = [{"t": 1, "id": "LECO", "lat": 43.3, "lon": -8.3, "alt": 327}]
    link._xp_float_dataref = lambda name: (
        17000.0 if name.endswith("fms_fpta_pilot") else 0.0)
    link._xp_named_id = lambda kind, name: None

    link._probe_cruise()

    assert link.fms_cruise_ft == 17000
    assert link._cruise_probe_key is not None
    assert link._cruise_probe_running is False


def test_gps_class_probe_rejects_the_absent_fpta_sentinel():
    link = XPlaneTraffic(enabled=False)
    link.fms = [{"t": 1, "id": "LECO", "lat": 43.3, "lon": -8.3, "alt": 327}]
    link._xp_float_dataref = lambda name: -1000.0
    link._xp_named_id = lambda kind, name: None

    link._probe_cruise()

    assert not link.fms_cruise_ft
    assert link._cruise_probe_key is None


def test_send_dref_parses_trailing_array_index_and_ground_op_direction(monkeypatch):
    link = XPlaneTraffic(enabled=True)
    sent: list[dict] = []
    monkeypatch.setattr(type(link), "supports_v2", property(lambda _s: True))
    link._send = lambda msg, **_k: sent.append(msg) or True

    assert link.send_dref("sim/cockpit2/switches/door_open_ratio[2]", 1.0) is True
    assert sent[-1]["path"] == "sim/cockpit2/switches/door_open_ratio"
    assert sent[-1]["index"] == 2
    assert sent[-1]["value"] == 1.0

    assert link.send_ground_op("pushback_start", direction="nose_left",
                               heading=255.0) is True
    assert sent[-1]["t"] == "ground_op"
    assert sent[-1]["op"] == "pushback_start"
    assert sent[-1]["direction"] == "nose_left"
    assert sent[-1]["heading"] == 255.0


def test_ground_op_confirmation_retries_until_the_plugin_acknowledges(monkeypatch):
    link = XPlaneTraffic(enabled=True)
    sent = []
    monkeypatch.setattr(type(link), "supports_v2", property(lambda _s: True))

    def fake_send(msg, **_kwargs):
        sent.append(dict(msg))
        if len(sent) == 2:
            link._ground_op_replies[msg["id"]] = {
                "ok": True, "via": "plugin", "id": msg["id"]}
        return True

    link._send = fake_send
    assert link.send_ground_op(
        "pushback_start", direction="nose_right", heading=255.0,
        confirm=True) is True
    assert len(sent) == 2
    assert sent[0]["id"] == sent[1]["id"]
    assert sent[0]["heading"] == 255.0


def test_xp_named_id_selects_the_exact_name_not_a_prefix_match():
    link = XPlaneTraffic(enabled=False)
    asked = {}

    def fake_json(path, payload=None, timeout=.5):
        asked["path"] = path
        return {"data": [
            {"id": 11, "name": "sim/cockpit2/radios/indicators/fms_cdu1_text_line10"},
            {"id": 7, "name": "sim/cockpit2/radios/indicators/fms_cdu1_text_line1"},
        ]}

    link._xp_api_json = fake_json
    assert link._xp_named_id(
        "datarefs", "sim/cockpit2/radios/indicators/fms_cdu1_text_line1") == 7
    assert "limit=100" in asked["path"]
    assert "fields=id%2Cname" in asked["path"]


def test_probe_cruise_does_not_query_the_absent_copilot_fpta_dataref():
    link = XPlaneTraffic(enabled=False)
    link.fms = [{"t": 1, "id": "LECO", "lat": 43.3, "lon": -8.3, "alt": 327}]
    names = []
    link._xp_named_id = lambda kind, name: names.append(name) or None
    link._xp_float_dataref = lambda name: names.append(name) or 0.0

    link._probe_cruise()

    assert "sim/cockpit2/radios/indicators/fms_fpta_pilot" in names
    assert "sim/cockpit2/autopilot/altitude_vnav_ft" in names
    assert "sim/cockpit2/radios/indicators/fms_fpta_copilot" not in names
