"""The MSFS 2024 live-EFB route bridge and its route conversion."""

import struct

import pytest

from meridianatc.atc.route import MsfsEnrouteLeg, MsfsPlannedRoute, from_msfs_planned
from meridianatc.sim.msfs_planned_route import parse_packet, parse_route_text, plan_key


def packet(text: str, seq: int = 7) -> bytes:
    raw = text.encode()
    return struct.pack("<I", seq) + raw + b"\x00" * (8192 - 4 - len(raw))


def test_route_packet_reads_procedures_legs_and_flight_levels():
    text = (
        "MROUTE1|OK|2|2|0\n"
        "H|A|KORD|A|KBOS|10L|ORD4|CENTR|22L|RNLG1|RNLG|RNAV Z 22L|FINAL|2|350|0\n"
        "L|0|W|K7||MYKOL|J134|2|240|0|0| | |||0|0\n"
        "L|1| |||BOSLAT|DCT|1|3000|42.12345678|-71.12345678| | |||0|0\n"
    )
    plan = parse_packet(packet(text))
    assert plan is not None
    assert plan.available
    assert plan.origin == "KORD"
    assert plan.destination == "KBOS"
    assert plan.departure_runway == "10L"
    assert plan.sid == "ORD4"
    assert plan.sid_transition == "CENTR"
    assert plan.arrival_runway == "22L"
    assert plan.star == "RNLG1"
    assert plan.star_transition == "RNLG"
    assert plan.approach == "RNAV Z 22L"
    assert plan.approach_transition == "FINAL"
    assert plan.cruise_type == 2
    assert plan.cruise_ft == 35000
    assert not plan.is_vfr
    assert [leg.ident for leg in plan.legs] == ["MYKOL", "BOSLAT"]
    assert plan.legs[0].alt_ft == 24000
    assert plan.legs[1].leg_type == 1
    assert plan.legs[1].alt_ft == 3000
    assert plan_key(plan) == plan_key(parse_route_text(text))


def test_no_route_is_a_positive_answer_not_a_bridge_failure():
    plan = parse_packet(packet("MROUTE1|NONE|0|0|0\n"))
    assert plan is not None
    assert not plan.available
    assert plan.status == "NONE"


def test_malformed_and_truncated_packets_are_rejected_safely():
    assert parse_packet(b"") is None
    assert parse_packet(packet("not a route")) is None
    header = "H|" + "|".join([
        "A", "KORD", "A", "KBOS", "", "", "", "I92",
        "", "", "", "", "1", "8000", "1"])
    assert parse_packet(packet(f"MROUTE1|OK|2|1|1\n{header}\n")).truncated


def test_planned_route_becomes_the_same_high_level_route_shape_as_a_pln():
    def resolve(ident, region, kind):
        known = {
            ("KORD", "apt"): (41.9742, -87.9073),
            ("MYKOL", "wpt"): (41.5, -86.0),
            ("KBOS", "apt"): (42.3656, -71.0096),
        }
        return known.get((ident, kind))

    plan = MsfsPlannedRoute(
        status="OK", origin="KORD", destination="KBOS", departure_runway="10L",
        sid="ORD4", sid_transition="CENTR", arrival_runway="22L", star="RNLG1",
        star_transition="RNLG", approach="RNAV Z 22L", cruise_type=2,
        cruise_ft=35000,
        legs=(MsfsEnrouteLeg(ident="MYKOL", fix_type="W", via="J134",
                             alt_type=2, alt_ft=24000),),
    )
    route = from_msfs_planned(plan, resolve)
    assert route.origin == "KORD" and route.destination == "KBOS"
    assert [fix.ident for fix in route.fixes] == ["KORD", "MYKOL", "KBOS"]
    assert route.fixes[1].via == "J134"
    assert route.fixes[1].kind == "wpt"
    assert route.fixes[1].alt_ft == 24000
    assert route.sid == "ORD4" and route.sid_runway == "10L"
    assert route.sid_transition == "CENTR"
    assert route.star == "RNLG1" and route.star_runway == "22L"
    assert route.star_transition == "RNLG"
    assert route.approach == "RNAV Z 22L"
    assert route.cruise_ft == 35000 and route.cruise_exact
    assert route.source == "sim"


def test_planned_route_places_latlon_and_point_bearing_distance_legs():
    def resolve(ident, region, kind):
        return (42.0, -71.0) if ident == "REF" else None

    plan = MsfsPlannedRoute(
        status="OK", origin="KAAA", destination="KBBB", cruise_ft=0,
        legs=(
            MsfsEnrouteLeg(leg_type=1, lat=42.5, lon=-71.5, alt_ft=6000),
            MsfsEnrouteLeg(leg_type=2, ref_type="W", ref_ident="REF",
                           bearing_deg=90.0, distance_nm=10.0, alt_ft=7000),
        ),
    )
    route = from_msfs_planned(plan, resolve)
    assert len(route.fixes) >= 2
    latlon, pbd = route.fixes[:2]
    assert latlon.lat == pytest.approx(42.5)
    assert pbd.lat == pytest.approx(42.0, abs=0.02)
    assert pbd.lon > -71.0
    # Without a cruise field the highest en-route level is only an inference.
    assert route.cruise_ft == 7000
    assert not route.cruise_exact


def test_truncation_and_unplaced_fixes_are_notes_not_silent_losses():
    plan = MsfsPlannedRoute(
        status="OK", total_legs=3, written_legs=1, truncated=True,
        origin="KAAA", destination="KBBB",
        legs=(MsfsEnrouteLeg(ident="NOPLACE", fix_type="W"),),
    )
    route = from_msfs_planned(plan, lambda *_: None)
    assert any("only the first 1 fit" in note for note in route.notes)
    assert any("NOPLACE could not be placed" in note for note in route.notes)


# ------------------------------------------------------------------
# source and engine integration
# ------------------------------------------------------------------

def test_msfs_source_prefers_the_live_route_bridge_and_parses_its_reply():
    from meridianatc.sim.source import SimConnectSource

    src = SimConnectSource()
    src._connected = True
    text = (
        "MROUTE1|OK|0|0|0\n"
        "H|A|KORD|A|KBOS|10L|ORD4||22L|||||2|350|0\n"
    )
    wasm = type("Wasm", (), {})()
    wasm.available = True
    wasm.request_planned_route = lambda: True
    wasm.planned_route_reply = lambda: packet(text, seq=3)
    src.set_wasm_bridge(wasm)

    assert src.request_flight_plan() is True
    plan = src.flight_plan_reply()
    assert isinstance(plan, MsfsPlannedRoute)
    assert plan.origin == "KORD"
    assert plan.destination == "KBOS"
    assert plan.cruise_ft == 35000
    # The answer is consumed once; another poll is a new request.
    wasm.planned_route_reply = lambda: None
    assert src.flight_plan_reply() is None




def test_an_unanswered_route_probe_falls_back_to_the_legacy_pln_reply():
    import time

    from meridianatc.sim.source import SimConnectSource

    class Dll:
        def __init__(self):
            self.calls = []
        def RequestSystemState(self, handle, request_id, name):
            self.calls.append((request_id, name))
            return 0

    src = SimConnectSource()
    src._connected = True
    dll = Dll()
    src._sim = type("Sim", (), {"dll": dll, "hSimConnect": object(),
                                "IsHR": lambda self, hr, ok: True})()
    wasm = type("Wasm", (), {})()
    wasm.available = True
    wasm.request_planned_route = lambda: True
    wasm.planned_route_reply = lambda: None
    src.set_wasm_bridge(wasm)

    assert src.request_flight_plan() is True
    assert src.flight_plan_reply() is None
    assert dll.calls == []
    src._flight_plan_modern_at = time.monotonic() -         (src._PLANNED_ROUTE_PROBE_S + 0.01)
    assert src.flight_plan_reply() is None
    assert dll.calls == [(src._FLIGHT_PLAN_REQUEST_ID, b"FlightPlan")]
    with src._system_state_lock:
        src._system_state[src._FLIGHT_PLAN_REQUEST_ID] = "C:/sim/plan.pln"
    assert src.flight_plan_reply() == "C:/sim/plan.pln"
    assert not src._flight_plan_modern


def test_msfs_source_falls_back_to_the_legacy_pln_path_without_the_module():
    from meridianatc.sim.source import SimConnectSource

    class Dll:
        def RequestSystemState(self, handle, request_id, name):
            assert name == b"FlightPlan"
            return 0

    src = SimConnectSource()
    src._connected = True
    src._sim = type("Sim", (), {"dll": Dll(), "hSimConnect": object(),
                                "IsHR": lambda self, hr, ok: True})()
    assert src.request_flight_plan() is True
    assert not src._flight_plan_modern


def _plan_engine():
    from types import SimpleNamespace

    from meridianatc.engine.flight_plan import FlightPlanMixin

    eng = FlightPlanMixin.__new__(FlightPlanMixin)
    eng.route = None
    eng.session = object()
    eng.source = object()
    eng.used, eng.begun = [], 0
    eng.use_route = eng.used.append
    eng.begin_session = lambda: setattr(eng, "begun", eng.begun + 1)
    eng.emitted = []
    eng.emit = lambda *a, **k: eng.emitted.append((a, k))
    eng.config = SimpleNamespace(
        flight=SimpleNamespace(departure="", destination="",
                               cruise_altitude_ft=0, ifr=True))
    eng.brain = SimpleNamespace(plan_runways={})
    positions = {"KORD": (41.9742, -87.9073), "KBOS": (42.3656, -71.0096),
                 "MYKOL": (41.5, -86.0)}
    eng._route_resolver = lambda: lambda ident, region, kind: positions.get(ident)
    return eng


def test_live_msfs_route_is_adopted_with_procedures_and_exact_cruise():
    eng = _plan_engine()
    plan = MsfsPlannedRoute(
        status="OK", origin="KORD", destination="KBOS", departure_runway="10L",
        sid="ORD4", arrival_runway="22L", star="RNLG1", approach="RNAV Z 22L",
        cruise_type=2, cruise_ft=35000,
        legs=(MsfsEnrouteLeg(ident="MYKOL", fix_type="W", lat=41.5, lon=-86.0,
                             via="J134", alt_ft=24000),),
    )
    eng._use_sim_plan(plan)
    assert eng.begun == 1
    route = eng.used[0]
    assert route.origin == "KORD" and route.destination == "KBOS"
    assert route.sid == "ORD4" and route.sid_runway == "10L"
    assert route.star == "RNLG1" and route.star_runway == "22L"
    assert route.approach == "RNAV Z 22L"
    assert route.cruise_ft == 35000 and route.cruise_exact
    assert eng.config.flight.cruise_altitude_ft == 35000
    assert eng.emitted

    # The next poll's identical packet is the same plan, not a new session.
    eng._use_sim_plan(plan)
    assert eng.begun == 1 and len(eng.used) == 1


def test_live_msfs_upload_echo_does_not_reset_the_active_session():
    import time
    eng = _plan_engine()
    eng.source = type("Source", (), {
        "_fms_written": True,
        "_fms_written_until": time.monotonic() + 30.0})()
    plan = MsfsPlannedRoute(
        status="OK", origin="KORD", destination="KBOS",
        legs=(MsfsEnrouteLeg(ident="MYKOL", fix_type="W", lat=41.5, lon=-86.0),),
    )
    eng._use_sim_plan(plan)
    assert eng.used == [] and eng.begun == 0
    assert eng._sim_plan_fp == plan_key(plan)


def test_airborne_upload_echo_learns_its_fingerprint_without_adopting_it():
    import time
    from types import SimpleNamespace

    eng = _plan_engine()
    eng.source = type("Source", (), {
        "connected": True,
        "_fms_written": True,
        "_fms_written_until": time.monotonic() + 30.0,
        "request_flight_plan": lambda self: True,
        "flight_plan_reply": lambda self: None,
    })()
    eng.config.immersion = SimpleNamespace(autonomous_read_sim_plan=True)
    eng.state = SimpleNamespace(on_ground=False)
    eng._sim_plan_requested = False
    eng._sim_plan_at = time.monotonic()
    plan = MsfsPlannedRoute(
        status="OK", origin="KORD", destination="KBOS",
        legs=(MsfsEnrouteLeg(ident="MYKOL", fix_type="W", lat=41.5, lon=-86.0),),
    )
    eng._sim_plan_seen = plan

    eng._poll_sim_plan()
    assert eng._sim_plan_fp == plan_key(plan)
    assert eng.used == [] and eng.begun == 0

    # Once the write window has expired, the identical readback is still the
    # echo already learned airborne -- not a new post-landing flight.
    eng.source._fms_written_until = time.monotonic() - 1.0
    eng.state.on_ground = True
    eng._use_sim_plan(plan)
    assert eng.used == [] and eng.begun == 0


def test_live_msfs_vfr_route_moves_the_flight_rules_to_vfr():
    eng = _plan_engine()
    plan = MsfsPlannedRoute(
        status="OK", origin="KORD", destination="KBOS", is_vfr=True,
        legs=(MsfsEnrouteLeg(ident="MYKOL", fix_type="W", lat=41.5, lon=-86.0),),
    )
    eng._use_sim_plan(plan)
    assert eng.begun == 1
    assert eng.config.flight.ifr is False
    assert eng.used[0].ifr is False
