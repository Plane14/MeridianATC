"""Contract tests for X-Plane apt.dat, earth_nav.dat, UDP chunking, and TCAS decoding."""

from __future__ import annotations

import json

from meridianatc.integrations.xpground import XPlaneGround, _parse_block, _scan_index
from meridianatc.integrations.xpnavaids import XPlaneNavaids
from meridianatc.integrations.xpobserved import parse_tcas_packet
from meridianatc.integrations.xptraffic import XPlaneTraffic


def test_xpground_scan_index_accepts_float_elev_and_7char_id_and_json_stamp(tmp_path):
    apt = tmp_path / "Custom Scenery" / "Test" / "Earth nav data" / "apt.dat"
    apt.parent.mkdir(parents=True)
    apt.write_text(
        "A\n1200 Version\n"
        "1 12.5 0 0 XK0004A Strip\n"
        "1201 48.0 11.0 0 1\n"
        "1201 48.001 11.001 0 2\n"
        "1202 1 2 twoway taxiway_A B\n"
        "1204 ils 09\n"
        "99\n",
        encoding="utf-8",
    )
    index = _scan_index(apt)
    assert "XK0004A" in index
    block = _parse_block(apt.read_text(encoding="utf-8"))
    # 1204 ils must not relabel a taxiway segment as a runway.
    assert block.edges[0][3] == "B"
    # ...but its active zone is kept: the segment sits in 09's ILS area.
    assert block.zones[0] == [("ils", frozenset({"09"}))]
    ground = XPlaneGround(root=tmp_path)
    idx1 = ground._index_for(apt)
    # Cached stamp roundtrips as JSON list so cache stays valid on next instance.
    from meridianatc.integrations.xpground import _index_path
    cached = json.loads(_index_path(apt).read_text(encoding="utf-8"))
    assert isinstance(cached["stamp"], list)
    assert cached["stamp"] == [apt.stat().st_mtime_ns, apt.stat().st_size]
    assert "XK0004A" in idx1


def test_xpnavaids_preserves_dme_airport_and_refuses_wrong_airport_ils(tmp_path):
    (tmp_path / "Resources" / "plugins").mkdir(parents=True)
    nav = tmp_path / "Custom Data" / "earth_nav.dat"
    nav.parent.mkdir(parents=True)
    nav.write_text(
        "I\n1200 Version\n"
        "4 48.35 11.78 1480 10950 18 82.0 IMNE EDDM ED 08L ILS-cat-I\n"
        "12 48.35 11.78 1480 10950 25 0.0 IMNE EDDM ED DME\n",
        encoding="utf-8",
    )
    navaids = XPlaneNavaids(root=tmp_path)
    loc = navaids.navaid("IMNE", airport="EDDM", runway="08L")
    assert loc is not None and loc["name"] == "ILS-cat-I"
    assert navaids.navaid("IMNE", airport="KJFK") is None


def test_xplane_traffic_chunk_cap_and_detach_clears_session_state():
    link = XPlaneTraffic(enabled=True)
    assert link._reassemble_chunk(
        {"v": 2, "t": "chunk", "id": 1, "i": 0, "n": 65, "d": "{}"}, 1.0
    ) is None
    assert link._reassemble_chunk(
        {"v": 2, "t": "chunk", "id": True, "i": 0, "n": 1, "d": "{}"}, 1.0
    ) is None
    link.sysroot = "G:/X-Plane 12"
    link.fms = [{"t": 1, "id": "EDDM", "lat": 48.35, "lon": 11.78, "alt": 1487}]
    link.fms_cruise_ft = 32000
    link._nativepos["DLH1"] = (1.0, {"lat": 48.35})
    link.detach()
    assert link.sysroot == "" and link.fms == [] and link.fms_cruise_ft == 0
    assert link._nativepos == {}


def test_parse_tcas_packet_rejects_nan_heading():
    out = parse_tcas_packet({
        "v": 2, "t": "tcas",
        "ac": [{"slot": 1, "mode_s": 0x123456, "lat": 48.0, "lon": 11.0,
                "alt_ft": 5000.0, "hdg": float("nan"), "gs_kt": 180.0, "vs_fpm": 0.0}],
    }, 10.0)
    assert out == []
