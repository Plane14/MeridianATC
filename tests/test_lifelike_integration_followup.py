"""Follow-up checks for Wave 1 ground-layout and observed-type integration."""

from __future__ import annotations

from meridianatc.atc.ground import GroundLayout


def test_shared_observed_type_accepts_extended_designators():
    from meridianatc.atc.traffic import observed_type
    from meridianatc.atc.traffic._shared import observed_type as shared_type
    from meridianatc.atc.live import observed_type as live_type

    for raw, expected in (
        ("CUB", "CUB"),
        ("TT:ATCCOM.AC_MODEL_CUB.0.text", "CUB"),
        ("GLID", "GLID"),
        ("BALL", "BALL"),
        ("ASK21", "ASK21"),
        ("H125", "H125"),
        ("R44", "R44"),
    ):
        assert shared_type(raw) == expected
        assert observed_type(raw) == expected
        assert live_type(raw) == expected
    assert shared_type("Cherokee") == ""
    assert observed_type("Cherokee") == ""
    assert live_type("Cherokee") == ""


def test_entries_default_is_strict_and_departure_gets_end_slack():
    layout = GroundLayout.__new__(GroundLayout)
    layout.xy = {
        ("p", 0): (0.0, 0.0),
        ("p", 1): (0.0, 4000.0),
        ("p", 2): (0.0, 3100.0),
        ("p", 3): (100.0, 3100.0),
    }
    layout.runway_nodes = {("p", 0), ("p", 1), ("p", 2)}
    layout.edges = {
        ("p", 0): [(("p", 2), 3100.0, True, "")],
        ("p", 2): [(("p", 0), 3100.0, True, ""),
                   (("p", 1), 900.0, True, ""),
                   (("p", 3), 100.0, False, "A")],
        ("p", 1): [(("p", 2), 900.0, True, "")],
        ("p", 3): [(("p", 2), 100.0, False, "A")],
    }

    # Strict default: an entry past the published end is not returned.
    strict = layout.entries((0.0, 0.0), 0.0, 3000.0)
    assert strict == []
    # A departure keeps the old tolerance past the end.
    with_slack = layout.entries((0.0, 0.0), 0.0, 3000.0,
                                end_slack_m=150.0)
    assert [node for _along, node in with_slack] == [("p", 2)]
    # The strict LAHSO cap is never widened by end slack.
    capped = layout.entries((0.0, 0.0), 0.0, 5000.0, max_along_m=2000.0,
                            end_slack_m=150.0)
    assert capped == []


def test_departure_still_passes_end_slack_to_entries():
    layout = GroundLayout.__new__(GroundLayout)
    nodes = ["n0", "n1", "n2", "r0", "r1", "f0", "f1"]
    across_of = {"n0": -189.0, "n1": -90.0, "n2": -54.4,
                 "r0": -19.8, "r1": 2.0, "f0": 27.9, "f1": 51.2}
    layout.xy = {node: (float(i * 50), across_of[node])
                 for i, node in enumerate(nodes)}
    layout.runway_nodes = {"r0", "r1"}
    layout.edges = {}
    seen = {}

    def entries(*args, **kwargs):
        seen.update(kwargs)
        return [(150.0, "f1")]

    layout.entries = entries
    layout.nearest_node = lambda *a: "n0"
    layout.route = lambda start, entry, avoid=None: list(nodes)
    layout.runway_frame = lambda x, z, threshold, heading: (x, z)
    layout.names_along = lambda named: []

    legs = layout.departure(None, (0.0, 0.0), (0.0, 0.0), 0.0, 3000.0)
    assert legs is not None
    assert seen.get("end_slack_m") == 150.0
