"""Guard the ModelFor static audit tool against plugin drift."""

from __future__ import annotations

import re
from pathlib import Path

import tools.modelcheck as modelcheck


def test_modelcheck_tables_mirror_traffic_renderer():
    source = (Path(__file__).resolve().parent.parent
              / "xplane/plugin/src/TrafficRenderer.cpp").read_text(encoding="utf-8")

    heli_block = re.search(r"heliTypes = \{(.*?)\n    \};", source, re.S).group(1)
    assert set(re.findall(r'"(\w+)"', heli_block)) == modelcheck.HELI

    prop_block = re.search(r"propTwin = \{(.*?)\n    \};", source, re.S).group(1)
    assert set(re.findall(r'"(\w+)"', prop_block)) == modelcheck.PROP_TWIN

    table_block = re.search(r"table\[\] = \{(.*?)\n    \};", source, re.S).group(1)
    assert re.findall(r'\{"(\w+)", "([^"]+)"\}', table_block) == modelcheck.NEEDLES


def test_modelcheck_reads_the_preserved_install_scan():
    assert modelcheck.FILES
    assert modelcheck.model_for("BE58")[1] == "exact"
    assert modelcheck.model_for("B77L", "FDX")[0].endswith("B772LRAIF.acf")
