"""Regression tests for the Scenery Gateway bridge and the ported control
profiles."""

import json
import zipfile
import io
import base64
from pathlib import Path
from unittest.mock import patch

import pytest


def test_gateway_pack_written_and_negative_cached(tmp_path):
    from meridianatc.integrations import gwscenery

    apt = "I\n1200 test\n\n1 100 0 0 XTEST Test Field\n1302 icao_code XTEST\n99\n"
    inner = io.BytesIO()
    with zipfile.ZipFile(inner, "w") as zf:
        zf.writestr("pack/Earth nav data/apt.dat", apt)
    blob = base64.b64encode(inner.getvalue()).decode()

    def fake_fetch(url, timeout=30):
        if "/airport/" in url:
            return {"airport": {"recommendedSceneryId": 42}}
        return {"scenery": {"masterZipBlob": blob}}

    root = tmp_path / "root"
    (root / "Custom Scenery").mkdir(parents=True)
    with patch.object(gwscenery, "_fetch_json", side_effect=fake_fetch):
        assert gwscenery.ensure_pack(root, "XTEST")
    assert (root / "Custom Scenery" / "GW_XTEST"
            / "Earth nav data" / "apt.dat").read_text() == apt

    # An airport the gateway does not cover: negative cached, never re-asked.
    calls = []

    def counting_fetch(url, timeout=30):
        calls.append(url)
        return {"airport": {}} if "/airport/" in url else {}

    with patch.object(gwscenery, "_fetch_json", side_effect=counting_fetch):
        assert not gwscenery.ensure_pack(root, "XNONE")
        assert not gwscenery.ensure_pack(root, "XNONE")
    assert len(calls) == 1  # the second ask never hit the network


def test_profile_loader_matches_and_binds():
    from meridianatc.sim.adapters.profile_data import profile_for

    profile = profile_for("Fenix A320 CFM")
    assert profile is not None
    assert "fenix" in profile.name.lower()
    landing = profile.write_for("light_landing")
    assert landing is not None and "L:S_OH_EXT_LT_LANDING_L" in landing.lvar
    assert landing.on == 2.0
    assert "autopilot" in profile.cannot


def test_profiled_adapter_writes_flap_handle_index():
    from meridianatc.sim.adapters.profiled import ProfiledAdapter
    from meridianatc.sim.adapters.profile_data import profile_for

    writes = []

    class Director:
        sim = None

        def write(self, name, value):
            writes.append((name, value))
            return True

    adapter = ProfiledAdapter(Director(), profile_for("Fenix A320"))
    assert adapter.flaps(1.0) is True
    assert ("L:S_FC_FLAPS", 4.0) in writes
    writes.clear()
    assert adapter.flaps(0.0) is True
    assert ("L:S_FC_FLAPS", 0.0) in writes


def test_profiled_adapter_registers_only_without_handwritten():
    from meridianatc.sim.adapters import adapter_for

    class Director:
        sim = None

    assert type(adapter_for("fslabs_a320", Director())).__name__ == "ProfiledAdapter"
    assert type(adapter_for("headwind_a339", Director())).__name__ == "ProfiledAdapter"
    assert type(adapter_for("fenix", Director())).__name__ == "AirbusAdapter"
    assert adapter_for("some_unknown_ga", Director()) is None
