"""Regression tests for Batch 6: navdata, CLI, installer and X-Plane plugin."""

from __future__ import annotations

import gzip
import json
import os
import shutil
import sqlite3
import subprocess
import zipfile
from pathlib import Path

import pytest

from meridianatc import xplane_plugin as xp
from meridianatc.cli_cmds import sim_cmds
from meridianatc.installer import core
from meridianatc.navdata import approach_areas, build, localdata, simspace, vfrdata
from meridianatc.navdata.db import NavDB
from meridianatc.navdata.magvar import to_true, variation


def _write_minimal_csvs(data_dir: Path, *, with_boundary: bool = False) -> None:
    data_dir.mkdir(parents=True, exist_ok=True)
    (data_dir / "airports.csv").write_text(
        "ident,type,name,latitude_deg,longitude_deg,elevation_ft,iso_country,"
        "iso_region,municipality,scheduled_service,icao_code,iata_code\n"
        "KJFK,large_airport,John F Kennedy International Airport,"
        "40.6398,-73.7789,13,US,US-NY,New York,yes,KJFK,JFK\n",
        encoding="utf-8",
    )
    (data_dir / "airport-frequencies.csv").write_text(
        "airport_ident,type,description,frequency_mhz\n"
        "KJFK,TWR,KENNEDY TWR,119.1\n",
        encoding="utf-8",
    )
    (data_dir / "runways.csv").write_text(
        "airport_ident,le_ident,he_ident,length_ft,width_ft,surface,lighted,"
        "closed,le_latitude_deg,le_longitude_deg,le_elevation_ft,"
        "le_heading_degT,le_displaced_threshold_ft,he_latitude_deg,"
        "he_longitude_deg,he_elevation_ft,he_heading_degT,"
        "he_displaced_threshold_ft\n"
        "KJFK,04L,22R,12079,200,ASP,1,0,40.6254,-73.7885,12,,0,"
        "40.6514,-73.7611,12,,0\n",
        encoding="utf-8",
    )
    (data_dir / "navaids.csv").write_text(
        "ident,name,type,frequency_khz,latitude_deg,longitude_deg,elevation_ft,"
        "iso_country,associated_airport\n",
        encoding="utf-8",
    )
    if with_boundary:
        geojson = {
            "type": "FeatureCollection",
            "features": [
                {
                    "type": "Feature",
                    "properties": {"id": "NFFF", "oceanic": 1},
                    "geometry": {
                        "type": "Polygon",
                        "coordinates": [
                            [
                                [179.0, -2.0],
                                [-179.0, -2.0],
                                [-179.0, 2.0],
                                [179.0, 2.0],
                                [179.0, -2.0],
                            ]
                        ],
                    },
                }
            ],
        }
        (data_dir / "Boundaries.geojson").write_text(
            json.dumps(geojson), encoding="utf-8"
        )
        (data_dir / "VATSpy.dat").write_text(
            "[FIRS]\nNFFF|Nadi Oceanic FIR|Nadi|NFFF\n", encoding="utf-8"
        )


def _create_min_db(db_path: Path) -> None:
    db_path.parent.mkdir(parents=True, exist_ok=True)
    conn = sqlite3.connect(db_path)
    try:
        conn.executescript(build.SCHEMA)
        conn.execute(
            "INSERT INTO airports VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?)",
            (
                "KJFK", "KJFK", "JFK",
                "John F Kennedy International Airport", "Kennedy",
                "large_airport", 40.6398, -73.7789, 13.0,
                "US", "US-NY", "New York", 1, 3,
            ),
        )
        conn.execute(
            "INSERT INTO frequencies VALUES (?,?,?,?,?,?)",
            ("KJFK", "TWR", 119.1, "Kennedy", "KENNEDY TWR", 0),
        )
        conn.execute(
            "INSERT INTO runways VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)",
            (
                "KJFK", "04L", "22R", 12079.0, 200.0, "ASP", 1, 0,
                40.6254, -73.7885, 12.0, None, 0.0,
                40.6514, -73.7611, 12.0, None, 0.0,
            ),
        )
        conn.commit()
    finally:
        conn.close()


# ------------------------------------------------------------------ Bug 1 ---

def test_build_failure_leaves_no_partial_pending_db(tmp_path, monkeypatch):
    data_dir = tmp_path / "data"
    _write_minimal_csvs(data_dir)
    db_path = tmp_path / "nav.sqlite"
    _create_min_db(db_path)
    original_bytes = db_path.read_bytes()
    pending = build.pending_path(db_path)
    tmp_file = pending.with_name(pending.name + ".tmp")

    def boom(*_args, **_kwargs):
        raise RuntimeError("simulated build crash")

    monkeypatch.setattr(build, "_load_boundaries", boom)
    with pytest.raises(RuntimeError, match="simulated build crash"):
        build.build(data_dir=data_dir, db_path=db_path)

    assert not pending.exists()
    assert not tmp_file.exists()
    assert db_path.read_bytes() == original_bytes


def test_build_failure_preserves_existing_pending_db(tmp_path, monkeypatch):
    data_dir = tmp_path / "data"
    _write_minimal_csvs(data_dir)
    db_path = tmp_path / "nav.sqlite"
    pending = build.pending_path(db_path)
    pending.write_bytes(b"existing-good-pending")

    monkeypatch.setattr(
        build, "_load_sectors",
        lambda *_a, **_k: (_ for _ in ()).throw(RuntimeError("boom")),
    )
    with pytest.raises(RuntimeError, match="boom"):
        build.build(data_dir=data_dir, db_path=db_path)

    assert pending.read_bytes() == b"existing-good-pending"
    assert not pending.with_name(pending.name + ".tmp").exists()


def test_build_success_leaves_no_tmp_or_pending(tmp_path):
    data_dir = tmp_path / "data"
    _write_minimal_csvs(data_dir, with_boundary=True)
    db_path = tmp_path / "nav.sqlite"

    build.build(data_dir=data_dir, db_path=db_path)

    pending = build.pending_path(db_path)
    assert db_path.exists()
    assert not pending.exists()
    assert not pending.with_name(pending.name + ".tmp").exists()
    db = NavDB(db_path)
    try:
        assert db.airport("KJFK") is not None
    finally:
        db.close()


# ------------------------------------------------------------------ Bug 2 ---

def test_installer_js_check_path_debounce_and_stale_responses():
    js_path = Path(core.__file__).resolve().parent / "ui" / "installer.js"
    source = js_path.read_text(encoding="utf-8")
    assert "checkSeq" in source
    assert "state.checking += 1" not in source

    node = shutil.which("node")
    if not node:
        pytest.skip("node not installed")

    harness = r"""
const fs = require("fs");
const vm = require("vm");
const assert = require("assert");

const src = fs.readFileSync(process.argv[1], "utf8");
const elements = new Map();
function makeEl(id) {
  return {
    id, value: "", textContent: "", title: "", hidden: false, disabled: false,
    dataset: {}, style: {},
    classList: { toggle() {}, add() {}, remove() {} },
    setAttribute() {}, append() {}, focus() {},
    addEventListener() {},
    querySelector() { return makeEl(id + "-child"); },
  };
}
function getEl(id) {
  if (!elements.has(id)) elements.set(id, makeEl(id));
  return elements.get(id);
}

let timerId = 0;
const timers = new Map();
const pending = [];
const sandbox = {
  console, Intl, Set, Map, Object, Array, Number, String, Boolean, Math, Promise,
  setTimeout(fn) { const id = ++timerId; timers.set(id, fn); return id; },
  clearTimeout(id) { timers.delete(id); },
  document: {
    documentElement: { lang: "en", dir: "ltr" },
    getElementById: getEl,
    querySelectorAll() { return []; },
    createElement(tag) { return makeEl(tag); },
    addEventListener() {},
  },
  window: {
    BOOT: { strings: {}, lang: "en", version: "1.0", path: "C:\\App", payload: true },
    pywebview: {
      api: {
        check_path(asked) {
          return new Promise((resolve, reject) => {
            pending.push({ asked, resolve, reject });
          });
        },
        set_title() {},
      },
    },
    addEventListener() {},
  },
};
vm.runInNewContext(src, sandbox);

(async () => {
  const flush = () => new Promise((r) => setImmediate(r));
  sandbox.state.step = 2;

  // 1) Rapid typing cancels earlier debounce timers without sticking checking.
  getEl("path").value = "C:\\A";
  sandbox.checkPath();
  getEl("path").value = "C:\\AB";
  sandbox.checkPath();
  getEl("path").value = "C:\\ABC";
  sandbox.checkPath();
  assert.strictEqual(timers.size, 1);
  assert.strictEqual(sandbox.canGoOn(), false);

  const [finalId, finalFn] = [...timers.entries()][0];
  timers.delete(finalId);
  const pFinal = finalFn();
  assert.strictEqual(pending.length, 1);
  pending[0].resolve({ path: "C:\\ABC", problems: [], notes: [], free: 100, total: 200, needed: 10, later: 10 });
  await pFinal;
  await flush();
  assert.strictEqual(sandbox.state.checking, false);
  assert.strictEqual(sandbox.canGoOn(), true);

  // 2) Stale response arriving after newer typing is ignored.
  getEl("path").value = "C:\\ONE";
  sandbox.checkPath();
  const [id1, fn1] = [...timers.entries()][0];
  timers.delete(id1);
  const p1 = fn1();
  getEl("path").value = "C:\\TWO";
  sandbox.checkPath();
  const [id2, fn2] = [...timers.entries()][0];
  timers.delete(id2);
  const p2 = fn2();

  pending[1].resolve({ path: "C:\\ONE", problems: ["path.invalid"], notes: [], free: 100, total: 200, needed: 10, later: 10 });
  await p1;
  await flush();
  assert.strictEqual(sandbox.state.checking, true);
  assert.strictEqual(sandbox.canGoOn(), false);

  pending[2].resolve({ path: "C:\\TWO", problems: [], notes: [], free: 100, total: 200, needed: 10, later: 10 });
  await p2;
  await flush();
  assert.strictEqual(sandbox.state.checking, false);
  assert.strictEqual(sandbox.state.check.path, "C:\\TWO");
  assert.strictEqual(sandbox.canGoOn(), true);

  // 3) Rejected check_path clears checking and does not leave a stale valid check.
  getEl("path").value = "C:\\ERR";
  sandbox.checkPath();
  const [id3, fn3] = [...timers.entries()][0];
  timers.delete(id3);
  const p3 = fn3();
  pending[3].reject(new Error("boom"));
  await p3;
  await flush();
  assert.strictEqual(sandbox.state.checking, false);
  assert.strictEqual(sandbox.state.check, null);
  assert.strictEqual(sandbox.canGoOn(), false);
})().catch((err) => { console.error(err); process.exit(1); });
"""
    # Expose top-level lexical state/checkPath/canGoOn via vm.runInNewContext
    result = subprocess.run(
        [node, "-e", harness.replace("sandbox.state", "vm.runInNewContext('state', sandbox)")
         .replace("sandbox.checkPath", "vm.runInNewContext('checkPath', sandbox)")
         .replace("sandbox.canGoOn", "vm.runInNewContext('canGoOn', sandbox)"),
         str(js_path)],
        capture_output=True, text=True, check=False,
    )
    assert result.returncode == 0, result.stderr or result.stdout


# ------------------------------------------------------------------ Bug 3 ---

def test_localdata_refuses_missing_db_without_creating_file(tmp_path):
    missing = tmp_path / "nav.sqlite"

    with pytest.raises(FileNotFoundError, match="setup"):
        localdata.add_frequency("KJFK", "TWR", 119.1, db_path=missing)
    assert not missing.exists()

    with pytest.raises(FileNotFoundError, match="setup"):
        localdata.replace_airport("KJFK", [object()], db_path=missing)
    assert not missing.exists()

    with pytest.raises(FileNotFoundError, match="setup"):
        localdata.restore_published("KJFK", db_path=missing)
    assert not missing.exists()

    with pytest.raises(FileNotFoundError, match="setup"):
        localdata.snap_in_place(db_path=missing)
    assert not missing.exists()


def test_audit_frequencies_missing_db_returns_error_without_creating_file(
    tmp_path, monkeypatch
):
    missing = tmp_path / "nav.sqlite"
    monkeypatch.setattr(build, "DB_PATH", missing)

    assert sim_cmds._audit_frequencies(fix=False) == 1
    assert not missing.exists()

    assert sim_cmds._audit_frequencies(fix=True) == 1
    assert not missing.exists()


def test_localdata_handles_uri_special_chars(tmp_path):
    parts = ("dir #1", "100%") if os.name == "nt" else ("dir #1", "q?mark", "100%")
    db_path = tmp_path.joinpath(*parts, "nav.sqlite")
    _create_min_db(db_path)

    assert localdata.snap_in_place(db_path=db_path) == 0


# ------------------------------------------------------------------ Bug 4 ---

def _make_upgrade_zip(path: Path, files: dict[str, bytes]) -> Path:
    with zipfile.ZipFile(path, "w") as zf:
        for rel, data in files.items():
            zf.writestr(f"MeridianATC/{rel}", data)
    return path


def test_upgrade_rollback_restores_all_replaced_entries(tmp_path, monkeypatch):
    target = tmp_path / "app"
    (target / "_internal").mkdir(parents=True)
    (target / "_internal" / "old.py").write_bytes(b"old-internal")
    (target / "MeridianATC.exe").write_bytes(b"old-exe")
    (target / "MeridianATC-console.exe").write_bytes(b"old-console")
    (target / "msfs-panel").mkdir()
    (target / "msfs-panel" / "manifest.json").write_bytes(b"old-panel")
    (target / "xplane-plugin" / "MeridianATC").mkdir(parents=True)
    (target / "xplane-plugin" / "MeridianATC" / "version.json").write_bytes(b"old-xp")
    (target / "data" / "navdata").mkdir(parents=True)
    (target / "data" / "navdata" / "nav.sqlite").write_bytes(b"old-db")
    (target / "data" / "navdata" / "overrides.csv").write_bytes(b"pilot-keep")

    archive = _make_upgrade_zip(
        tmp_path / "release.zip",
        {
            "MeridianATC.exe": b"new-exe",
            "MeridianATC-console.exe": b"new-console",
            "_internal/new.py": b"new-internal",
            "msfs-panel/manifest.json": b"new-panel",
            "xplane-plugin/MeridianATC/version.json": b"new-xp",
            "NEW.txt": b"brand-new",
            "data/navdata/nav.sqlite": b"new-db",
            "data/navdata/overrides.csv": b"should-not-overwrite",
            "data/navdata/extra.csv": b"fail-here",
        },
    )
    payload = core.Payload(archive)
    real_open = payload._zip.open

    def failing_open(info, *args, **kwargs):
        if info.filename.endswith("data/navdata/extra.csv"):
            raise OSError("simulated disk full")
        return real_open(info, *args, **kwargs)

    monkeypatch.setattr(payload._zip, "open", failing_open)
    try:
        with pytest.raises(core.InstallError) as exc_info:
            core.install(
                payload, target,
                core.Options(toolbar_panel=False, xplane_plugin=False),
                register=False,
            )
    finally:
        payload.close()

    assert exc_info.value.key == "err.copy"
    assert (target / "MeridianATC.exe").read_bytes() == b"old-exe"
    assert (target / "MeridianATC-console.exe").read_bytes() == b"old-console"
    assert (target / "_internal" / "old.py").read_bytes() == b"old-internal"
    assert not (target / "_internal" / "new.py").exists()
    assert (target / "msfs-panel" / "manifest.json").read_bytes() == b"old-panel"
    assert (target / "xplane-plugin" / "MeridianATC" / "version.json").read_bytes() == b"old-xp"
    assert (target / "data" / "navdata" / "nav.sqlite").read_bytes() == b"old-db"
    assert (target / "data" / "navdata" / "overrides.csv").read_bytes() == b"pilot-keep"
    assert not (target / "NEW.txt").exists()
    assert not (target / "data" / "navdata" / "extra.csv").exists()
    assert not list(target.glob(".upgrade-backup-*"))


def test_long_prefixes_short_and_unc_paths_on_win32(monkeypatch):
    monkeypatch.setattr(core.sys, "platform", "win32")
    monkeypatch.setattr(core.os.path, "isabs", lambda _p: True)
    assert core._long(Path(r"C:\short\app")) == r"\\?\C:\short\app"
    assert core._long(Path(r"\\server\share\app")) == r"\\?\UNC\server\share\app"
    assert core._long(Path(r"\\?\C:\already\prefixed")) == r"\\?\C:\already\prefixed"


# ------------------------------------------------------------------ Bug 5 ---

@pytest.mark.parametrize(
    "content",
    [": [unclosed\n", "- a\n- b\n", '"just a string"\n'],
)
def test_write_settings_handles_corrupt_and_non_dict_config(tmp_path, content):
    config = tmp_path / "config.yaml"
    config.write_text(content, encoding="utf-8")

    core.write_settings(tmp_path, check=False, language="fr")

    assert config.read_text(encoding="utf-8") == content
    assert not list(tmp_path.glob(".config-*.tmp"))


def test_write_settings_atomic_failure_leaves_original_config(tmp_path, monkeypatch):
    config = tmp_path / "config.yaml"
    original = "# keep comment\nui:\n  check_updates: true\n"
    config.write_text(original, encoding="utf-8")

    monkeypatch.setattr(
        core.os, "replace",
        lambda *_a, **_k: (_ for _ in ()).throw(OSError("replace failed")),
    )
    core.write_settings(tmp_path, check=False, language="fr")

    assert config.read_text(encoding="utf-8") == original
    assert not list(tmp_path.glob(".config-*.tmp"))


def test_install_continues_past_corrupt_config(tmp_path):
    target = tmp_path / "app"
    target.mkdir()
    config = target / "config.yaml"
    config.write_text(": [broken", encoding="utf-8")

    xp_root = tmp_path / "xp12"
    (xp_root / "Resources" / "plugins").mkdir(parents=True)
    archive = _make_upgrade_zip(
        tmp_path / "release.zip",
        {
            "MeridianATC.exe": b"app",
            f"xplane-plugin/{xp.NAME}/{xp.platform_folder()}/{xp.NAME}.xpl": b"xpl",
            f"xplane-plugin/{xp.NAME}/Resources/Doc8643.txt": b"A320\n",
            f"xplane-plugin/{xp.NAME}/version.json": b'{"version":"1.0"}',
        },
    )
    payload = core.Payload(archive)
    try:
        result = core.install(
            payload, target,
            core.Options(toolbar_panel=False, xplane_plugin=True, language="fr"),
            register=False, xplanes=[xp_root],
        )
    finally:
        payload.close()

    assert config.read_text(encoding="utf-8") == ": [broken"
    assert (target / core.UNINSTALLER).is_file()
    assert result["xplane"] == [str(xp_root)]


# ------------------------------------------------------------------ Bug 6 ---

def test_resolve_port_keeps_matching_ini_port_when_silent(monkeypatch):
    monkeypatch.setattr(xp, "probe", lambda *a, **kw: None)

    monkeypatch.setattr(xp, "plugin_ports", lambda: [52510])
    assert xp.resolve_port(configured=52510) == 52510

    monkeypatch.setattr(xp, "plugin_ports", lambda: [52510, 53000])
    assert xp.resolve_port(configured=52510) == 52510


# ------------------------------------------------------------------ Bug 7 ---

def test_navdb_opens_paths_with_uri_special_chars(tmp_path):
    parts = ("dir #1", "100%") if os.name == "nt" else ("dir #1", "q?mark", "100%")
    db_path = tmp_path.joinpath(*parts, "nav.sqlite")
    _create_min_db(db_path)

    db = NavDB(db_path)
    try:
        airport = db.airport("KJFK")
        assert airport is not None
        assert airport.ident == "KJFK"
    finally:
        db.close()


# ------------------------------------------------------------------ Bug 8 ---

def test_db_runways_preserves_none_heading_so_runway_ends_applies_magvar(tmp_path):
    db_path = tmp_path / "nav.sqlite"
    _create_min_db(db_path)

    db = NavDB(db_path)
    try:
        rws = db.db_runways("KJFK")
        assert len(rws) == 1
        assert rws[0].le_heading is None
        assert rws[0].he_heading is None

        ends = {ident: hdg for ident, hdg, _rw in db.runway_ends("KJFK")}
        var = variation(40.6398, -73.7789)
        assert abs(var) > 5.0
        assert ends["04L"] == pytest.approx(to_true(40.0, var))
        assert ends["22R"] == pytest.approx(to_true(220.0, var))
    finally:
        db.close()


# ------------------------------------------------------------------ Bug 9 ---

def test_openair_gnd_datum_parsed_as_agl():
    text = """\
AC D
AN GND TEST
AL 500 GND
AH 2500FT GND
DP 40:00:00 N 010:00:00 E
DP 40:30:00 N 010:00:00 E
DP 40:30:00 N 010:30:00 E

AC D
AN METERS GND
AL 1000FT SFC
AH 500M GND
DP 40:00:00 N 010:00:00 E
DP 40:30:00 N 010:00:00 E
DP 40:30:00 N 010:30:00 E

AC D
AN AMSL TEST
AL GND
AH 2500 AMSL
DP 40:00:00 N 010:00:00 E
DP 40:30:00 N 010:00:00 E
DP 40:30:00 N 010:30:00 E
"""
    vols = {v.name: v for v in simspace.parse_openair(text, "xp0")}
    assert (vols["GND TEST"].lower_ft, vols["GND TEST"].lower_ref) == (500, "AGL")
    assert (vols["GND TEST"].upper_ft, vols["GND TEST"].upper_ref) == (2500, "AGL")
    assert (vols["METERS GND"].lower_ft, vols["METERS GND"].lower_ref) == (1000, "AGL")
    assert vols["METERS GND"].upper_ref == "AGL"
    assert vols["METERS GND"].upper_ft == round(500 * simspace.METERS_TO_FT)
    assert vols["AMSL TEST"].lower_ref == "SFC"
    assert (vols["AMSL TEST"].upper_ft, vols["AMSL TEST"].upper_ref) == (2500, "MSL")


# ----------------------------------------------------------------- Bug 10 ---

def test_unwrap_ring_and_polar_guard():
    east_start = [[179.0, -2.0], [-179.0, -2.0], [-179.0, 2.0], [179.0, 2.0], [179.0, -2.0]]
    unwrapped = build.unwrap_ring(east_start, lon_idx=0)
    assert [p[0] for p in unwrapped] == [179.0, 181.0, 181.0, 179.0, 179.0]

    west_start = [[-179.0, -2.0], [179.0, -2.0], [179.0, 2.0], [-179.0, 2.0], [-179.0, -2.0]]
    unwrapped_west = build.unwrap_ring(west_start, lon_idx=0)
    assert [p[0] for p in unwrapped_west] == [181.0, 179.0, 179.0, 181.0, 181.0]

    polar = [
        [-180.0, -60.0], [-90.0, -60.0], [0.0, -60.0], [90.0, -60.0],
        [180.0, -60.0], [180.0, -90.0], [-180.0, -90.0], [-180.0, -60.0],
    ]
    assert build.unwrap_ring(polar, lon_idx=0) == polar


def test_build_and_navdb_fir_at_antimeridian(tmp_path):
    data_dir = tmp_path / "data"
    _write_minimal_csvs(data_dir, with_boundary=True)
    db_path = tmp_path / "nav.sqlite"
    build.build(data_dir=data_dir, db_path=db_path)

    conn = sqlite3.connect(db_path)
    min_lon, max_lon = conn.execute(
        "SELECT min_lon, max_lon FROM boundaries WHERE id = 'NFFF'"
    ).fetchone()
    conn.close()
    assert (min_lon, max_lon) == (179.0, 181.0)

    db = NavDB(db_path)
    try:
        assert db.fir_at(0.0, 179.5)["id"] == "NFFF"
        assert db.fir_at(0.0, -179.5)["id"] == "NFFF"
        assert db.fir_at(0.0, 0.0) is None
    finally:
        db.close()

    # Legacy DB rows stored without unwrapping still resolve on load.
    legacy = tmp_path / "legacy.sqlite"
    _create_min_db(legacy)
    raw_ring = [[[179.0, -2.0], [-179.0, -2.0], [-179.0, 2.0], [179.0, 2.0], [179.0, -2.0]]]
    conn = sqlite3.connect(legacy)
    conn.execute(
        "INSERT INTO boundaries VALUES (?,?,?,?,?,?,?)",
        ("NFFF", 1, -2.0, 2.0, -179.0, 179.0, json.dumps(raw_ring)),
    )
    conn.execute(
        "INSERT INTO firs VALUES (?,?,?,?,?)",
        ("NFFF", "Nadi Oceanic FIR", "Nadi", "Nadi", "NFFF"),
    )
    conn.commit()
    conn.close()

    legacy_db = NavDB(legacy)
    try:
        assert legacy_db.fir_at(0.0, 179.5)["id"] == "NFFF"
        assert legacy_db.fir_at(0.0, -179.5)["id"] == "NFFF"
        assert legacy_db.fir_at(0.0, 0.0) is None
    finally:
        legacy_db.close()


def test_vfrdata_polygon_and_circle_antimeridian(tmp_path):
    csv_path = tmp_path / "airspace.csv"
    csv_path.write_text(
        vfrdata.AIRSPACE_HEADER
        + "p1,Poly,D,NFNA,0,SFC,5000,MSL,polygon,,,,\"-2 179;-2 -179;2 -179;2 179\",,test\n"
        + "c1,Circ,D,NFNA,0,SFC,5000,MSL,circle,0,179.8,30,,,test\n",
        encoding="utf-8",
    )
    vols = {v.id: v for v in vfrdata.load_airspace([csv_path])}
    poly = vols["p1"]
    assert poly.covers(0.0, 179.5)
    assert poly.covers(0.0, -179.5)
    assert not poly.covers(0.0, 0.0)
    assert not poly.covers(0.0, 170.0)

    circ = vols["c1"]
    assert circ.covers(0.0, 179.9)
    assert circ.covers(0.0, -179.9)
    assert not circ.covers(0.0, -178.0)


def test_simspace_openair_and_msfs_antimeridian():
    text = """\
AC D
AN DATE LINE POLY
AL 0 MSL
AH 5000 MSL
DP 02:00:00 S 179:00:00 E
DP 02:00:00 S 179:00:00 W
DP 02:00:00 N 179:00:00 W
DP 02:00:00 N 179:00:00 E

AC D
AN DATE LINE CIRCLE
AL 0 MSL
AH 5000 MSL
V X=00:00:00 N 179:48:00 E
DC 30
"""
    vols = {v.name: v for v in simspace.parse_openair(text, "xp0")}
    assert vols["DATE LINE POLY"].covers(0.0, 179.5)
    assert vols["DATE LINE POLY"].covers(0.0, -179.5)
    assert not vols["DATE LINE POLY"].covers(0.0, 0.0)
    assert vols["DATE LINE CIRCLE"].covers(0.0, -179.9)
    assert not vols["DATE LINE CIRCLE"].covers(0.0, -178.0)

    msfs = simspace.boundary_volumes(
        {
            "id": 99,
            "name": "DATELINE B",
            "type": 3,
            "minAlt": 0.0,
            "maxAlt": 3000.0,
            "minAltType": 1,
            "maxAltType": 1,
            "vectors": [
                {"type": 1, "lat": -2.0, "lon": 179.0},
                {"type": 2, "lat": -2.0, "lon": -179.0},
                {"type": 2, "lat": 2.0, "lon": -179.0},
                {"type": 2, "lat": 2.0, "lon": 179.0},
            ],
        }
    )
    assert len(msfs) == 1
    assert msfs[0].covers(0.0, 179.5)
    assert msfs[0].covers(0.0, -179.5)
    assert not msfs[0].covers(0.0, 0.0)


def test_approach_areas_antimeridian(tmp_path):
    path = tmp_path / approach_areas.FILE_NAME
    payload = {
        "version": "test",
        "areas": [
            {
                "id": "NADI",
                "name": "Nadi Approach",
                "rings": [
                    [
                        [179.0, -2.0],
                        [-179.0, -2.0],
                        [-179.0, 2.0],
                        [179.0, 2.0],
                        [179.0, -2.0],
                    ]
                ],
            }
        ],
    }
    path.write_bytes(gzip.compress(json.dumps(payload).encode("utf-8")))

    areas = approach_areas.ApproachAreas.load(path)
    assert len(areas.areas) == 1
    area = areas.areas[0]
    assert area.size == pytest.approx(8.0, abs=0.1)
    assert area.covers(0.0, 179.5)
    assert area.covers(0.0, -179.5)
    assert not area.covers(0.0, 0.0)
    assert not area.covers(0.0, 170.0)
