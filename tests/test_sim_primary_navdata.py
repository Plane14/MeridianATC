"""The simulator's navigation data is primary; the bundled data the backup."""

import sqlite3
from types import SimpleNamespace

import pytest

from meridianatc.navdata import localdata


def _db(tmp_path):
    path = tmp_path / "nav.sqlite"
    conn = sqlite3.connect(path)
    conn.executescript(
        "CREATE TABLE airports (ident TEXT, name TEXT, spoken TEXT);"
        "CREATE TABLE frequencies (ident TEXT NOT NULL, position TEXT NOT NULL,"
        " mhz REAL NOT NULL, facility TEXT NOT NULL, description TEXT,"
        " priority INTEGER DEFAULT 0);")
    conn.execute("INSERT INTO airports VALUES ('LFPG', 'Charles de Gaulle', 'De Gaulle')")
    conn.executemany(
        "INSERT INTO frequencies VALUES (?,?,?,?,?,?)",
        [("LFPG", "TWR", 118.650, "De Gaulle", "TWR (RWY 08L/26R)", 0),
         ("LFPG", "GND", 121.800, "De Gaulle", "GND", 0)])
    conn.commit()
    conn.close()
    return path


def _rows(path, table="frequencies"):
    conn = sqlite3.connect(path)
    try:
        return conn.execute(
            f"SELECT position, mhz, description FROM {table} "
            "WHERE ident = 'LFPG' ORDER BY position, mhz").fetchall()
    finally:
        conn.close()


def _sim(*entries):
    return [SimpleNamespace(position=p, mhz=m, name=n) for p, m, n in entries]


def test_a_sim_import_sets_the_published_rows_aside_and_restore_brings_them_back(tmp_path):
    path = _db(tmp_path)
    added, gone = localdata.replace_airport(
        "LFPG", _sim(("TWR", 118.650, "DE GAULLE"),
                     ("GND", 121.605, "DE GAULLE")), db_path=path)
    assert (added, gone) == (2, 2)
    assert [r[1] for r in _rows(path)] == [121.6, 118.65]
    assert len(_rows(path, "frequencies_published")) == 2

    assert localdata.restore_published("LFPG", db_path=path) == (2, 2)
    assert [r[1] for r in _rows(path)] == [121.8, 118.65]
    assert _rows(path, "frequencies_published") == []


def test_a_second_import_neither_loses_the_backup_nor_nests_the_runway_note(tmp_path):
    path = _db(tmp_path)
    sim = _sim(("TWR", 118.650, "DE GAULLE"))
    localdata.replace_airport("LFPG", sim, db_path=path)
    localdata.replace_airport("LFPG", sim, db_path=path)
    (tower,) = _rows(path)
    assert tower[2] == "DE GAULLE (TWR (RWY 08L/26R))"
    assert len(_rows(path, "frequencies_published")) == 2


def test_cli_restore_removes_sim_rows_even_without_published_frequencies(tmp_path, monkeypatch):
    from meridianatc import cli
    from meridianatc.cli_cmds import sim_cmds

    path = _db(tmp_path)
    conn = sqlite3.connect(path)
    with conn:
        conn.execute("DELETE FROM frequencies WHERE ident = 'LFPG'")
    conn.close()
    assert localdata.replace_airport(
        "LFPG", _sim(("TWR", 118.650, "DE GAULLE")), db_path=path) == (1, 0)
    conn = sqlite3.connect(path)
    with conn:
        conn.execute("INSERT INTO frequencies VALUES "
                     "('LFPG', 'GND', 121.8, 'Pilot', 'Pilot entry', -2, 'local')")
    conn.close()

    output = []
    monkeypatch.setattr(localdata, "DB_PATH", path)
    monkeypatch.setattr(sim_cmds, "console", SimpleNamespace(print=output.append))
    monkeypatch.setattr(cli, "NavDB", lambda: SimpleNamespace(
        airport=lambda ident: SimpleNamespace(
            ident=ident, name="Charles de Gaulle", spoken="De Gaulle",
            elev_ft=392, dialect="icao"),
        stations=lambda _: [], runways=lambda _: [],
    ))
    args = SimpleNamespace(airport="LFPG", restore=True)
    assert sim_cmds.cmd_freq(args) == 0
    assert _rows(path) == [("GND", 121.8, "Pilot entry")]
    assert "1 simulator frequency removed" in output[0]

    output.clear()
    assert sim_cmds.cmd_freq(args) == 1
    assert "nothing to restore" in output[0]


@pytest.mark.parametrize("reimport", [False, True])
def test_cli_restore_preserves_legacy_import_without_an_archive(tmp_path, monkeypatch, reimport):
    from meridianatc import cli
    from meridianatc.cli_cmds import sim_cmds

    path = _db(tmp_path)
    conn = sqlite3.connect(path)
    with conn:
        conn.executescript(
            "ALTER TABLE frequencies ADD COLUMN source TEXT DEFAULT '';"
            "DELETE FROM frequencies WHERE ident = 'LFPG';"
            "INSERT INTO frequencies VALUES "
            "('LFPG', 'TWR', 118.65, 'De Gaulle', 'Legacy import', -1, 'sim');")
    conn.close()
    if reimport:
        assert localdata.replace_airport(
            "LFPG", _sim(("TWR", 118.650, "DE GAULLE")), db_path=path) == (1, 1)
    before = _rows(path)

    def navdb_after_restore():
        assert _rows(path) == before
        pytest.fail("legacy restore should stop after warning the user")

    output = []
    monkeypatch.setattr(cli, "NavDB", navdb_after_restore)
    monkeypatch.setattr(localdata, "DB_PATH", path)
    monkeypatch.setattr(sim_cmds, "console", SimpleNamespace(print=output.append))
    assert sim_cmds.cmd_freq(SimpleNamespace(airport="LFPG", restore=True)) == 1
    assert "published frequencies cannot be restored" in output[0]
    assert "simulator frequencies kept" in output[0]
    assert _rows(path) == before


def test_an_out_of_band_sim_list_leaves_the_published_rows_live(tmp_path):
    path = _db(tmp_path)
    assert localdata.replace_airport(
        "LFPG", _sim(("APP", 250.0, "MIL")), db_path=path) == (0, 0)
    assert len(_rows(path)) == 2


def _earth_nav(root, custom="", default=""):
    (root / "Resources" / "plugins").mkdir(parents=True)
    for sub, text in (("Custom Data", custom),
                      ("Resources/default data", default)):
        if text:
            d = root / sub
            d.mkdir(parents=True, exist_ok=True)
            (d / "earth_nav.dat").write_text("I\n1200 Version\n" + text + "99\n",
                                             encoding="utf-8")


def test_xplane_lists_nearby_navaids_once_with_the_subscription_winning(tmp_path):
    from meridianatc.integrations.xpnavaids import XPlaneNavaids

    root = tmp_path / "xp"
    _earth_nav(
        root,
        custom="3 50.9000 4.5000 100 11460 130 0.0 HUL ENRT EB HUL VOR/DME\n",
        default=("3 50.9001 4.5001 100 11460 130 0.0 HUL ENRT EB HUL VOR/DME\n"
                 "2 50.8000 4.4000 0 352 50 0.0 BUB ENRT EB BRUSSELS NDB\n"
                 "3 40.0000 -74.0000 0 11300 130 0.0 FAR ENRT K6 FAR VORTAC\n"
                 "4 50.9100 4.4900 175 11030 25 249.9 IBRU EBBR EB 25L ILS-cat-III\n"))
    nav = XPlaneNavaids(root)
    found = nav.nearest(50.9, 4.48, limit=10, max_nm=60.0,
                        types=("VOR", "VOR-DME", "VORTAC", "TACAN", "NDB"))
    assert [(row["ident"], row["type"]) for row, _ in found] == [
        ("HUL", "VOR-DME"), ("BUB", "NDB")]
    assert found[0][0]["lat"] == pytest.approx(50.9)


def test_navdb_asks_the_simulator_before_its_own_table():
    from meridianatc.navdata.db import NavDB

    db = NavDB.__new__(NavDB)
    sim = SimpleNamespace(
        navaid=lambda ident, near=None: {"ident": ident, "lat": 1.0, "lon": 2.0},
        nearest=lambda *a, **k: [({"ident": "SIM"}, 1.0)])
    db.use_sim_navaids(lambda: sim)
    assert db.navaid("HUL")["lat"] == 1.0
    assert db.nearest_navaids(0.0, 0.0)[0][0]["ident"] == "SIM"


def test_xplane_prefers_retuned_navaid_without_hiding_a_distinct_station(tmp_path):
    from meridianatc.integrations.xpnavaids import XPlaneNavaids

    root = tmp_path / "xp"
    _earth_nav(
        root,
        custom="3 50.9100 4.5000 100 11465 130 0.0 HUL ENRT EB HUL VOR/DME\n",
        default=("3 50.9000 4.5000 100 11460 130 0.0 HUL ENRT EB HUL VOR/DME\n"
                 "3 51.9000 4.5000 100 11465 130 0.0 HUL ENRT EB OTHER VOR/DME\n"))
    nearby = XPlaneNavaids(root).nearest(50.9, 4.5)
    assert [row["freq_khz"] for row, _ in nearby] == [114650.0, 114650.0]
    assert [row["lat"] for row, _ in nearby] == [50.91, 51.9]


def test_xplane_deduplicates_reclassified_navaids_but_keeps_separate_dme(tmp_path):
    from meridianatc.integrations.xpnavaids import XPlaneNavaids

    root = tmp_path / "xp"
    _earth_nav(
        root,
        custom=("5 50.9100 4.5000 175 11035 25 249.9 IBRU EBBR EB 25L LOC\n"
                "3 50.9200 4.5000 100 11465 130 0.0 HUL ENRT EB HUL VORTAC\n"),
        default=("4 50.9000 4.5000 175 11030 25 249.9 IBRU EBBR EB 25L ILS\n"
                 "12 50.9000 4.5000 175 11030 25 0.0 IBRU EBBR EB DME\n"
                 "3 50.9000 4.5000 100 11460 130 0.0 HUL ENRT EB HUL VOR/DME\n"))
    nav = XPlaneNavaids(root)
    nearby = nav.nearest(50.9, 4.5)
    assert [(row["type"], row["freq_khz"]) for row, _ in nearby] == [
        ("DME", 110300.0), ("LOC", 110350.0), ("VORTAC", 114650.0),
    ]
    assert nav.nearest(50.9, 4.5, types=("ILS", "VOR-DME")) == []


@pytest.mark.parametrize(("kind", "region", "expected"), [
    ("VOR", "EB", 50.0),
    ("NDB", "EB", 51.0),
    ("VOR", "EG", 52.0),
    ("VOR", "LF", 48.0),
    ("VOR", "", 50.0),
])
def test_pln_without_coordinates_respects_navaid_kind_region_and_near(
        tmp_path, kind, region, expected):
    from meridianatc.atc.route import from_pln, resolver
    from meridianatc.integrations.xpnavaids import XPlaneNavaids
    from meridianatc.navdata.db import NavDB

    root = tmp_path / "xp"
    _earth_nav(
        root,
        custom=("3 10.0 10.0 0 11460 130 0.0 ABC ENRT DN ABC VOR\n"
                "3 52.0 4.0 0 11460 130 0.0 ABC ENRT EG ABC VOR\n"
                "2 51.0 4.0 0 352 50 0.0 ABC ENRT EB ABC NDB\n"),
        default="3 50.0 4.0 0 11465 130 0.0 ABC ENRT EB ABC VOR/DME\n")
    db = NavDB.__new__(NavDB)
    sim = XPlaneNavaids(root)
    db.use_sim_navaids(lambda: sim)
    with sqlite3.connect(":memory:") as conn:
        conn.row_factory = sqlite3.Row
        conn.executescript(
            "CREATE TABLE navaids (ident TEXT, type TEXT, lat REAL, lon REAL);"
            "INSERT INTO navaids VALUES ('ABC', 'NDB', 49, 4), ('ABC', 'VOR', 48, 4);")
        db._local = SimpleNamespace(conn=conn)
        plan = from_pln(f"""
            <FlightPlan.FlightPlan><ATCWaypoint id="ABC">
              <ATCWaypointType>{kind}</ATCWaypointType>
              <ICAO><ICAORegion>{region}</ICAORegion></ICAO>
            </ATCWaypoint></FlightPlan.FlightPlan>
        """, resolver(db, near=(49.0, 4.0)))
    assert [fix.lat for fix in plan.fixes] == [expected]


def test_the_runway_navaid_ignores_a_same_ident_station_on_another_continent():
    from meridianatc.atc.approach_flight import _navaid

    rw = SimpleNamespace(le_ident="25L", he_ident="07R", le_ils="IBR",
                         he_ils="", le_ils_kind="ILS", he_ils_kind="")
    navdb = SimpleNamespace(
        runways=lambda ident: [rw],
        navaid=lambda ident, near=None: {"ident": ident, "type": "VOR",
                                         "freq_khz": 113000.0,
                                         "lat": -33.0, "lon": 151.0},
        nearest_navaids=lambda *a, **k: [])
    assert _navaid(navdb, "EBBR", "25L", "ils", (50.9, 4.48), None) is None


def test_the_runway_navaid_prefers_the_simulator_over_the_database():
    from meridianatc.atc.approach_flight import _navaid

    rw = SimpleNamespace(le_ident="25L", he_ident="07R", le_ils="BRU",
                         he_ils="", le_ils_kind="VOR", he_ils_kind="")
    navdb = SimpleNamespace(
        runways=lambda ident: [rw],
        navaid=lambda ident, near=None: {"ident": ident, "type": "VOR",
                                         "freq_khz": 114600.0,
                                         "lat": 50.9, "lon": 4.5},
        nearest_navaids=lambda *a, **k: [])
    brain = SimpleNamespace(navaid_lookup=lambda ident, **kw: {
        "ident": ident, "type": "VOR", "freq_khz": 114600.0 + 50.0,
        "lat": 50.9, "lon": 4.5})
    nav = _navaid(navdb, "EBBR", "25L", "vor", (50.9, 4.48), brain)
    assert nav.freq_mhz == pytest.approx(114.65)


def test_xplane_fix_region_wins_over_data_tree(tmp_path):
    from meridianatc.integrations.xpground import XPlaneFixes

    custom = tmp_path / "xp" / "Custom Data"
    default = tmp_path / "xp" / "Resources" / "default data"
    custom.mkdir(parents=True)
    default.mkdir(parents=True)
    (custom / "earth_fix.dat").write_text(
        "I\n1200 Version\n10.0 10.0 ABC ENRT DN 2115\n99\n", encoding="utf-8")
    (default / "earth_fix.dat").write_text(
        "I\n1200 Version\n50.0 4.0 ABC ENRT EB 2115\n99\n", encoding="utf-8")
    fixes = XPlaneFixes(roots=[tmp_path / "xp"])
    assert fixes("ABC", "EB") == (50.0, 4.0)
    assert fixes("ABC") == (10.0, 10.0)


def test_the_route_resolver_hands_the_departure_to_the_simulator():
    from meridianatc.atc.route import resolver

    seen = {}

    def sim(ident, region, kind, near=None):
        seen["near"] = near
        return (1.0, 2.0)

    assert resolver(None, sim, near=(50.0, 4.0))("ABC", "", "wpt") == (1.0, 2.0)
    assert seen["near"] == (50.0, 4.0)
    assert resolver(None, lambda i, r, k: (3.0, 4.0))("ABC", "", "wpt") == (3.0, 4.0)


def test_area_lookups_reach_across_the_date_line():
    from meridianatc.navdata.db import _lon_where

    assert _lon_where("lon", 179.0, 181.0) == (
        "(lon >= ? OR lon <= ?)", (179.0, -179.0))
    assert _lon_where("lon", -10.0, 10.0) == ("lon BETWEEN ? AND ?",
                                              (-10.0, 10.0))
    assert _lon_where("lon", -200.0, 200.0) == ("1", ())
