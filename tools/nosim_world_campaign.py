"""Continuous real-time worldwide no-sim chained-flight campaign.

The campaign owns coverage and routing; tools/drive_chain_fo_test.py owns one
chain. Every chain is a subprocess, so a crashed or hung validation cannot
corrupt the coverage ledger. Flight time is never accelerated: each child uses
the real autonomous Engine and wall-clock sleeps throughout preflight, taxi,
flight, turnaround and shutdown.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sqlite3
import subprocess
import sys
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from meridianatc.navdata.build import haversine_nm  # noqa: E402
from meridianatc.navdata.db import NavDB  # noqa: E402
from tools.nosim_fleet import FLEET, FleetAircraft, fleet_with_msfs_scan  # noqa: E402

PYTHON = ROOT / ".venv311" / "bin" / "python"
DRIVER = ROOT / "tools" / "drive_chain_fo_test.py"
DEFAULT_OUT = ROOT / "reports" / "nosim-worldwide"


SCHEMA = """
PRAGMA journal_mode=WAL;
CREATE TABLE IF NOT EXISTS airports (
  ident TEXT PRIMARY KEY,
  type TEXT NOT NULL,
  lat REAL NOT NULL,
  lon REAL NOT NULL,
  elev_ft REAL NOT NULL,
  country TEXT NOT NULL,
  max_runway_ft REAL NOT NULL,
  hard_runway INTEGER NOT NULL,
  covered_count INTEGER NOT NULL DEFAULT 0,
  first_covered_at TEXT,
  last_covered_at TEXT,
  reserved_by TEXT,
  reserved_at TEXT,
  attempts INTEGER NOT NULL DEFAULT 0,
  failures INTEGER NOT NULL DEFAULT 0
);
CREATE TABLE IF NOT EXISTS aircraft_state (
  aircraft_key TEXT PRIMARY KEY,
  current_ident TEXT NOT NULL,
  legs_completed INTEGER NOT NULL DEFAULT 0,
  airports_covered INTEGER NOT NULL DEFAULT 0,
  chains_completed INTEGER NOT NULL DEFAULT 0,
  chains_failed INTEGER NOT NULL DEFAULT 0,
  active_chain INTEGER,
  last_error TEXT,
  updated_at TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS chains (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  aircraft_key TEXT NOT NULL,
  worker TEXT NOT NULL,
  status TEXT NOT NULL,
  created_at TEXT NOT NULL,
  started_at TEXT,
  finished_at TEXT,
  exit_code INTEGER,
  log_path TEXT,
  result_json TEXT,
  error TEXT
);
CREATE TABLE IF NOT EXISTS legs (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  chain_id INTEGER NOT NULL,
  leg_index INTEGER NOT NULL,
  aircraft_key TEXT NOT NULL,
  origin TEXT NOT NULL,
  destination TEXT NOT NULL,
  cruise_ft REAL NOT NULL,
  rules TEXT NOT NULL,
  distance_nm REAL NOT NULL,
  status TEXT NOT NULL,
  created_at TEXT NOT NULL,
  started_at TEXT,
  finished_at TEXT,
  result_json TEXT,
  UNIQUE(chain_id, leg_index)
);
CREATE INDEX IF NOT EXISTS idx_legs_dest ON legs(destination, status);
CREATE INDEX IF NOT EXISTS idx_chains_status ON chains(status);
CREATE TABLE IF NOT EXISTS events (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  at TEXT NOT NULL,
  level TEXT NOT NULL,
  message TEXT NOT NULL
);
"""


def utcnow() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def fuel_flow_pph_for(aircraft: FleetAircraft) -> float:
    """Approximate all-engine cruise fuel flow from published range/endurance.

    The campaign inventory carries range, cruise speed and usable fuel rather
    than engine-deck fuel-flow tables. Deriving the flow from those three is
    intentionally conservative but physically consequential: long chains can
    exhaust fuel and impossible aircraft/runway/range combinations fail instead
    of being silently validated with an infinite tank.
    """
    if aircraft.propulsion in {"electric", "glider", "burner"} or aircraft.fuel_gal <= 0.0:
        return 0.0
    cruise = max(25.0, float(aircraft.cruise_kt or 80.0))
    endurance_h = max(0.2, float(aircraft.range_nm or 100.0) / cruise)
    density = 6.0 if aircraft.propulsion == "piston" else 6.7
    return float(aircraft.fuel_gal) * density / endurance_h


def connect(path: Path) -> sqlite3.Connection:
    # Chain runners are worker threads sharing one serialized ledger. SQLite
    # is already protected by db_lock; the default same-thread guard would
    # kill every runner merely because the connection was opened by main.
    db = sqlite3.connect(path, timeout=30.0, isolation_level=None,
                         check_same_thread=False)
    db.row_factory = sqlite3.Row
    db.execute("PRAGMA busy_timeout=30000")
    return db


class Campaign:
    def __init__(self, args):
        self.args = args
        self.out = Path(args.out).resolve()
        self.out.mkdir(parents=True, exist_ok=True)
        (self.out / "logs").mkdir(exist_ok=True)
        self.db_path = self.out / "coverage.sqlite"
        self.db_lock = threading.RLock()
        self.plan_lock = threading.RLock()
        self.stop_event = threading.Event()
        self.active_threads: dict[int, threading.Thread] = {}
        self.navdb = NavDB()
        self.db = connect(self.db_path)
        with self.db_lock:
            self.db.executescript(SCHEMA)
        self.runways: dict[str, tuple[float, bool]] = {}
        self.airports: dict[str, dict] = {}
        inventory = fleet_with_msfs_scan(args.msfs_scan or None, fleet=FLEET)
        inventory_by_key = {x.key: x for x in inventory}
        self.fleet = ([inventory_by_key[k] for k in args.aircraft.split(",") if k in inventory_by_key]
                      if args.aircraft else inventory)
        if args.modes:
            modes = {x.strip() for x in args.modes.split(",") if x.strip()}
            self.fleet = [x for x in self.fleet if x.mode in modes]
        self.fleet_by_key = {x.key: x for x in self.fleet}
        self._load_airports()
        self._init_aircraft()

    def log(self, level: str, message: str) -> None:
        line = f"{utcnow()} {level.upper()} {message}"
        print(line, flush=True)
        with self.db_lock:
            self.db.execute("INSERT INTO events(at,level,message) VALUES(?,?,?)",
                            (utcnow(), level, message[:2000]))

    def _load_airports(self) -> None:
        nav = sqlite3.connect(ROOT / "data" / "navdata" / "nav.sqlite")
        rows = nav.execute("""
            SELECT a.ident,a.type,a.lat,a.lon,COALESCE(a.elev_ft,0),COALESCE(a.country,''),
                   COALESCE(MAX(r.length_ft),0),
                   MAX(CASE WHEN UPPER(COALESCE(r.surface,'')) GLOB '*ASP*'
                         OR UPPER(COALESCE(r.surface,'')) GLOB '*CON*'
                         OR UPPER(COALESCE(r.surface,'')) GLOB '*BIT*'
                         OR UPPER(COALESCE(r.surface,'')) GLOB '*PAV*'
                       THEN 1 ELSE 0 END)
            FROM airports a LEFT JOIN runways r ON r.ident=a.ident AND COALESCE(r.closed,0)=0
            GROUP BY a.ident
        """).fetchall()
        with self.db_lock:
            existing = self.db.execute("SELECT COUNT(*) FROM airports").fetchone()[0]
            if not existing:
                self.db.execute("BEGIN")
                self.db.executemany(
                    "INSERT OR IGNORE INTO airports(ident,type,lat,lon,elev_ft,country,max_runway_ft,hard_runway) "
                    "VALUES(?,?,?,?,?,?,?,?)", rows)
                self.db.execute("COMMIT")
        for ident, typ, lat, lon, elev, country, maxrw, hard in rows:
            self.airports[ident] = dict(ident=ident, type=typ, lat=lat, lon=lon,
                                        elev_ft=elev, country=country)
            self.runways[ident] = (float(maxrw or 0.0), bool(hard))
        self.log("info", f"airport universe loaded: {len(rows)} airports/airfields")

    def suitable(self, aircraft: FleetAircraft, ident: str) -> bool:
        ap = self.airports.get(ident)
        if not ap:
            return False
        typ = ap["type"]
        maxrw, hard = self.runways.get(ident, (0.0, False))
        mode = aircraft.mode
        notes = (aircraft.notes + " " + aircraft.title).lower()
        watercraft = ("float" in notes or "amphib" in notes
                      or "flying boat" in notes or "seaplane" in notes
                      or aircraft.icao in {"A5", "G21", "CL2T", "DHC2", "DHC6"})
        pure_float = watercraft and "amphib" not in notes and aircraft.runway_ft <= 0
        # A no-sim plant has no terrain mesh, but the campaign still does not
        # seed a light aeroplane above a plausible operating ceiling. The 75%
        # margin leaves climb performance rather than using the absolute
        # ceiling as a runway elevation limit.
        if float(ap.get("elev_ft") or 0.0) > max(1500.0, aircraft.ceiling_ft * 0.75):
            return False
        if typ == "balloonport":
            return mode in {"balloon", "airship", "powered_lift", "rotorcraft"}
        if typ == "heliport":
            return mode in {"rotorcraft", "powered_lift", "gyroplane", "airship", "balloon"}
        if typ == "seaplane_base":
            # Rotorcraft and powered lift can use the shore/pad at a seaplane
            # base even where no land runway is published; fixed-wing access
            # remains watercraft-only.
            if mode in {"rotorcraft", "powered_lift"}:
                return True
            return watercraft and mode == "fixed"
        if typ not in {"small_airport", "medium_airport", "large_airport"}:
            return False
        if pure_float:
            return False
        if mode in {"rotorcraft", "powered_lift", "balloon", "airship"}:
            return True
        if mode == "gyroplane":
            return maxrw >= max(300.0, aircraft.runway_ft)
        if mode == "glider":
            return maxrw >= max(600.0, aircraft.runway_ft)
        if watercraft and maxrw < aircraft.runway_ft:
            # Amphibians may use a water runway where one is published; the
            # type filter above covers pure seaplane bases.
            return False
        if maxrw < aircraft.runway_ft:
            return False
        hard_required = aircraft.propulsion == "jet" and aircraft.runway_ft >= 3000
        if hard_required and maxrw > 0 and not hard:
            return False
        return maxrw > 0

    def _seed_candidates(self, aircraft: FleetAircraft) -> list[str]:
        # One airport per rough geographic cell, ranked toward real airports.
        cells: dict[tuple[int, int], tuple[int, str]] = {}
        rank = {"large_airport": 4, "medium_airport": 3, "small_airport": 2,
                "heliport": 1, "seaplane_base": 1, "balloonport": 0}
        for ident, ap in self.airports.items():
            if not self.suitable(aircraft, ident):
                continue
            cell = (int(math.floor((ap["lat"] + 90.0) / 8.0)),
                    int(math.floor((ap["lon"] + 180.0) / 8.0)))
            score = rank.get(ap["type"], 0) * 100000 + int(self.runways.get(ident, (0, False))[0])
            if score > cells.get(cell, (-1, ""))[0]:
                cells[cell] = (score, ident)
        return [x[1] for x in sorted(cells.values(), reverse=True)]

    def _init_aircraft(self) -> None:
        with self.db_lock:
            have = {r[0] for r in self.db.execute("SELECT aircraft_key FROM aircraft_state")}
        for index, aircraft in enumerate(self.fleet):
            if aircraft.key in have:
                continue
            seeds = self._seed_candidates(aircraft)
            if not seeds:
                self.log("error", f"no suitable seed airport for {aircraft.key} ({aircraft.title})")
                continue
            start = seeds[index % len(seeds)]
            with self.db_lock:
                self.db.execute(
                    "INSERT INTO aircraft_state(aircraft_key,current_ident,updated_at) VALUES(?,?,?)",
                    (aircraft.key, start, utcnow()))
            self.log("info", f"seeded {aircraft.key} at {start}")

    def airport_obj(self, ident: str):
        return self.navdb.airport(ident)

    def choose_next(self, aircraft: FleetAircraft, origin_ident: str,
                    exclude: set[str], covered: set[str], reserved: set[str],
                    failure_counts: dict[str, int] | None = None) -> tuple[str, float] | None:
        origin = self.airport_obj(origin_ident)
        if origin is None:
            return None
        endurance_h = float(aircraft.range_nm or 0.0) / max(
            25.0, float(aircraft.cruise_kt or 80.0))
        reserve_h = 0.75 if aircraft.ifr else 0.5
        # The legal reserve is part of the leg, and taxi/climb/contingency
        # still sit on top of the great-circle cruise figure. A nominal
        # 72 percent of still-air range priced short-endurance jets into
        # tanks they physically could not fill; shrink the planning band
        # by the reserve and a realistic overhead before choosing a field.
        usable_fraction = max(0.15, 1.0 - reserve_h / max(0.2, endurance_h))
        max_range = max(2.0, aircraft.range_nm
                        * min(0.72, usable_fraction * 0.82))
        candidates = self.navdb.nearest_airports(
            origin.lat, origin.lon, limit=5000, max_nm=max_range)
        usable = []
        for airport, distance in candidates:
            ident = airport.ident
            if ident in exclude or ident == origin_ident:
                continue
            if not self.suitable(aircraft, ident):
                continue
            # Hard score ordering: never-covered and unreserved first; then a
            # useful leg length rather than an apron-hop; then geographic order.
            novel = ident not in covered and ident not in reserved
            target = max_range * (0.45 if aircraft.range_nm > 200 else 0.35)
            failures = (failure_counts or {}).get(ident, 0)
            score = ((0 if novel else 100000.0) + failures * 750.0
                     + abs(distance - target) + distance * 0.02)
            usable.append((score, ident, distance))
        if not usable:
            return None
        usable.sort()
        _score, ident, distance = usable[0]
        return ident, distance

    def cruise_for(self, aircraft: FleetAircraft, distance: float) -> float:
        if aircraft.mode == "rotorcraft":
            base = 1500.0 + min(2500.0, distance * 12.0)
        elif aircraft.propulsion in {"jet", "turboprop"}:
            base = min(float(aircraft.ceiling_ft), 18000.0 + distance * 20.0)
            base = math.floor(base / 1000.0) * 1000.0
        else:
            base = 2500.0 + min(5500.0, distance * 12.0)
            base = math.floor(base / 500.0) * 500.0
        return max(1500.0, min(float(aircraft.ceiling_ft), base))

    def rules_for(self, aircraft: FleetAircraft, chain_seq: int) -> str:
        if not aircraft.ifr:
            return "vfr"
        if aircraft.propulsion == "jet" and aircraft.runway_ft >= 3000:
            return "ifr"
        return "ifr" if chain_seq % 2 == 0 else "vfr"

    def reserve_chain(self, aircraft: FleetAircraft) -> int | None:
        with self.plan_lock, self.db_lock:
            row = self.db.execute(
                "SELECT current_ident,legs_completed FROM aircraft_state WHERE aircraft_key=?",
                (aircraft.key,)).fetchone()
            if row is None:
                return None
            origin = row["current_ident"]
            if not self.suitable(aircraft, origin):
                seeds = self._seed_candidates(aircraft)
                if not seeds:
                    return None
                origin = seeds[0]
                self.db.execute("UPDATE aircraft_state SET current_ident=?,updated_at=? WHERE aircraft_key=?",
                                (origin, utcnow(), aircraft.key))
            covered = {r[0] for r in self.db.execute("SELECT ident FROM airports WHERE covered_count>0")}
            reserved = {r[0] for r in self.db.execute("SELECT ident FROM airports WHERE reserved_by IS NOT NULL")}
            failure_counts = dict(self.db.execute("SELECT ident,failures FROM airports WHERE failures>0"))
            exclude = {origin}
            chain_legs = []
            cur = origin
            for _legno in range(max(1, self.args.chain_legs)):
                choice = self.choose_next(aircraft, cur, exclude, covered, reserved,
                                          failure_counts)
                if choice is None:
                    break
                dest, distance = choice
                chain_legs.append((cur, dest, distance))
                exclude.add(dest)
                reserved.add(dest)  # do not pick the same airport twice inside this chain
                cur = dest
            if not chain_legs:
                return None
            worker = f"w{len(self.active_threads) % max(1, self.args.workers)}"
            now = utcnow()
            curdb = self.db.execute("INSERT INTO chains(aircraft_key,worker,status,created_at) VALUES(?,?,?,?)",
                                    (aircraft.key, worker, "reserved", now))
            chain_id = int(curdb.lastrowid)
            seq = int(row["legs_completed"] or 0)
            for leg_index, (orig, dest, distance) in enumerate(chain_legs):
                cruise = self.cruise_for(aircraft, distance)
                endpoint_high = max(
                    float(self.airports.get(orig, {}).get("elev_ft") or 0.0),
                    float(self.airports.get(dest, {}).get("elev_ft") or 0.0))
                agl_floor = 1000.0 if aircraft.mode == "rotorcraft" else 1500.0
                cruise = max(cruise, endpoint_high + agl_floor)
                rules = self.rules_for(aircraft, seq + leg_index)
                self.db.execute(
                    "INSERT INTO legs(chain_id,leg_index,aircraft_key,origin,destination,cruise_ft,rules,distance_nm,status,created_at) "
                    "VALUES(?,?,?,?,?,?,?,?,?,?)",
                    (chain_id, leg_index, aircraft.key, orig, dest, cruise, rules,
                     distance, "reserved", now))
                self.db.execute("UPDATE airports SET reserved_by=?,reserved_at=?,attempts=attempts+1 WHERE ident=?",
                                (f"chain-{chain_id}", now, dest))
            self.db.execute("UPDATE aircraft_state SET active_chain=?,updated_at=? WHERE aircraft_key=?",
                            (chain_id, utcnow(), aircraft.key))
            route = ",".join(f"{a}:{b}" for a, b, _d in chain_legs)
            self.log("info", f"reserved chain {chain_id}: {aircraft.key} {route}")
            return chain_id

    def chain_rows(self, chain_id: int) -> list[sqlite3.Row]:
        with self.db_lock:
            return list(self.db.execute(
                "SELECT * FROM legs WHERE chain_id=? ORDER BY leg_index", (chain_id,)))

    def run_chain(self, chain_id: int) -> None:
        rows = self.chain_rows(chain_id)
        if not rows:
            return
        aircraft = self.fleet_by_key[rows[0]["aircraft_key"]]
        leg_args = ",".join(
            f"{r['origin']}:{r['destination']}:{int(r['cruise_ft'])}:{r['rules']}"
            for r in rows)
        total_nm = sum(float(r["distance_nm"]) for r in rows)
        airborne_s = total_nm / max(35.0, aircraft.cruise_kt) * 3600.0
        timeout = int(max(5400.0, airborne_s * 1.45 + 4200.0 * len(rows)))
        log_path = self.out / "logs" / f"chain-{chain_id}-{aircraft.key}.log"
        sim_source = "xplane" if aircraft.sim in {"xplane12", "additive"} else "simconnect"
        cmd = [str(PYTHON), str(DRIVER),
               "--legs", leg_args,
               "--callsign", f"NOS{chain_id % 10000:04d}",
               "--aircraft-type", aircraft.icao,
               "--title", aircraft.title,
               "--timeout", str(timeout),
               "--label", f"campaign-{chain_id}",
               "--sim-source", sim_source,
               "--stall-kt", str(aircraft.stall_kt or (1.0 if aircraft.mode in {"rotorcraft", "powered_lift"} else 60.0)),
               "--vref-kt", str(aircraft.vref_kt or (55.0 if aircraft.mode in {"rotorcraft", "powered_lift"} else 80.0)),
               "--cruise-kt", str(max(0, aircraft.cruise_kt)),
               "--fuel-gal", str(max(1.0, aircraft.fuel_gal)),
               "--fuel-flow-pph", str(fuel_flow_pph_for(aircraft)),
               "--engine-count", str(max(0, aircraft.engines)),
               "--propulsion", aircraft.propulsion]
        with self.db_lock:
            self.db.execute("UPDATE chains SET status='running',started_at=?,log_path=? WHERE id=?",
                            (utcnow(), str(log_path), chain_id))
            self.db.execute("UPDATE legs SET status='running',started_at=? WHERE chain_id=?",
                            (utcnow(), chain_id))
        self.log("info", f"launch chain {chain_id}: {aircraft.key} {leg_args} timeout={timeout}s")
        try:
            child_env = os.environ.copy()
            child_env.setdefault("MERIDIANATC_TTS_THREADS", "1")
            child_env.setdefault("OMP_NUM_THREADS", "1")
            child_env.setdefault("OPENBLAS_NUM_THREADS", "1")
            child_env.setdefault("MKL_NUM_THREADS", "1")
            with log_path.open("w", encoding="utf-8", errors="replace") as fh:
                proc = subprocess.run(cmd, cwd=ROOT, stdout=fh, stderr=subprocess.STDOUT,
                                      timeout=timeout + 120, check=False, env=child_env)
            text = log_path.read_text(encoding="utf-8", errors="replace") if log_path.exists() else ""
            result_line = next((line.split("RESULT_JSON ", 1)[1] for line in reversed(text.splitlines())
                                if "RESULT_JSON " in line), "")
            result = json.loads(result_line) if result_line else {}
            leg_results = []
            for line in text.splitlines():
                if "LEG_JSON " not in line:
                    continue
                try:
                    leg_results.append(json.loads(line.split("LEG_JSON ", 1)[1]))
                except json.JSONDecodeError:
                    pass
            if leg_results:
                result["legs"] = leg_results
            ok = proc.returncode == 0 and bool(result.get("ok"))
            error = "" if ok else f"exit={proc.returncode} result={result or 'missing'}"
        except Exception as exc:
            result = {}
            ok = False
            error = f"runner exception: {exc}"
        self.finish_chain(chain_id, rows, ok, error, result)

    def finish_chain(self, chain_id: int, rows, ok: bool, error: str, result: dict) -> None:
        now = utcnow()
        aircraft_key = rows[0]["aircraft_key"]
        reported = {}
        for entry in result.get("legs", []) if isinstance(result, dict) else []:
            try:
                reported[int(entry.get("index"))] = entry
            except (TypeError, ValueError):
                continue
        if ok:
            completed = {int(row["leg_index"]) for row in rows}
        else:
            completed = {index for index, entry in reported.items()
                         if entry.get("status") == "done"}
        try:
            failed_index = int(result.get("leg_index", 0))
        except (TypeError, ValueError):
            failed_index = 0
        covered_idents: set[str] = set()
        completed_count = 0
        final_ident = rows[0]["origin"]
        with self.db_lock:
            self.db.execute("UPDATE chains SET status=?,finished_at=?,result_json=?,error=? WHERE id=?",
                            ("done" if ok else "failed", now, json.dumps(result), error[:1000], chain_id))
            for row in rows:
                index = int(row["leg_index"])
                entry = reported.get(index, {})
                leg_json = json.dumps(entry or result)
                if index in completed:
                    completed_count += 1
                    final_ident = row["destination"]
                    covered_idents.update((row["origin"], row["destination"]))
                    self.db.execute("UPDATE legs SET status='done',finished_at=?,result_json=? WHERE id=?",
                                    (now, leg_json, row["id"]))
                elif not ok and index == failed_index:
                    self.db.execute("UPDATE legs SET status='failed',finished_at=?,result_json=? WHERE id=?",
                                    (now, leg_json, row["id"]))
                    self.db.execute("UPDATE airports SET failures=failures+1,reserved_by=NULL,reserved_at=NULL WHERE ident=?",
                                    (row["destination"],))
                else:
                    # A later reserved leg never began when an earlier one
                    # failed. Release it without making that unflown airport
                    # look like validation evidence or a validation failure.
                    self.db.execute("UPDATE legs SET status='interrupted',finished_at=?,result_json=? WHERE id=?",
                                    (now, leg_json, row["id"]))
                    self.db.execute("UPDATE airports SET reserved_by=NULL,reserved_at=NULL WHERE ident=? AND reserved_by=?",
                                    (row["destination"], f"chain-{chain_id}"))
            for ident in covered_idents:
                self.db.execute(
                    "UPDATE airports SET covered_count=covered_count+1,first_covered_at=COALESCE(first_covered_at,?),"
                    "last_covered_at=?,reserved_by=NULL,reserved_at=NULL WHERE ident=?",
                    (now, now, ident))
            if ok:
                self.db.execute(
                    "UPDATE aircraft_state SET current_ident=?,legs_completed=legs_completed+?,"
                    "airports_covered=airports_covered+?,chains_completed=chains_completed+1,active_chain=NULL,"
                    "last_error=NULL,updated_at=? WHERE aircraft_key=?",
                    (final_ident, completed_count, len(covered_idents), now, aircraft_key))
            else:
                # Preserve partial progress: a multi-leg chain that fails on
                # the second leg still leaves the aircraft where the first
                # completed leg put it. Unflown later legs are replanned.
                self.db.execute(
                    "UPDATE aircraft_state SET current_ident=?,legs_completed=legs_completed+?,"
                    "airports_covered=airports_covered+?,chains_failed=chains_failed+1,active_chain=NULL,"
                    "last_error=?,updated_at=? WHERE aircraft_key=?",
                    (final_ident, completed_count, len(covered_idents), error[:1000], now, aircraft_key))
        status = "done" if ok else "failed"
        self.log("info" if ok else "error", f"chain {chain_id} {status}: {aircraft_key} {error}")

    def statuses(self) -> dict:
        with self.db_lock:
            row = self.db.execute("""
                SELECT COUNT(*) total,
                       SUM(CASE WHEN covered_count>0 THEN 1 ELSE 0 END) covered,
                       SUM(CASE WHEN reserved_by IS NOT NULL THEN 1 ELSE 0 END) reserved,
                       SUM(attempts) attempts,
                       SUM(failures) failures
                FROM airports
            """).fetchone()
            chains = dict(self.db.execute("SELECT status,COUNT(*) FROM chains GROUP BY status").fetchall())
            fleet = self.db.execute("SELECT COUNT(*),SUM(legs_completed),SUM(chains_completed),SUM(chains_failed) FROM aircraft_state").fetchone()
            return dict(total=row[0] or 0, covered=row[1] or 0, reserved=row[2] or 0,
                        airport_attempts=row[3] or 0, airport_failures=row[4] or 0,
                        chains=chains, fleet_count=fleet[0] or 0,
                        legs_completed=fleet[1] or 0,
                        chains_completed=fleet[2] or 0,
                        chains_failed=fleet[3] or 0)

    def write_status(self) -> None:
        status = self.statuses()
        status["at"] = utcnow()
        status["active_chains"] = sorted(self.active_threads)
        tmp = self.out / "status.json.tmp"
        tmp.write_text(json.dumps(status, indent=2, sort_keys=True), encoding="utf-8")
        tmp.replace(self.out / "status.json")
        self.write_report(status)

    def write_report(self, status: dict | None = None) -> None:
        """Human-readable snapshot beside the machine-readable ledger."""
        status = status or self.statuses()
        with self.db_lock:
            fleet_rows = list(self.db.execute(
                "SELECT * FROM aircraft_state ORDER BY legs_completed DESC,aircraft_key LIMIT 30"))
            chain_rows = list(self.db.execute(
                "SELECT id,aircraft_key,status,created_at,finished_at,error FROM chains ORDER BY id DESC LIMIT 20"))
            worst_rows = list(self.db.execute(
                "SELECT ident,failures,attempts FROM airports WHERE failures>0 ORDER BY failures DESC,attempts DESC LIMIT 20"))
        lines = [
            "# Worldwide no-sim chained-flight campaign",
            "",
            f"Snapshot: {status.get('at', utcnow())}",
            "",
            f"- Airport coverage: **{status.get('covered', 0)} / {status.get('total', 0)}**",
            f"- Reserved in active chains: {status.get('reserved', 0)}",
            f"- Completed legs: {status.get('legs_completed', 0)}",
            f"- Chains complete/failed: {status.get('chains_completed', 0)} / {status.get('chains_failed', 0)}",
            f"- Airport attempts/failures: {status.get('airport_attempts', 0)} / {status.get('airport_failures', 0)}",
            f"- Active chains: {', '.join(str(x) for x in status.get('active_chains', [])) or 'none'}",
            "",
            "Real-time rule: no virtual-time acceleration; every child leg is flown by an independent wall-clock process.",
            "",
            "## Fleet leaders",
            "",
            "| Aircraft | Position | Legs | Airports | Chains done/failed | Last error |",
            "|---|---:|---:|---:|---:|---|",
        ]
        for row in fleet_rows:
            lines.append(
                f"| {row['aircraft_key']} | {row['current_ident']} | {row['legs_completed']} | "
                f"{row['airports_covered']} | {row['chains_completed']}/{row['chains_failed']} | "
                f"{(row['last_error'] or '').replace('|', '/')} |")
        lines.extend(["", "## Recent chains", "", "| Chain | Aircraft | Status | Created | Finished | Error |",
                      "|---:|---|---|---|---|---|"])
        for row in chain_rows:
            lines.append(
                f"| {row['id']} | {row['aircraft_key']} | {row['status']} | {row['created_at']} | "
                f"{row['finished_at'] or ''} | {(row['error'] or '').replace('|', '/')} |")
        if worst_rows:
            lines.extend(["", "## Most repeated airport failures", "", "| Airport | Failures | Attempts |", "|---|---:|---:|"])
            for row in worst_rows:
                lines.append(f"| {row['ident']} | {row['failures']} | {row['attempts']} |")
        lines.append("")
        tmp = self.out / "summary.md.tmp"
        tmp.write_text("\n".join(lines), encoding="utf-8")
        tmp.replace(self.out / "summary.md")

    def recover_interrupted(self) -> None:
        # A restarted orchestrator cannot know whether a child died with the
        # VM. Reserved/running chains are retryable; their airports return to
        # the pool rather than being silently skipped.
        with self.db_lock:
            running = list(self.db.execute("SELECT id,aircraft_key FROM chains WHERE status IN ('reserved','running')"))
            for row in running:
                chain_id = row["id"]
                dests = [r[0] for r in self.db.execute("SELECT destination FROM legs WHERE chain_id=?", (chain_id,))]
                self.db.execute("UPDATE chains SET status='interrupted',finished_at=?,error='orchestrator restart' WHERE id=?",
                                (utcnow(), chain_id))
                self.db.execute("UPDATE legs SET status='interrupted',finished_at=? WHERE chain_id=?",
                                (utcnow(), chain_id))
                for dest in dests:
                    self.db.execute("UPDATE airports SET reserved_by=NULL,reserved_at=NULL WHERE ident=? AND reserved_by=?",
                                    (dest, f"chain-{chain_id}"))
                self.db.execute("UPDATE aircraft_state SET active_chain=NULL,updated_at=? WHERE aircraft_key=? AND active_chain=?",
                                (utcnow(), row["aircraft_key"], chain_id))
            if running:
                self.log("info", f"recovered {len(running)} interrupted chains")

    def spawn(self, chain_id: int) -> None:
        thread = threading.Thread(target=self._thread_main, args=(chain_id,),
                                  name=f"chain-{chain_id}", daemon=True)
        self.active_threads[chain_id] = thread
        thread.start()

    def _thread_main(self, chain_id: int) -> None:
        try:
            self.run_chain(chain_id)
        finally:
            self.active_threads.pop(chain_id, None)

    def aircraft_available(self) -> list[FleetAircraft]:
        with self.db_lock:
            rows = dict(self.db.execute(
                "SELECT aircraft_key,legs_completed FROM aircraft_state"))
            busy = {key for key, row in self.db.execute(
                "SELECT aircraft_key,active_chain FROM aircraft_state WHERE active_chain IS NOT NULL")}
        order = {x.key: i for i, x in enumerate(self.fleet)}
        available = [x for x in self.fleet if x.key not in busy]
        mode_by_key = {x.key: x.mode for x in self.fleet}
        busy_modes: dict[str, int] = {}
        for key in busy:
            mode = mode_by_key.get(key, "")
            busy_modes[mode] = busy_modes.get(mode, 0) + 1
        # Round-robin by work performed and flight mode, not inventory order.
        # Otherwise the long fixed-wing inventory occupies every worker before
        # the first rotorcraft has flown once, effectively skipping rotorcraft
        # for the opening days of an indefinite campaign.
        return sorted(available,
                      key=lambda x: (int(rows.get(x.key) or 0),
                                     busy_modes.get(x.mode, 0),
                                     order.get(x.key, 9999)))

    def worker_target(self) -> int:
        """Current concurrency target, adjustable without restarting chains."""
        target = max(1, int(self.args.workers))
        try:
            text = (self.out / "workers").read_text().strip()
            if text:
                target = max(1, min(96, int(text)))
        except (OSError, ValueError):
            pass
        return target

    def run(self) -> int:
        self.recover_interrupted()
        self.log("info", f"campaign start: fleet={len(self.fleet)} workers={self.args.workers} chain_legs={self.args.chain_legs}")
        last_status = 0.0
        workers = self.worker_target()
        while not self.stop_event.is_set():
            workers_now = self.worker_target()
            if workers_now != workers:
                self.log("info", f"worker target {workers} -> {workers_now}; active={len(self.active_threads)}")
                workers = workers_now
            while len(self.active_threads) < workers:
                planned = False
                for aircraft in self.aircraft_available():
                    chain_id = self.reserve_chain(aircraft)
                    if chain_id is not None:
                        self.spawn(chain_id)
                        planned = True
                        break
                if not planned:
                    break
            now = time.monotonic()
            if now - last_status >= self.args.status_interval:
                self.write_status()
                s = self.statuses()
                self.log("info", "coverage {covered}/{total} airports; reserved={reserved}; "
                                 "legs={legs_completed}; chains done/failed={chains_completed}/{chains_failed}".format(**s))
                last_status = now
            time.sleep(5.0)
        self.log("info", "stop requested; waiting for active chains is not attempted")
        self.write_status()
        return 0


def arguments():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", default=str(DEFAULT_OUT))
    p.add_argument("--workers", type=int, default=6)
    p.add_argument("--chain-legs", type=int, default=2)
    p.add_argument("--modes", default="fixed,rotorcraft",
                   help="comma-separated fleet modes")
    p.add_argument("--aircraft", default="",
                   help="comma-separated fleet keys; default is every inventory entry in the selected modes")
    p.add_argument("--msfs-scan", default="",
                   help="JSON inventory from tools/scan_msfs_install.py; omitted uses the built-in first-party inventory")
    p.add_argument("--status-interval", type=float, default=300.0)
    return p.parse_args()


def main() -> int:
    args = arguments()
    campaign = Campaign(args)
    return campaign.run()


if __name__ == "__main__":
    raise SystemExit(main())
