"""X-Plane's localizers and VORs from earth_nav.dat.

X-Plane publishes every localizer in plain navigation data rather than the
airport's apt.dat. The rows needed here are the documented XP-NAV format:
``4/5 lat lon elev frequency*100 range bearing ident airport region runway``.
"""

from __future__ import annotations

import logging
import math
import threading
from pathlib import Path

from ..xplane_plugin import install_roots

log = logging.getLogger(__name__)

_SAME_STATION_NM = 15.0
_KIND_FAMILY = {"LOC": "ILS", "VOR-DME": "VOR", "VORTAC": "VOR", "TACAN": "VOR"}


def _rows(path: Path, priority: int = 0):
    try:
        lines = path.read_text(encoding="utf-8", errors="ignore").splitlines()
    except OSError:
        return
    for line in lines:
        fields = line.split()
        if len(fields) < 9 or fields[0] not in ("2", "3", "4", "5", "12", "13"):
            continue
        try:
            row_id = int(fields[0])
            freq_units = float(fields[4])
            # NDB (row 2) stores kHz directly; VOR/ILS/LOC/DME store MHz * 100.
            freq_khz = freq_units if row_id == 2 else freq_units * 10.0
            airport = fields[8].upper() if row_id in (4, 5, 12, 13) else ""
            region = fields[9].upper() if len(fields) > 9 else ""
            runway = fields[10].upper() if (row_id in (4, 5) and len(fields) > 10) else ""
            if row_id in (4, 5):
                name = " ".join(fields[11:]) if len(fields) > 11 else ""
            else:
                name = " ".join(fields[10:]) if len(fields) > 10 else ""
            yield {
                "row": row_id,
                "priority": priority,
                "lat": float(fields[1]), "lon": float(fields[2]),
                "elev_ft": float(fields[3]),
                "freq_khz": freq_khz,
                "ident": fields[7].upper(),
                "airport": airport,
                "region": region,
                "runway": runway,
                "name": name,
            }
        except (ValueError, IndexError):
            continue


class XPlaneNavaids:
    """An ident/airport/runway lookup over every earth_nav.dat."""

    def __init__(self, root=None):
        raw = install_roots(root) if root is not None else install_roots()
        seen: set[str] = set()
        self._roots = []
        for entry in raw:
            key = str(entry).casefold()
            if key not in seen:
                seen.add(key)
                self._roots.append(entry)
        self._lock = threading.RLock()
        self._records: list[dict] | None = None
        self._warming = False

    def _load(self) -> list[dict]:
        with self._lock:
            if self._records is not None:
                return self._records
            records = []
            # Custom Data (priority 0) always takes precedence over Resources/default data (priority 1).
            for root in self._roots:
                for priority, path in (
                        (0, root / "Custom Data" / "earth_nav.dat"),
                        (1, root / "Resources" / "default data" / "earth_nav.dat")):
                    records.extend(_rows(path, priority=priority) or ())
            self._records = records
            return records

    def navaid(self, ident: str, airport: str = "", runway: str = "",
               region: str = "", near: tuple[float, float] | None = None, *,
               types=()) -> dict | None:
        ident = (ident or "").strip().upper()
        airport = (airport or "").strip().upper()
        runway = (runway or "").strip().upper()
        region = (region or "").strip().upper()
        if not ident:
            return None
        candidates = [row for row in self._load() if row["ident"] == ident]
        if airport:
            exact = [row for row in candidates if row["airport"] == airport]
            if not exact:
                # Never substitute an unrelated airport's localizer/DME.
                if any(row["row"] in (4, 5, 12, 13) and row["airport"] for row in candidates):
                    return None
            else:
                candidates = exact
        if runway:
            exact = [row for row in candidates if row["runway"] == runway]
            if not exact:
                return None
            candidates = exact
        if region:
            candidates = [row for row in candidates if row["region"] == region]
        if types:
            wanted = {t.upper() for t in types}
            candidates = [row for row in candidates if _kind(row) in wanted]
        if not candidates:
            return None
        if near is None:
            return _as_row(min(candidates, key=lambda row: row["priority"]))
        from ..navdata.build import haversine_nm

        stations = _unique_stations(
            (rec["priority"], haversine_nm(*near, rec["lat"], rec["lon"]), _as_row(rec))
            for rec in candidates)
        return min(stations, key=lambda item: item[1])[0]

    @property
    def ready(self) -> bool:
        """Whether the files are read, so a lookup will not block on disk."""
        return self._records is not None

    def warm(self) -> None:
        """Read the files on a background thread, once."""
        with self._lock:
            if self._records is not None or self._warming:
                return
            self._warming = True
        threading.Thread(target=self._load, name="MeridianATC-xpnav",
                         daemon=True).start()

    def nearest(self, lat: float, lon: float, limit: int = 5,
                max_nm: float = 120.0, types=()) -> list[tuple[dict, float]]:
        """The navaids within ``max_nm``, nearest first, as NavDB rows.

        ``types`` are the database's names (VOR, VORTAC, VOR-DME, TACAN,
        NDB, ILS, LOC, DME); empty means any. A navaid both data trees
        carry is listed once, from the subscription data.
        """
        from ..navdata.build import haversine_nm

        wanted = {t.upper() for t in types or ()}
        search_nm = max_nm + _SAME_STATION_NM
        dlat = search_nm / 60.0
        cos_lat = max(0.02, math.cos(math.radians(lat)))
        dlon = min(180.0, search_nm / (60.0 * cos_lat))
        candidates = []
        for rec in self._load():
            if abs(rec["lat"] - lat) > dlat:
                continue
            if abs(((rec["lon"] - lon + 180.0) % 360.0) - 180.0) > dlon:
                continue
            d = haversine_nm(lat, lon, rec["lat"], rec["lon"])
            if d <= search_nm:
                candidates.append((rec["priority"], d, _as_row(rec)))
        out = [(row, d) for row, d in _unique_stations(candidates)
               if d <= max_nm and (not wanted or row["type"] in wanted)]
        out.sort(key=lambda item: item[1])
        return out[:limit]


def _unique_stations(candidates):
    from ..navdata.build import haversine_nm

    stations: dict[tuple[str, str], list[dict]] = {}
    for _, d, row in sorted(candidates, key=lambda item: item[:2]):
        kind = row["type"]
        family = _KIND_FAMILY.get(kind, kind)
        same_ident = stations.setdefault((row["ident"], family), [])
        if any(haversine_nm(row["lat"], row["lon"], held["lat"], held["lon"])
               <= _SAME_STATION_NM for held in same_ident):
            continue
        same_ident.append(row)
        yield row, d


def _kind(rec: dict) -> str:
    """The database's navaid type for one earth_nav.dat record."""
    code = rec["row"]
    name = (rec.get("name") or "").upper()
    if code == 2:
        return "NDB"
    if code == 3:
        if "VORTAC" in name:
            return "VORTAC"
        if "VOR/DME" in name or "VOR-DME" in name:
            return "VOR-DME"
        return "VOR"
    if code in (12, 13):
        return "TACAN" if "TACAN" in name and "VORTAC" not in name else "DME"
    return {4: "ILS", 5: "LOC"}.get(code, "VOR")


def _as_row(rec: dict) -> dict:
    return {
        "ident": rec["ident"], "name": rec.get("name", ""),
        "type": _kind(rec),
        "freq_khz": rec["freq_khz"], "lat": rec["lat"],
        "lon": rec["lon"], "elev_ft": rec["elev_ft"],
        "country": "", "airport": rec["airport"], "region": rec["region"],
    }


__all__ = ["XPlaneNavaids"]
