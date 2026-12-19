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
               region: str = "", near: tuple[float, float] | None = None) -> dict | None:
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
            exact = [row for row in candidates if row["region"] == region]
            if exact:
                candidates = exact
        if not candidates:
            return None
        if near is not None:
            nlat, nlon = near
            cos_lat = math.cos(math.radians(nlat))
            candidates.sort(key=lambda r: (
                r["priority"],
                (r["lat"] - nlat) ** 2
                + ((((r["lon"] - nlon + 180.0) % 360.0) - 180.0) * cos_lat) ** 2,
            ))
        else:
            candidates.sort(key=lambda r: r["priority"])
        row = candidates[0]
        kind = {
            2: "NDB",
            3: "VOR",
            4: "ILS",
            5: "LOC",
            12: "DME",
            13: "DME",
        }.get(row["row"], "VOR")
        return {
            "ident": row["ident"], "name": row.get("name", ""),
            "type": kind,
            "freq_khz": row["freq_khz"], "lat": row["lat"],
            "lon": row["lon"], "elev_ft": row["elev_ft"],
            "country": "", "airport": row["airport"],
        }


__all__ = ["XPlaneNavaids"]
