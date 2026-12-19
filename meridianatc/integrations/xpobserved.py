"""Decode X-Plane TCAS targets streamed by MeridianATC-XP v0.3.0+."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class ObservedTcasAircraft:
    """One TCAS target observed inside X-Plane 12."""

    slot: int
    mode_s: int
    callsign: str
    type: str
    lat: float
    lon: float
    altitude_ft: float
    heading: float
    ground_speed_kt: float
    vertical_rate_fpm: float
    on_ground: bool
    received_at: float

    def to_record(self) -> dict:
        """Shape compatible with traffic trackers."""
        return {
            "source": "tcas",
            "slot": self.slot,
            "mode_s": self.mode_s,
            "callsign": self.callsign,
            "type": self.type,
            "lat": self.lat,
            "lon": self.lon,
            "altitude_ft": self.altitude_ft,
            "heading": self.heading,
            "ground_speed_kt": self.ground_speed_kt,
            "vertical_rate_fpm": self.vertical_rate_fpm,
            "on_ground": self.on_ground,
            "received_at": self.received_at,
        }


def parse_tcas_packet(packet: dict, received_at: float) -> list[ObservedTcasAircraft]:
    """Validate and convert a v2 ``tcas`` plugin packet into clean records."""
    if (not isinstance(packet, dict) or packet.get("v") != 2
            or packet.get("t") != "tcas" or not isinstance(packet.get("ac"), list)):
        return []
    out: list[ObservedTcasAircraft] = []
    for row in packet["ac"][:64]:
        if not isinstance(row, dict):
            continue
        try:
            slot = int(row.get("slot", 0))
            mode_s = int(row.get("mode_s", 0))
            lat = float(row["lat"])
            lon = float(row["lon"])
            alt_ft = float(row["alt_ft"])
            raw_hdg = float(row.get("hdg", 0.0))
            gs_raw = float(row.get("gs_kt", 0.0))
            vs = float(row.get("vs_fpm", 0.0))
        except (KeyError, TypeError, ValueError):
            continue
        if (slot < 1 or slot > 63 or mode_s <= 0
                or not (math.isfinite(lat) and -90.0 <= lat <= 90.0)
                or not (math.isfinite(lon) and -180.0 <= lon <= 180.0)
                or not (math.isfinite(alt_ft) and -2000.0 <= alt_ft <= 100000.0)
                or not math.isfinite(raw_hdg)
                or not math.isfinite(gs_raw) or not math.isfinite(vs)):
            continue
        hdg = raw_hdg % 360.0
        gs = max(0.0, gs_raw)
        callsign = str(row.get("id") or f"{mode_s:06X}").strip()[:16]
        ac_type = str(row.get("type") or "").strip().upper()[:8]
        out.append(ObservedTcasAircraft(
            slot=slot,
            mode_s=mode_s,
            callsign=callsign,
            type=ac_type,
            lat=lat,
            lon=lon,
            altitude_ft=alt_ft,
            heading=hdg,
            ground_speed_kt=gs,
            vertical_rate_fpm=vs,
            on_ground=bool(row.get("gnd", False)),
            received_at=received_at,
        ))
    return out
