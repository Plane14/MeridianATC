"""Wire parser for the MSFS 2024 planned-route bridge.

``MeridianATCRoute.wasm`` owns the simulator-side half of this protocol. It
uses the MSFS 2024 WASM Planned Route API -- the only supported API that
reads the live EFB/world-map route rather than the path of a saved ``.pln``
-- and publishes a compact text snapshot through a SimConnect client-data
area. The area is at most 8192 bytes, so the wire format is deliberately
terse rather than JSON.

Packet layout::

    uint32 little-endian sequence
    NUL-padded UTF-8 text

Text layout::

    MROUTE1|OK|<total legs>|<written legs>|<truncated>
    H|<dep type>|<dep ident>|<dest type>|<dest ident>|<dep runway>|<sid>|<sid trans>|<arr runway>|<star>|<star trans>|<approach>|<approach trans>|<cruise type>|<cruise ft>|<is vfr>
    L|<leg type>|<fix type>|<region>|<airport>|<ident>|<via>|<alt type>|<alt ft>|<lat>|<lon>|<ref type>|<ref region>|<ref airport>|<ref ident>|<bearing deg>|<distance nm>

A ``MROUTE1|NONE|0|0|0`` packet is a positive answer too: the modern API is
present and there is no user route. That is different from no packet at all,
which means the bridge module is absent (notably MSFS 2020) and the caller
should use the legacy ``RequestSystemState("FlightPlan")`` path instead.
"""

from __future__ import annotations

import logging
import struct

from ..atc.route import MsfsEnrouteLeg, MsfsPlannedRoute

log = logging.getLogger(__name__)

ROUTE_PACKET_SIZE = 8192
ROUTE_WIRE_MAGIC = "MROUTE1"


def split_packet(raw: bytes) -> tuple[int, str]:
    """``(sequence, text)`` of a route packet, or ``(0, "")`` when malformed."""
    if not isinstance(raw, (bytes, bytearray)) or len(raw) < 5:
        return 0, ""
    seq = struct.unpack_from("<I", raw, 0)[0]
    text = bytes(raw[4:]).split(b"\x00", 1)[0].decode("utf-8", "replace").strip()
    return int(seq), text


def _int(raw: str, default: int = 0) -> int:
    try:
        return int(float(raw))
    except (TypeError, ValueError):
        return default


def _float(raw: str, default: float = 0.0) -> float:
    try:
        return float(raw)
    except (TypeError, ValueError):
        return default


def _bool01(raw: str) -> bool:
    return raw.strip() in ("1", "true", "TRUE", "yes")


def _altitude_ft(raw: str, alt_type: int) -> int:
    """The wire altitude in feet: type two is a flight level."""
    value = _int(raw)
    return value * 100 if alt_type == 2 else value


def parse_route_text(text: str) -> MsfsPlannedRoute | None:
    """Parse the text half of a bridge packet."""
    lines = [line for line in (text or "").splitlines() if line]
    if not lines or not lines[0].startswith(ROUTE_WIRE_MAGIC + "|"):
        return None
    first = lines[0].split("|")
    if len(first) < 5:
        return None
    status = first[1].upper()
    total = max(0, _int(first[2]))
    written = max(0, _int(first[3]))
    truncated = _bool01(first[4])
    if status != "OK":
        return MsfsPlannedRoute(status=status, total_legs=total,
                                written_legs=written, truncated=truncated)

    header: list[str] = []
    legs: list[MsfsEnrouteLeg] = []
    for line in lines[1:]:
        parts = line.split("|")
        if parts[0] == "H" and len(parts) >= 16:
            header = parts
        elif parts[0] == "L" and len(parts) >= 17:
            alt_type = _int(parts[7])
            legs.append(MsfsEnrouteLeg(
                leg_type=_int(parts[1]),
                fix_type=parts[2][:1].upper(),
                region=parts[3].upper(),
                airport=parts[4].upper(),
                ident=parts[5].upper(),
                via=parts[6].upper(),
                alt_type=alt_type,
                alt_ft=_altitude_ft(parts[8], alt_type),
                lat=_float(parts[9]),
                lon=_float(parts[10]),
                ref_type=parts[11][:1].upper(),
                ref_region=parts[12].upper(),
                ref_airport=parts[13].upper(),
                ref_ident=parts[14].upper(),
                bearing_deg=_float(parts[15]),
                distance_nm=_float(parts[16]),
            ))
    if not header:
        return None
    cruise_type = _int(header[13])
    return MsfsPlannedRoute(
        status=status,
        total_legs=total,
        written_legs=written,
        truncated=truncated,
        origin=header[2].upper(),
        destination=header[4].upper(),
        departure_runway=header[5].upper(),
        sid=header[6].upper(),
        sid_transition=header[7].upper(),
        arrival_runway=header[8].upper(),
        star=header[9].upper(),
        star_transition=header[10].upper(),
        approach=header[11].upper(),
        approach_transition=header[12].upper(),
        cruise_type=cruise_type,
        cruise_ft=_altitude_ft(header[14], cruise_type),
        is_vfr=_bool01(header[15]),
        legs=tuple(legs),
    )


def parse_packet(raw: bytes) -> MsfsPlannedRoute | None:
    """Parse one packet received from ``MeridianATC.Route``."""
    seq, text = split_packet(raw)
    if not text:
        return None
    parsed = parse_route_text(text)
    if parsed is None:
        log.debug("unrecognised MSFS planned-route packet seq=%s", seq)
    return parsed


def plan_key(plan: MsfsPlannedRoute) -> tuple:
    """A stable semantic fingerprint, ignoring packet sequence numbers."""
    return (
        plan.status, plan.origin, plan.destination, plan.departure_runway,
        plan.sid, plan.sid_transition, plan.arrival_runway, plan.star,
        plan.star_transition, plan.approach, plan.approach_transition,
        plan.cruise_ft, plan.is_vfr,
        tuple(
            (leg.leg_type, leg.fix_type, leg.region, leg.airport, leg.ident,
             leg.via, leg.alt_ft, round(leg.lat, 6), round(leg.lon, 6),
             leg.ref_type, leg.ref_region, leg.ref_airport, leg.ref_ident,
             round(leg.bearing_deg, 3), round(leg.distance_nm, 3))
            for leg in plan.legs
        ),
    )


__all__ = [
    "ROUTE_PACKET_SIZE",
    "ROUTE_WIRE_MAGIC",
    "parse_packet",
    "parse_route_text",
    "plan_key",
    "split_packet",
]
