"""Canonical quick-reply phrases shared across Web UI, MSFS Panel, and EFB."""

from __future__ import annotations

from fastapi import FastAPI

CANONICAL_PHRASES: dict[str, list[str]] = {
    "preflight": ["request clearance", "request pushback", "radio check"],
    "cleared": ["ready to taxi", "request pushback"],
    "pushback": ["ready to taxi"],
    "taxi_out": ["holding short, ready for departure", "say again"],
    "holding_short": ["holding short, ready for departure"],
    "lined_up": ["ready for departure"],
    "takeoff": ["with you, climbing", "request climb"],
    "departure": ["with you, climbing", "request climb", "request direct"],
    "enroute": ["request climb", "request descent", "request direct"],
    "descent": ["request descent", "request approach", "field in sight"],
    "approach": ["request approach", "field in sight", "going around"],
    "landing": ["going around"],
    "landed": ["request taxi to parking"],
    "taxi_in": ["request taxi to parking"],
}

VFR_CIRCUIT_PHRASES: list[str] = [
    "downwind",
    "final",
    "touch and go",
    "full stop",
    "runway vacated",
    "leaving the zone",
]

VFR_PHRASES: dict[str, list[str]] = {
    "preflight": ["request vfr departure", "request taxi", "radio check"],
    "cleared": ["request taxi"],
    "taxi_out": ["ready for departure", "say again"],
    "holding_short": ["ready for departure"],
    "lined_up": ["lined up"],
    "takeoff": ["leaving the zone", "downwind"],
    "departure": ["leaving the zone", "request frequency change"],
    "enroute": ["inbound for landing", "request frequency change"],
    "descent": ["inbound for landing", "downwind"],
    "approach": ["downwind", "final", "full stop"],
    "landing": ["full stop", "runway vacated"],
    "landed": ["runway vacated", "request taxi to parking"],
    "taxi_in": ["request taxi to parking"],
}

_AIRBORNE_PHASES = frozenset({
    "takeoff", "departure", "enroute", "descent", "approach", "landing",
})


def phrases_for(flight_rules: str = "IFR", phase: str = "preflight",
                pattern_work: bool = False) -> list[str]:
    """Return canonical phrases for the current rules, phase, and pattern mode."""
    phase_key = str(phase or "preflight")
    if pattern_work and phase_key in _AIRBORNE_PHASES:
        return list(VFR_CIRCUIT_PHRASES)
    if str(flight_rules or "IFR").upper() == "VFR":
        return list(VFR_PHRASES.get(phase_key, ["say again", "radio check"]))
    return list(CANONICAL_PHRASES.get(phase_key, ["say again", "radio check"]))


def register(app: FastAPI, engine=None) -> None:
    """Expose GET /api/phrases on both main and setup apps."""

    @app.get("/api/phrases")
    async def phrases() -> dict:
        session = getattr(engine, "session", None) if engine is not None else None
        phase = getattr(getattr(session, "phase", None), "value", None) or "preflight"
        if session is not None and hasattr(session, "ifr"):
            rules = "IFR" if session.ifr else "VFR"
        else:
            rules = str(getattr(session, "flight_rules", "IFR") or "IFR")
        pattern = bool(getattr(session, "pattern_work", False))
        return {
            "phrases": CANONICAL_PHRASES,
            "vfr_phrases": VFR_PHRASES,
            "vfr_circuit": VFR_CIRCUIT_PHRASES,
            "phase": phase,
            "rules": rules,
            "current": phrases_for(rules, phase, pattern),
        }
