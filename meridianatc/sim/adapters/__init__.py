"""Aircraft-specific simulator adapters (e.g. Colimata Concorde FXP, DC Designs Concorde)."""

from __future__ import annotations

from .concorde import ColimataConcordeAdapter, ConcordeAdapter, DcdConcordeAdapter


def adapter_for(model: str, director) -> ConcordeAdapter | None:
    """Return an add-on adapter for ``model``, or ``None`` for stock controls."""
    if model == "colimata_concorde":
        return ColimataConcordeAdapter(director)
    if model == "dcd_concorde":
        return DcdConcordeAdapter(director)
    return None


__all__ = [
    "ConcordeAdapter",
    "ColimataConcordeAdapter",
    "DcdConcordeAdapter",
    "adapter_for",
]
