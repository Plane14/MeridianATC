"""Aircraft-specific simulator adapters (Concorde, Airbus, Boeing, Rotorcraft/VTOL)."""

from __future__ import annotations

from .airbus import AirbusAdapter
from .b2707 import B2707Adapter
from .base import AircraftAdapter
from .boeing import BoeingAdapter
from .c90b import KingAirC90BAdapter
from .concorde import ColimataConcordeAdapter, ConcordeAdapter, DcdConcordeAdapter
from .rotorcraft import RotorcraftAdapter

_AIRBUS_MODELS = frozenset({
    "fbw_a32nx", "fbw_a380x", "fenix", "toliss", "mad_a320",
    "ini_a310", "ini_a350", "ini_a380", "inibuilds",
})
_BOEING_MODELS = frozenset({
    "zibo_738", "pmdg_737", "pmdg_747", "pmdg_777", "ifly_737",
})
_ROTOR_MODELS = frozenset({"taog", "nemeth", "cowansim"})


def adapter_for(model: str, director) -> AircraftAdapter | None:
    """Return an add-on or family adapter for ``model``, or ``None`` for stock controls."""
    if model == "colimata_concorde":
        return ColimataConcordeAdapter(director)
    if model == "dcd_concorde":
        return DcdConcordeAdapter(director)
    if model == "devinci_b2707":
        return B2707Adapter(director)
    if model == "laminar_c90b":
        return KingAirC90BAdapter(director)
    if model in _AIRBUS_MODELS:
        return AirbusAdapter(director, model=model)
    if model in _BOEING_MODELS:
        return BoeingAdapter(director, model=model)
    if model in _ROTOR_MODELS:
        return RotorcraftAdapter(director, model=model)
    return None


__all__ = [
    "AircraftAdapter",
    "AirbusAdapter",
    "B2707Adapter",
    "BoeingAdapter",
    "ColimataConcordeAdapter",
    "ConcordeAdapter",
    "DcdConcordeAdapter",
    "KingAirC90BAdapter",
    "RotorcraftAdapter",
    "adapter_for",
]
