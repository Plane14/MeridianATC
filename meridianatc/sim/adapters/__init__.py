"""Aircraft-specific simulator adapters (Concorde, Airbus, Boeing, Rotorcraft/VTOL)."""

from __future__ import annotations

from .airbus import AirbusAdapter
from .b738 import LaminarB738Adapter
from .b747 import LaminarB747Adapter
from .b2707 import B2707Adapter
from .base import AircraftAdapter
from .bell47 import Bell47G2Adapter
from .boeing import BoeingAdapter
from .c90b import KingAirC90BAdapter
from .ch53 import CH53EAdapter
from .citx import CitationXAdapter
from .concorde import ColimataConcordeAdapter, ConcordeAdapter, DcdConcordeAdapter
from .md82 import LaminarMD82Adapter
from .rotorcraft import RotorcraftAdapter
from .s76 import SikorskyS76Adapter
from .s97 import S97RaiderAdapter
from .sf50 import VisionSF50Adapter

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
    if model == "laminar_s76":
        return SikorskyS76Adapter(director)
    if model == "laminar_citx":
        return CitationXAdapter(director)
    if model == "laminar_b738":
        return LaminarB738Adapter(director)
    if model == "laminar_sf50":
        return VisionSF50Adapter(director)
    if model == "laminar_md82":
        return LaminarMD82Adapter(director)
    if model == "ch53e":
        return CH53EAdapter(director)
    if model == "laminar_b747":
        return LaminarB747Adapter(director)
    if model == "bell47g2":
        return Bell47G2Adapter(director)
    if model == "s97_raider":
        return S97RaiderAdapter(director)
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
    "Bell47G2Adapter",
    "BoeingAdapter",
    "CH53EAdapter",
    "CitationXAdapter",
    "ColimataConcordeAdapter",
    "ConcordeAdapter",
    "DcdConcordeAdapter",
    "KingAirC90BAdapter",
    "LaminarB738Adapter",
    "LaminarB747Adapter",
    "LaminarMD82Adapter",
    "RotorcraftAdapter",
    "S97RaiderAdapter",
    "SikorskyS76Adapter",
    "VisionSF50Adapter",
    "adapter_for",
]
