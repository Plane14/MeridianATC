"""Typed dual-sim backend bundle and flight-plan contract.

Gives the engine a single, simulator-agnostic surface for the active source
(MSFS SimConnect, X-Plane 12 UDP/Web/Plugin, or manual/replay) so engine
orchestration does not reach into ``simtraffic.sysroot`` or branch on concrete
traffic renderer types.
"""

from __future__ import annotations

import contextlib
from dataclasses import dataclass, field
from typing import Any, Literal

from .capabilities import SimulatorCapabilities, capabilities

PlanKind = Literal["pln", "fms", "none"]


@dataclass(frozen=True)
class SimPlan:
    """Normalized representation of a simulator-loaded flight plan."""

    kind: PlanKind = "none"
    path: str = ""
    entries: tuple[dict[str, Any], ...] = ()
    cruise_ft: int | None = None
    echo_id: str = ""

    @classmethod
    def from_raw(cls, raw: Any) -> SimPlan:
        """Convert legacy untyped return values into a ``SimPlan``."""
        if isinstance(raw, SimPlan):
            return raw
        if isinstance(raw, str) and raw:
            return cls(kind="pln", path=raw)
        if isinstance(raw, (list, tuple)) and raw:
            cleaned = tuple(e for e in raw if isinstance(e, dict))
            if cleaned:
                return cls(kind="fms", entries=cleaned)
        return cls()


@dataclass
class SimBackend:
    """Active simulator collaborators bound to one connection generation."""

    source_key: str = "manual"
    capabilities: SimulatorCapabilities = field(default_factory=lambda: capabilities("manual"))
    state_source: Any = None
    sysroot: str = ""
    traffic_renderer: Any = None
    airport_data: Any = None
    ground_ops: Any = None
    plan_link: Any = None
    weather_probe: Any = None

    @property
    def is_xplane(self) -> bool:
        return self.capabilities.traffic_backend == "xplane_plugin"

    @property
    def is_msfs(self) -> bool:
        return self.capabilities.traffic_backend == "simconnect_ai"

    def close(self) -> None:
        """Best-effort shutdown of owned optional collaborators."""
        for obj in (self.traffic_renderer, self.airport_data, self.ground_ops):
            close = getattr(obj, "close", None)
            if callable(close):
                with contextlib.suppress(Exception):
                    close()


def backend_key(source_name: str, sysroot: str = "") -> str:
    """Stable key identifying a simulator backend and install root."""
    name = (source_name or "manual").strip().lower()
    root = (sysroot or "").strip().casefold()
    return f"{name}:{root}" if root else name


__all__ = ["PlanKind", "SimBackend", "SimPlan", "backend_key"]
