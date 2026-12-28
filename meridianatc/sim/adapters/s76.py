"""Laminar Research Sikorsky S-76 adapter (X-Plane 12)."""

from __future__ import annotations

from .base import AircraftAdapter

_FUEL_LEVERS = {
    1: "laminar/s76/controls/fuel_lever_L",
    2: "laminar/s76/controls/fuel_lever_R",
}
_LEFT_TANK_POSITIONS = frozenset({2, 19})
_RIGHT_TANK_POSITIONS = frozenset({3, 20})


class SikorskyS76Adapter(AircraftAdapter):
    """Drive the S-76's physical fuel levers instead of the derived stock refs.

    The stock S-76 XLua script copies its internal lever detents back over
    ``sim/cockpit2/fuel/fuel_tank_selector_left/right`` every frame, so the
    generic X-Plane fuel-selector commands can move the stock value for a
    frame but cannot move the cockpit levers or change the real selection.
    Its custom lever positions are 0 OFF, 1 direct feed, 2 prime, and
    3 crossfeed. Meridian's canonical "all/both" request has no S-76 detent;
    the normal direct-feed position is the correct operational equivalent.
    """

    def write_system(self, variable: str, value: float) -> bool | None:
        if not variable.startswith("FUEL TANK SELECTOR:"):
            return None
        try:
            engine = int(variable.rsplit(":", 1)[1])
        except (TypeError, ValueError):
            return False
        path = _FUEL_LEVERS.get(engine)
        if path is None:
            return None
        try:
            position = int(round(float(value)))
        except (TypeError, ValueError, OverflowError):
            return False
        if position == 0:
            lever = 0.0
        elif engine == 1 and position in _RIGHT_TANK_POSITIONS:
            lever = 3.0       # left engine crossfeeding from the right tank
        elif engine == 2 and position in _LEFT_TANK_POSITIONS:
            lever = 3.0       # right engine crossfeeding from the left tank
        else:
            lever = 1.0       # direct feed; also the normal answer to ALL/BOTH
        return True if self._dref(path, lever) else None
