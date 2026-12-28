"""Bell 47G-2 adapter (X-Plane)."""

from __future__ import annotations

from .base import AircraftAdapter

_FUEL_LEVER = "bretts/bell47g2/fuel_lever"
_FUEL_ON = "bretts/bell47g2/fuel_on"


class Bell47G2Adapter(AircraftAdapter):
    """Drive the Bell 47's physical fuel valve rather than the derived selector.

    The XLua fuel script recomputes the stock tank selector from its own
    ``fuel_lever``/``fuel_on`` datarefs every physics frame. Moving the stock
    selector therefore cannot open fuel in a cold aircraft: the script puts it
    straight back to none. The cockpit fuel control writes the custom fuel-on
    dataref directly.
    """

    def write_system(self, variable: str, value: float) -> bool | None:
        if variable != "FUEL TANK SELECTOR:1":
            return None
        try:
            open_fuel = int(round(float(value))) != 0
        except (TypeError, ValueError, OverflowError):
            return False
        ok = self._dref(_FUEL_ON, 1.0 if open_fuel else 0.0)
        if open_fuel:
            ok = bool(self._dref(_FUEL_LEVER, 1.0)) and ok
        return True if ok else None
