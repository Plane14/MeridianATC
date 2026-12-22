"""Concorde's add-on-specific aircraft systems.

The two supported Concorde models are not modern Airbus/Boeing aircraft
with generic flap, autothrottle and engine-start behaviour. Colimata's
X-Plane aeroplane uses reheat for the takeoff and the transonic
acceleration, while DC Designs' MSFS aeroplane uses reheat levers and
takeoff/climb/cruise rating switches in L: variables. This module owns
those phase-dependent duties; the ordinary flight modes remain in
:mod:`meridianatc.atc.ap`, and the Colimata VFE, nose and trim sequences
remain in :mod:`meridianatc.atc.colimata`.
"""

from __future__ import annotations

import logging

from . import colimata

log = logging.getLogger(__name__)


def _write_lvar(director, name: str, value: float) -> bool:
    try:
        return bool(director.write("L:" + name, float(value)))
    except Exception:
        return False


class ConcordeSystems:
    """The first officer's Concorde-specific systems watch."""

    def __init__(self) -> None:
        self._reheat_on: bool | None = None
        self._rating_mode: tuple[bool, bool] | None = None

    def reset(self) -> None:
        self._reheat_on = None
        self._rating_mode = None

    def tick(self, flight, state) -> None:
        """Run the model-specific systems owed by the current phase."""
        director = getattr(flight, "director", None)
        if director is None:
            return
        model = getattr(director, "_model", "")
        if model == "colimata_concorde":
            self._colimata_reheat(flight, state)
        elif model == "dcd_concorde":
            self._dcd_reheat(flight, state)
            self._dcd_ratings(flight, state)

    # -- shared phase decisions ---------------------------------------------

    @staticmethod
    def _reheat_wanted(flight, state) -> bool:
        """Reheat for takeoff and the transonic acceleration only.

        Colimata's guide calls for reheat through the initial acceleration
        until both a safe height -- roughly 2,000 to 3,000 feet -- and 250
        knots are behind the aeroplane. It comes back on to carry the climb
        through Mach 1 and goes off by Mach 1.7; Concorde supercruises
        above that.
        """
        phase = getattr(getattr(flight, "state", None), "phase", None)
        name = getattr(phase, "value", str(phase or ""))
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        raw_agl = getattr(state, "altitude_agl_ft", None)
        agl = None if raw_agl is None else float(raw_agl)
        mach = float(getattr(state, "airspeed_mach", 0.0) or 0.0)
        if getattr(state, "on_ground", False):
            return name in {"line_up", "takeoff"}
        transonic = 0.9 <= mach < 1.7
        if transonic and name in {"climb", "cruise"}:
            return True
        if name == "takeoff":
            return True
        if name == "climb":
            return (agl is not None and agl < 2500.0) or (0.0 < ias < 250.0)
        return False

    # -- Colimata ------------------------------------------------------------

    def _colimata_reheat(self, flight, state) -> None:
        want = self._reheat_wanted(flight, state)
        if want == self._reheat_on:
            return
        # The CTY/reheat selector is a three-position control and the
        # command is a toggle, so the low-level model integration reads
        # the reheat lamp and presses it only when a change is owed.
        if colimata.reheat(flight.director, want):
            self._reheat_on = want

    # -- DC Designs -----------------------------------------------------------

    def _dcd_reheat(self, flight, state) -> None:
        want = self._reheat_wanted(flight, state)
        if want == self._reheat_on:
            return
        ok = True
        for engine in range(1, 5):
            ok = _write_lvar(flight.director, f"ENG_CTRL{engine}",
                             1.0 if want else 0.0) and ok
        if ok:
            self._reheat_on = want

    def _dcd_ratings(self, flight, state) -> None:
        """Keep the four engine rating switches in the phase's detent.

        ``ENG_FLIGHT_RATING_MODE`` true is takeoff rating; false is flight
        rating. ``ENG_CRUISE_RATING_SWITCH`` true is cruise, false climb.
        """
        phase = getattr(getattr(flight, "state", None), "phase", None)
        name = getattr(phase, "value", str(phase or ""))
        agl = getattr(state, "altitude_agl_ft", None)
        takeoff = name in {"line_up", "takeoff"} or (
            name == "climb" and agl is not None and float(agl) < 2500.0)
        cruise = name == "cruise"
        want = (takeoff, cruise)
        if want == self._rating_mode:
            return
        ok = True
        for engine in range(1, 5):
            ok = _write_lvar(flight.director,
                             f"ENG_FLIGHT_RATING_MODE_{engine}",
                             1.0 if takeoff else 0.0) and ok
            ok = _write_lvar(flight.director,
                             f"ENG_CRUISE_RATING_SWITCH_{engine}",
                             1.0 if cruise else 0.0) and ok
        if ok:
            self._rating_mode = want


__all__ = ["ConcordeSystems"]
