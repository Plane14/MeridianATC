"""Canonical aircraft, rotorcraft, and powered-lift capability catalog.

Single source of truth combining classification, propulsion kind, landing gear
geometry, VTOL/conversion regime, AFCS/IFR capability, and runway/helipad
limits from simulator state + ICAO Doc 8643 + POH metadata.
"""

from __future__ import annotations

from dataclasses import dataclass
from types import SimpleNamespace

from . import aircraft_class as ac
from .tailwheel import is_castoring, is_tailwheel

_IFR_HELI_TYPES = frozenset({
    "S76", "EC35", "EC45", "H145", "H160", "A109", "A139", "B412", "EC25", "AS32",
})
_AFCS_HELI_TYPES = _IFR_HELI_TYPES | frozenset({"B407", "H125"})
_WHEELED_HELI_TYPES = frozenset({"S76", "A109", "A139", "EC25", "AS32", "H47", "H160"})
_RETRACT_HELI_TYPES = frozenset({"S76", "A109", "A139", "H160"})
_VFR_ONLY_FIXED = frozenset({"A103", "L5", "PA18", "J3", "CUB", "ASK21", "ASK1"})
_GLIDER_TYPES = frozenset({"GLID", "ASK21", "DG80", "LS8", "ASW2"})


@dataclass(frozen=True)
class AircraftProfile:
    """Unified capability description used by FO, checklists, and dispatch."""

    icao: str
    aircraft_class: str
    propulsion: str          # piston | turboprop | turboshaft | jet | electric | glider
    gear_kind: str           # tricycle | tailwheel | castoring | skid | wheeled_fixed | wheeled_retract | float | amphib
    vtol_kind: str           # none | helicopter | tiltrotor | lift_cruise | stovl
    flight_mode: str         # fixed_wing | rotorcraft | powered_lift
    retractable_gear: bool = False
    afcs_capable: bool = True
    ifr_capable: bool = True
    pressurized: bool = False
    min_runway_ft: int = 3000
    max_engines: int = 16


def _vtol_kind(code: str, title: str, ac_class: str, state=None) -> str:
    if ac_class == ac.HELICOPTER:
        return "helicopter"
    said = f"{code} {title}".lower().replace("-", " ").replace("_", " ")
    is_vtol_flag = bool(getattr(state, "is_vtol", False)) if state is not None else False
    if ac_class != ac.POWERED_LIFT and not is_vtol_flag:
        return "none"
    if code in ("V22", "A609") or "osprey" in said or "tiltrotor" in said or "aw609" in said:
        return "tiltrotor"
    if code in ("HAR", "AV8B") or (code == "F35" and ("f35b" in said or "stovl" in said)) or "harrier" in said:
        return "stovl"
    return "lift_cruise"


def _propulsion(code: str, ac_class: str, state=None) -> str:
    if state is not None and bool(getattr(state, "is_electric", False)):
        return "electric"
    title = (getattr(state, "title", "") or "").lower() if state is not None else ""
    if code in _GLIDER_TYPES or "ask 21" in title or "ask21" in title or "sailplane" in title:
        return "glider"
    if code in ("ALIA", "A250", "JAS4", "MDNT") or any(
        k in title for k in ("alia", "joby", "midnight", "volocity", "volocopter", "jetson")
    ):
        return "electric"
    raw_en = getattr(state, "engine_type", -1) if state is not None else -1
    if raw_en == ac.SIM_PISTON:
        return "piston"
    if raw_en == ac.SIM_TURBOPROP:
        return "turboshaft" if ac_class == ac.HELICOPTER else "turboprop"
    if raw_en == ac.SIM_HELO_TURBINE:
        return "turboshaft"
    if raw_en == ac.SIM_JET:
        return "jet"
    if raw_en == ac.SIM_NONE:
        return "glider"
    if ac_class == ac.HELICOPTER:
        desc = ac.DOC_8643.get(code, "")
        return "piston" if desc.endswith("P") else "turboshaft"
    if ac_class in (ac.PISTON_SINGLE, ac.PISTON_TWIN):
        return "piston"
    if ac_class in (ac.TURBOPROP_SINGLE, ac.TURBOPROP_TWIN):
        return "turboprop"
    if ac_class == ac.POWERED_LIFT:
        if code in ("V22", "A609"):
            return "turboprop"
        if code in ("HAR", "AV8B", "F35"):
            return "jet"
        return "electric"
    return "jet"


def _gear_kind(code: str, title: str, ac_class: str, state=None) -> tuple[str, bool]:
    on_floats = bool(getattr(state, "on_floats", False)) if state is not None else False
    if ac.amphibious(code, on_floats):
        desc = ac.DOC_8643.get(code, "L")
        if desc.startswith("S"):
            return "float", False
        return "amphib", code not in ("A5", "LAKE")
    if ac_class == ac.HELICOPTER:
        if code in _RETRACT_HELI_TYPES:
            return "wheeled_retract", True
        if code in _WHEELED_HELI_TYPES or any(
            w in title.lower() for w in ("chinook", "puma", "super puma", "skycrane")
        ):
            return "wheeled_fixed", False
        return "skid", False
    probe_state = state if state is not None else SimpleNamespace(type_code=code, title=title)
    if is_tailwheel(probe_state):
        return "tailwheel", False
    if is_castoring(probe_state):
        return "castoring", False
    retract = code in (
        "BE58", "BE36", "BE35", "BE9L", "B350", "PC12", "TBM9", "TBM8", "M20P", "M20T",
        "P28R", "PA24", "PA34", "PA44", "PA46", "C210", "C310", "C340", "C414", "C421",
        "DA42", "DA62", "SF50", "F14", "F4", "C750", "MD82", "B738", "B744", "A320",
        "A333", "CONC", "B2707", "V22", "A609", "HAR", "AV8B", "F35",
    ) or ac_class in (ac.BUSINESS_JET, ac.AIRLINER, ac.TURBOPROP_TWIN)
    return "tricycle", retract


def profile_for(icao: str = "", title: str = "", state=None) -> AircraftProfile:
    """Resolve a complete capability profile from ICAO code, title, and live state."""
    if state is not None:
        code = (icao or getattr(state, "type_code", "") or "").strip().upper()
        name = title or getattr(state, "title", "") or ""
        raw_en = getattr(state, "engine_type", -1)
        en = -1 if raw_en is None else raw_en
        classified = ac.of_state(state) if not icao and not title else ac.classify(
            code,
            engine_type=(None if en < 0 else en),
            engines=getattr(state, "engine_count", 0) or 0,
            category=getattr(state, "category", "") or "",
            title=name,
            airline=bool(getattr(state, "airline", "")),
        )
    else:
        code = (icao or "").strip().upper()
        name = title or ""
        classified = ac.classify(code, title=name)

    ac_class = classified.name
    vtol_kind = _vtol_kind(code, name, ac_class, state)
    if ac_class == ac.HELICOPTER:
        flight_mode = "rotorcraft"
    elif vtol_kind in ("tiltrotor", "stovl"):
        flight_mode = "powered_lift"
    elif vtol_kind == "lift_cruise" or ac_class == ac.POWERED_LIFT:
        # A lift+cruise airframe is an aeroplane whose vertical fans fold
        # away in wingborne flight: BETA's ALIA certifies for runway
        # operations and flies its commercial legs as CTOL because the
        # fans cost the energy the wing does not. The dedicated vertical
        # controller cannot hover it regardless -- a hover without
        # fly-by-wire stabilization is an unstable inverted pendulum, and
        # the live validation aircraft nose-dragged itself inverted the
        # moment hover power hit the pusher -- so the aeroplane flies as
        # the aeroplane it is: rolling takeoff, wingborne cruise,
        # conventional landing, fans never powered (the xpcontrols
        # throttle clamp holds them at zero).
        flight_mode = "fixed_wing"
    else:
        flight_mode = "fixed_wing"

    propulsion = _propulsion(code, ac_class, state)
    gear_kind, retract = _gear_kind(code, name, ac_class, state)
    if ac_class == ac.HELICOPTER:
        ifr_capable = code in _IFR_HELI_TYPES or (
            state is not None and int(getattr(state, "engine_count", 0) or 0) >= 2
        )
        afcs_capable = code in _AFCS_HELI_TYPES or ifr_capable
    elif propulsion == "glider" or code in _VFR_ONLY_FIXED:
        ifr_capable = False
        afcs_capable = code not in _GLIDER_TYPES and code not in ("A103",)
    elif flight_mode == "powered_lift":
        ifr_capable = True
        afcs_capable = True
    else:
        ifr_capable = True
        afcs_capable = True

    from .envelope_model import is_pressurized_type
    pressurized = is_pressurized_type(code, ac_class, state=state)

    return AircraftProfile(
        icao=code,
        aircraft_class=ac_class,
        propulsion=propulsion,
        gear_kind=gear_kind,
        vtol_kind=vtol_kind,
        flight_mode=flight_mode,
        retractable_gear=retract,
        afcs_capable=afcs_capable,
        ifr_capable=ifr_capable,
        pressurized=pressurized,
        min_runway_ft=ac.min_runway_ft(code),
        max_engines=16,
    )


__all__ = ["AircraftProfile", "profile_for"]
