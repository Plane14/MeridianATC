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
_WHEELED_HELI_TYPES = frozenset({
    "S76", "A109", "A139", "EC25", "AS32", "H47", "H160",
    "CH53", "H53", "H53S", "EH10", "AW10", "S61", "H225",
})
_RETRACT_HELI_TYPES = frozenset({"S76", "A109", "A139", "H160", "CH53", "H53", "H53S", "EH10", "AW10", "S61"})
_VFR_ONLY_FIXED = frozenset({
    "A103", "L5", "PA18", "J3", "CUB", "ASK21", "AS21", "ASK1",
    "DG1T", "DG10", "LS8", "S12G", "TAUR", "M24", "BALL", "SHIP",
})
_GLIDER_TYPES = frozenset({
    "GLID", "ASK21", "AS21", "ASK1", "DG80", "DG1T", "DG10", "LS8", "ASW2", "S12G", "TAUR",
})
_LIFTING_BODY_TYPES = frozenset({"X15", "STS", "SHU"})
_AIRSHIP_TYPES = frozenset({"SHIP"})
_BALLOON_TYPES = frozenset({"BALL"})
_GYROPLANE_TYPES = frozenset({"M24"})
_MANUAL_SPECIALTY_TYPES = frozenset({"ORNI"})
_TILTROTOR_CODES = frozenset({"V22", "A609", "AW69"})
_STOVL_CODES = frozenset({"HAR", "AV8B"})


@dataclass(frozen=True)
class AircraftProfile:
    """Unified capability description used by FO, checklists, and dispatch."""

    icao: str
    aircraft_class: str
    propulsion: str          # piston | turboprop | turboshaft | jet | electric | glider
    gear_kind: str           # tricycle | tailwheel | castoring | skid | wheeled_fixed | wheeled_retract | float | amphib
    vtol_kind: str           # none | helicopter | gyrodyne | tiltrotor | lift_cruise | stovl
    flight_mode: str         # fixed_wing | rotorcraft | powered_lift
    retractable_gear: bool = False
    # Free-castoring gear, including a castoring wheeled helicopter.
    # gear_kind keeps its wheeled_fixed/wheeled_retract/skid semantics.
    castoring: bool = False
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
    if code == "ROTO" or "rotodyne" in said:
        return "gyrodyne"
    if code in _TILTROTOR_CODES or "osprey" in said or "tiltrotor" in said or "aw609" in said:
        return "tiltrotor"
    if code in ("VOLO", "VOL") or "volocity" in said or "volocopter" in said:
        return "multicopter"
    if code in _STOVL_CODES or (code == "F35" and ("f35b" in said.replace(" ", "") or "stovl" in said)) or "harrier" in said:
        return "stovl"
    return "lift_cruise"


def _propulsion(code: str, ac_class: str, state=None, title: str = "") -> str:
    if state is not None and bool(getattr(state, "is_electric", False)):
        return "electric"
    title = (title or (getattr(state, "title", "") or "") if state is not None
             else title or "").lower()
    if code in _GLIDER_TYPES or any(
        k in title for k in ("ask 21", "ask21", "sailplane", "dg-1001", "dg1001", "ls8", "stemme", "s12g", "taurus")
    ):
        return "glider"
    if code in ("ALIA", "A250", "JAS4", "MDNT", "JBY4", "AMID", "ES30", "VOLO") or any(
        k in title for k in ("alia", "joby", "midnight", "volocity", "volocopter", "jetson", "es-30", "es30")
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
        if code in ("HAR", "AV8B", "F35", "D031", "DO31"):
            return "jet"
        return "electric"
    return "jet"


_FIXED_TURBOPROP_TWINS = frozenset({"DHC6", "C408", "D228", "SC7"})
_RETRACT_TYPES = frozenset({
    "BE58", "BE36", "BE35", "BE60", "BE95", "BE18", "BE9L", "BE20", "B350",
    "PC12", "PC21", "TBM9", "TBM8", "TBM7", "M20P", "M20T", "M600", "EVOT",
    "P28R", "PA24", "PA31", "PA34", "PA44", "PA46", "P31T", "PA38",
    "C210", "C310", "C337", "C340", "C404", "C414", "C421", "C441",
    "DA42", "DA62", "DC3", "BT67", "SF50", "C750", "MD82", "B738", "B744",
    "A320", "A333", "CONC", "B2707", "V22", "A609", "HAR", "AV8B", "F35",
    "L188", "D328", "F27", "F50", "C130", "C17", "A400", "A10", "F18S",
    "L39", "F104", "F106", "F14", "F15", "F16", "F22", "F4", "F117",
    "B1", "B1B", "B2", "B29", "B47", "B52", "SR71", "SR72", "SPIT", "P38",
    "P51", "ALIA", "JAS4", "MDNT", "JBY4", "AMID", "CL41", "CL2T", "U16",
    "PBY", "PBYA", "G21", "G73", "G73T", "LAKE", "A5", "FN33", "SSEA",
})


_AMPHIB_RETRACT_TYPES = frozenset({
    "A5", "LAKE", "CL41", "CL2T", "U16", "PBY", "PBYA",
    "G21", "G73", "G73T", "FN33", "SSEA", "RC3",
})


def _gear_kind(code: str, title: str, ac_class: str, state=None) -> tuple[str, bool]:
    code = (code or "").strip().upper()
    title = title or ""
    explicit = getattr(state, "retractable_gear", None) if state is not None else None
    on_floats = bool(getattr(state, "on_floats", False)) if state is not None else False
    desc = ac.DOC_8643.get(code, "")
    title_low = title.lower()
    state_amphib = None
    for attr in ("amphibious", "is_amphibious"):
        if state is not None and hasattr(state, attr):
            value = getattr(state, attr)
            if value is not None:
                state_amphib = bool(value)
    explicitly_amphibious = bool(state_amphib) or "amphib" in title_low
    water_capable = (ac.amphibious(code, on_floats)
                     or desc[:1] in ("A", "S")
                     or "float" in title_low or "seaplane" in title_low
                     or "pontoon" in title_low)
    if water_capable:
        # Doc 8643 'A' types are true amphibians (hull with wheels).
        # Float conversions of landplanes keep their landplane code --
        # a C172/C180/PA18 on floats is a fixed floatplane unless the
        # model itself declares amphibious/retractable wheels.
        true_amphibian = desc.startswith("A") or explicitly_amphibious
        if true_amphibian:
            if explicit is not None:
                retract_amphib = bool(explicit)
            else:
                retract_amphib = code in _AMPHIB_RETRACT_TYPES \
                    or desc.startswith("A") or explicitly_amphibious
            return "amphib", retract_amphib
        if explicit is True:
            # Retractable wheels on floats are an amphibian by design.
            return "amphib", True
        return "float", bool(explicit) if explicit is not None else False
    if ac_class == ac.HELICOPTER:
        if explicit is True or code in _RETRACT_HELI_TYPES:
            return "wheeled_retract", True
        if code in _WHEELED_HELI_TYPES or any(
            w in title_low for w in ("chinook", "puma", "super puma", "skycrane", "merlin", "aw101", "s-61", "ch-53")
        ):
            return "wheeled_fixed", False
        return "skid", False
    if state is None:
        probe_state = SimpleNamespace(type_code=code, title=title)
    else:
        # Effective code/title arguments win over a stale state, while
        # the state's reported gear flags (tail_dragger, castoring_wheel,
        # on_floats) are preserved.
        probe_state = SimpleNamespace(
            type_code=code, title=title, on_floats=on_floats,
            tail_dragger=getattr(state, "tail_dragger", None),
            castoring_wheel=getattr(state, "castoring_wheel", None))
    if is_tailwheel(probe_state):
        return "tailwheel", (bool(explicit) if explicit is not None else code in _RETRACT_TYPES)
    if is_castoring(probe_state):
        return "castoring", (bool(explicit) if explicit is not None else code in _RETRACT_TYPES)
    if explicit is not None:
        return "tricycle", bool(explicit)
    retract = (
        code in _RETRACT_TYPES
        or (ac_class in (ac.BUSINESS_JET, ac.AIRLINER))
        or (ac_class == ac.TURBOPROP_TWIN and code not in _FIXED_TURBOPROP_TWINS)
    )
    return "tricycle", retract


def profile_for(icao: str = "", title: str = "", state=None) -> AircraftProfile:
    """Resolve a complete capability profile from ICAO code, title, and live state."""
    if state is not None:
        code = ac.canonical_type(icao or getattr(state, "type_code", "") or "")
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
        code = ac.canonical_type(icao or "")
        name = title or ""
        classified = ac.classify(code, title=name)

    ac_class = classified.name
    vtol_kind = _vtol_kind(code, name, ac_class, state)
    name_low = (name or "").lower()
    if code in _BALLOON_TYPES or "hot air balloon" in name_low or "hotairballoon" in name_low:
        flight_mode = "lighter_than_air"
    elif code in _MANUAL_SPECIALTY_TYPES or "ornithopter" in name_low:
        flight_mode = "manual_only"
    elif code in _AIRSHIP_TYPES or any(k in name_low for k in ("skyship", "blimp", "airship")):
        flight_mode = "airship"
    elif code in _GYROPLANE_TYPES or any(k in name_low for k in ("magni", "gyrocopter")):
        flight_mode = "gyroplane"
    elif ac_class == ac.HELICOPTER:
        flight_mode = "rotorcraft"
    elif vtol_kind != "none" or ac_class == ac.POWERED_LIFT:
        flight_mode = "powered_lift"
    elif (code in _GLIDER_TYPES and code not in ("S12G", "TAUR")) or (
        code in _LIFTING_BODY_TYPES and state is not None and not getattr(state, "on_ground", True)
    ):
        flight_mode = "glider"
    else:
        flight_mode = "fixed_wing"

    propulsion = _propulsion(code, ac_class, state, name)
    gear_kind, retract = _gear_kind(code, name, ac_class, state)
    castoring = False
    if ac_class == ac.HELICOPTER and gear_kind.startswith("wheeled"):
        # X-Plane publishes the gear-castors flag and X-Plane's zero tiller
        # travel is a fallback there. SimConnect publishes no castoring flag,
        # so besides the explicit flag keep conservative config aliases and
        # the title-fragment rule (tailwheel.is_castoring). No helicopter
        # type is assumed castoring from its ICAO code alone: a false
        # classification would replace a real steerable nosewheel's tiller
        # with differential braking.
        flag = getattr(state, "castoring_wheel", None) \
            if state is not None else None
        if flag is None and state is not None:
            for attr in ("nosewheel_castoring", "castoring_nosewheel",
                         "free_castoring"):
                seen = getattr(state, attr, None)
                if seen is not None:
                    flag = bool(seen)
                    break
        probe = SimpleNamespace(
            type_code=code, title=name, castoring_wheel=flag)
        castoring = bool(is_castoring(probe))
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
        castoring=castoring,
        afcs_capable=afcs_capable,
        ifr_capable=ifr_capable,
        pressurized=pressurized,
        min_runway_ft=ac.min_runway_ft(code),
        max_engines=16,
    )


__all__ = ["AircraftProfile", "profile_for"]
