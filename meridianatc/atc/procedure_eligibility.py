"""Aircraft-specific SID/STAR eligibility.

The procedure database says what a transition asks of the aircraft --
ordinary RNAV coding, RF legs or a low RNP value -- while the aircraft
model says what the airframe can plausibly do. Neither alone is enough:
a turbojet procedure is not a helicopter procedure merely because the
helicopter has a moving-map box, and an RF leg is not an ordinary RNAV
procedure merely because the aircraft is RNAV capable.

The answers here are deliberately conservative where equipment cannot be
known from a type designator. A caller with better evidence (the FMS is
loaded, GPS drives the HSI, the operator is RNP-AR approved) can pass it
explicitly; invented traffic uses the type/class defaults.
"""

from __future__ import annotations

from dataclasses import dataclass

from . import aircraft_class as ac
from .procedure_legs import ProcedureTransition, TerminalProcedure


@dataclass(frozen=True)
class NavCapability:
    """What this aircraft may be cleared for."""

    fixed_wing_terminal: bool
    rnav: bool
    rnp_ar: bool
    why: str


# Light aircraft whose common simulator fit is a modern GPS/FMS. The type
# designator alone cannot distinguish a steam-gauge C172 from a G1000 one,
# so callers with avionics evidence should pass it explicitly; this table
# only keeps the usual glass cockpit types from being treated as unable.
_RNAV_PISTON_TYPES = frozenset({
    "C172", "C182", "C206", "C210", "T206", "T210",
    "SR20", "SR22", "DA40", "DA42", "DA62", "PA46", "M20T",
    "BE36", "BE58", "P28R", "RV10", "BL8",
})

# Types that are ordinarily conventional-navigation-only in their common
# simulator fit, whatever their class fallback would say.
_NON_RNAV_TYPES = frozenset({
    "J3", "CUB", "PA18", "L5", "T6", "P51", "SPIT", "DH82", "AN2",
    "JU52", "DC3", "B17", "B24", "B25", "B29", "JN4", "NYP", "WACO",
    "YMF5", "DRCO", "ASK21", "AS21", "GLID", "LS8", "DG1T", "DG10",
})


def _unpowered(type_code: str) -> bool:
    description = ac.DOC_8643.get(ac.canonical_type(type_code), "")
    return bool(description) and description.endswith("-")


def nav_capability(type_code: str = "", class_name: str = "", *,
                   rnav_capable: bool | None = None,
                   rnp_ar_capable: bool | None = None) -> NavCapability:
    """The navigation capability to plan against.

    Explicit evidence wins. Otherwise the class and type answer: turbine
    transport aircraft are treated as RNAV capable, RNP AR only where the
    existing approach policy already treats the operation as an airliner's,
    and light piston types only where the type table names a common glass
    fit. Helicopters and powered lift are capable airframes but not users
    of fixed-wing terminal procedures, which are the only procedures this
    source decodes today.
    """
    code = ac.canonical_type(type_code)
    cls = class_name or ac.classify(code).name
    fixed_wing = cls not in (ac.HELICOPTER, ac.POWERED_LIFT) \
        and not _unpowered(code)
    if not fixed_wing:
        return NavCapability(False, False, False,
                             "not a powered fixed-wing aircraft")

    if rnav_capable is None:
        if code in _NON_RNAV_TYPES:
            rnav = False
        elif cls in (ac.AIRLINER, ac.BUSINESS_JET,
                     ac.TURBOPROP_SINGLE, ac.TURBOPROP_TWIN):
            rnav = True
        elif cls in (ac.PISTON_SINGLE, ac.PISTON_TWIN):
            rnav = code in _RNAV_PISTON_TYPES if code else True
        else:
            rnav = cls in (ac.AIRLINER, ac.BUSINESS_JET)
    else:
        rnav = bool(rnav_capable)

    if rnp_ar_capable is None:
        # Authorization-required is an operator approval, not just a box.
        # The simulator has no operator certificate to read; matching the
        # approach policy's airliner line is the least wrong default.
        rnp_ar = bool(rnav and cls == ac.AIRLINER)
    else:
        rnp_ar = bool(rnp_ar_capable) and rnav

    return NavCapability(fixed_wing, rnav, rnp_ar,
                         f"{code or 'unknown type'} / {cls}")


def leg_requirements(legs) -> tuple[bool, bool]:
    """(requires RNAV, requires RNP AR) implied by a leg list."""
    legs = list(legs or ())
    rnp_ar = any(getattr(leg, "path", "") == "RF"
                 or 0.0 < float(getattr(leg, "rnp_m", 0.0) or 0.0) < 556.0
                 for leg in legs)
    rnav = rnp_ar or any(float(getattr(leg, "rnp_m", 0.0) or 0.0) > 0.0
                         for leg in legs)
    return bool(rnav), bool(rnp_ar)


def transition_requirements(procedure: TerminalProcedure | None,
                            transition: ProcedureTransition | None) -> tuple[bool, bool]:
    """The transition's requirements, with leg evidence folded in."""
    if transition is None:
        return False, False
    rnav, rnp_ar = leg_requirements(transition.legs)
    # The procedure-level aggregate is only a publication summary -- "some
    # transition of this procedure is RNAV". Applying it to every
    # transition would wrongly bar a conventional aircraft from the one
    # conventional transition of an otherwise-RNAV procedure. The decoded
    # transition and its legs are the authoritative evidence.
    rnav = bool(rnav or getattr(transition, "requires_rnav", False))
    rnp_ar = bool(rnp_ar or getattr(transition, "requires_rnp_ar", False))
    return rnav, rnp_ar


def transition_eligible(procedure: TerminalProcedure | None,
                        transition: ProcedureTransition | None,
                        type_code: str = "", class_name: str = "", *,
                        rnav_capable: bool | None = None,
                        rnp_ar_capable: bool | None = None) -> tuple[bool, str]:
    """Whether the aircraft may be assigned this transition, and why not."""
    cap = nav_capability(type_code, class_name,
                         rnav_capable=rnav_capable,
                         rnp_ar_capable=rnp_ar_capable)
    if not cap.fixed_wing_terminal:
        return False, "not a powered fixed-wing aircraft"
    rnav, rnp_ar = transition_requirements(procedure, transition)
    if rnp_ar and not cap.rnp_ar:
        return False, "RNP AR authorization required"
    if rnav and not cap.rnav:
        return False, "RNAV capability required"
    return True, ""


def procedure_copy_eligible(procedure: TerminalProcedure,
                            type_code: str = "", class_name: str = "", *,
                            rnav_capable: bool | None = None,
                            rnp_ar_capable: bool | None = None
                            ) -> tuple[TerminalProcedure, bool, str]:
    """A shallow procedure copy containing only transitions this aircraft
    may fly; ``has_ineligible`` distinguishes "none published" from "none
    this aircraft may fly".
    """
    eligible: list[ProcedureTransition] = []
    reasons: list[str] = []
    for transition in procedure.transitions:
        ok, why = transition_eligible(
            procedure, transition, type_code, class_name,
            rnav_capable=rnav_capable, rnp_ar_capable=rnp_ar_capable)
        if ok:
            eligible.append(transition)
        elif why:
            reasons.append(why)
    direct_rnav, direct_rnp = leg_requirements(procedure.direct_legs)
    direct = ProcedureTransition(legs=procedure.direct_legs,
                                 requires_rnav=direct_rnav,
                                 requires_rnp_ar=direct_rnp)
    direct_ok, direct_why = transition_eligible(
        procedure, direct, type_code, class_name,
        rnav_capable=rnav_capable, rnp_ar_capable=rnp_ar_capable)
    direct_legs = procedure.direct_legs if direct_ok else ()
    if direct_why:
        reasons.append(direct_why)
    copied = TerminalProcedure(
        procedure.name, procedure.kind, list(eligible), direct_legs,
        procedure.requires_rnav, procedure.requires_rnp_ar)
    had = bool(procedure.transitions or procedure.direct_legs)
    return copied, had and not eligible and not direct_legs, "; ".join(reasons)


__all__ = [
    "NavCapability",
    "leg_requirements",
    "nav_capability",
    "procedure_copy_eligible",
    "transition_eligible",
    "transition_requirements",
]
