"""Infer which published procedure an FMS route is flying.

X-Plane's FMS readback is a list of legs, not procedure metadata: the box
knows it is flying the LUNIK 2A but hands the plugin only the fixes. The
procedure data knows which transitions walk which fixes, so the names can
be recovered by ordered subsequence matching. This is deliberately a
validation step, not invention: at least two procedure fixes in order (or
the only fix of a one-fix transition) must be present.
"""

from __future__ import annotations

from ..navdata.db import normalize_runway
from .procedure_legs import AirportProcedures, ProcedureTransition, TerminalProcedure


def _clean(idents) -> list[str]:
    out = []
    for ident in idents:
        text = str(ident or "").strip().upper()
        if not text or text.startswith(("RW", "RWY")):
            continue
        if text not in out:
            out.append(text)
    return out


def _ordered_hits(haystack: list[str], needles: list[str]) -> tuple[int, int]:
    """(hits, first haystack index) of needles found in order."""
    at = 0
    hits = 0
    first = -1
    for needle in needles:
        for index in range(at, len(haystack)):
            if haystack[index] == needle:
                hits += 1
                if first < 0:
                    first = index
                at = index + 1
                break
    return hits, first


def _runway_match(transition: ProcedureTransition, runway: str) -> bool:
    return not runway or not transition.runway or \
        normalize_runway(transition.runway) == normalize_runway(runway)


def _best(table: dict[str, TerminalProcedure], idents: list[str],
          runway: str = "") -> tuple[TerminalProcedure | None,
                                     ProcedureTransition | None, int]:
    best_proc = None
    best_trans = None
    best_key = None
    idents = _clean(idents)
    if not idents:
        return None, None, 0
    for proc in table.values():
        transitions = list(proc.transitions)
        if proc.direct_legs:
            transitions.append(ProcedureTransition(legs=proc.direct_legs))
        for transition in transitions:
            if not _runway_match(transition, runway):
                continue
            fixes = _clean(leg.fix_ident for leg in transition.legs)
            if not fixes:
                continue
            hits, first = _ordered_hits(idents, fixes)
            if hits < min(2, len(fixes)):
                continue
            # More procedure fixes in order is the evidence; appearing
            # earlier in the relevant end of the FMS route breaks ties.
            key = (hits, -first if first >= 0 else 0,
                   1 if transition.runway else 0)
            if best_key is None or key > best_key:
                best_proc, best_trans, best_key = proc, transition, key
    return best_proc, best_trans, best_key[0] if best_key else 0


def infer_sid(procedures: AirportProcedures | None, route_idents,
              runway: str = ""):
    """(procedure, transition) the leading FMS legs walk, if any."""
    if procedures is None:
        return None, None
    return _best(procedures.departures, list(route_idents), runway)[:2]


def infer_star(procedures: AirportProcedures | None, route_idents,
               runway: str = ""):
    """(procedure, transition) the trailing FMS legs walk, if any."""
    if procedures is None:
        return None, None
    return _best(procedures.arrivals, list(route_idents), runway)[:2]


__all__ = ["infer_sid", "infer_star"]
