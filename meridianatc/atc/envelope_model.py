"""Unified aircraft, rotorcraft, and powered-lift speed/altitude/config envelope model."""

from __future__ import annotations

from dataclasses import dataclass

from . import aircraft_class as ac
from .atmosphere import scale_speed_for_weight

_UNPRESSURIZED_TURBOPROPS = frozenset({
    "C208", "C408", "KODI", "PC6", "PC6T", "P750", "DHC6", "BE99", "D228",
    "SH33", "SH36", "AT8T", "G73T", "BT67", "DRCO", "V22", "AW69",
})
_PRESSURIZED_PISTONS = frozenset({
    "PA46", "P46T", "P210", "C340", "C414", "C421", "AEST",
})


def oxygen_system_available(state) -> bool:
    """Whether the aircraft carries usable supplemental crew oxygen.

    A published capacity proves the system exists; when the remaining
    gauge is published, it must show oxygen left. Older models that do
    not publish a contents gauge rely on the installed capacity.
    """
    if state is None:
        return False
    capacity = float(getattr(state, "oxygen_capacity_liters", 0.0) or 0.0)
    remaining = float(getattr(state, "oxygen_remaining_liters", 0.0) or 0.0)
    if capacity > 0.0:
        unavailable = getattr(state, "unavailable", ()) or ()
        if "oxygen_remaining_liters" not in unavailable:
            return remaining > 0.0
        return True
    return bool(remaining > 0.0 or getattr(state, "oxygen_on", False))


def is_pressurized_type(code: str = "", ac_class: str = "", state=None) -> bool:
    """Shared single source of truth for cabin pressurization capability."""
    if state is not None:
        if getattr(state, "pressurization_capable", False):
            return True
        if float(getattr(state, "pressurization_diff_psi", 0.0) or 0.0) > 0.2:
            return True
        altitude = float(
            getattr(state, "pressure_altitude_ft", 0.0)
            or getattr(state, "altitude_ft", 0.0)
            or 0.0
        )
        cabin = float(getattr(state, "cabin_altitude_ft", 0.0) or 0.0)
        if altitude > 10000.0 and cabin and cabin < altitude - 2000.0:
            return True
    norm = (code or "").strip().upper()
    if norm in _PRESSURIZED_PISTONS:
        return True
    if norm in _UNPRESSURIZED_TURBOPROPS:
        return False
    raw_engine = getattr(state, "engine_type", -1) if state is not None else -1
    engine = int(raw_engine if raw_engine is not None else -1)
    if engine == 3 or bool(getattr(state, "is_electric", False) if state is not None else False):
        return False
    if engine in (1, 5):
        return norm not in _UNPRESSURIZED_TURBOPROPS
    if engine == 0:
        return False
    cls = ac_class or (ac.classify(norm).name if norm else "")
    return cls in (ac.BUSINESS_JET, ac.AIRLINER, ac.TURBOPROP_SINGLE, ac.TURBOPROP_TWIN)


# Per-type config & operational envelope overrides where cruise speed alone misleads.
_TYPE_SPECS: dict[str, dict] = {
    "C750": {"vfe": 180.0, "vlo": 210.0, "vle": 210.0, "vmo": 350.0, "mmo": 0.92, "has_reversers": True, "has_spoilers": True},
    "SF50": {"vfe": 170.0, "vlo": 150.0, "vle": 150.0, "vmo": 250.0, "mmo": 0.53, "has_reversers": False, "has_spoilers": False},
    "EVOT": {"vfe": 140.0, "vlo": 150.0, "vle": 150.0, "vmo": 230.0, "has_reversers": False},
    "BE58": {"vfe": 152.0, "vlo": 152.0, "vle": 152.0, "vyse": 100.0, "vmc": 84.0, "has_reversers": False},
    "BE9L": {"vfe": 181.0, "vlo": 181.0, "vle": 181.0, "vyse": 106.0, "vmc": 91.0, "vs1": 89.0, "vs0": 76.0, "has_reversers": True},
    "PC12": {"vfe": 165.0, "vlo": 177.0, "vle": 236.0, "vmo": 236.0, "mmo": 0.48, "has_reversers": True},
    "TBM9": {"vfe": 178.0, "vlo": 178.0, "vle": 178.0, "vmo": 266.0, "has_reversers": True},
    "C172": {"vfe": 110.0, "vno": 129.0, "vne": 163.0, "vx": 62.0, "vy": 74.0, "vbg": 68.0, "has_reversers": False, "has_spoilers": False},
    "PA18": {"vfe": 85.0, "vno": 115.0, "vne": 153.0, "vbg": 58.0, "has_reversers": False, "has_spoilers": False},
    "ASK21": {"vfe": 0.0, "vne": 151.0, "vbg": 49.0, "min_ias_floor": 35.0, "has_flaps": False, "has_reversers": False, "has_spoilers": True},
    "A103": {"vfe": 0.0, "vne": 63.0, "vbg": 38.0, "min_ias_floor": 28.0, "has_flaps": False, "has_reversers": False, "has_spoilers": False},
    "SR22": {"vfe": 119.0, "vno": 178.0, "vne": 205.0, "vbg": 88.0, "has_reversers": False},
    "B738": {"vfe": 250.0, "vlo": 270.0, "vle": 320.0, "vmo": 340.0, "mmo": 0.82, "has_reversers": True, "has_spoilers": True},
    "A320": {"vfe": 230.0, "vlo": 250.0, "vle": 280.0, "vmo": 350.0, "mmo": 0.82, "has_reversers": True, "has_spoilers": True},
    "A20N": {"vfe": 230.0, "vlo": 250.0, "vle": 280.0, "vmo": 350.0, "mmo": 0.82, "has_reversers": True, "has_spoilers": True},
    "CONC": {"vfe": 0.0, "vlo": 270.0, "vle": 270.0, "vmo": 530.0, "mmo": 2.04, "ceiling_ft": 60000.0, "climb_fpm": 5000.0, "descend_fpm": 4500.0, "has_flaps": False, "has_reversers": True},
    "B2707": {"vfe": 250.0, "vlo": 270.0, "vle": 270.0, "vmo": 540.0, "mmo": 2.70, "ceiling_ft": 65000.0, "climb_fpm": 6000.0, "descend_fpm": 5000.0, "has_reversers": True},
    "F14": {"vfe": 225.0, "vlo": 280.0, "vle": 280.0, "vmo": 800.0, "mmo": 2.34, "ceiling_ft": 55000.0, "climb_fpm": 10000.0, "descend_fpm": 6000.0, "has_reversers": False, "has_spoilers": True},
    "F4": {"vfe": 250.0, "vlo": 250.0, "vle": 250.0, "vmo": 750.0, "mmo": 2.23, "ceiling_ft": 58000.0, "climb_fpm": 10000.0, "descend_fpm": 6000.0, "has_reversers": False, "has_spoilers": True},
    "V22": {"vfe": 220.0, "vlo": 150.0, "vle": 150.0, "vmo": 275.0, "ceiling_ft": 25000.0, "conversion": ((1.0, 0.0, 110.0), (0.5, 45.0, 145.0), (0.0, 105.0, 275.0)), "has_reversers": False},
    "ALIA": {"vfe": 115.0, "vne": 165.0, "vbg": 85.0, "ceiling_ft": 10000.0, "conversion": ((1.0, 0.0, 75.0), (0.0, 70.0, 165.0)), "has_reversers": False},
    "JAS4": {"vfe": 110.0, "vne": 175.0, "ceiling_ft": 10000.0, "conversion": ((1.0, 0.0, 85.0), (0.5, 40.0, 125.0), (0.0, 80.0, 175.0)), "has_reversers": False},
    "MDNT": {"vfe": 110.0, "vne": 150.0, "ceiling_ft": 10000.0, "conversion": ((1.0, 0.0, 80.0), (0.5, 40.0, 120.0), (0.0, 75.0, 150.0)), "has_reversers": False},
}


@dataclass(frozen=True)
class AirframeEnvelope:
    """Resolved aircraft/rotorcraft/powered-lift operating and structural envelope."""

    icao: str = ""
    aircraft_class: str = ""
    vs0_kt: float = 0.0
    vs1_kt: float = 0.0
    vr_kt: float = 0.0
    v1_kt: float = 0.0
    v2_kt: float = 0.0
    vx_kt: float = 0.0
    vy_kt: float = 0.0
    vyse_kt: float = 0.0
    vmc_kt: float = 0.0
    vbg_kt: float = 0.0
    va_kt: float = 0.0
    vfe_kt: float = 110.0
    vlo_kt: float = 130.0
    vle_kt: float = 130.0
    vno_kt: float = 0.0
    vne_kt: float = 0.0
    vmo_kt: float = 0.0
    mmo: float = 0.0
    vref_kt: float = 0.0
    vapp_kt: float = 0.0
    climb_kt: float = 0.0
    cruise_kt: float = 0.0
    cruise_mach: float = 0.0
    descent_kt: float = 0.0
    min_ias_floor_kt: float = 45.0
    climb_fpm: float = 1000.0
    descend_fpm: float = 1000.0
    pos_g: float = 2.5
    neg_g: float = -1.0
    service_ceiling_ft: float = 0.0
    pressurized: bool = False
    max_unpressurized_o2_ft: float = 25000.0
    rvsm_capable: bool = True
    has_reversers: bool = False
    has_spoilers: bool = False
    has_flaps: bool = True
    retractable_gear: bool = False
    conversion_corridor: tuple[tuple[float, float, float], ...] = ()


def resolve_envelope(
    *,
    icao: str = "",
    state=None,
    profile=None,
    performance=None,
    speeds=None,
    autofly_prof: dict | None = None,
) -> AirframeEnvelope:
    """Resolve one coherent operating envelope using strict data precedence."""
    code = (icao or (getattr(state, "type_code", "") if state is not None else "") or "").strip().upper()
    ac_class = getattr(profile, "aircraft_class", "") or (ac.classify(code).name if code else "")
    spec = _TYPE_SPECS.get(code, {})
    af_perf = (autofly_prof.get("performance") or {}) if isinstance(autofly_prof, dict) else {}

    cruise_kt = float(getattr(performance, "cruise_kt", 0.0) or af_perf.get("cruiseSpeedKnots", 0.0) or 120.0)
    climb_kt = float(getattr(performance, "climb_kt", 0.0) or af_perf.get("climbSpeedKnots", 0.0) or cruise_kt * 0.85)
    descent_kt = 0.85 * cruise_kt

    # A curated type stall figure outranks Plane Maker's design labels.
    # X-Plane's own C90B manual publishes 89/76 kt while the model reports
    # 100/90 through the design datarefs; trusting those labels raised the
    # flap-down speed floor above the real 100-kt approach speed.
    vs0 = float(spec.get("vs0", 0.0) or (getattr(state, "design_vs0_kt", 0.0) if state is not None else 0.0) or 0.0)
    vs1 = float(spec.get("vs1", 0.0) or (getattr(state, "design_vs1_kt", 0.0) if state is not None else 0.0) or 0.0)
    weight_lb = float((getattr(state, "total_weight_lb", 0.0) if state is not None else 0.0) or 0.0)
    max_weight_lb = float((getattr(state, "max_gross_weight_lb", 0.0) if state is not None else 0.0) or 0.0)

    vr = float(getattr(speeds, "vr", 0.0) or getattr(performance, "rotate_kt", 0.0) or af_perf.get("rotationSpeedKnots", 0.0) or 0.0)
    v1 = float(getattr(speeds, "v1", 0.0) or 0.0)
    v2 = float(getattr(speeds, "v2", 0.0) or 0.0)
    vapp = float(getattr(speeds, "vapp", 0.0) or getattr(performance, "approach_kt", 0.0) or af_perf.get("approachSpeedKnots", 0.0) or 0.0)

    if weight_lb > 0.0 and max_weight_lb > 0.0 and weight_lb < max_weight_lb * 0.98:
        if vs0 > 0.0:
            vs0 = scale_speed_for_weight(vs0, weight_lb, max_weight_lb)
        if vs1 > 0.0:
            vs1 = scale_speed_for_weight(vs1, weight_lb, max_weight_lb)
        if vapp > 0.0 and getattr(speeds, "vapp", None) is None:
            vapp = scale_speed_for_weight(vapp, weight_lb, max_weight_lb)

    # Config speeds: sim/autofly/type spec before cruise-speed proxy.
    def_vfe, def_gear = (250.0, 265.0) if cruise_kt >= 230.0 else ((200.0, 200.0) if cruise_kt >= 140.0 else (110.0, 130.0))
    vfe = float(
        (getattr(state, "flap_max_kt", 0.0) if state is not None else 0.0)
        or (getattr(state, "design_vfe_kt", 0.0) if state is not None else 0.0)
        or af_perf.get("vfeKnots", 0.0)
        or spec.get("vfe", 0.0)
        or def_vfe
    )
    vlo = float(
        (getattr(state, "design_vlo_kt", 0.0) if state is not None else 0.0)
        or af_perf.get("vloKnots", 0.0)
        or spec.get("vlo", 0.0)
        or def_gear
    )
    vle = float(
        (getattr(state, "gear_max_kt", 0.0) if state is not None else 0.0)
        or (getattr(state, "design_vle_kt", 0.0) if state is not None else 0.0)
        or af_perf.get("vleKnots", 0.0)
        or spec.get("vle", 0.0)
        or vlo
    )

    mmo = float(
        (getattr(state, "mach_max_operate", 0.0) if state is not None else 0.0)
        or (getattr(state, "barber_pole_mach", 0.0) if state is not None else 0.0)
        or af_perf.get("mmo", 0.0)
        or spec.get("mmo", 0.0)
        or 0.0
    )
    vmo = float(
        (getattr(state, "max_indicated_kt", 0.0) if state is not None else 0.0)
        or (getattr(state, "barber_pole_kt", 0.0) if state is not None else 0.0)
        or af_perf.get("vmoKnots", 0.0)
        or spec.get("vmo", 0.0)
        or spec.get("vne", 0.0)
        or 0.0
    )

    pressurized = is_pressurized_type(code, ac_class, state=state)
    if af_perf.get("pressurized") is not None:
        pressurized = bool(af_perf["pressurized"])
    elif profile is not None and getattr(profile, "pressurized", False):
        pressurized = True

    has_reversers = bool(
        af_perf["hasReversers"]
        if "hasReversers" in af_perf
        else spec.get(
            "has_reversers",
            ac_class in (ac.AIRLINER, ac.BUSINESS_JET, ac.TURBOPROP_SINGLE, ac.TURBOPROP_TWIN)
            and code not in ("SF50", "F4", "F14", "F18S", "F35"),
        )
    )
    has_spoilers = bool(
        af_perf["hasSpoilers"]
        if "hasSpoilers" in af_perf
        else spec.get("has_spoilers", ac_class in (ac.AIRLINER, ac.BUSINESS_JET) or code == "ASK21")
    )
    has_flaps = bool(spec.get("has_flaps", True))
    retractable = bool(
        getattr(profile, "retractable_gear", False)
        if profile is not None
        else (
            spec.get("retractable_gear")
            if "retractable_gear" in spec
            else ac_class in (ac.AIRLINER, ac.BUSINESS_JET, ac.TURBOPROP_TWIN)
        )
    )

    service_ceiling = float(
        getattr(state, "service_ceiling_ft", 0.0) if state is not None else 0.0)
    cruise_ceiling = float(
        getattr(state, "design_cruise_alt_ft", 0.0) if state is not None else 0.0)
    declared_ceiling = (min(service_ceiling, cruise_ceiling)
                        if service_ceiling and cruise_ceiling
                        else service_ceiling or cruise_ceiling)
    ceiling_ft = float(
        declared_ceiling
        or af_perf.get("ceilingFt", 0.0)
        or spec.get("ceiling_ft", 0.0)
        or getattr(performance, "ceiling_ft", 0.0)
        or 0.0
    )
    if ceiling_ft > 0.0 and not pressurized and state is not None:
        oxygen_available = oxygen_system_available(state)
        # A service ceiling is an engine/wing number, not evidence that the
        # occupants can breathe there. EASA/FAA operational practice keeps an
        # unpressurised crew below 10,000 ft without supplemental oxygen;
        # with a charged bottle the shared ceiling is the practical 25,000 ft
        # hypoxia limit rather than a licence to cruise there indefinitely.
        ceiling_ft = min(ceiling_ft, 25000.0 if oxygen_available else 10000.0)

    touchdown_kt = float(getattr(performance, "touchdown_kt", 0.0) or 0.0)
    default_floor = max(25.0, min(45.0, touchdown_kt * 0.95)) if 0.0 < touchdown_kt < 48.0 else 45.0
    min_floor = float(spec.get("min_ias_floor", default_floor))

    climb_fpm = float(
        af_perf.get("climbRateFpm", 0.0)
        or spec.get("climb_fpm", 0.0)
        or getattr(performance, "climb_fpm", 0.0)
        or 1000.0
    )
    descend_fpm = float(
        (getattr(state, "typical_descent_fpm", 0.0) if state is not None else 0.0)
        or af_perf.get("descentRateFpm", 0.0)
        or spec.get("descend_fpm", 0.0)
        or getattr(performance, "descend_fpm", 0.0)
        or 1000.0
    )
    pos_g = float(getattr(performance, "pos_g", 0.0) or (2.5 if cruise_kt >= 140.0 else 3.8))
    neg_g = float(getattr(performance, "neg_g", 0.0) or (-1.0 if cruise_kt >= 140.0 else -1.5))

    return AirframeEnvelope(
        icao=code,
        aircraft_class=ac_class,
        vs0_kt=vs0,
        vs1_kt=vs1,
        vr_kt=vr,
        v1_kt=v1,
        v2_kt=v2,
        vx_kt=float(spec.get("vx", 0.0) or 0.0),
        vy_kt=float(spec.get("vy", 0.0) or 0.0),
        vyse_kt=float(af_perf.get("vyseKnots", 0.0) or spec.get("vyse", 0.0) or 0.0),
        vmc_kt=float(spec.get("vmc", 0.0) or 0.0),
        vbg_kt=float(af_perf.get("bestGlideKnots", 0.0) or spec.get("vbg", 0.0) or (vs1 * 1.4 if vs1 > 0.0 else 0.0)),
        va_kt=float((getattr(state, "design_va_kt", 0.0) if state is not None else 0.0) or 0.0),
        vfe_kt=vfe,
        vlo_kt=vlo,
        vle_kt=vle,
        vno_kt=float(spec.get("vno", 0.0) or 0.0),
        vne_kt=float(af_perf.get("vneKnots", 0.0) or spec.get("vne", 0.0) or 0.0),
        vmo_kt=vmo,
        mmo=mmo,
        vref_kt=vapp,
        vapp_kt=vapp,
        climb_kt=climb_kt,
        cruise_kt=cruise_kt,
        cruise_mach=max(0.0, min(mmo - 0.02, 0.80)) if mmo >= 0.65 else 0.0,
        descent_kt=descent_kt,
        min_ias_floor_kt=min_floor,
        climb_fpm=climb_fpm,
        descend_fpm=descend_fpm,
        pos_g=pos_g,
        neg_g=neg_g,
        service_ceiling_ft=ceiling_ft,
        pressurized=pressurized,
        max_unpressurized_o2_ft=25000.0,
        rvsm_capable=pressurized or code not in _UNPRESSURIZED_TURBOPROPS,
        has_reversers=has_reversers,
        has_spoilers=has_spoilers,
        has_flaps=has_flaps,
        retractable_gear=retractable,
        conversion_corridor=tuple(spec.get("conversion", ())),
    )


__all__ = ["AirframeEnvelope", "is_pressurized_type", "resolve_envelope"]
