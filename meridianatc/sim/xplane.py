"""X-Plane 12's built-in UDP aircraft link (no plugin required).

Names and units checked against X-Plane's 1208 DataRefs.txt, mirrored at
https://github.com/X-Plane/XPlane2Blender/blob/master/io_xplane2blender/resources/DataRefs.txt
Commands checked against Resources/plugins/Commands.txt mirrored at
https://github.com/Rororo098/Xplane-Dataref-Bridge/blob/main/Commands.txt
UDP remains the control loop's low-latency command transport; the 12.1.1+
Web API (8086) is a fallback for command activation when UDP cannot send.
"""

from __future__ import annotations

import contextlib
import logging
import math
import socket
import struct
import threading
import time
import typing
from dataclasses import fields
from pathlib import Path

import requests

from .capabilities import capabilities as sim_capabilities
from .models import (
    XP_READ_ALIASES,
    XP_WRITE_ALIASES,
    xp_model_key,
    xp_read_bool,
    xp_write_position,
)
from .source import SimConnectSource, serialized_methods
from .state import AircraftState, floats_said
from .xpcontrols import OVERRIDES, OVR, READS, XPlaneControls

FT = 3.280839895
KT = 1.943844492
LB = 2.204622622
RADIOS = "sim/cockpit2/radios/actuators/"

log = logging.getLogger(__name__)

# X-Plane's weather/region/rain_percent is a 0..1 ratio (older builds or
# wrappers occasionally answer percent 0..100): both normalize onto the
# same fraction.  A full-scale X-Plane rain event is a heavy rain; 20 mm/h
# is a sensible upper-middle conversion for the friction model.
XP_RAIN_SCALE_MMH = 20.0

# X-Plane's ground/surface_texture_type enum onto MSFS's SURFACE TYPE enum
# (0 Concrete, 1 Grass, 2 Water, 4 Asphalt, 8 Snow, 12 Dirt, 14 Gravel).
# 0 None and 12 Object have no surface meaning and stay unpublished (-1).
XP_SURFACE_TO_TYPE = {
    1: 2, 7: 2,             # Water, Lake -> Water
    2: 0, 10: 0,            # Concrete, Blastpad -> Concrete
    3: 4, 9: 4,             # Asphalt, Shoulder -> Asphalt
    4: 1,                   # grass -> Grass
    5: 12,                  # Dirt -> Dirt
    6: 14,                  # Gravel -> Gravel
    8: 8,                   # Snow -> Snow
    11: 12,                 # Ground -> Dirt
}

# AMBIENT PRECIP STATE mask semantics used across the sources: 0 none,
# 2 frozen precipitation (snow), 4 ordinary rain.  Frozen precipitation
# also publishes the explicit ``snow`` flag so a consumer cannot confuse
# the two on a summary value.
XP_PRECIP_NONE = 0
XP_PRECIP_RAIN = 4
XP_PRECIP_SNOW = 2


def _xp_precip_fraction(raw) -> float:
    """Normalize X-Plane's 0..1 rain ratio (or legacy percent) to 0..1."""
    try:
        value = float(raw)
    except (TypeError, ValueError, OverflowError):
        return 0.0
    if not math.isfinite(value) or value <= 0.0:
        return 0.0
    if value > 1.0:
        value /= 100.0
    return max(0.0, min(1.0, value))


def acf_design_values(acf_path: str, roots=None) -> dict:
    """The loaded .acf's airframe-life-support and ATC design values.

    Plane Maker writes the keys X-Plane's own systems use; they are not
    all exposed under stable public dataref paths on every build, so the
    aircraft file itself is the authority. Zero is Plane Maker's unset
    value and means callers keep their table fallback.
    """
    rel = (acf_path or "").replace("\\", "/").lstrip("/")
    empty = {"service_ceiling_ft": 0.0,
             "oxygen_capacity_liters": 0.0,
             "pressurization_capable": False,
             "castoring_wheel": None,
             "is_vtol": False,
             "gear_type": 0,
             "retractable_gear": None,
             "has_apu": False,
             "has_rotor_brake": None}
    if not rel or ".." in Path(rel).parts:
        return empty
    if roots is None:
        try:
            from ..xplane_plugin import install_roots
            roots = install_roots()
        except Exception:
            return empty
    keys = {"P acf/_max_atc_alt_ft": "service_ceiling_ft",
            "P acf/_o2_bottle_liter": "oxygen_capacity_liters",
            "P acf/_max_press_diff": "_max_press_diff",
            "P _gear/0/_gear_castors": "_gear_castors",
            "P acf/_is_vtol": "_is_vtol",
            "P _gear/0/_gear_type": "_gear_type",
            "P acf/_gear_retract": "_gear_retract",
            "P acf/_has_APU_switch": "_has_apu"}
    found = dict(empty)
    raw_press_diff = 0.0
    raw_castoring = None
    raw_rotor_brake = None
    for root in roots or ():
        candidate = Path(root) / rel
        try:
            if not candidate.is_file():
                continue
            with candidate.open("r", encoding="utf-8", errors="replace") as handle:
                for line in handle:
                    parts = line.split()
                    if len(parts) < 3 or parts[0] != "P":
                        continue
                    key = " ".join(parts[:2])
                    try:
                        value = float(parts[2])
                    except ValueError:
                        continue
                    if ("rotor" in key.lower()
                            and "brake" in key.lower()):
                        # Plane Maker has carried the rotor-brake flag under
                        # more than one key spelling across versions: any
                        # positive configured rotor/brake scalar is evidence.
                        if value > 0.5 and raw_rotor_brake is not True:
                            raw_rotor_brake = True
                        elif raw_rotor_brake is None:
                            raw_rotor_brake = False
                        continue
                    name = keys.get(key)
                    if name is None:
                        continue
                    if name == "service_ceiling_ft":
                        found[name] = value if 0.0 < value <= 100000.0 else 0.0
                    elif name == "oxygen_capacity_liters":
                        found[name] = max(0.0, value)
                    elif name == "_gear_castors":
                        raw_castoring = value > 0.5
                    elif name == "_is_vtol":
                        found["is_vtol"] = value > 0.5
                    elif name == "_gear_type":
                        found["gear_type"] = int(round(value))
                    elif name == "_gear_retract":
                        found["retractable_gear"] = value > 0.5
                    elif name == "_has_apu":
                        found["has_apu"] = value > 0.5
                    else:
                        raw_press_diff = max(0.0, value)
            found["pressurization_capable"] = raw_press_diff > 0.0
            found["castoring_wheel"] = raw_castoring
            found["has_rotor_brake"] = raw_rotor_brake
            return found
        except OSError:
            continue
    return found


def acf_service_ceiling(acf_path: str, roots=None) -> float:
    """X-Plane 12.1+'s ``acf/_max_atc_alt_ft`` from the loaded .acf."""
    return acf_design_values(acf_path, roots)["service_ceiling_ft"]


def _slot(key):
    """A per-engine state name's engine index ("eng3_..." -> 3), else 0."""
    for prefix in ("eng", "magneto"):
        if key.startswith(prefix):
            digits = key[len(prefix):].split("_", 1)[0]
            if digits.isdigit():
                return int(digits)
    return 0


def _prop_lever_pct(values, index: int, fallback):
    """Constant-speed blue-lever percent from its requested prop speed.

    On X-Plane's constant-speed props ``prop_ratio`` is not the governor's
    lever input and can read zero while the requested-speed channel is full.
    Verification has to read the channel the lever actually commands.
    """
    requested = values.get(f"rsc{index}")
    prop_type = values.get(f"prop_type{index}")
    try:
        prop_type = int(round(prop_type)) if prop_type is not None else None
    except (TypeError, ValueError, OverflowError):
        prop_type = None
    if requested is None or prop_type != 1:
        return fallback
    try:
        requested = float(requested)
    except (TypeError, ValueError, OverflowError):
        return fallback
    if requested <= 0.05:
        return 0.0
    lo = values.get("acf_rsc_mingov")
    hi = values.get("acf_rsc_redline")
    if lo is None or hi is None or not float(lo) < float(hi):
        design = values.get(f"acf_des_rpm{index}")
        if design is None or float(design) <= 1.0:
            return fallback
        hi = float(design) * math.tau / 60.0
        lo = hi * 0.5
    ratio = (requested - float(lo)) / (float(hi) - float(lo))
    return max(0.0, min(100.0, ratio * 100.0))


def _engine_type(raw):
    """X-Plane's ``acf_en_type`` onto the state's SimConnect enum.

    X-Plane 12's own DataRefs.txt names 3 as electric; the SimConnect
    model has no electric type, so it is "none", not a rocket. The gaps
    in X-Plane's numbering are the legacy free/fixed turbine rows.
    """
    try:
        return {0: 0, 1: 0, 2: 5, 3: 2, 4: 1, 5: 1, 6: 4,
                7: 1, 8: 5, 9: 5, 10: 5}.get(int(raw), -1)
    except (TypeError, ValueError, OverflowError):
        return -1


def _xp_fuel_selector(raw) -> int:
    """X-Plane's tank enum onto the SimConnect-compatible state enum."""
    try:
        return {0: 0, 1: 2, 2: 6, 3: 3, 4: 1, 5: 8}.get(int(raw), -1)
    except (TypeError, ValueError, OverflowError):
        return -1


def _state_field_kinds() -> tuple[frozenset[str], frozenset[str]]:
    """Return ``(bool_fields, int_fields)`` declared on ``AircraftState``."""
    bool_fields: set[str] = set()
    int_fields: set[str] = set()
    hints = typing.get_type_hints(AircraftState)
    for f in fields(AircraftState):
        hint = hints.get(f.name, f.type)
        args = [a for a in typing.get_args(hint) if a is not type(None)]
        base = args[0] if len(args) == 1 else hint
        if base is bool:
            bool_fields.add(f.name)
        elif base is int:
            int_fields.add(f.name)
    return frozenset(bool_fields), frozenset(int_fields)


_STATE_BOOL_FIELDS, _STATE_INT_FIELDS = _state_field_kinds()


# attribute: (dataref, multiplier); booleans retain their dataclass type.
DATAREFS = {
    "latitude": ("sim/flightmodel/position/latitude", 1),
    "longitude": ("sim/flightmodel/position/longitude", 1),
    "altitude_ft": ("sim/flightmodel/position/elevation", FT),
    "altitude_agl_ft": ("sim/flightmodel/position/y_agl", FT),
    "radio_altitude_ft": ("sim/cockpit2/gauges/indicators/radio_altimeter_height_ft_pilot", 1),
    "indicated_altitude_ft": ("sim/cockpit2/gauges/indicators/altitude_ft_pilot", 1),
    "heading_true": ("sim/flightmodel/position/true_psi", 1),
    "heading_magnetic": ("sim/flightmodel/position/mag_psi", 1),
    "track_true": ("sim/cockpit2/gauges/indicators/ground_track_true_pilot", 1),
    "ground_speed_kt": ("sim/flightmodel/position/groundspeed", KT),
    "indicated_airspeed_kt": ("sim/flightmodel/position/indicated_airspeed", 1),
    "true_airspeed_kt": ("sim/flightmodel/position/true_airspeed", KT),
    "vertical_speed_fpm": ("sim/flightmodel/position/vh_ind_fpm", 1),
    "pitch_rate_degs": ("sim/flightmodel/position/Q", 1),
    "roll_rate_degs": ("sim/flightmodel/position/P", 1),
    "yaw_rate_degs": ("sim/flightmodel/position/R", 1),
    "on_ground": ("sim/flightmodel/failures/onground_any", 1),
    "crashed": ("sim/flightmodel2/misc/has_crashed", 1),
    "bank_deg": ("sim/flightmodel/position/phi", 1),
    # The envelope protection's reads (atc/autonomous/x_the_load): the
    # normal load factor and the pitch attitude. flightmodel2/misc is
    # the XP11+ namespace, fine on 12; a build without it lists the
    # field in state.unavailable and the protections quietly stand down.
    "g_force": ("sim/flightmodel2/misc/gforce_normal", 1),
    "pitch_deg": ("sim/flightmodel/position/theta", 1),
    # The stall watch's (atc/autonomous/x_the_stall): the horn itself,
    # the angle of attack, and the model's own warning angle -- a model
    # that does not wire them lands in state.unavailable, which the
    # watch reads as unpublished rather than never stalling.
    "stall_warning": ("sim/flightmodel/failures/stallwarning", 1),
    "aoa_deg": ("sim/flightmodel/position/alpha", 1),
    "stall_aoa_deg": ("sim/aircraft/overflow/acf_stall_warn_alpha", 1),
    "parking_brake": ("sim/cockpit2/controls/parking_brake_ratio", 1),
    "parking_brake_valve": ("sim/cockpit2/controls/park_brake_valve", 1),
    "parking_brake_trap": ("sim/aircraft/gear/acf_park_brake_trap", 1),
    "gear_down": ("sim/cockpit2/controls/gear_handle_down", 1),
    "seatbelt_sign": ("sim/cockpit2/switches/fasten_seat_belts", 1),
    "beacon_light": ("sim/cockpit2/switches/beacon_on", 1),
    "landing_light": ("sim/cockpit2/switches/landing_lights_on", 1),
    "taxi_light": ("sim/cockpit2/switches/taxi_light_on", 1),
    "nav_light": ("sim/cockpit2/switches/navigation_lights_on", 1),
    "strobe_light": ("sim/cockpit2/switches/strobe_lights_on", 1),
    "engine_count": ("sim/aircraft/engine/acf_num_engines", 1),
    "kohlsman_hpa": ("sim/cockpit2/gauges/actuators/barometer_setting_in_hg_pilot", 33.86389),
    "mixture_pct": ("sim/cockpit2/engine/actuators/mixture_ratio[0]", 100),
    "pitot_heat": ("sim/cockpit2/ice/ice_pitot_heat_on_pilot", 1),
    "avionics_master": ("sim/cockpit2/switches/avionics_power_on", 1),
    "battery_master": ("sim/cockpit2/electrical/battery_on[0]", 1),
    "nav1_freq": (RADIOS + "nav1_frequency_hz", .01),
    "adf1_freq_khz": (RADIOS + "adf1_frequency_hz", 1),
    "ap_airspeed_kt": ("sim/cockpit2/autopilot/airspeed_dial_kts", 1),
    "ap_altitude_ft": ("sim/cockpit2/autopilot/altitude_dial_ft", 1),
    "ap_heading_deg": ("sim/cockpit2/autopilot/heading_dial_deg_mag_pilot", 1),
    "elev_trim_control": ("sim/cockpit2/autopilot/electric_trim_on", 1),
    "throttle_pct": ("sim/flightmodel/engine/ENGN_thro_use[0]", 100),
    # The trim actuators, ratio of their travel to per cent -- the
    # figures a trim write reads back as (xpcontrols.TRIMS writes the
    # same datarefs).
    "elevator_trim_pct": ("sim/cockpit2/controls/elevator_trim", 100),
    "aileron_trim_pct": ("sim/cockpit2/controls/aileron_trim", 100),
    "rudder_trim_pct": ("sim/cockpit2/controls/rudder_trim", 100),
    "airspeed_mach": ("sim/flightmodel/misc/machno", 1),
    "total_weight_lb": ("sim/flightmodel/weight/m_total", LB),
    "max_gross_weight_lb": ("sim/aircraft/weight/acf_m_max", LB),
    "fuel_total_lb": ("sim/flightmodel/weight/m_fuel_total", LB),
    "paused": ("sim/time/paused", 1),
    # The sim's own clock: seconds since Zulu and local midnight. The
    # world's greetings, traffic rhythm and apt.dat flow windows keep
    # the field's time, not the host PC's.
    "zulu_time_sec": ("sim/time/zulu_time_sec", 1),
    "local_time_sec": ("sim/time/local_time_sec", 1),
    "ambient_wind_direction": ("sim/weather/aircraft/wind_now_direction_degt", 1),
    "ambient_wind_velocity": ("sim/weather/aircraft/wind_now_speed_msc", KT),
    "ambient_temperature_c": ("sim/weather/aircraft/temperature_ambient_deg_c", 1),
    "total_air_temperature_c": ("sim/weather/aircraft/temperature_leadingedge_deg_c", 1),
    "ambient_visibility_m": ("sim/weather/aircraft/visibility_reported_sm", 1609.344),
    "ambient_humidity_pct": ("sim/weather/aircraft/relative_humidity_sealevel_percent", 1),
    "sea_level_pressure_hpa": ("sim/weather/aircraft/qnh_pas", .01),
    "com1_receive": (RADIOS + "audio_selection_com1", 1),
    "com2_receive": (RADIOS + "audio_selection_com2", 1),
    "structural_ice_pct": ("sim/flightmodel/failures/frm_ice", 100),
    "pressure_altitude_ft": ("sim/flightmodel2/position/pressure_altitude", 1),
    "autothrottle": ("sim/cockpit2/autopilot/autothrottle_on", 1),
    "design_vs0_kt": ("sim/aircraft/view/acf_Vso", 1),
    "design_vs1_kt": ("sim/aircraft/view/acf_Vs", 1),
    "design_vc_kt": ("sim/aircraft/view/acf_Vno", 1),
    "barber_pole_kt": ("sim/aircraft/view/acf_Vne", 1),
    "mach_max_operate": ("sim/aircraft/view/acf_Mmo", 1),
    # Plane Maker's published flap and gear ceilings. Vfe is the full-flap
    # ceiling (the first-detent value is not exposed as a dataref); Vle
    # lives in the overflow block on X-Plane 12.
    "flap_max_kt": ("sim/aircraft/view/acf_Vfe", 1),
    "gear_max_kt": ("sim/aircraft/overflow/acf_Vle", 1),
    "nav1_cdi": ("sim/cockpit2/radios/indicators/nav1_hdef_dots_pilot", 127 / 2.5),
    "nav1_gsi": ("sim/cockpit2/radios/indicators/nav1_vdef_dots_pilot", 119 / 2.5),
    "nav1_has_glideslope": ("sim/cockpit2/radios/indicators/nav1_display_vertical", 1),
    "rotor_brake_active": ("sim/cockpit2/switches/rotor_brake", 1),
    "rotor_clutch_active": ("sim/cockpit2/switches/clutch_engage", 1),
    "low_rotor_rpm": ("sim/cockpit2/annunciators/low_rotor", 1),
    "high_rotor_rpm": ("sim/cockpit2/annunciators/high_rotor", 1),
    "is_vtol": ("sim/aircraft2/metadata/is_vtol", 1),
    "thrust_vector_ratio": ("sim/flightmodel2/controls/thrust_vector_ratio", 1),
    # The tug's own readback: on the nosewheel while the push runs, off
    # when it has let go -- what an open-ended pushback command knows it
    # is finished by. XP's ground services publish nothing for "a tug is
    # on its way", so pushback_wait is never set here.
    "pushback_attached": ("sim/flightmodel2/misc/tow_in_progress", 1),
    "collective_position": ("sim/cockpit2/engine/actuators/prop_ratio[0]", 100),
    # X-Plane's surface datarefs already use trailing-edge-down/right as
    # positive. The standard wing indices are left/right ailerons 0/1,
    # left elevator 8, and rudder 10.
    "left_aileron_deflection_deg": ("sim/flightmodel2/wing/aileron1_deg[0]", 1),
    "right_aileron_deflection_deg": ("sim/flightmodel2/wing/aileron1_deg[1]", 1),
    "elevator_deflection_deg": ("sim/flightmodel2/wing/elevator1_deg[8]", 1),
    "rudder_deflection_deg": ("sim/flightmodel2/wing/rudder1_deg[10]", 1),
    "rotor_cyclic_friction_ratio": ("laminar/r22/cyclic_friction_ratio", 1),
    "rotor_collective_ratio": ("laminar/r22/rotor_collective_ratio", 1),
    "control_roll_ratio": ("sim/cockpit2/controls/yoke_roll_ratio", 1),
    "control_pitch_ratio": ("sim/cockpit2/controls/yoke_pitch_ratio", 1),
    "fuel_selector": ("sim/cockpit2/fuel/fuel_tank_selector", 1),
    # The engine watch's instruments (atc.powerplant): gas-producer/fan
    # and power-turbine per cent, the turbine temperature (X-Plane's
    # EGT is what its turbine models carry), the piston crankshaft RPM.
    # A dataref a model does not publish lands in state.unavailable and
    # the protection stands down, which is the wanted answer.
    "eng_n1_pct": ("sim/flightmodel/engine/ENGN_N1_[0]", 1),
    "eng_n2_pct": ("sim/flightmodel/engine/ENGN_N2_[0]", 1),
    # X-Plane publishes ITT on its own dataref; EGT is the fallback on
    # models that carry only exhaust temperature.
    "eng_itt_c": ("sim/flightmodel/engine/ENGN_ITT_c[0]", 1),
    "eng_rpm": ("sim/cockpit2/engine/indicators/engine_speed_rpm[0]", 1),
    # The rest of the cockpit the checklists name (the same fields the
    # SimConnect source fills): starter, gauges, brakes, de-ice, the
    # APU, packs, hydraulics, the cabin and the minimums bug. A dataref
    # a model does not publish leaves its field None and the check
    # reads it as agreement, never an objection.
    "starter_active": ("sim/flightmodel2/engines/starter_is_running[0]", 1),
    "oil_pressure_psi": ("sim/cockpit2/engine/indicators/oil_pressure_psi[0]", 1),
    "eng2_oil_pressure_psi": ("sim/cockpit2/engine/indicators/oil_pressure_psi[1]", 1),
    "suction_inhg": ("sim/cockpit/misc/vacuum", 1),
    "battery_amps": ("sim/cockpit2/electrical/battery_amps[0]", 1),
    "brake_left_pct": ("sim/cockpit2/controls/left_brake_ratio", 100),
    "brake_right_pct": ("sim/cockpit2/controls/right_brake_ratio", 100),
    "carb_heat_pct": ("sim/cockpit2/engine/actuators/carb_heat_ratio[0]", 100),
    "yaw_damper_on": ("sim/cockpit2/switches/yaw_damper_on", 1),
    "autobrake_pos": ("sim/cockpit2/switches/auto_brake_level", 1),
    # X-Plane 12 models anti-skid as installed airframe equipment rather
    # than a cockpit switch; publication still lets a checklist verify it.
    "antiskid_on": ("sim/aircraft/gear/acf_has_abs", 1),
    "apu_on": ("sim/cockpit/engine/APU_switch", 1),
    "apu_pct": ("sim/cockpit2/electrical/APU_N1_percent", 1),
    "apu_gen_on": ("sim/cockpit2/electrical/APU_generator_on", 1),
    "apu_bleed_on": ("sim/cockpit2/bleedair/actuators/apu_bleed", 1),
    "pack_left_on": ("sim/cockpit2/bleedair/actuators/pack_left", 1),
    "pack_right_on": ("sim/cockpit2/bleedair/actuators/pack_right", 1),
    "engine_anti_ice_on": ("sim/cockpit2/ice/ice_inlet_heat_on", 1),
    "window_heat_on": ("sim/cockpit2/ice/ice_window_heat_on", 1),
    "prop_deice_on": ("sim/cockpit2/ice/ice_prop_heat_on", 1),
    "aoa_heat_on": ("sim/cockpit2/ice/ice_AOA_heat_on", 1),
    "cabin_altitude_ft": ("sim/cockpit2/pressurization/indicators/cabin_altitude_ft", 1),
    "cabin_altitude_goal_ft": ("sim/cockpit2/pressurization/actuators/cabin_altitude_ft", 1),
    # X-Plane's own spelling: "diffential". The correctly spelled name is
    # not registered on 12.4.5.
    "pressurization_diff_psi": ("sim/cockpit2/pressurization/indicators/pressure_diffential_psi", 1),
    "minimums_ft": ("sim/cockpit2/gauges/actuators/radio_altimeter_bug_ft_pilot", 1),
    "no_smoking_sign": ("sim/cockpit2/switches/no_smoking", 1),
    "wiper_pos": ("sim/cockpit2/switches/wiper_speed", 1),
    "oxygen_on": ("sim/cockpit2/oxygen/actuators/o2_valve_on", 1),
    "oxygen_remaining_liters": ("sim/cockpit2/oxygen/indicators/o2_bottle_rem_liter", 1),
    "oxygen_plugged_in": ("sim/cockpit2/oxygen/actuators/num_plugged_in_o2", 1),
    "oxygen_flow_setting": ("sim/cockpit2/oxygen/actuators/demand_flow_setting", 1),
    "pilot_felt_altitude_ft": ("sim/cockpit2/oxygen/indicators/pilot_felt_altitude_ft", 1),
    "hydraulic_pressure": ("sim/cockpit2/hydraulics/indicators/hydraulic_pressure_1", 1),
    "hydraulic_pump_on": ("sim/cockpit2/switches/electric_hydraulic_pump_on", 1),
    "rotor_brake_handle_pos": ("sim/cockpit2/switches/rotor_brake_ratio", 100),
}
for _radio in (1, 2):
    for _standby in (False, True):
        _suffix = "standby" if _standby else "active"
        _path = f"com{_radio}_" + ("standby_" if _standby else "") + "frequency_hz_833"
        # Despite the historic 'hz' spelling, 833 channel numbers are kHz.
        DATAREFS[f"com{_radio}_{_suffix}"] = (RADIOS + _path, .001)

EXTRA = {
    "xp_engine_type": "sim/aircraft/prop/acf_en_type[0]",
    "helicopter": "sim/aircraft2/metadata/is_helicopter",
    # X-Plane's own classification: float-fitted variants (C172 float,
    # Twin Otter float) carry it while their gear_type stays a wheel type,
    # and an A320's gear_type is 3 -- so the old gear_type==3 guess flagged
    # airliners as floatplanes and missed real ones.
    "is_seaplane": "sim/aircraft2/metadata/is_seaplane",
    "xp_transponder": RADIOS + "transponder_mode",
    "ident": "sim/cockpit2/radios/indicators/transponder_id",
    "squawk": RADIOS + "transponder_code",
    "flaps": "sim/cockpit2/controls/flap_handle_request_ratio",
    "flap_detents": "sim/aircraft/controls/acf_flap_detents",
    "speedbrake": "sim/cockpit2/controls/speedbrake_ratio",
    "transmit": RADIOS + "audio_com_selection",
    "autopilot_mode": "sim/cockpit2/autopilot/servos_on",
    # The FD/servo switch's own enum (0 off, 1 FD, 2 FD plus servos).
    # The master engagement guard reads it because X-Plane's labelled
    # "on" commands still behave as panel-button toggles once the
    # combined mode is up.
    "fd_mode": "sim/cockpit2/autopilot/flight_director_mode",
    # DataRefs.txt says 'appears to be in lbs'; in practice this is kg,
    # matching m_fuel_total and the per-tank quantities.
    "fuel_capacity_kg": "sim/aircraft/weight/acf_m_fuel_tot",
    "hsi_source": RADIOS + "HSI_source_select_pilot",
    "nav_type": "sim/cockpit2/radios/indicators/nav1_type",
    "rain": "sim/weather/aircraft/precipitation_on_aircraft_ratio",
    "rain_rate": "sim/weather/region/rain_percent",
    "hail": "sim/weather/aircraft/hail_on_aircraft_ratio",
    # X-Plane's ground-material enum (0=None, 1=Water, 2=Concrete,
    # 3=Asphalt, 4=grass, 5=Dirt, 6=Gravel, 7=Lake, 8=Snow, 9=Shoulder,
    # 10=Blastpad, 11=Ground, 12=Object).  Mapped to SimConnect's
    # SURFACE TYPE values in read().
    "surface_texture": "sim/flightmodel/ground/surface_texture_type",
    # Grass contact is a second opinion for the grass surface check when
    # the ground-texture enum is not populated on a model.
    "on_grass0": "sim/flightmodel2/gear/on_grass[0]",
    # The nosewheel's own authority in degrees -- what a -1..1 steering
    # write scales by; 0 or absent leaves the controls' default.
    "steer_deg": "sim/aircraft/gear/acf_nw_steerdeg1",
    # The AP bank selector's six steps in degrees, for
    # AP_MAX_BANK_ANGLE_SET picking the nearest one.
    "cht_is_c": "sim/aircraft/engine/acf_CHT_is_C",
    "oil_is_c": "sim/aircraft/engine/acf_oilT_is_C",
    # The model's own CHT red line where it publishes one -- the ceiling
    # the cooling watch works against before the class figure is used.
    "cht_red_hi": "sim/aircraft/limits/red_hi_CHT",
    # The same story for the torque the rotorcraft collective limit
    # watches: shaft torque in N-m against the book's red line in ft-lbs.
    "trq_nm": "sim/flightmodel/engine/ENGN_TRQ[0]",
    "trq_red_hi_ftpds": "sim/aircraft/limits/red_hi_TRQ",
    # Degrees of tail-rotor pitch the model expects to be mixed in with
    # collective. Direct blade-angle collective writes bypass that mix.
    "tail_with_coll": "sim/aircraft/vtolcontrols/acf_tail_with_coll",
    "trq_grn_hi_ftpds": "sim/aircraft/limits/green_hi_TRQ",
    "acf_max_trq_nm": "sim/aircraft/controls/acf_trq_max_eng",
    "itt_red_hi_c": "sim/aircraft/limits/red_hi_ITT",
    "itt_grn_hi_c": "sim/aircraft/limits/green_hi_ITT",
    # COM1's power switch, the honest half of the COM STATUS enum; and
    # the two tank gauges, kilograms like X-Plane's other fuel figures.
    "com1_powered": "sim/cockpit2/radios/actuators/com1_power",
    "fuel_left_kg": "sim/cockpit2/fuel/fuel_level_indicated_left",
    "fuel_right_kg": "sim/cockpit2/fuel/fuel_level_indicated_right",
    # The wind vector at the aeroplane, metres a second in the world
    # axes -- read() turns it into the body-axes knots the weather watch
    # reads.
    "wind_x_ms": "sim/weather/aircraft/wind_now_x_msc",
    "wind_y_ms": "sim/weather/aircraft/wind_now_y_msc",
    "wind_z_ms": "sim/weather/aircraft/wind_now_z_msc",
}
for _layer in range(3):
    # The cloud layers the aeroplane's own weather knows: base and tops
    # in metres MSL and the coverage, so read() can say "in cloud" the
    # way SimConnect's AMBIENT IN CLOUD does.
    EXTRA[f"cloud_base_m{_layer}"] = (
        f"sim/weather/aircraft/cloud_base_msl_m[{_layer}]")
    EXTRA[f"cloud_top_m{_layer}"] = (
        f"sim/weather/aircraft/cloud_tops_msl_m[{_layer}]")
    EXTRA[f"cloud_cov{_layer}"] = (
        f"sim/weather/aircraft/cloud_coverage_percent[{_layer}]")
    # Blended type: 0 cirrus, 1 stratus, 2 cumulus, 3 cumulonimbus.
    EXTRA[f"cloud_type{_layer}"] = (
        f"sim/weather/aircraft/cloud_type[{_layer}]")
for _layer in range(13):
    EXTRA[f"turbulence{_layer}"] = (
        f"sim/weather/aircraft/turbulence[{_layer}]")
for _engine in range(8):
    EXTRA[f"cht{_engine}"] = f"sim/flightmodel/engine/ENGN_CHT_c[{_engine}]"
    EXTRA[f"oil{_engine}"] = f"sim/flightmodel/engine/ENGN_oil_temp_c[{_engine}]"
    EXTRA[f"cowl{_engine}"] = f"sim/cockpit2/engine/actuators/cowl_flap_ratio[{_engine}]"
for _step in range(6):
    EXTRA[f"bank_angle{_step}"] = f"sim/cockpit2/autopilot/bank_angles_values[{_step}]"
# ...and which of those steps the selector currently stands on.
EXTRA["bank_mode"] = "sim/cockpit2/autopilot/bank_angle_mode"
for _engine in range(16):
    EXTRA[f"running{_engine}"] = f"sim/flightmodel/engine/ENGN_running[{_engine}]"
    # Positive power is the combustion flag's physical cross-check: a
    # windmilling prop can still turn after the fire is out, but it does
    # not make power. ENGN_power is watts per DataRefs.txt's per-engine
    # output figure.
    EXTRA[f"power{_engine}"] = f"sim/flightmodel/engine/ENGN_power[{_engine}]"
    EXTRA[f"flow{_engine}"] = f"sim/flightmodel/engine/ENGN_FF_[{_engine}]"
    # The governor's pitch stops per prop: the scale the override's
    # POINT_pitch_deg_use writes are mapped through (props forward is
    # fine pitch -- the min -- on an RPM lever, more blade on a
    # collective).
    EXTRA[f"acf_min_pitch{_engine}"] = \
        f"sim/aircraft/prop/acf_min_pitch[{_engine}]"
    EXTRA[f"acf_max_pitch{_engine}"] = \
        f"sim/aircraft/prop/acf_max_pitch[{_engine}]"
    # What the software governor in xpcontrols runs against while the
    # prop override is latched: the prop's own speed and the design
    # point a full lever asks for.
    EXTRA[f"prop_rpm{_engine}"] = \
        f"sim/cockpit2/engine/indicators/prop_speed_rpm[{_engine}]"
    EXTRA[f"acf_des_rpm{_engine}"] = \
        f"sim/aircraft/prop/acf_des_rpm_prp[{_engine}]"
    EXTRA[f"rsc{_engine}"] = \
        f"sim/cockpit2/engine/actuators/prop_rotation_speed_rad_sec[{_engine}]"
    # The governor's working side: the requested speed it is actually
    # holding (the lever->request pipeline freezes at min-governor
    # whenever a prop override is latched -- every command channel can
    # read full while this sits ~122 rad/s) and the blades' true angle,
    # which a latched override pins at a stop.
    EXTRA[f"prop_rsc_req{_engine}"] = \
        f"sim/cockpit2/engine/indicators/prop_speed_rsc[{_engine}]"
    EXTRA[f"pitch_deg_act{_engine}"] = \
        f"sim/flightmodel/engine/POINT_pitch_deg[{_engine}]"
    EXTRA[f"engn_prop{_engine}"] = \
        f"sim/flightmodel/engine/ENGN_prop[{_engine}]"
    EXTRA[f"engn_propmode{_engine}"] = \
        f"sim/flightmodel/engine/ENGN_propmode[{_engine}]"
# The prop overrides themselves: each one latched uncouples a lever the
# governor needs, and the flags outlive whichever backend set them.
EXTRA["ovr_prop_pitch"] = "sim/operation/override/override_prop_pitch"
EXTRA["ovr_prop_mode"] = "sim/operation/override/override_prop_mode"
for _engine in range(1, 16):
    # Engines two through sixteen's own gauges and levers: engine one's
    # figures keep the scalar names in DATAREFS, these land under the
    # state's engN_ fields -- X-Plane 12 numbers its engine arrays to
    # sixteen, for the eVTOLs its flight model was rebuilt for.
    # acf_num_engines is the roster read() believes -- the arrays
    # answer zeros past it, and a zero is not an engine.
    EXTRA[f"trq_nm{_engine}"] = \
        f"sim/flightmodel/engine/ENGN_TRQ[{_engine}]"
    EXTRA[f"itt{_engine}"] = \
        f"sim/flightmodel/engine/ENGN_ITT_c[{_engine}]"
    EXTRA[f"n1_{_engine}"] = \
        f"sim/flightmodel/engine/ENGN_N1_[{_engine}]"
    EXTRA[f"n2_{_engine}"] = \
        f"sim/flightmodel/engine/ENGN_N2_[{_engine}]"
    EXTRA[f"rpm{_engine}"] = \
        f"sim/cockpit2/engine/indicators/engine_speed_rpm[{_engine}]"
    EXTRA[f"thr{_engine}"] = \
        f"sim/flightmodel/engine/ENGN_thro_use[{_engine}]"
    EXTRA[f"mix{_engine}"] = \
        f"sim/cockpit2/engine/actuators/mixture_ratio[{_engine}]"
    EXTRA[f"prop{_engine}"] = \
        f"sim/cockpit2/engine/actuators/prop_ratio[{_engine}]"
for _tank in range(9):
    EXTRA[f"tank{_tank}"] = f"sim/flightmodel/weight/m_fuel[{_tank}]"
    EXTRA[f"tank_ratio{_tank}"] = f"sim/aircraft/overflow/acf_tank_rat[{_tank}]"
# The checklist systems' per-engine switches: fuel pumps, generators,
# magneto keys, turbine ignition and bleed valves -- and the oil
# pressure gauge, engines three up (two's rides DATAREFS).
for _engine in range(16):
    EXTRA[f"fuelpump{_engine}"] = \
        f"sim/cockpit2/engine/actuators/fuel_pump_on[{_engine}]"
    EXTRA[f"gen{_engine}"] = \
        f"sim/cockpit2/electrical/generator_on[{_engine}]"
    EXTRA[f"bleed{_engine}"] = \
        f"sim/cockpit2/bleedair/actuators/engine_bleed_sov[{_engine}]"
    EXTRA[f"ign_key{_engine}"] = \
        f"sim/cockpit2/engine/actuators/ignition_key[{_engine}]"
    EXTRA[f"ignition_on{_engine}"] = \
        f"sim/cockpit2/engine/actuators/ignition_on[{_engine}]"
for _engine in range(2, 16):
    EXTRA[f"oilpress{_engine}"] = \
        f"sim/cockpit2/engine/indicators/oil_pressure_psi[{_engine}]"
# The doors' open ratios, the rotor's free-turbine percent and
# governor switch (a helicopter's Nr and its governor's presence),
# the yaw pedals (its anti-torque channel), and the wing de-ice's
# two spellings (boots and the hot surface -- XP's "surfce" typo).
for _door in range(10):
    EXTRA[f"door{_door}"] = f"sim/flightmodel2/misc/door_open_ratio[{_door}]"
EXTRA["n2_0"] = "sim/cockpit2/engine/indicators/N2_percent[0]"
EXTRA["gov_0"] = "sim/cockpit2/engine/actuators/governor_on[0]"
EXTRA["acf_has_clutch"] = "sim/aircraft/artstability/acf_has_clutch"
# Native artificial-stability gains and switch (read-only subscription so
# autonomous rotorcraft can inspect real values before deciding to write or
# save/restore them).
EXTRA["acf_ASp_lo_rate"] = "sim/aircraft/artstability/acf_ASp_lo_rate"
EXTRA["acf_ASr_lo_rate"] = "sim/aircraft/artstability/acf_ASr_lo_rate"
EXTRA["acf_ASh_lo_rate"] = "sim/aircraft/artstability/acf_ASh_lo_rate"
EXTRA["acf_ASmaxp_lo"] = "sim/aircraft/artstability/acf_ASmaxp_lo"
EXTRA["acf_ASmaxr_lo"] = "sim/aircraft/artstability/acf_ASmaxr_lo"
EXTRA["acf_ASmaxh_lo"] = "sim/aircraft/artstability/acf_ASmaxh_lo"
EXTRA["acf_ASloV"] = "sim/aircraft/artstability/acf_ASloV"
EXTRA["acf_AShiV"] = "sim/aircraft/artstability/acf_AShiV"
EXTRA["art_stab_on"] = "sim/cockpit/switches/art_stab_on"
# The legacy ``failures/onground_any`` flag can remain set through a
# helicopter's first feet of flight. Weight on wheels is physical, not a
# failure flag: any wheel contact is ground, no wheel contact is not.
for _gear in range(10):
    EXTRA[f"gear_on_ground{_gear}"] =         f"sim/flightmodel2/gear/on_ground[{_gear}]"
EXTRA["gear_normal_force"] = "sim/flightmodel/forces/fnrml_gear"
# The physical struts, not the handle: the handle is what was asked for,
# these are what the aeroplane actually did with it. A gear in transit,
# or one a custom airframe never actuated, reads between zero and one
# here while the handle already says down -- the flare's gates must judge
# the metal, not the switch.
for _gear in range(3):
    EXTRA[f"gear_deploy{_gear}"] =         f"sim/flightmodel2/gear/deploy_ratio[{_gear}]"
EXTRA["thrust_vector_ctrl"] = "sim/cockpit2/controls/thrust_vector_ratio"
EXTRA["pedal_yaw"] = "sim/cockpit2/controls/yoke_heading_ratio"
EXTRA["wing_boot"] = "sim/cockpit2/ice/ice_surface_boot_on"
EXTRA["wing_heat"] = "sim/cockpit2/ice/ice_surfce_heat_on"

# The gear table's ten slots: Plane Maker's types are 0 none, 1 wheel,
# 2 skid, 3 float -- a float anywhere is a float-fitted airframe, which
# a landplane's own code never says (a C172 on floats is "C172").
for _gear in range(10):
    EXTRA[f"gear_type{_gear}"] = f"sim/aircraft/parts/acf_gear_type[{_gear}]"
for _engine in range(16):
    # Plane Maker's direction for each propeller: +1 clockwise, -1
    # anticlockwise from the cockpit (sim/aircraft/prop/acf_prop_dir).
    # It is configuration rather than motion, but it is small and the
    # websocket already batches the static reads.
    EXTRA[f"propdir{_engine}"] = (
        f"sim/aircraft/prop/acf_prop_dir[{_engine}]")
    # Prop type: 3 = main rotor, 5 = tail rotor (keeps collective out of
    # the tail rotor channel).
    EXTRA[f"prop_type{_engine}"] = (
        f"sim/aircraft/prop/acf_prop_type[{_engine}]")
# Constant-speed propeller governing limits in radians/second. The blue
# lever's real input is the requested speed between these stops; the
# normalized cockpit ratio alone is not what the governor listens to.
EXTRA["acf_rsc_mingov"] = "sim/aircraft/controls/acf_RSC_mingov_prp"
EXTRA["acf_rsc_redline"] = "sim/aircraft/controls/acf_RSC_redline_prp"

for _bus in range(6):
    # bus_volts is a set of independent rails, not one guaranteed main
    # bus at index zero: the stock XP12 C172 wires its powered bus on
    # index one while index zero stays zero. The scalar state reads the
    # strongest live rail; a genuinely collapsed electrical system still
    # reads zero.
    EXTRA[f"bus_volts{_bus}"] = f"sim/cockpit2/electrical/bus_volts[{_bus}]"
EXTRA.update(READS)

STRINGS = {
    "type_code": ("sim/aircraft/view/acf_ICAO", 40),
    "tail_number": ("sim/aircraft/view/acf_tailnum", 40),
    "title": ("sim/aircraft/view/acf_ui_name", 250),
    # The .acf's path below the install identifies the add-on when the
    # display name does not -- the MAD A320 calls itself "Airbus A320
    # Neo", exactly like a stock model would.
    "acf_path": ("sim/aircraft/view/acf_relative_path", 512),
}

DERIVED = {
    "flaps_index": ("flaps", "flap_detents"),
    "transponder_code": ("squawk",),
    "transponder_state": ("xp_transponder",),
    "transponder_mode": ("xp_transponder", "ident"),
    "autopilot": ("autopilot_mode",),
    "spoilers_armed": ("speedbrake",),
    "engines_running": tuple(f"running{i}" for i in range(16)),
    "speedbrake_pct": ("speedbrake",),
    "exits_open_pct": ("door0",),
    "exit1_open_pct": ("door0",),
    "exit2_open_pct": ("door1",),
    "exit3_open_pct": ("door2",),
    "exit4_open_pct": ("door3",),
    "eng_fuel_flow_pph": ("flow0",),
    "is_electric": ("xp_engine_type",),
}
# The per-engine systems, slots 0-15 for engines 1-16: fuel pump,
# generator (the one electrical switch the alternator's name shares),
# bleed valve, the magneto key and its two switches, and the turbine
# ignition switch.
for _engine in range(16):
    _eng = "" if _engine == 0 else f"eng{_engine + 1}_"
    DERIVED[f"{_eng}fuel_pump_on"] = (f"fuelpump{_engine}",)
    DERIVED[f"{_eng}generator_on"] = (f"gen{_engine}",)
    DERIVED[f"{_eng}alternator_on"] = (f"gen{_engine}",)
    DERIVED[f"{_eng}bleed_air_on"] = (f"bleed{_engine}",)
    DERIVED[f"{_eng}magneto_pos"] = (f"ign_key{_engine}",)
    DERIVED[f"{_eng}ignition_on"] = (f"ignition_on{_engine}",)
    DERIVED[f"magneto{_engine + 1}_left"] = (f"ign_key{_engine}",)
    DERIVED[f"magneto{_engine + 1}_right"] = (f"ign_key{_engine}",)

WRITABLE = {
    "BRAKE PARKING POSITION": ("parking_brake", 1),
    "GEAR HANDLE POSITION": ("gear_down", 1),
    "ELECTRICAL MASTER BATTERY": ("battery_master", 1),
    "AVIONICS MASTER SWITCH": ("avionics_master", 1),
    "LIGHT BEACON": ("beacon_light", 1),
    "LIGHT LANDING": ("landing_light", 1),
    "LIGHT TAXI": ("taxi_light", 1),
    "LIGHT NAV": ("nav_light", 1),
    "LIGHT STROBE": ("strobe_light", 1),
    "KOHLSMAN SETTING MB": ("kohlsman_hpa", 1 / 33.86389),
    # The checklist systems' switches, under the SimConnect names the
    # FO's switch table asks for on both sims. The ratio-backed slots
    # write a percent over the dataref's ratio; the rest are booleans
    # and enumerations at their own scale. GENERAL ENG ANTI ICE POSITION:*
    # is owned exclusively by XPlaneControls.set_variable so percent vs
    # bool/position units and range checks stay consistent.
    "BRAKE LEFT POSITION": ("brake_left_pct", 0.01),
    "BRAKE RIGHT POSITION": ("brake_right_pct", 0.01),
    "SPOILERS HANDLE POSITION": ("speedbrake", 0.01),
    "EXIT OPEN:1": ("door0", 0.01),
    "EXIT OPEN": ("door0", 0.01),
    "AUTOPILOT YAW DAMPER": ("yaw_damper_on", 1),
    "AUTO BRAKE SWITCH CB": ("autobrake_pos", 1),
    "APU SWITCH": ("apu_on", 1),
    "APU GENERATOR SWITCH": ("apu_gen_on", 1),
    "BLEED AIR APU": ("apu_bleed_on", 1),
    "APU PACKS": ("pack_left_on", 1),
    "PACK LEFT SWITCH": ("pack_left_on", 1),
    "PACK RIGHT SWITCH": ("pack_right_on", 1),
    "PACK RIGHT": ("pack_right_on", 1),
    "ENG ANTI ICE:1": ("engine_anti_ice_on", 1),
    "STRUCTURAL DEICE SWITCH": ("wing_heat", 1),
    "WINDSHIELD DEICE SWITCH": ("window_heat_on", 1),
    "PROP DEICE SWITCH:1": ("prop_deice_on", 1),
    "PANEL ANTI ICE SWITCH": ("aoa_heat_on", 1),
    "HYDRAULIC SWITCH:1": ("hydraulic_pump_on", 1),
    "HYDRAULIC SWITCH": ("hydraulic_pump_on", 1),
    "ROTOR CLUTCH SWITCH": ("rotor_clutch_active", 1),
    "THRUST VECTOR RATIO": ("thrust_vector_ctrl", 1),
    "PRESSURIZATION CABIN ALTITUDE GOAL": ("cabin_altitude_goal_ft", 1),
    "DECISION HEIGHT": ("minimums_ft", 1),
    "CABIN NO SMOKING ALERT SWITCH": ("no_smoking_sign", 1),
    "OXYGEN SWITCH": ("oxygen_on", 1),
    "OXYGEN PLUGGED IN": ("oxygen_plugged_in", 1),
    "OXYGEN FLOW SETTING": ("oxygen_flow_setting", 1),
    "WIPER SWITCH": ("wiper_pos", 1),
    "IGNITION KEY:1": ("ign_key0", 1),
    "IGNITION KEY:2": ("ign_key1", 1),
}
for _door in range(10):
    WRITABLE[f"EXIT OPEN:{_door + 1}"] = (f"door{_door}", 0.01)
for _w in range(16):
    WRITABLE[f"GENERAL ENG FUEL PUMP SWITCH:{_w + 1}"] = (f"fuelpump{_w}", 1)
    WRITABLE[f"GENERAL ENG GENERATOR SWITCH:{_w + 1}"] = (f"gen{_w}", 1)
    WRITABLE[f"GENERAL ENG MASTER ALTERNATOR:{_w + 1}"] = (f"gen{_w}", 1)
    WRITABLE[f"BLEED AIR ENGINE:{_w + 1}"] = (f"bleed{_w}", 1)
    WRITABLE[f"IGNITION KEY:{_w + 1}"] = (f"ign_key{_w}", 1)


@serialized_methods(
    "connect", "weather_radar_points", "read", "read_now", "dref",
    "value", "subscribe", "_dref", "_command", "set_com", "swap_com",
    "set_nav", "set_adf",
    "set_squawk", "pushback", "set_variable", "_send", "loaded_flight_plan",
    "request_flight_plan", "flight_plan_reply", "load_fms_plan",
    "fuel_tanks", "set_fuel", "close")
class XPlaneSource:
    # ``XPlaneControls`` translates CENTER_AILER_RUDDER into zeroing and
    # releasing pitch, roll and yaw itself. The generic SimConnect event
    # of the same name does not include pitch.
    center_event_centres_elevator = True
    # The simulator's level-change is pitch-for-speed: the throttle
    # manager chases the same airspeed, and two controllers on one
    # variable is a phugoid -- the descent it owned porpoised the
    # aeroplane into terrain. VS owns the axis on it outright, so it
    # is also the flag the FLC probe reads to leave the mode alone;
    # and its autopilot mode-status reads run armed at one -- only
    # two means engaged. MSFS needs neither: its readback is a
    # boolean where one already means engaged, and its FLC manages
    # the levers itself.
    flc_pitch_only = True
    ap_status_engaged = 2.0
    box_nav = False
    capabilities = sim_capabilities("xplane")

    def main_rotor_indices(self) -> list[int]:
        """Return indices of main rotors (acf_prop_type == 3), never tail rotors (== 5)."""
        with self._lock:
            types = {i: self._values.get(f"prop_type{i}") for i in range(16)}
        main = [i for i, kind in types.items() if kind is not None and int(round(kind)) == 3]
        if main:
            return main
        # Fallback if prop types aren't loaded yet, but skip any slot explicitly marked as tail rotor (5).
        if types.get(0) is not None and int(round(types[0])) == 5:
            non_tail = [i for i, kind in types.items() if kind is not None and int(round(kind)) != 5]
            return non_tail or [0]
        return [0]

    SUBSCRIBE_CHUNK = 64
    SUBSCRIBE_GAP_S = .02

    def __init__(self, host="127.0.0.1", port=49000, poll_interval=.25,
                 timeout_s=1.0, disconnect_s=5.0, gone_s=30.0,
                 discovery_s=1.1, web_port=0):
        self.host, self.port = host, int(port)
        self.web_port = int(web_port or 0)
        self._command_ids: dict[str, int] = {}
        self._web_commands_down_until = 0.0
        self._web_api = ""
        self._http = requests.Session()
        self._http.headers.update({
            "Accept": "application/json",
            "Content-Type": "application/json",
        })
        self.version = None
        self.timeout_s, self.disconnect_s = timeout_s, disconnect_s
        self.gone_s = max(gone_s, disconnect_s)
        self.discovery_s = discovery_s
        self.frequency = max(1, round(1 / max(.05, poll_interval)))
        self._socket = None
        self._peer = None
        self._thread = None
        self._stop = threading.Event()
        self._answered = threading.Event()
        self._lock = threading.Lock()
        # Public source operations also run under this re-entrant I/O lock
        # (serialized_methods); the receive thread keeps using _lock for the
        # value cache it owns.
        self._io_lock = threading.RLock()
        self._values = {}
        # Timestamped weather-radar scan points, keyed by the simulator's
        # one-minute scan vertex so new passes replace stale samples.
        self._radar = {}
        self._radar_requested = False
        # RREF asks are one UDP packet each, paced at connect so the
        # simulator's receive buffer is not flooded; what the network
        # still drops is whichever packet it drops, which is how
        # acf_ICAO or acf_ui_name -- the
        # string cells, subscribed last -- answer once and never again:
        # a Baron the link keeps calling the last-saved King Air. An
        # index that never answered is re-asked until it does, up to
        # RESEND_LIMIT -- after that the name is one X-Plane refused,
        # and leaving it alone is what "unavailable" reports honestly.
        self._unanswered: set[int] = set()
        self._resend_at = 0.0
        self._resends: dict[int, int] = {}
        # The endpoint that answers the subscriptions: the first packet
        # pins it, and only it is heard afterwards. The simulator's own
        # send port is not the one the requests went to, so it is learned
        # rather than assumed.
        self._sender = None
        # Set by the engine once the traffic plugin is up: a callable
        # returning the FMS entries the plugin reads, for the flight
        # plan the simulator itself is flying.
        self.fms_reader = None
        self.fms_cycle_reader = None
        self._plugin_bridge = None
        # Teleport/slew detection: the position a read ago and until when
        # a jump it could not have flown marks the state relocated.
        self._last_geo = None
        self._relocated_until = 0.0
        self._controls = XPlaneControls(self)
        self._last_packet = 0.0
        # The study-level add-on the loaded aircraft belongs to, as
        # models.py names it. Its custom datarefs are subscribed under
        # "alias:<attr>" so a name the stock ref also answers still
        # resolves deterministically to the add-on's own value.
        self._model = ""
        self._alias_factors: dict[str, float] = {}
        self._alias_index: dict[str, int] = {}
        self._ceiling_acf = ""
        self._acf_design = {}
        self._aircraft_identity = None
        self._subscriptions = [(key, path) for key, (path, _) in DATAREFS.items()]
        self._subscriptions += list(EXTRA.items())
        self._subscriptions += [(f"{key}:{i}", f"{path}[{i}]")
                                for key, (path, size) in STRINGS.items()
                                for i in range(size)]

    @staticmethod
    def parse_beacon(packet, sender):
        if len(packet) < 21 or packet[:5] != b"BECN\0":
            return None
        major, _minor, app, version, role, port = struct.unpack_from("<BBiiIH", packet, 5)
        if major != 1 or app != 1 or role != 1 or version < 120000 or not port:
            return None
        return sender[0], port, version

    def _discover(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP) as beacon:
            beacon.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            beacon.bind(("", 49707))
            beacon.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                              socket.inet_aton("239.255.1.1") + socket.inet_aton("0.0.0.0"))
            deadline = time.monotonic() + self.discovery_s
            while time.monotonic() < deadline:
                beacon.settimeout(max(.001, deadline - time.monotonic()))
                packet, sender = beacon.recvfrom(2048)
                found = self.parse_beacon(packet, sender)
                if found:
                    return found
        return None

    @property
    def connected(self):
        return (self._socket is not None and self._answered.is_set()
                and time.monotonic() - self._last_packet < self.disconnect_s)

    @property
    def alive(self):
        # Whether X-Plane is plausibly still there: answered once, and not
        # silent past ``gone_s``. A long frame or a scenery load stops the
        # RREF stream exactly like a crash does, so silence alone is not
        # yet gone -- ``connected`` asks "fresh", this asks "still here".
        return (self._socket is not None and self._answered.is_set()
                and time.monotonic() - self._last_packet < self.gone_s)

    def connect(self):
        if self.connected:
            return True
        self.close()
        self._values.clear()
        self._answered.clear()
        self._stop.clear()
        self._aircraft_identity = None
        self._controls.reset_artstab_policy()
        found = None
        with contextlib.suppress(OSError):
            found = self._discover()
        candidates = [(self.host, self.port)]
        if found:
            self.version = found[2]
            candidates.insert(0, found[:2])
        for endpoint in dict.fromkeys(candidates):
            try:
                with self._lock:
                    self._values.clear()
                    self._last_packet = 0.0
                    self._sender = None
                    self._last_geo = None
                self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self._socket.bind(("", 0))
                # The answers leave from the simulator's send port (49001 by
                # default), not the port the requests went to: a connected
                # socket would silently drop every one of them.
                self._peer = (socket.gethostbyname(endpoint[0]), endpoint[1])
                self._socket.settimeout(.1)
                self._stop.clear()
                self._answered.clear()
                self._unanswered = set(range(len(self._subscriptions)))
                self._resends.clear()
                self._resend_at = float("inf")
                self._thread = threading.Thread(target=self._receive,
                                                name="XPlane-RREF", daemon=True)
                self._thread.start()
                for start in range(0, len(self._subscriptions), self.SUBSCRIBE_CHUNK):
                    for index, (_key, path) in enumerate(
                            self._subscriptions[start:start + self.SUBSCRIBE_CHUNK], start):
                        self._subscribe(index, path, self.frequency)
                    if start + self.SUBSCRIBE_CHUNK < len(self._subscriptions):
                        time.sleep(self.SUBSCRIBE_GAP_S)
                self._resend_at = time.monotonic() + 1.0
                # Ten scan vertices is the documented tactical-weather
                # cadence; X-Plane walks them around the aircraft itself.
                self._request_radar(10)
                self._radar_requested = True
                if self._answered.wait(self.timeout_s) and self.connected:
                    return True
            except OSError:
                pass
            self.close()
        return False

    def _subscribe_model_aliases(self):
        """Subscribe the custom datarefs the detected add-on publishes.

        Each lands in ``_values`` under ``alias:<attr>`` so it cannot
        race the stock ref that answers under the bare attribute. A
        subscription slot is reused per attribute, so an aircraft
        change re-points the slot rather than growing the table. Data
        that arrives while no model is detected is ignored at read
        time (the attribute is only honoured from ``_alias_factors``).
        """
        self._alias_factors.clear()
        for attr, (path, factor) in XP_READ_ALIASES.get(self._model, {}).items():
            key = f"alias:{attr}"
            if attr in self._alias_index:
                index = self._alias_index[attr]
                self._subscriptions[index] = (key, path)
            else:
                index = len(self._subscriptions)
                self._subscriptions.append((key, path))
                self._alias_index[attr] = index
            self._alias_factors[attr] = factor
            self._unanswered.add(index)
            self._resends.pop(index, None)
            self._subscribe(index, path, self.frequency)

    def _packet(self, payload):
        if self._peer is not None and self._socket is not None:
            self._socket.sendto(payload, self._peer)

    def _request_radar(self, points: int) -> None:
        if self._peer is not None and self._socket is not None:
            # Exactly fifteen bytes: command, one pad byte, ten ASCII digits.
            payload = struct.pack("<4sx10s", b"RADR",
                                  str(points).encode("ascii"))
            self._socket.sendto(payload, self._peer)

    def _subscribe(self, index, path, frequency):
        self._packet(b"RREF\0" + struct.pack("<ii400s", frequency, index, path.encode("ascii")))

    #: Passes a dropped subscription is re-asked before it is called
    #: refused: ten seconds of unanswered streaming is a name the
    #: simulator does not have, not a packet still in flight.
    RESEND_LIMIT = 10
    #: Re-asks per pass: a second or so of asks rather than the whole
    #: table again, so the resend cannot flood the way the burst did
    #: nor hold the receiver away from the stream.
    RESEND_CHUNK = 96

    def _resend_unanswered(self) -> None:
        """Re-ask the subscriptions whose connect-burst packet was lost,
        paced so the resend does not flood the way the burst did."""
        if not self._unanswered:
            return
        now = time.monotonic()
        if now < self._resend_at:
            return
        self._resend_at = now + 1.0
        asked = 0
        for index in sorted(self._unanswered):
            if asked >= self.RESEND_CHUNK:
                break
            if self._resends.get(index, 0) >= self.RESEND_LIMIT:
                continue
            self._resends[index] = self._resends.get(index, 0) + 1
            try:
                self._subscribe(index, self._subscriptions[index][1],
                                self.frequency)
            except OSError:
                return          # the socket is the dead side of a close
            asked += 1
            time.sleep(0.001)

    def _receive(self):
        while not self._stop.is_set():
            try:
                packet, sender = self._socket.recvfrom(65535)
            except TimeoutError:
                self._resend_unanswered()
                continue
            except OSError:
                return
            if self._peer is None or sender[0] != self._peer[0]:
                continue
            if packet[:4] == b"RADR" and len(packet) == 29:
                # X-Plane 12's tightly packed scan sample. The scan walks a
                # one-minute-of-latitude/longitude mesh around the aircraft
                # rather than answering arbitrary points.
                try:
                    _tag, lon, lat, base_m, top_m, clouds, precip = struct.unpack(
                        "<4sxffffff", packet)
                    if not (math.isfinite(lat) and math.isfinite(lon)
                            and math.isfinite(base_m) and math.isfinite(top_m)
                            and math.isfinite(clouds) and math.isfinite(precip)):
                        continue
                    key = (round(lat, 3), round(lon, 3))
                    stamp = time.time()
                    with self._lock:
                        self._radar[key] = (lat, lon, base_m, top_m,
                                            clouds, precip, stamp)
                except (struct.error, ValueError, OverflowError):
                    pass
                continue
            if len(packet) < 13 or packet[:4] != b"RREF" or (len(packet) - 5) % 8:
                continue
            valid = False
            with self._lock:
                if self._sender is not None and sender != self._sender:
                    continue
                for index, value in struct.iter_unpack("<if", packet[5:]):
                    if 0 <= index < len(self._subscriptions) and math.isfinite(value):
                        self._values[self._subscriptions[index][0]] = value
                        self._unanswered.discard(index)
                        valid = True
                if valid:
                    self._sender = self._sender or sender
                    self._last_packet = time.monotonic()
                    self._answered.set()
            self._resend_unanswered()

    def weather_radar_points(self):
        """The freshest X-Plane tactical-weather scan points."""
        from ..weather.enroute import METERS_TO_FEET, RadarPoint

        with self._lock:
            rows = list(self._radar.values())
        return [RadarPoint(lat, lon, base_m * METERS_TO_FEET,
                           top_m * METERS_TO_FEET, clouds, precip, stamp)
                for lat, lon, base_m, top_m, clouds, precip, stamp in rows]

    def read(self):
        with self._lock:
            values = self._values.copy()
        state = AircraftState(source="xplane", connected=self.connected)
        state.stalled = self.alive and not self.connected
        for key, (_path, factor) in DATAREFS.items():
            akey = f"alias:{key}"
            aliased = akey in values and key in self._alias_factors
            if aliased:
                # The add-on publishes this system on its own dataref;
                # its answer beats the stock ref's standing value.
                raw = values[akey] * self._alias_factors[key]
            elif key in values:
                raw = values[key] * factor
            else:
                continue
            if _slot(key) > state.engine_count:
                # An array slot past the roster answers a zero that is
                # not an engine (two's oil gauge on a single). engine_
                # count is read above every per-engine key in the table.
                continue
            if key in _STATE_BOOL_FIELDS:
                coerced = (xp_read_bool(self._model, key, raw) if aliased
                           else bool(raw))
            elif key in _STATE_INT_FIELDS:
                coerced = int(round(raw))
            else:
                coerced = raw
            setattr(state, key, coerced)
        bus_volts = [values.get(f"bus_volts{index}") for index in range(6)]
        live_buses = [float(volts) for volts in bus_volts
                      if volts is not None and float(volts) > 1.0]
        if live_buses:
            state.main_bus_volts = max(live_buses)
        elif any(volts is not None for volts in bus_volts):
            state.main_bus_volts = 0.0
        gear_contacts = [values.get(f"gear_on_ground{index}")
                         for index in range(10)]
        gear_contacts = [contact for contact in gear_contacts
                         if contact is not None]
        gear_force = values.get("gear_normal_force")
        if gear_force is not None:
            # Total upward gear/ground force is the physical weight-on-
            # wheels signal. The per-wheel flightmodel2 contacts do not
            # stream through the legacy UDP RREF interface on XP12, so
            # trusting the legacy failure flag left the S76 nominally
            # weight-on-wheels throughout the liftoff.
            state.on_ground = float(gear_force) > 10.0
        elif gear_contacts:
            def _contact_value(contact):
                if isinstance(contact, (list, tuple)):
                    return bool(contact[0]) if contact else False
                return bool(contact)
            state.on_ground = any(_contact_value(contact)
                                  for contact in gear_contacts)
        deploys = [values.get(f"gear_deploy{index}") for index in range(3)]
        types = [values.get(f"gear_type{index}") for index in range(3)]
        if all(deploy is not None for deploy in deploys)                 and all(kind is not None for kind in types):
            struts = [float(deploys[i]) for i in range(3)
                      if float(types[i]) != 0.0]
            # The metal, where the metal is honestly reported. A reading
            # at either stop is the truth on any airframe; a mid-travel
            # reading is only the truth where the channel demonstrably
            # moves -- the validation C90 answers a frozen 0.15/0.19/0.16
            # for ever, handle up or down, while its wheels are plainly
            # out on the video: that airframe animates its gear outside
            # the stock channel, and believing a frozen mid-range cost
            # two finals to a phantom "wheels still up". Where the
            # channel never moves the lever is the truth, because the
            # direct-write actuation is what the cockpit control itself
            # does.
            if struts:
                previous = getattr(self, "_gear_deploy_seen", None)
                if previous is not None and any(
                        abs(a - b) > 0.01 for a, b in zip(struts, previous, strict=False)):
                    self._gear_deploy_live = True
                self._gear_deploy_seen = list(struts)
                if all(d <= 0.02 for d in struts):
                    state.gear_down = False
                elif all(d >= 0.98 for d in struts):
                    state.gear_down = True
                elif getattr(self, "_gear_deploy_live", False):
                    state.gear_down = False
        if "alias:parking_brake" not in values or "parking_brake" not in self._alias_factors:
            # X-Plane 12.2 replaced the old ratio with the master brake
            # cylinder's request: toe braking for a sharp turn can leave
            # it non-zero without any parking brake selected. On a
            # trapped-pressure system the valve is the parking control;
            # otherwise the mechanical handle's ratio is, with a point
            # actuation rather than any residual pressure at all.
            ratio = values.get("parking_brake")
            valve = values.get("parking_brake_valve")
            trap = values.get("parking_brake_trap")
            state.parking_brake_valve = None if valve is None else bool(valve)
            state.parking_brake_trap = None if trap is None else bool(trap)
            if ratio is not None:
                # The valve position is not the braking: XP12 persists
                # it across flight reloads even when the pressure it
                # trapped is long gone, so a valve-only reading had the
                # watchdog crying wolf through rolls that were in fact
                # rolling free. The ratio is the pressure actually at
                # the slave cylinders -- the thing a crew asked "is the
                # parking brake on" means by it. The valve is kept as
                # corroboration where the ratio is somehow absent.
                state.parking_brake = bool(
                    ratio >= 0.5
                    or (trap and bool(valve) and ratio >= 0.1))
        for key, (_path, size) in STRINGS.items():
            raw = bytes(max(0, min(255, int(values.get(f"{key}:{i}", 0)))) for i in range(size))
            setattr(state, key, raw.split(b"\0", 1)[0].decode("utf-8", errors="replace").strip())
        # The gear/law detectors normalize too, but keeping the shared state
        # itself canonical stops a lower-case or padded acf_ICAO from leaking
        # into catalog/type comparisons.
        state.type_code = (state.type_code or "").strip().upper()
        state.title = " ".join((state.title or "").split())
        if state.acf_path != self._ceiling_acf:
            self._ceiling_acf = state.acf_path
            self._acf_design = acf_design_values(state.acf_path)
        state.service_ceiling_ft = self._acf_design.get(
            "service_ceiling_ft", 0.0)
        state.oxygen_capacity_liters = self._acf_design.get(
            "oxygen_capacity_liters", 0.0)
        state.pressurization_capable = bool(self._acf_design.get(
            "pressurization_capable", False))
        if self._acf_design.get("retractable_gear") is not None:
            state.retractable_gear = bool(self._acf_design["retractable_gear"])
        if self._acf_design.get("has_apu") is not None:
            state.has_apu = bool(self._acf_design["has_apu"])
        if self._acf_design.get("castoring_wheel") is not None:
            # ``acf_nw_steerdeg1`` is not evidence on its own: the
            # corrected stock SF50 carries nonzero steering angles in
            # Plane Maker while its first gear is still flagged as a
            # free caster. The checkbox is the behaviour; the degrees
            # are only the steering system's travel where there is one.
            state.castoring_wheel = bool(self._acf_design["castoring_wheel"])
        model = xp_model_key(state.acf_path, state.title)
        if model != self._model:
            self._model = model
            self._subscribe_model_aliases()
        identity = (state.acf_path, state.type_code, state.title)
        previous_identity = self._aircraft_identity
        if previous_identity is not None and identity != previous_identity:
            # A bare-airframe rotorcraft's artstab policy must not leak
            # into the next aircraft loaded in the same X-Plane session.
            self._controls.reset_artstab_policy()
        self._aircraft_identity = identity

        def alias_read(attr):
            """The add-on's own value for a field, or None to fall
            back to whatever the stock refs answered."""
            akey = f"alias:{attr}"
            if attr in self._alias_factors and akey in values:
                return values[akey] * self._alias_factors[attr]
            return None
        state.callsign = state.tail_number
        # The pitot's signed flightpath figure can read a knot or two
        # negative standing still; indicated airspeed itself cannot.
        state.indicated_airspeed_kt = max(0.0, state.indicated_airspeed_kt)
        raw_at = values.get("control:autothrottle")
        state.autothrottle_enabled = -1.0 if raw_at is None else float(raw_at)
        def combusting(index: int) -> bool:
            flag = values.get(f"running{index}")
            if flag is not None and bool(flag):
                return True
            power = values.get(f"power{index}")
            if power is not None:
                # A few hundred watts is far below even idle output on the
                # smallest stock engine, and far above the zero/negative
                # figure a windmilling or stopped engine makes.
                return float(power) > 500.0
            return bool(flag)

        # The scalar is engine one's combustion flag, matching the
        # cross-sim state contract used by the engine-out logic. It is not
        # an any-engine summary: on a twin, engine one's fire being out is
        # exactly what has to read False here even while number two runs.
        state.engines_running = combusting(0)
        for i in range(1, 16):
            if (f"running{i}" in values or f"power{i}" in values) \
                    and state.engine_count > i:
                setattr(state, f"eng{i + 1}_combustion", combusting(i))
        state.engine_type = _engine_type(values.get("xp_engine_type", -1))
        state.is_electric = (int(values.get("xp_engine_type", -1)) == 3)
        state.is_vtol = bool(state.is_vtol) or bool(self._acf_design.get("is_vtol", False))
        prop_dirs: list[float] = []
        for i in range(max(0, min(16, int(state.engine_count or 0)))):
            raw_dir = values.get(f"propdir{i}")
            if raw_dir is not None:
                prop_dirs.append(1.0 if raw_dir >= 0.0 else -1.0)
        state.prop_rotation_dirs = tuple(prop_dirs)
        # X-Plane has no taildragger flag dataref; tailwheel.is_tailwheel
        # falls back to the type code and title when this stays None.
        state.tail_dragger = None
        # acf_nw_steerdeg1 is the deflection the gear steers by; a model
        # that reports ~0 has a free-castoring wheel the brakes steer.
        # Only fall back to it when the .acf gear-castors flag did not answer.
        if state.castoring_wheel is None:
            state.castoring_wheel = (float(values["steer_deg"]) < 0.5
                                     if "steer_deg" in values else None)
        if "is_seaplane" in values:
            state.on_floats = bool(values["is_seaplane"])
        else:
            # The metadata did not answer; the aircraft's own name is the
            # remaining evidence ("Cessna Skyhawk Floats", and the like).
            state.on_floats = floats_said(state.title)
        state.category = "Helicopter" if values.get("helicopter") else "Airplane"
        if state.category == "Helicopter":
            state.engine_type = 3 if state.engine_type == 5 else state.engine_type
        # X-Plane has no condition-lever dataref: on a turboprop the
        # model wires that lever to the mixture channel outright -- a
        # parked C90 reads props forward, mixture zero, which is the
        # condition levers at cut-off. The single-lever scheme the 12.1
        # joystick curves added ("Prop Lever with Feather and Shutoff")
        # is Plane-Maker opt-in and would instead read prop at zero here.
        if state.engine_type == 5 and "mixture_pct" in values:
            state.condition_pct = state.mixture_pct
        # The blue lever reads the same actuator the collective does on
        # a helicopter: on a fixed-wing piston or turboprop prop_ratio
        # is the prop control; jets have neither lever and a helicopter
        # keeps the collective's name for it.
        if state.category != "Helicopter" and state.engine_type in (0, 5) and "collective_position" in values:
            state.prop_pct = _prop_lever_pct(
                values, 0, state.collective_position)
        # The checklists' remaining cockpit, per engine first: fuel
        # pumps, generators (the one electrical switch answers the
        # piston alternator's name too), bleeds, the magneto keys'
        # five stops, and the turbine ignition switches. Slots past
        # acf_num_engines stay unset -- the arrays answer them zeros,
        # and a phantom engine's "off" is not a check to fail.
        for i in range(16):
            if i and state.engine_count <= i:
                break
            attr = "fuel_pump_on" if i == 0 else f"eng{i + 1}_fuel_pump_on"
            alias = alias_read(attr)
            if alias is not None:
                setattr(state, attr, xp_read_bool(self._model, attr, alias))
            elif f"fuelpump{i}" in values:
                setattr(state, attr, bool(values[f"fuelpump{i}"]))
        for i in range(16):
            if i and state.engine_count <= i:
                break
            attr = "generator_on" if i == 0 else f"eng{i + 1}_generator_on"
            alias = alias_read(attr)
            if alias is not None:
                on = xp_read_bool(self._model, attr, alias)
            elif f"gen{i}" in values:
                on = bool(values[f"gen{i}"])
            else:
                continue
            setattr(state, attr, on)
            setattr(state, ("alternator_on" if i == 0
                            else f"eng{i + 1}_alternator_on"), on)
        for i in range(16):
            if i and state.engine_count <= i:
                break
            attr = "bleed_air_on" if i == 0 else f"eng{i + 1}_bleed_air_on"
            alias = alias_read(attr)
            if alias is not None:
                setattr(state, attr, xp_read_bool(self._model, attr, alias))
            elif f"bleed{i}" in values:
                setattr(state, attr, bool(values[f"bleed{i}"]))
        for i in range(16):
            if i and state.engine_count <= i:
                break
            if f"ign_key{i}" in values:
                pos = int(values[f"ign_key{i}"])
                setattr(state, ("magneto_pos" if i == 0
                                else f"eng{i + 1}_magneto_pos"), pos)
                # The two switches the position is the sum of, for the
                # files that check a magneto on its own.
                setattr(state, f"magneto{i + 1}_left", pos in (1, 3, 4))
                setattr(state, f"magneto{i + 1}_right", pos in (2, 3, 4))
        for i in range(16):
            if i and state.engine_count <= i:
                break
            attr = "ignition_on" if i == 0 else f"eng{i + 1}_ignition_on"
            alias = alias_read(attr)
            if alias is not None:
                setattr(state, attr, xp_read_bool(self._model, attr, alias))
            elif f"ignition_on{i}" in values:
                setattr(state, attr, bool(values[f"ignition_on{i}"]))
        # The doors: per-exit reads plus the most-open figure a
        # "doors ... closed" item checks.
        doors = [values[f"door{i}"] for i in range(10) if f"door{i}" in values]
        if doors:
            state.exits_open_pct = max(doors) * 100.0
        for i in range(4):
            attr = f"exit{i + 1}_open_pct"
            alias = alias_read(attr)
            if alias is not None:
                setattr(state, attr, alias)
            elif f"door{i}" in values:
                setattr(state, attr, values[f"door{i}"] * 100.0)
        state.speedbrake_pct = max(0.0, values.get("speedbrake", 0.0)) * 100.0
        if "flow0" in values:
            state.eng_fuel_flow_pph = values["flow0"] * LB * 3600
        wing = [bool(values[k]) for k in ("wing_boot", "wing_heat")
                if k in values]
        if wing:
            state.wing_deice_on = any(wing)
        # The helicopter's rotor instruments XP publishes no dedicated
        # names for: the main rotor's prop-speed/design-speed ratio is Nr,
        # the governor's switch is its target's presence, and the yaw
        # channel is the anti-torque pedals.
        if state.category == "Helicopter":
            rotor_index = (self.main_rotor_indices() or [0])[0]
            prop_rpm = values.get(f"prop_rpm{rotor_index}")
            des_rpm = values.get(f"acf_des_rpm{rotor_index}")
            if prop_rpm is not None and des_rpm is not None and des_rpm > 1.0:
                # Do not substitute N2 for Nr: the free turbine surges and
                # droops with fuel metering while the rotor's inertia keeps
                # turning. On the stock S76 the main rotor is prop index 0
                # (313/313 = 100% in a healthy governed deck); the tail
                # rotor's thousand-RPM shaft is explicitly excluded above.
                state.rotor_rpm_pct = (prop_rpm / des_rpm) * 100.0
            # Otherwise leave rotor_rpm_pct unavailable rather than
            # inventing a reading from the free-turbine N2 channel.
            controls = getattr(self, "_controls", None)
            if controls is not None and "override_prop_pitch" in getattr(
                controls, "_latched_overrides", ()
            ):
                last_coll = getattr(controls, "_last_collective_ratio", None)
                if last_coll is not None:
                    state.collective_position = float(last_coll) * 100.0
            if "gov_0" in values:
                state.rotor_governor_on = bool(values["gov_0"])
                # XP publishes the switch but not the beep trim's target:
                # keep the legacy per cent synthesis for older cards, while
                # rotor_governor_on carries the control's actual state.
                state.rotor_gov_target_pct = \
                    100.0 if values["gov_0"] else 0.0
            if "pedal_yaw" in values:
                state.tail_rotor_pedal_position = values["pedal_yaw"] * 100.0
                state.control_yaw_ratio = values["pedal_yaw"]
            # Rotor brake availability: Plane Maker's configuration is
            # authoritative where present; otherwise a live brake or a
            # non-zero handle ratio proves the channel is fitted.  A zero
            # switch with no configuration evidence stays None, never a
            # fabricated False/True that would let shutdown guess.
            configured = self._acf_design.get("has_rotor_brake")
            available = None if configured is None else bool(configured)
            if "rotor_brake_active" in values and bool(
                    values["rotor_brake_active"]):
                available = True
            if "rotor_brake_handle_pos" in values:
                try:
                    if float(values["rotor_brake_handle_pos"]) > 0.5:
                        available = True
                except (TypeError, ValueError, OverflowError):
                    pass
            state.rotor_brake_available = available
        try:
            raw_detents = max(0, int(values.get("flap_detents", 0) or 0))
        except (TypeError, ValueError, OverflowError):
            raw_detents = 0
        try:
            flap_ratio = float(values.get("flaps", 0.0) or 0.0)
        except (TypeError, ValueError, OverflowError):
            flap_ratio = 0.0
        if raw_detents > 0 and math.isfinite(flap_ratio):
            # acf_flap_detents counts the stops above the zeroth detent:
            # a 3-position Baron lever publishes 2, a 4-position C172 one
            # publishes 3. State carries the SimConnect convention (total
            # handle positions) and the notch index is the ratio's notch
            # across those raw stops, matching X-Plane's own rounding.
            clamped = max(0.0, min(1.0, flap_ratio))
            state.flaps_index = max(
                0, min(raw_detents, int(math.floor(clamped * raw_detents + 0.5))))
            state.flaps_detents = raw_detents + 1
        else:
            state.flaps_index = 0
            state.flaps_detents = 0
        # X-Plane's knob order is off/standby/on/alt/test/ground. The
        # state's SimConnect-compatible enum has a distinct ground value;
        # flattening it into ALT made the simulator interfaces disagree
        # about whether the transponder was in airborne Mode C or ground
        # mode.
        state.transponder_state = {0: 0, 1: 1, 2: 3, 3: 4, 4: 2, 5: 5, 6: 4, 7: 4}.get(
            int(values.get("xp_transponder", 0)), 0)
        # The older transponder_mode field has no ground value and uses 5
        # for IDENT, so ground remains folded onto ALT there even though
        # transponder_state now carries the honest distinct value.
        state.transponder_mode = 5 if values.get("ident") else (
            1 if state.transponder_state == 2
            else 4 if state.transponder_state == 5
            else state.transponder_state)
        state.transponder_code = f"{int(values.get('squawk', 1200)):04d}"
        # audio_com_selection is the mic selector: 0 COM1, 1 COM2. Absent
        # means "assume the radio the pilot was last on" -- COM1.
        state.com1_transmit = values.get("transmit", 0) == 0
        # servos_on is the autopilot's engaged answer. cockpit2's
        # autopilot_on is a flight-director/power annunciation on the
        # stock light-aircraft panels, not the servo state: it reads one
        # with the servos still off, so preferring it invents an AP that
        # is not flying the aeroplane.
        alias = alias_read("autopilot")
        alias2 = alias_read("autopilot2")  # a second AP channel (CMD B)
        if alias is not None or alias2 is not None:
            state.autopilot = bool(alias) or bool(alias2)
        else:
            state.autopilot = bool(values.get("autopilot_mode"))
        # X-Plane's selector is its own enum (0 none, 1 left, 2 centre,
        # 3 right, 4 all, 5 aft); the state carries the SimConnect one.
        alias = alias_read("fuel_selector")
        if alias is None:
            state.fuel_selector = _xp_fuel_selector(
                values.get("fuel_selector", -1))
        else:
            state.fuel_selector = int(alias)
        if state.engine_count >= 2:
            # A twin's scalar selector is not evidence of either side's
            # cockpit lever. The left/right actuators are the real fuel
            # system inputs, and custom XLua aircraft overwrite them from
            # their own levers. Mapping both sides also fills the state's
            # eng2_fuel_selector instead of leaving twin verification blind.
            if "control:fuel_selector_left" in values:
                state.fuel_selector = _xp_fuel_selector(
                    values["control:fuel_selector_left"])
            if "control:fuel_selector_right" in values:
                state.eng2_fuel_selector = _xp_fuel_selector(
                    values["control:fuel_selector_right"])
        if "elev_trim_control" in self._alias_factors \
                and "alias:elev_trim_control" not in values:
            # On the C90B the stock electric-trim dataref is a different
            # system; until the custom interlock answers, the honest state
            # is unknown rather than a misleading ON.
            state.elev_trim_control = None
        state.gps_drives_nav1 = values.get("hsi_source", 0) in (2, 3)
        state.nav1_has_localizer = bool(int(values.get("nav_type", 0)) & (8 | 16))
        # XP12 publishes the falling precipitation as one rain ratio, not
        # separate rain and snow channels (there is no region/snow_percent
        # dataref). At freezing temperatures that precipitation is snow;
        # the windshield ratio remains a rain-only fallback on builds or
        # aircraft that do not answer the regional rate.
        rain_rate = _xp_precip_fraction(values.get("rain_rate", 0.0))
        local_rain = _xp_precip_fraction(values.get("rain", 0.0))
        intensity = max(rain_rate, local_rain)
        if intensity > 0.0:
            freezing = float(values.get("ambient_temperature_c", 15.0)
                             or 0.0) <= 0.0
            state.ambient_precip_state = (XP_PRECIP_SNOW if freezing
                                          else XP_PRECIP_RAIN)
            state.ambient_precip_rate_mmh = intensity * XP_RAIN_SCALE_MMH
            state.snow = freezing
        else:
            state.ambient_precip_state = XP_PRECIP_NONE
            state.ambient_precip_rate_mmh = 0.0
            state.snow = False if ("rain_rate" in values
                                   or "rain" in values) else None
        # Ground material under the aircraft, mapped onto the SimConnect
        # enum the rest of the app expects (grass=1, water=2, ...).  The
        # texture enum is authoritative; a gear on-grass contact is a
        # fallback where it did not answer a usable material.
        surface_type = -1
        if "surface_texture" in values:
            try:
                raw_type = int(round(float(values["surface_texture"])))
            except (TypeError, ValueError, OverflowError):
                raw_type = -1
            surface_type = XP_SURFACE_TO_TYPE.get(raw_type, -1)
        if surface_type < 0 and "on_grass0" in values and bool(
                values["on_grass0"]):
            surface_type = 1
        if surface_type >= 0:
            state.surface_type = surface_type
        state.hail_ratio = values.get("hail", 0.0)
        state.cloud_type_max = max((values.get(f"cloud_type{i}", 0.0)
                                    for i in range(3)), default=0.0)
        state.turbulence_factor = max((values.get(f"turbulence{i}", 0.0)
                                       for i in range(13)), default=0.0)
        # The bank selector's active step. The mode dataref is an enum:
        # 0 is automatic and 1-6 pick bank_angles_values[0..5] -- the same
        # indexing AP_MAX_BANK writes use (xpcontrols.py sends index+1).
        bank_mode = int(values.get("bank_mode", -1))
        state.ap_max_bank_deg = (
            values[f"bank_angle{bank_mode - 1}"]
            if 1 <= bank_mode <= 6 and f"bank_angle{bank_mode - 1}" in values
            else 0.0)
        state.spoilers_armed = values.get("speedbrake", 0) < 0
        # X-Plane reports fuel mass, not volume. Density follows the fuel:
        # Jet-A on the turbine types, 100LL everywhere else.
        # as ManualSource where the model does not declare a fuel density.
        lb_per_gal = 6.7 if state.engine_type in (1, 3, 5) else 6.0
        state.fuel_total_gal = state.fuel_total_lb / lb_per_gal
        state.fuel_capacity_gal = values.get("fuel_capacity_kg", 0) * LB / lb_per_gal
        state.est_fuel_flow_pph = sum(values.get(f"flow{i}", 0) for i in range(16)) * LB * 3600
        if "fuel_left_kg" in values:
            state.fuel_left_gal = values["fuel_left_kg"] * LB / lb_per_gal
        if "fuel_right_kg" in values:
            state.fuel_right_gal = values["fuel_right_kg"] * LB / lb_per_gal
        # The SimConnect COM STATUS's two honest answers onto the power
        # switch X-Plane publishes: on means working, off means no
        # electricity. Not fitted and failed it cannot say.
        if "com1_powered" in values:
            state.com1_status = 0 if values["com1_powered"] else 2
        # The published Mmo is also the barber pole's Mach where a red
        # line of its own is not separately published.
        if "mach_max_operate" in values and "barber_pole_mach" not in values:
            state.barber_pole_mach = state.mach_max_operate
        trq, trq_red = values.get("trq_nm"), values.get("trq_red_hi_ftpds", 0.0)
        if trq_red < 50.0:
            # A 1 ft-lb red line is a field the model did not fill in, not
            # a limit any engine has -- reading it as real made a King
            # Air's healthy torque report seventeen hundred times its
            # ceiling and flapped the collective limiter every tick.
            trq_red = 0.0
        reference_nm = trq_red * 1.35582 if trq_red > 0.0 else 0.0
        if state.category == "Helicopter"                 and values.get("acf_max_trq_nm", 0.0) >= 100.0:
            reference_nm = values["acf_max_trq_nm"]
        if trq is not None and reference_nm > 0.0:
            # N-m against the book's ft-lbs red line, the per cent of
            # rated the collective limit reads. A helicopter's little
            # piston-style red_hi_TRQ paint is not its transmission
            # limit: Plane Maker's maximum engine torque is the meaningful
            # reference there (the stock S76 reads 110 ft-lb against a
            # 20,557 N-m engine ceiling).
            state.eng_torque_pct = trq / reference_nm * 100.0
        if trq is not None:
            state.eng_torque_nm = trq
        # The model's own red lines, where it publishes them as numbers:
        # Plane Maker's limit fields all default to paint (red_hi_TRQ
        # reading 1.0 is a King Air's way of saying the author never set
        # it), so every figure gets a plausibility gate before it can
        # rule the lever cap.
        tq_lim = tq_toff = 0.0
        if values.get("acf_max_trq_nm", 0.0) >= 100.0:
            tq_toff = values["acf_max_trq_nm"]
        if values.get("trq_red_hi_ftpds", 0.0) >= 50.0:
            tq_toff = tq_toff or values["trq_red_hi_ftpds"] * 1.35582
        if values.get("trq_grn_hi_ftpds", 0.0) >= 50.0:
            tq_lim = values["trq_grn_hi_ftpds"] * 1.35582
        if not tq_toff:
            tq_toff = tq_lim
        if not tq_lim:
            tq_lim = tq_toff
        state.eng_tq_limit_nm, state.eng_tq_takeoff_nm = tq_lim, tq_toff
        itt_red, itt_grn = (values.get("itt_red_hi_c", 0.0),
                            values.get("itt_grn_hi_c", 0.0))
        if 300.0 <= itt_red <= 1400.0:
            state.eng_itt_takeoff_c = itt_red
            state.eng_itt_limit_c = (itt_grn
                                     if 300.0 <= itt_grn <= itt_red
                                     else itt_red)
        elif 300.0 <= itt_grn <= 1400.0:
            state.eng_itt_takeoff_c = state.eng_itt_limit_c = itt_grn
        # Engines two through sixteen, where the airframe has them: the
        # same gauges and levers engine one's scalars report, under the
        # engN_ names. acf_num_engines is the roster -- the dataref
        # arrays answer zeros past it, and a zero is not an engine --
        # so an absent count stands the whole row down rather than
        # inventing more engines' readings.
        for i in range(1, 16):
            if state.engine_count <= i:
                break
            eng = f"eng{i + 1}"
            if i >= 2 and f"oilpress{i}" in values:
                setattr(state, f"{eng}_oil_pressure_psi",
                        values[f"oilpress{i}"])
            if f"thr{i}" in values:
                setattr(state, f"{eng}_throttle_pct",
                        values[f"thr{i}"] * 100.0)
            if f"mix{i}" in values:
                setattr(state, f"{eng}_mixture_pct",
                        values[f"mix{i}"] * 100.0)
                # On a turboprop the mixture channel is the condition
                # lever, the same wiring engine one's condition_pct
                # derives.
                if state.engine_type == 5:
                    setattr(state, f"{eng}_condition_pct",
                            values[f"mix{i}"] * 100.0)
            if f"prop{i}" in values and state.engine_type in (0, 5):
                setattr(state, f"{eng}_prop_pct",
                        _prop_lever_pct(values, i, values[f"prop{i}"] * 100.0))
            if f"trq_nm{i}" in values:
                setattr(state, f"{eng}_torque_nm", values[f"trq_nm{i}"])
                if reference_nm > 0.0:
                    setattr(state, f"{eng}_torque_pct",
                            values[f"trq_nm{i}"]
                            / reference_nm * 100.0)
            if f"itt{i}" in values:
                setattr(state, f"{eng}_itt_c", values[f"itt{i}"])
            if f"n1_{i}" in values:
                setattr(state, f"{eng}_n1_pct", values[f"n1_{i}"])
            if f"n2_{i}" in values:
                setattr(state, f"{eng}_n2_pct", values[f"n2_{i}"])
            if f"rpm{i}" in values:
                setattr(state, f"{eng}_rpm", values[f"rpm{i}"])
        # The world-axes wind onto the body axes the weather watch
        # reads: along the nose and across the wing, knots.
        if "wind_x_ms" in values or "wind_z_ms" in values:
            psi = math.radians(float(state.heading_true or 0.0))
            wx, wz = values.get("wind_x_ms", 0.0), values.get("wind_z_ms", 0.0)
            state.aircraft_wind_x_kt = (wx * math.cos(psi)
                                        + wz * math.sin(psi)) * KT
            state.aircraft_wind_z_kt = (-wx * math.sin(psi)
                                        + wz * math.cos(psi)) * KT
        if "wind_y_ms" in values:
            vertical = values["wind_y_ms"] * KT
            state.ambient_wind_y_kt = vertical
            state.aircraft_wind_y_kt = vertical
        # The FAA heavy line on the model's own maximum weight.
        if state.max_gross_weight_lb > 0:
            state.atc_heavy = state.max_gross_weight_lb >= 255000.0
        # Inside a broken-or-thicker layer's base and tops is what "in
        # cloud" means; scattered wisps below that coverage are not.
        altitude_m = float(state.altitude_ft or 0.0) / FT
        state.ambient_in_cloud = any(
            values.get(f"cloud_cov{i}", 0.0) >= 0.5
            and values.get(f"cloud_base_m{i}", -1.0)
            <= altitude_m <= values.get(f"cloud_top_m{i}", -1.0)
            for i in range(3))
        # The cooling watch's instruments (atc.powerplant.cooling_for):
        # the hottest cylinder-head and oil temperatures the engines
        # report -- degc_or_f datarefs, converted by their acf flags --
        # the model's own CHT red line, and where the cowl-flap levers
        # sit. Missing engines contribute nothing to the max, so a
        # single reads engine one's gauges and a twin the hotter of two.
        count = max(1, min(16, int(state.engine_count or 0)))
        if not bool(values.get("cht_is_c", 1)):
            def _to_c(t):
                return (t - 32.0) * 5.0 / 9.0
        else:
            def _to_c(t):
                return t
        if "cht0" in values:
            state.eng_cht_c = max(_to_c(values.get(f"cht{i}", 0.0))
                                  for i in range(count))
        red = values.get("cht_red_hi", 0.0)
        if red > 0.0:
            state.eng_cht_limit_c = _to_c(red)
        if not bool(values.get("oil_is_c", 1)):
            def _to_c(t):
                return (t - 32.0) * 5.0 / 9.0
        else:
            def _to_c(t):
                return t
        if "oil0" in values:
            state.eng_oil_temp_c = max(_to_c(values.get(f"oil{i}", 0.0))
                                     for i in range(count))
        if "cowl0" in values:
            state.eng_cowl_pct = max(values.get(f"cowl{i}", 0.0)
                                     for i in range(count)) * 100.0
        known = {key for key in set(DATAREFS).intersection(values)
                 if _slot(key) <= state.engine_count}
        # The structural fields are not simulator data at all -- a read
        # always has them, whatever answered -- and the strings arrive
        # byte by byte rather than under their own names, so neither
        # kind can be matched against the subscription table above.
        # Listing ``title`` or ``type_code`` as unavailable while the
        # aircraft's own name is sitting in them is how a panel (or
        # ``read_now``) comes to believe the sim never said what it did.
        known.update(("connected", "source", "timestamp", "stalled",
                      "unavailable", "callsign"))
        for key in STRINGS:
            if f"{key}:0" in values:
                known.add(key)
        if "xp_engine_type" in values:
            known.add("engine_type")
        if "helicopter" in values:
            known.add("category")
        if "acf_path" in known:
            # The design figures are parsed out of the .acf the path
            # names; they are as answered as the path itself is.
            known.update(("service_ceiling_ft", "oxygen_capacity_liters",
                          "pressurization_capable", "castoring_wheel"))
        if "fuel_capacity_kg" in values:
            known.add("fuel_capacity_gal")
        if "fuel_total_lb" in known or "fuel_total_kg" in values:
            known.add("fuel_total_gal")
        if "is_seaplane" in values or "title" in known:
            # is_seaplane is the sim's answer; the floats fallback reads
            # the aircraft's own name, as answered as the title is.
            known.add("on_floats")
        if "steer_deg" in values:
            known.add("castoring_wheel")
        if any(f"propdir{i}" in values for i in range(16)):
            known.add("prop_rotation_dirs")
        # The derived names the dependencies answered for -- minus the
        # slots past the engine roster, whose zero answers are not an
        # engine's state (a twin's third pump is "unavailable", not off).
        known.update(key for key, dependencies in DERIVED.items()
                     if all(dependency in values for dependency in dependencies)
                     and _slot(key) <= state.engine_count)
        for derived, source_key in (("eng_cht_c", "cht0"),
                                    ("eng_oil_temp_c", "oil0"),
                                    ("eng_cowl_pct", "cowl0"),
                                    ("eng_cht_limit_c", "cht_red_hi"),
                                    ("fuel_left_gal", "fuel_left_kg"),
                                    ("fuel_right_gal", "fuel_right_kg"),
                                    ("com1_status", "com1_powered"),
                                    ("barber_pole_mach", "mach_max_operate"),
                                    ("aircraft_wind_x_kt", "wind_x_ms"),
                                    ("aircraft_wind_y_kt", "wind_y_ms"),
                                    ("aircraft_wind_z_kt", "wind_z_ms"),
                                    ("atc_heavy", "max_gross_weight_lb"),
                                    ("ambient_in_cloud", "cloud_cov0")):
            if source_key in values:
                known.add(derived)
        if trq is not None and reference_nm > 0.0:
            known.add("eng_torque_pct")
        if trq is not None:
            known.add("eng_torque_nm")
        if state.eng_tq_limit_nm:
            known.add("eng_tq_limit_nm")
            known.add("eng_tq_takeoff_nm")
        if state.eng_itt_limit_c:
            known.add("eng_itt_limit_c")
            known.add("eng_itt_takeoff_c")
        if state.engine_type == 5 and "mixture_pct" in values:
            known.add("condition_pct")
        if state.category != "Helicopter" and state.engine_type in (0, 5) and "collective_position" in values:
            known.add("prop_pct")
        for i in range(1, 16):
            if state.engine_count <= i:
                break
            eng = f"eng{i + 1}"
            if i >= 2 and f"oilpress{i}" in values:
                known.add(f"{eng}_oil_pressure_psi")
            for suffix, src in (("throttle_pct", f"thr{i}"),
                                ("mixture_pct", f"mix{i}"),
                                ("torque_nm", f"trq_nm{i}"),
                                ("itt_c", f"itt{i}"),
                                ("n1_pct", f"n1_{i}"),
                                ("n2_pct", f"n2_{i}"),
                                ("rpm", f"rpm{i}")):
                if src in values:
                    known.add(f"{eng}_{suffix}")
            if f"prop{i}" in values and state.engine_type in (0, 5):
                known.add(f"{eng}_prop_pct")
            if f"mix{i}" in values and state.engine_type == 5:
                known.add(f"{eng}_condition_pct")
            if f"trq_nm{i}" in values and reference_nm > 0.0:
                known.add(f"{eng}_torque_pct")
        if "wing_boot" in values or "wing_heat" in values:
            known.add("wing_deice_on")
        if state.category == "Helicopter":
            rotor_index = (self.main_rotor_indices() or [0])[0]
            has_prop_rpm = (
                f"prop_rpm{rotor_index}" in values
                and f"acf_des_rpm{rotor_index}" in values
                and (values.get(f"acf_des_rpm{rotor_index}") or 0.0) > 1.0)
            if has_prop_rpm:
                known.add("rotor_rpm_pct")
            if state.rotor_brake_available is not None:
                known.add("rotor_brake_available")
            for attr, src in (("rotor_governor_on", "gov_0"),
                              ("rotor_gov_target_pct", "gov_0"),
                              ("tail_rotor_pedal_position", "pedal_yaw"),
                              ("control_yaw_ratio", "pedal_yaw")):
                if src in values:
                    known.add(attr)
        if "rain_rate" in values or "rain" in values:
            known.update(("ambient_precip_state", "ambient_precip_rate_mmh",
                          "snow"))
        if ("surface_texture" in values or state.surface_type >= 0) \
                and state.surface_type >= 0:
            known.add("surface_type")
        if state.is_vtol or self._acf_design.get("is_vtol"):
            known.add("is_vtol")
        if state.ap_max_bank_deg:
            known.add("ap_max_bank_deg")
        known.add("relocated")
        state.unavailable = tuple(f.name for f in fields(state) if f.name not in known)
        # A menu move or a slew is a position the aeroplane could not have
        # flown to -- further than its groundspeed could carry it since
        # the last read. Marked for a couple of seconds so the change-
        # watchers hold rather than fire on the delta.
        now = time.monotonic()
        if self.connected and state.has_position:
            if self._last_geo is not None:
                lat0, lon0, t0 = self._last_geo
                dt = max(0.05, now - t0)
                dlat = (state.latitude - lat0) * 60.0
                delta_lon = (state.longitude - lon0 + 180.0) % 360.0 - 180.0
                dlon = (delta_lon
                        * math.cos(math.radians((state.latitude + lat0) / 2))
                        * 60.0)
                reach_nm = (state.ground_speed_kt or 0.0) / 3600.0 * dt * 2.5 + 0.25
                if math.hypot(dlat, dlon) > reach_nm:
                    self._relocated_until = now + 2.0
            self._last_geo = (state.latitude, state.longitude, now)
        state.relocated = now < self._relocated_until
        self._controls.tick_starters()
        self._controls.tick_prop_levers()
        return state

    def read_now(self, attribute):
        if not self.connected:
            return None
        normalized = str(attribute).upper().replace("_", " ")
        attribute = next((attr for name, attr, _kind, _tier in SimConnectSource.REQUESTS
                          if name.replace("_", " ") == normalized), attribute)
        state = self.read()
        return None if attribute in state.unavailable else getattr(state, attribute, None)

    def set_plugin_bridge(self, bridge) -> None:
        """Attach optional MeridianATC-XP v0.3.0+ bridge for fast v2 paths."""
        self._plugin_bridge = bridge

    def _dref(self, path, value):
        try:
            if not self.connected or not math.isfinite(float(value)):
                return False
            bridge = getattr(self, "_plugin_bridge", None)
            if (bridge is not None and getattr(bridge, "supports_v2", False)
                    and bridge.send_dref(path, float(value))):
                return True
            self._packet(b"DREF\0" + struct.pack("<f500s", float(value), path.encode("ascii")))
            return True
        except (OSError, ValueError, TypeError, OverflowError):
            return False

    def dref(self, path, value):
        # Public write for channels outside the FO's named set, e.g. the
        # multiplayer control arrays driving AI slots.
        return self._dref(path, value)

    def value(self, key):
        with self._lock:
            return self._values.get(key)

    def subscribe(self, key, path, frequency=None):
        # Late subscriptions (native-traffic plane feedback): appended at
        # connect-time order otherwise, subscribed at once when live. The
        # index stays bound to the subscription list position, so removals
        # are not possible -- callers keep their keys.
        with self._lock:
            if any(existing == key for existing, _ in self._subscriptions):
                return
            index = len(self._subscriptions)
            self._subscriptions.append((key, path))
        if self.connected:
            self._subscribe(index, path, frequency or self.frequency)

    def _web_command(self, command, duration: float = 0.0) -> bool:
        """Activate one command through X-Plane 12's Web API.

        UDP CMND is fire-and-forget; the Web API activation is acknowledged
        and can hold a custom pushbutton for ``duration`` seconds. It is too
        slow to be the control loop's every-tick transport, so ordinary
        commands still use it only when the UDP datagram itself cannot be
        sent.
        """
        if not self.web_port:
            return False
        now = time.monotonic()
        if now < self._web_commands_down_until:
            return False
        timeout = min(0.45, max(0.1, float(self.timeout_s)))
        try:
            if not self._web_api:
                # A 12.1.1-12.3 install has no v3 command resource; ask
                # the server which version it actually serves.
                from .xpweb import negotiate_web_api
                base = f"http://{self.host}:{self.web_port}"
                version = negotiate_web_api(self._http, base, timeout)
                if version is None:
                    self._web_commands_down_until = now + 5.0
                    return False
                self._web_api = f"{base}/api/{version}"
            api = self._web_api
            for _attempt in range(2):
                ident = self._command_ids.get(command)
                if ident is None:
                    answer = self._http.get(
                        f"{api}/commands",
                        params=[("filter[name]", command), ("limit", 1),
                                ("fields", "id,name")],
                        timeout=timeout)
                    rows = answer.json().get("data", []) \
                        if answer.status_code == 200 else []
                    row = next((row for row in rows
                                if row.get("name") == command), None)
                    if row is None:
                        return False
                    ident = int(row["id"])
                    self._command_ids[command] = ident
                answer = self._http.post(
                    f"{api}/command/{ident}/activate",
                    json={"duration": max(0.0, float(duration))},
                    timeout=timeout)
                if 200 <= answer.status_code < 300:
                    return True
                if answer.status_code in (400, 404):
                    # IDs are session-local: a simulator restart makes the
                    # cached one meaningless. Drop it and ask once more.
                    self._command_ids.pop(command, None)
                    continue
                return False
        except (OSError, ValueError, TypeError, requests.RequestException):
            pass
        self._web_commands_down_until = now + 5.0
        return False

    def _command(self, command, duration: float = 0.0):
        if not self.connected:
            return False
        if duration > 0.0:
            # UDP CMND is only a one-shot press. A custom cockpit button
            # whose handler checks the held phase needs the Web API's
            # timed activation instead.
            return self._web_command(command, duration)
        bridge = getattr(self, "_plugin_bridge", None)
        if (bridge is not None and getattr(bridge, "supports_v2", False)
                and bridge.send_command(command)):
            return True
        try:
            self._packet(b"CMND\0" + command.encode("ascii") + b"\0")
            return True
        except OSError:
            # UDP is the low-latency transport the control loop is timed
            # around. The acknowledged Web API costs several milliseconds
            # a press, so it is the fallback for a failed datagram rather
            # than the every-tick path.
            return self._web_command(command)

    # How long a write is given to show in the subscribed readback before
    # it is called a refusal -- the same pattern SimConnect's set_com uses.
    CONFIRM_S = 0.8
    CONFIRM_STEP_S = 0.05

    def _await(self, key, predicate):
        """Wait for the subscribed ``key`` to satisfy ``predicate``.

        DREF and CMND writes are fire-and-forget datagrams: this is the
        read-back half SimConnect's set_com already does. True when the
        key confirmed; False when it read back something else. A key the
        subscription never answers returns None -- the write went out and
        cannot be verified, which is an honest "sent", not a failure.
        """
        deadline = time.monotonic() + self.CONFIRM_S
        seen = False
        while time.monotonic() < deadline:
            with self._lock:
                found = self._values.get(key)
            if found is not None:
                seen = True
                if predicate(found):
                    return True
            time.sleep(self.CONFIRM_STEP_S)
        return False if seen else None

    def set_com(self, mhz, radio=1, standby=False):
        try:
            value = float(mhz)
            if radio not in (1, 2) or not 118 <= value <= 136.999:
                return False
            path = f"com{radio}_" + ("standby_" if standby else "") + "frequency_hz_833"
            if not self._dref(RADIOS + path, round(value * 1000)):
                return False
            # kHz channels: the subscribed key is the same dataref just
            # written, so the readback is the honest answer.
            key = f"com{radio}_{'standby' if standby else 'active'}"
            confirmed = self._await(key, lambda khz: abs(khz - value * 1000) <= 2.0)
            return confirmed is not False
        except (ValueError, TypeError):
            return False

    def swap_com(self, radio=1):
        return radio in (1, 2) and self._command(f"sim/radios/com{radio}_standy_flip")

    def set_nav(self, mhz, radio=1):
        try:
            value = float(mhz)
            if radio not in (1, 2) or not 108 <= value <= 117.95:
                return False
            if not self._dref(RADIOS + f"nav{radio}_frequency_hz", round(value * 100)):
                return False
            confirmed = self._await(f"nav{radio}_freq",
                                    lambda khz: abs(khz - value * 100) < 2.0)
            return confirmed is not False
        except (ValueError, TypeError):
            return False

    def set_adf(self, khz, radio=1):
        """Tune an NDB on the ADF -- the receiver NAV cannot reach."""
        try:
            radio = int(radio)
            value = float(khz)
            if radio not in (1, 2) or not 190.0 <= value <= 1750.0:
                return False
            # DataRefs.txt labels this integer dataref "10kHz", but the
            # running sim writes and reads whole kHz: 36 clamps to the
            # 190 kHz minimum while 356 tunes 356 kHz.
            return self._dref(
                RADIOS + f"adf{radio}_frequency_hz", round(value))
        except (ValueError, TypeError):
            return False

    def set_squawk(self, code):
        code = str(code)
        if not (len(code) == 4 and all(c in "01234567" for c in code)):
            return False
        if not self._dref(RADIOS + "transponder_code", int(code)):
            return False
        confirmed = self._await("squawk", lambda seen: int(seen) == int(code))
        return confirmed is not False

    PUSH_ASK_S = 150.0

    def pushback(self, direction="straight", heading=None):
        """Start the tug in the direction the crew briefed.

        Guards against double-dispatching a tug that is already attached or
        was requested inside PUSH_ASK_S (matching SimConnectSource.pushback).
        """
        now = time.monotonic()
        lock = getattr(self, "_lock", None)
        with lock if lock is not None else contextlib.nullcontext():
            attached = bool((getattr(self, "_values", None) or {}).get("pushback_attached", 0.0))
        if attached or now - getattr(self, "_pushback_asked_at", -1e9) < self.PUSH_ASK_S:
            # The push is already owed: the same cross-sim answer as MSFS,
            # without double-dispatching a second tug command.
            return True
        bridge = getattr(self, "_plugin_bridge", None)
        if bridge is not None and getattr(bridge, "supports_v2", False):
            ok = (
                bridge.send_ground_op("pushback_start", direction=direction,
                                      heading=heading, confirm=True)
                if direction and direction != "straight"
                else bridge.send_ground_op("pushback_start", heading=heading,
                                           confirm=True)
            )
            if ok:
                self._pushback_asked_at = now
                return True
        command = {
            "nose_left": "sim/ground_ops/pushback_left",
            "nose_right": "sim/ground_ops/pushback_right",
        }.get(direction, "sim/ground_ops/pushback_straight")
        ok = self._command(command)
        if ok:
            self._pushback_asked_at = now
        return ok

    def remove_chocks(self):
        """Take the wheel chocks off. A no-op command where none are on."""
        return self._command("sim/flight_controls/remove_chocks")

    def install_chocks(self):
        """Put the wheel chocks on at the stand."""
        return self._command("sim/flight_controls/install_chocks")

    def gpu(self, on: bool):
        """The ground power unit, connected or taken away."""
        return self._command(
            "sim/electrical/GPU_on" if on else "sim/electrical/GPU_off")

    def pushback_stop(self):
        """Release the X-Plane pushback tug via plugin bridge or command."""
        self._pushback_asked_at = -1e9
        bridge = getattr(self, "_plugin_bridge", None)
        if (bridge is not None and getattr(bridge, "supports_v2", False)
                and bridge.send_ground_op("pushback_stop", confirm=True)):
            return True
        return self._command("sim/ground_ops/pushback_stop")

    def set_variable(self, name, value, unit=None):
        try:
            name = str(name).upper().replace("_", " ")
            value = float(value)
            if not math.isfinite(value):
                return False
            if name == "ROTOR CYCLIC FRICTION RATIO":
                return self._dref("laminar/r22/cyclic_friction_ratio", value)
            # The add-on watches its own dataref for this switch, not
            # the stock actuator the WRITABLE table names.
            if (path := XP_WRITE_ALIASES.get(self._model,
                                             {}).get(name)) is not None:
                return self._dref(
                    path, xp_write_position(self._model, name, value))
            if self._controls.set_variable(name, value, unit):
                return True
            if name == "LIGHT LANDING":
                # cockpit2's scalar switch drives only the first light.
                # X-Plane models up to sixteen independent landing-light
                # systems in the brightness array; write every slot so a
                # twin with separate left/right switches really has both
                # on or both off. Nonexistent slots are harmlessly refused
                # by the sim, while the scalar keeps older aircraft honest.
                ok = self._dref(DATAREFS["landing_light"][0], value)
                for index in range(16):
                    ok = self._dref(
                        "sim/cockpit2/switches/landing_lights_switch"
                        f"[{index}]", value) or ok
                return ok
            if name == "FUEL TRANSFER PUMP LEFT":
                return self._dref("sim/cockpit2/fuel/transfer_pump_left",
                                  int(value))
            if name == "FUEL TRANSFER PUMP RIGHT":
                return self._dref("sim/cockpit2/fuel/transfer_pump_right",
                                  int(value))
            if name == "FUEL TANK SELECTOR:1":
                # SimConnect's selector enum to X-Plane's: positions the
                # model does not have (aux, tips, externals, crossfeeds)
                # are asked for as all -- fuel flowing beats none.
                translated = {0: 0, 1: 4, 2: 1, 3: 3, 4: 1, 5: 3, 6: 2,
                              7: 2, 8: 5, 9: 4, 10: 4, 11: 3, 12: 1,
                              13: 4, 14: 4, 15: 4, 16: 4, 17: 4, 18: 0,
                              19: 1, 20: 3}.get(int(value), 4)
                return self._dref(DATAREFS["fuel_selector"][0], translated)
            mapping = WRITABLE.get(name)
            if mapping is None:
                return False
            attribute, scale = mapping
            # DATAREFS entries are (path, factor) pairs, EXTRA entries
            # the path alone -- the two shapes, not one.
            if attribute in DATAREFS:
                path = DATAREFS[attribute][0]
            else:
                path = EXTRA.get(attribute)
            if not path:
                return False
            return self._dref(path, float(value) * scale)
        except (TypeError, ValueError, OverflowError):
            return False

    def _send(self, name, value):
        return self._controls.send(name, value)

    def release_overrides(self) -> None:
        """Release all latched joystick/lever overrides back to the user's hardware."""
        self._controls.clear()

    def center_controls(self, release_brakes: bool = False) -> bool:
        """Centre flight controls, preserving wheel brakes by default."""
        return self._controls.center_controls(release_brakes=release_brakes)

    def loaded_flight_plan(self):
        # There is no plan file on this link; the engine's _poll_sim_plan
        # drives request_flight_plan/flight_plan_reply instead, which the
        # plugin's FMS readback answers.
        return None

    def request_flight_plan(self):
        """Whether the FMS entries can be asked for right now."""
        try:
            ready = bool(self.fms_reader and self.fms_reader())
            if ready:
                with self._lock:
                    ground = bool(self._values.get("on_ground", 0))
                prober = getattr(self, "fms_cruise_prober", None)
                if ground and prober:
                    prober()
            return ready
        except Exception:
            return False

    def flight_plan_reply(self):
        """The plan in the FMS, as the plugin last read it -- a list of
        entry dicts, not a path; the engine turns it into a route."""
        try:
            entries = self.fms_reader() if self.fms_reader else None
        except Exception:
            return None
        return list(entries) if entries else None

    def load_fms_plan(self, route) -> bool:
        """The route into the simulator's own FMS, over the UDP channel.

        X-Plane 12.06 and later take an ``FPLN`` datagram carrying a
        v1100-format flight plan -- the exact text
        ``XPLMLoadFMSFlightPlan`` would take, procedures and all -- so
        the box ends up flying what the engine thinks was filed. Older
        builds silently drop the packet, which is a polite no. The
        plugin's next status read carries the new entries back, which
        is the verification this write cannot otherwise have.
        """
        try:
            from ..atc.route import to_fms

            cycle = ""
            reader = getattr(self, "fms_cycle_reader", None)
            if reader:
                try:
                    cycle = reader() or ""
                except Exception:
                    cycle = ""
            text = to_fms(route, cycle=cycle)
        except Exception:
            log.debug("the .fms text could not be built", exc_info=True)
            return False
        if not text or not self.connected:
            return False
        bridge = getattr(self, "_plugin_bridge", None)
        if (bridge is not None and getattr(bridge, "supports_v2", False)
                and bridge.send_fms_load(text, device=0)):
            return True
        payload = text.encode("utf-8", "replace")
        # The reference client pads the plan to 1400 bytes; a longer one
        # is sent whole and its own datagram length ends it.
        try:
            self._packet(b"FPLN\0" + payload.ljust(
                max(1400, len(payload)), b"\x00"))
            return True
        except OSError:
            return False

    def fuel_tanks(self):
        if not self.connected:
            return []
        with self._lock:
            values = self._values.copy()
        capacity = values.get("fuel_capacity_kg", 0)
        lb_per_gal = 6.7 if _engine_type(values.get("xp_engine_type", -1)) in (1, 3, 5)             else 6.0
        return [(f"sim/flightmodel/weight/m_fuel[{i}]",
                 capacity * values[f"tank_ratio{i}"] * LB / lb_per_gal,
                 values.get(f"tank{i}", 0) * LB / lb_per_gal)
                for i in range(9) if values.get(f"tank_ratio{i}", 0) > 0]

    def set_fuel(self, gallons):
        """Fill every tank to the same fraction of its capacity.

        A tank that refuses the write does not void the others: fuel is
        set when at least one took it, which is what the caller's
        "did the fuel go in" is asking. A model that does not publish its
        total capacity is filled by even share of the tanks it does show.
        """
        try:
            gallons = float(gallons)
            if not math.isfinite(gallons) or gallons < 0:
                return False
            with self._lock:
                values = self._values.copy()
            tanks = self.fuel_tanks()
            capacity = sum(cap for _, cap, _ in tanks)
            if capacity > 0:
                fraction = min(1, gallons / capacity)
                wanted = [(path, cap * fraction) for path, cap, _ in tanks]
            else:
                present = [f"sim/flightmodel/weight/m_fuel[{i}]"
                           for i in range(9)
                           if values.get(f"tank{i}", 0) > 0
                           or values.get(f"tank_ratio{i}", 0) > 0]
                if not present:
                    return False
                wanted = [(path, gallons / len(present)) for path in present]
            lb_per_gal = 6.7 if _engine_type(values.get("xp_engine_type", -1)) in (1, 3, 5)                 else 6.0
            writes = [self._dref(path, gal * lb_per_gal / LB)
                      for path, gal in wanted]
            return any(writes)
        except (ValueError, TypeError):
            return False

    def close(self):
        self._stop.set()
        if (self._thread is not None
                and self._thread is not threading.current_thread()):
            # The receiver joins before the teardown burst, not after it:
            # a receiver still inside a resend pass re-asked subscriptions
            # the close had already withdrawn, and the late packet landing
            # behind the unsubscribe left the simulator streaming what the
            # link meant to switch off.
            self._thread.join(timeout=.5)
        if self._socket is not None:
            # The overrides first, while there is still a socket to say
            # it on, and whether or not the link is still answering:
            # released after the socket was shut, the write went nowhere
            # and X-Plane was left ignoring the pilot's own stick, pedals
            # and brakes for the rest of the session.
            for flag in OVERRIDES:
                with contextlib.suppress(OSError, ValueError):
                    self._packet(b"DREF\0" + struct.pack(
                        "<f500s", 0.0, (OVR + flag).encode("ascii")))
            # The teardown is paced for the same reason the connect burst
            # is: fourteen hundred UDP datagrams at once overrun the
            # simulator's receive queue, and a dropped unsubscribe leaves
            # X-Plane streaming a dead client for the rest of its session.
            for start in range(0, len(self._subscriptions), self.SUBSCRIBE_CHUNK):
                for index, (_key, path) in enumerate(
                        self._subscriptions[start:start + self.SUBSCRIBE_CHUNK], start):
                    with contextlib.suppress(OSError):
                        self._subscribe(index, path, 0)
                if start + self.SUBSCRIBE_CHUNK < len(self._subscriptions):
                    time.sleep(self.SUBSCRIBE_GAP_S)
            with contextlib.suppress(OSError):
                self._request_radar(0)
            self._socket.close()
            self._socket = None
        self._peer = None
        self._sender = None
        self._answered.clear()
        self._web_api = ""
        self._controls.clear()
        http = getattr(self, "_http", None)
        if http is not None:
            with contextlib.suppress(Exception):
                http.close()


# The real class object for sibling transports. Tests monkeypatch the public
# XPlaneSource name when they are exercising source selection; subclassing
# through that mutable name would make the Web API transport inherit a Mock.
XPLANE_SOURCE_IMPL = XPlaneSource
