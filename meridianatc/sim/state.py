"""The aircraft state the controller reasons about."""

from __future__ import annotations

import math
import re
import time
from dataclasses import dataclass, field, make_dataclass

# The slots every engine past the first carries: engine one's figures
# live under the scalar names (engines_running, throttle_pct,
# fuel_pump_on and the rest), a legacy subset of engines two through four is
# declared in the class body below, and five through sixteen ride on a generated
# base -- the same names and the same None-means-unpublished contract,
# written once rather than twelve times over. Both sims number their
# engine variables to sixteen now: the MSFS SDK's 0.24.5 notes raised
# the index maximum from four, and X-Plane 12's engine dataref arrays
# are [16].
_PER_ENGINE_SLOTS: tuple[tuple[str, object], ...] = (
    ("combustion", bool),
    ("itt_c", float),
    ("n1_pct", float),
    ("n2_pct", float),
    ("rpm", float),
    ("torque_nm", float),
    ("torque_pct", float),
    ("throttle_pct", float),
    ("mixture_pct", float),
    ("prop_pct", float),
    ("condition_pct", float),
    ("fuel_pump_on", bool),
    ("fuel_selector", int),
    ("generator_on", bool),
    ("alternator_on", bool),
    ("bleed_air_on", bool),
    ("magneto_pos", int),
    ("ignition_on", bool),
    ("oil_pressure_psi", float),
)

# The four the hand-written block gave engine two alone. They are in
# the generated table for engines three and four as well, so every
# engine past the first carries the identical set.
_ENG2_ONLY_SLOTS = frozenset(
    ("alternator_on", "ignition_on", "magneto_pos", "oil_pressure_psi"))

_ExtraEngines = make_dataclass(
    "ExtraEngines",
    [(f"eng{n}_{suffix}", kind | None, field(default=None))
     for n in range(3, 17)
     for suffix, kind in _PER_ENGINE_SLOTS
     if n >= 5 or suffix in _ENG2_ONLY_SLOTS]
    # The left/right magneto switches the position enum is the sum of:
    # engines one and two name them below; three on carry the same
    # pair under the magneto{n}_ name.
    + [(f"magneto{n}_{side}", bool | None, field(default=None))
       for n in range(3, 17) for side in ("left", "right")])


@dataclass
class AircraftState(_ExtraEngines):
    """One snapshot of the aircraft, in the units ATC thinks in.

    Angles are degrees, altitudes feet, speeds knots. Whatever the source
    reports internally is converted before it gets here, so nothing downstream
    has to know that SimConnect prefers radians.
    """

    # --- position ---
    latitude: float = 0.0
    longitude: float = 0.0
    altitude_ft: float = 0.0            # true altitude, MSL
    indicated_altitude_ft: float = 0.0  # what the altimeter reads
    altitude_agl_ft: float = 0.0
    radio_altitude_ft: float = 0.0
    heading_true: float = 0.0
    heading_magnetic: float = 0.0
    track_true: float = 0.0

    # --- motion ---
    ground_speed_kt: float = 0.0
    indicated_airspeed_kt: float = 0.0
    true_airspeed_kt: float = 0.0
    vertical_speed_fpm: float = 0.0
    pitch_rate_degs: float = 0.0
    roll_rate_degs: float = 0.0
    yaw_rate_degs: float = 0.0
    on_ground: bool = True
    # The simulator's own terminal crash latch. Spurious post-impact
    # telemetry can still show a level parked aircraft, so downstream
    # landing/ATC logic must treat this as terminal rather than a rollout.
    crashed: bool = False
    # The exact vertical speed measured at the most recent wheel contact,
    # where the backing simulation can publish it. Live vertical speed is
    # often already zero on the first on-ground sample.
    last_touchdown_vertical_speed_fpm: float | None = None

    # --- radios ---
    com1_active: float = 0.0
    com1_standby: float = 0.0
    com2_active: float = 0.0
    com2_standby: float = 0.0
    com1_receive: bool = True
    com1_transmit: bool = True
    com2_receive: bool = False
    transponder_code: str = "1200"
    transponder_mode: int = 0           # 0 off, 1 standby, 3 on, 4 alt, 5 ident

    # --- identity ---
    callsign: str = ""                  # ATC ID, e.g. DAL1234 or N172SP
    airline: str = ""
    flight_number: str = ""
    tail_number: str = ""
    type_code: str = ""                 # ICAO type, e.g. B739
    title: str = ""                     # sim's own aircraft title
    acf_path: str = ""                  # XP's acf_relative_path (add-on id)

    # --- configuration ---
    # Engine one's combustion flag (GENERAL ENG COMBUSTION:1). None is
    # the same contract as the per-engine slots below: the source never
    # answered, which is not evidence of a stopped engine.
    engines_running: bool | None = None
    parking_brake: bool = False
    # X-Plane 12.2 hydraulic-brake metadata. None means the simulator
    # never answered; a trapped-pressure system reports the valve as
    # the parking control, while ordinary toe-brake pressure is not a
    # parking brake at all.
    parking_brake_valve: bool | None = None
    parking_brake_trap: bool | None = None
    gear_down: bool = True
    # IS TAIL DRAGGER (SimConnect) / acf_is_taildragger (X-Plane). None
    # means the source never answered, and callers then fall back to the
    # type code and title (meridianatc.atc.tailwheel.is_tailwheel).
    tail_dragger: bool | None = None
    # Free-castoring nosewheel (Cirrus, Grumman AA, ...): the wheel
    # trails, it does not steer, and the aeroplane turns on its brakes.
    # X-Plane answers via acf_nw_steerdeg1 == 0; SimConnect exposes no
    # flag, so None there and callers fall back to the type table
    # (meridianatc.atc.tailwheel.is_castoring).
    castoring_wheel: bool | None = None
    # The airframe is fitted for water. A landplane's float variant still
    # reports the landplane's code -- a C172 on floats is "C172" -- so
    # the source finds the floats themselves: X-Plane's gear-type table,
    # the aircraft's own title, or water beneath it. The ATC side reads
    # it through aircraft_class.amphibious(type, on_floats).
    on_floats: bool = False
    # SimConnect's SURFACE TYPE under the aircraft (0 concrete, 1 grass,
    # 2 water, ...), mapped from X-Plane's ground/surface_texture_type
    # where that dataref answers; -1 when unpublished.
    surface_type: int = -1
    water_rudder_down: bool | None = None
    flaps_index: int = 0
    flaps_detents: int = 0
    # The two switches the crew talk about. Nothing on the radio needs them --
    # a controller never mentions the seatbelt sign -- but the first officer
    # and the cabin do, and saying "the captain has switched off the seatbelt
    # sign" while it is still on is the loudest way this program can show it
    # is reading a script rather than the aeroplane.
    seatbelt_sign: bool = False
    beacon_light: bool = False
    # What kind of aeroplane the model is, for the first officer's
    # checklists (meridianatc.atc.aircraft_class): ENGINE TYPE (-1 until the
    # simulator has said), NUMBER OF ENGINES and CATEGORY.
    engine_type: int = -1
    engine_count: int = 0
    category: str = ""
    # Propeller rotation by engine, left to right: +1 clockwise and -1
    # anticlockwise from the cockpit. X-Plane publishes it directly;
    # MSFS has it only in the aircraft's static engines.cfg. Empty means
    # the source never established it, not that the aeroplane has no
    # propellers.
    prop_rotation_dirs: tuple[float, ...] = ()
    # What a checklist answer is checked against (meridianatc.atc.checklist).
    # A default here is not evidence: the first officer reads a variable
    # again on its own before objecting, and says nothing if it has no
    # answer.
    landing_light: bool = False
    taxi_light: bool = False
    nav_light: bool = False
    strobe_light: bool = False
    kohlsman_hpa: float = 0.0
    # FUEL TANK SELECTOR:1, the simulator's tank enumeration (0 off, 1 all,
    # 2 left, 3 right, ... 16 both).
    fuel_selector: int = -1
    eng2_fuel_selector: int | None = None
    eng3_fuel_selector: int | None = None
    eng4_fuel_selector: int | None = None
    eng5_fuel_selector: int | None = None
    eng6_fuel_selector: int | None = None
    eng7_fuel_selector: int | None = None
    eng8_fuel_selector: int | None = None
    eng9_fuel_selector: int | None = None
    eng10_fuel_selector: int | None = None
    eng11_fuel_selector: int | None = None
    eng12_fuel_selector: int | None = None
    eng13_fuel_selector: int | None = None
    eng14_fuel_selector: int | None = None
    eng15_fuel_selector: int | None = None
    eng16_fuel_selector: int | None = None
    mixture_pct: float = 0.0
    # The turboprop's third lever, 0 cut-off .. ~50 low idle .. 100 high
    # idle: TURB ENG CONDITION LEVER POSITION where the sim publishes one
    # (an enum of three stops, scaled), and the mixture channel where it
    # does not -- X-Plane wires a turboprop's condition lever to the red
    # lever outright, which a parked C90 shows as props forward, mixture
    # zero. Published only on turboprops; a piston's or a jet's quadrant
    # has no such stop and the field joins state.unavailable.
    condition_pct: float = 0.0
    # The blue lever, 0 feather/low .. 100 full forward: PROPELLER LEVER
    # POSITION on MSFS, and X-Plane's prop_ratio actuator where the type
    # is a fixed-wing prop -- on a helicopter that channel is the
    # collective instead, so the field joins state.unavailable there (a
    # fixed-pitch prop simply reads 100 for the lever it does not have).
    prop_pct: float = 0.0
    # The gauges' own red lines, where the model publishes them as
    # numbers rather than paint: ENGN_TRQ's shaft torque in N-m and the
    # ITT/torque ceilings Plane Maker's limit fields carry when an author
    # filled them in. Zero means the model published nothing and the
    # type's or the class's book figures rule -- a King Air whose
    # red_hi_TRQ reads 1.0 has a painted red line and no published one.
    eng_torque_nm: float = 0.0
    eng_tq_limit_nm: float = 0.0
    eng_tq_takeoff_nm: float = 0.0
    eng_itt_limit_c: float = 0.0
    eng_itt_takeoff_c: float = 0.0
    autopilot: bool = False
    # Whether electric pitch trim is enabled: X-Plane's stock trim power,
    # replaced by a model's own trim-control switch where it publishes one
    # (the C90B's interlock clears the trim failure its autopilot needs).
    # None where the simulator does not publish the system.
    elev_trim_control: bool | None = None
    gps_drives_nav1: bool = False
    pitot_heat: bool = False
    fuel_total_gal: float = 0.0
    spoilers_armed: bool = False
    avionics_master: bool = False
    battery_master: bool = False
    # COM STATUS:1 -- 0 working, 1 not fitted, 2 no electricity, 3 failed --
    # and the main bus in volts; -1 for either until the simulator has said.
    com1_status: int = -1
    main_bus_volts: float = -1.0
    # TRANSPONDER STATE:1: 0 off, 1 standby, 2 test, 3 on, 4 altitude, 5 ground;
    # -1 until the simulator has said.
    transponder_state: int = -1
    # The aeroplane's own speeds, where the model declares them (zero where
    # it does not), for the rotate callout.
    design_takeoff_kt: float = 0.0
    min_rotation_kt: float = 0.0
    # The model's own performance figures, where it declares them (MSFS
    # "Design Performance" variables, all zero where it does not): speeds
    # in knots, rates feet a minute, weights pounds, lengths feet. These
    # are the aeroplane's, not a class's -- the first officer's targets
    # prefer them over any table.
    estimated_cruise_kt: float = 0.0
    typical_descent_fpm: float = 0.0
    design_vs0_kt: float = 0.0
    design_vs1_kt: float = 0.0
    design_vc_kt: float = 0.0
    min_drag_kt: float = 0.0
    barber_pole_kt: float = 0.0
    barber_pole_mach: float = 0.0
    mach_max_operate: float = 0.0
    # Static configuration the package declares but the live variables
    # may not expose: the reference-speed indicated red line and the
    # flap/gear extension ceilings, knots. Zeros mean undeclared.
    max_indicated_kt: float = 0.0
    flap_max_kt: float = 0.0
    gear_max_kt: float = 0.0
    # The airframe's own altitude figures, feet. ``service_ceiling_ft``
    # is the certified/ATC ceiling where the simulator publishes one
    # (X-Plane 12.1+'s acf/_max_atc_alt_ft); ``design_cruise_alt_ft`` is
    # MSFS's DESIGN CRUISE ALT, the flight-model cruise_alt ATC uses for
    # planning. Zero means the model did not declare the figure.
    service_ceiling_ft: float = 0.0
    design_cruise_alt_ft: float = 0.0
    total_weight_lb: float = 0.0
    max_gross_weight_lb: float = 0.0
    atc_heavy: bool = False
    suggested_runway_takeoff_ft: float = 0.0
    suggested_runway_landing_ft: float = 0.0
    # Rotorcraft: engine torque, per cent, and the lateral cyclic trim --
    # the two figures a collective limit and a wings-level hover need.
    # UNVERIFIED on a running 2024.
    eng_torque_pct: float = 0.0
    rotor_lateral_trim_pct: float = 0.0
    # The fixed-wing trims, per cent of their travel: pitch -100 nose
    # down to +100 nose up, aileron and rudder negative left to positive
    # right. What a trim write reads back as, and the figure a checklist
    # "trim ... set for takeoff" is checked against.
    elevator_trim_pct: float = 0.0
    aileron_trim_pct: float = 0.0
    rudder_trim_pct: float = 0.0
    # The engine-instrument reads the autonomous engine watch
    # (atc.powerplant + autonomous/x_the_engines) works against: the
    # gas-producer/fan per cent (TURB ENG N1), the power-turbine per
    # cent where the model splits it out (TURB ENG N2), the turbine
    # temperature Celsius (TURB ENG ITT -- the ITT/MGT/TOT the type's
    # limits are written against), and the piston crankshaft RPM.
    # Zero where the model does not publish them; a missing read is
    # never a limit.
    eng_n1_pct: float = 0.0
    eng_n2_pct: float = 0.0
    eng_itt_c: float = 0.0
    eng_rpm: float = 0.0
    # The piston engine's rated RPM ceiling from its static configuration,
    # where SimConnect does not expose engines.cfg's max_rated_rpm.
    max_rated_rpm: float = 0.0
    # The cooling watch's instruments: the hottest cylinder-head
    # temperature the engines report (Celsius -- the SimConnect gauge
    # reads engine one's; X-Plane's is the max over the running set),
    # the model's own CHT red line where the sim publishes one, the
    # hottest oil temperature, and how far open the cowl-flap levers
    # are, per cent. Zero where the model reports none of them; a
    # missing read is never a limit.
    eng_cht_c: float = 0.0
    eng_cht_limit_c: float = 0.0
    eng_oil_temp_c: float = 0.0
    eng_cowl_pct: float = 0.0
    # What the first officer's callouts watch (meridianatc.atc.callouts): the
    # bank, signed degrees, right positive; NAV1's localizer and glideslope
    # and how far off them the needles are (+/-127 and +/-119, full scale);
    # the speed set on the autopilot, 0 where there is none.
    bank_deg: float = 0.0
    # The airframe's own readings the autonomous envelope protection works
    # off: the normal load factor (G FORCE / gforce_normal -- 1.0 is also
    # what a model that never reports it leaves here, and a parked
    # aeroplane honestly reads one), the pitch attitude the rotation and
    # the go-around aim at, and the autopilot's own maximum bank setting,
    # which the FO reads back after asking the AP to limit it.
    g_force: float = 1.0
    pitch_deg: float = 0.0
    ap_max_bank_deg: float = 0.0
    # The stall watch's (atc/autonomous/x_the_stall): the horn or shaker
    # where the model wires one, the angle of attack, and the angle the
    # model says the warning sounds at -- 0 where it does not publish,
    # which the watch treats as unpublished, not as never stalling.
    stall_warning: bool = False
    aoa_deg: float = 0.0
    stall_aoa_deg: float = 0.0
    nav1_has_localizer: bool = False
    nav1_cdi: float = 127.0
    nav1_has_glideslope: bool = False
    nav1_gsi: float = 119.0
    # What NAV1 is tuned to, MHz -- what the first officer set for the
    # approach, so it can tell a needle that is alive from one that is not.
    nav1_freq: float = 0.0
    # ADF1's tuned frequency, kHz -- the NDB approach's counterpart to
    # NAV1. Zero means unset or unreported.
    adf1_freq_khz: float = 0.0
    ap_airspeed_kt: float = 0.0
    # The FCU/MCP windows: AUTOPILOT ALTITUDE LOCK VAR and HEADING LOCK
    # DIR on MSFS, the altitude and heading dials on X-Plane -- what a
    # checklist's "FCU altitude ... set" item can be held to.
    ap_altitude_ft: float = 0.0
    ap_heading_deg: float = 0.0
    # AUTOTHROTTLE ACTIVE: whether the sim's own autothrottle is driving
    # the levers -- the FO's throttle servo reads this before touching them.
    autothrottle: bool = False
    # X-Plane's autothrottle mode where published: -1 hard off (or
    # unpublished / no autothrottle), 0 armed but declutched, 1 airspeed
    # hold, 2 N1 hold, 3 retard. A mode can be commanded even when
    # ``autothrottle`` never becomes really working.
    autothrottle_enabled: float = -1.0
    # What the first officer notices (meridianatc.atc.notices): engine 1's
    # throttle, per cent; the fuel either side, gallons; the total by
    # weight, pounds.
    throttle_pct: float = 0.0
    fuel_left_gal: float = 0.0
    fuel_right_gal: float = 0.0
    fuel_total_lb: float = 0.0
    # What the tanks hold and what cannot be used, in gallons, and whether
    # the model runs the new [FUEL_SYSTEM] section or the legacy [FUEL]
    # one -- the difference between which SimVars carry the fuel.
    fuel_capacity_gal: float = 0.0
    fuel_unusable_gal: float = 0.0
    new_fuel_system: bool = False
    # ESTIMATED FUEL FLOW in pounds an hour, the model's own figure for
    # what cruise burns, where it declares one.
    est_fuel_flow_pph: float = 0.0
    # AIRSPEED MACH -- the number the high-altitude overspeed watch needs,
    # which knots alone cannot give.
    airspeed_mach: float = 0.0
    # Combustion per engine, for engines two through four (engine one's is
    # engines_running; five through sixteen live on the generated base).
    # None where the model does not publish them, so a multi that
    # reports nothing is not treated as having failed.
    eng2_combustion: bool | None = None
    eng3_combustion: bool | None = None
    eng4_combustion: bool | None = None
    eng5_combustion: bool | None = None
    eng6_combustion: bool | None = None
    eng7_combustion: bool | None = None
    eng8_combustion: bool | None = None
    # The same for every gauge and lever the engine watch and the
    # checklists read: engine one's figure keeps the scalar's name and
    # engines two through sixteen carry it under the engN_ prefix
    # (two through four below, the rest on the base). A lever item like
    # "throttles ... idle" or "mixture ...
    # rich" then answers for every engine the sim reports, not only the
    # first -- a twin whose second lever never moved cannot pass the
    # check on the first's say-so. None where the engine is not there
    # or the model does not publish it, which is agreement, never an
    # objection (and never a ghost lever at zero).
    eng2_itt_c: float | None = None
    eng3_itt_c: float | None = None
    eng4_itt_c: float | None = None
    eng5_itt_c: float | None = None
    eng6_itt_c: float | None = None
    eng7_itt_c: float | None = None
    eng8_itt_c: float | None = None
    eng2_n1_pct: float | None = None
    eng3_n1_pct: float | None = None
    eng4_n1_pct: float | None = None
    eng5_n1_pct: float | None = None
    eng6_n1_pct: float | None = None
    eng7_n1_pct: float | None = None
    eng8_n1_pct: float | None = None
    eng2_n2_pct: float | None = None
    eng3_n2_pct: float | None = None
    eng4_n2_pct: float | None = None
    eng5_n2_pct: float | None = None
    eng6_n2_pct: float | None = None
    eng7_n2_pct: float | None = None
    eng8_n2_pct: float | None = None
    eng2_rpm: float | None = None
    eng3_rpm: float | None = None
    eng4_rpm: float | None = None
    eng5_rpm: float | None = None
    eng6_rpm: float | None = None
    eng7_rpm: float | None = None
    eng8_rpm: float | None = None
    eng2_torque_nm: float | None = None
    eng3_torque_nm: float | None = None
    eng4_torque_nm: float | None = None
    eng5_torque_nm: float | None = None
    eng6_torque_nm: float | None = None
    eng7_torque_nm: float | None = None
    eng8_torque_nm: float | None = None
    eng2_torque_pct: float | None = None
    eng3_torque_pct: float | None = None
    eng4_torque_pct: float | None = None
    eng5_torque_pct: float | None = None
    eng6_torque_pct: float | None = None
    eng7_torque_pct: float | None = None
    eng8_torque_pct: float | None = None
    eng2_throttle_pct: float | None = None
    eng3_throttle_pct: float | None = None
    eng4_throttle_pct: float | None = None
    eng5_throttle_pct: float | None = None
    eng6_throttle_pct: float | None = None
    eng7_throttle_pct: float | None = None
    eng8_throttle_pct: float | None = None
    eng2_mixture_pct: float | None = None
    eng3_mixture_pct: float | None = None
    eng4_mixture_pct: float | None = None
    eng5_mixture_pct: float | None = None
    eng6_mixture_pct: float | None = None
    eng7_mixture_pct: float | None = None
    eng8_mixture_pct: float | None = None
    eng2_prop_pct: float | None = None
    eng3_prop_pct: float | None = None
    eng4_prop_pct: float | None = None
    eng5_prop_pct: float | None = None
    eng6_prop_pct: float | None = None
    eng7_prop_pct: float | None = None
    eng8_prop_pct: float | None = None
    eng2_condition_pct: float | None = None
    eng3_condition_pct: float | None = None
    eng4_condition_pct: float | None = None
    eng5_condition_pct: float | None = None
    eng6_condition_pct: float | None = None
    eng7_condition_pct: float | None = None
    eng8_condition_pct: float | None = None
    # Independent primary-control surface positions, signed degrees. The
    # simulator-native signs are normalised by the source: positive is
    # trailing-edge down for ailerons and elevator, trailing-edge right
    # for rudder. Input positions use the pilot's axes: roll/turn right
    # and pull/aft positive. These channels let a control check verify
    # correct movement instead of merely answering the line.
    left_aileron_deflection_deg: float = 0.0
    right_aileron_deflection_deg: float = 0.0
    elevator_deflection_deg: float = 0.0
    rudder_deflection_deg: float = 0.0
    control_roll_ratio: float = 0.0
    control_pitch_ratio: float = 0.0
    control_yaw_ratio: float = 0.0
    # What a helicopter's instruments say (MSFS 2024 "Helicopter
    # Variables"): the collective lever, per cent depressed; the main
    # rotor's per cent of rated RPM; how many main rotors the model has;
    # the tail rotor pedals, per cent; the rotor brake and clutch; and
    # the governor's target, per cent of nominal RPM. UNVERIFIED on a
    # running 2024: the percent-over-100 scaling and which add-ons
    # publish them at all.
    #
    # The rotor brake/clutch booleans are tri-state: None means the
    # simulator has not published the channel, which is *not* the same as
    # a brake or clutch reported off. Sources also list unpublished fields
    # in ``unavailable``; the None default lets a caller holding a bare
    # state distinguish a known False from a missing sensor.
    collective_position: float = 0.0
    rotor_rpm_pct: float = 0.0
    num_main_rotors: int = 0
    tail_rotor_pedal_position: float = 0.0
    rotor_brake_active: bool | None = None
    rotor_brake_handle_pos: float = 0.0
    rotor_brake_available: bool | None = None
    rotor_clutch_active: bool | None = None
    low_rotor_rpm: bool | None = None
    high_rotor_rpm: bool | None = None
    is_vtol: bool = False
    thrust_vector_ratio: float = 0.0
    is_electric: bool = False
    retractable_gear: bool | None = None
    has_apu: bool | None = None
    # The governor switch itself, distinct from the RPM target: the R22
    # shutdown turns it off while the target percentage remains whatever
    # the governor was last demanding. None means the sim never said.
    rotor_governor_on: bool | None = None
    rotor_gov_target_pct: float = 0.0
    # Robinson's own control-friction and true rotor-collective ratios
    # where the model publishes them. None means unpublished; these are
    # not substitutes for the generic lever channels on other aircraft.
    rotor_cyclic_friction_ratio: float | None = None
    rotor_collective_ratio: float | None = None
    # The rest of the cockpit the checklists name, engine one first like
    # engines_running. Every one of them is None until the simulator has
    # said -- and stays None on a sim or model that never publishes it --
    # because a check against None reads as agreement, never an
    # objection: a C172 without an autobrake must not fail "Auto Brake
    # ... off" for having no such knob to check.
    #
    # The magneto/ignition keys, 0 off, 1 left, 2 right, 3 both, 4 start
    # -- the enum the piston twins' "left/right magneto switch" items
    # name. The turbine start/ignition switches ride beside them, True
    # where the switch is on; and the starter itself while it cranks.
    magneto_pos: int | None = None
    eng2_magneto_pos: int | None = None
    eng3_magneto_pos: int | None = None
    eng4_magneto_pos: int | None = None
    eng5_magneto_pos: int | None = None
    eng6_magneto_pos: int | None = None
    eng7_magneto_pos: int | None = None
    eng8_magneto_pos: int | None = None
    magneto1_left: bool | None = None
    magneto1_right: bool | None = None
    magneto2_left: bool | None = None
    magneto2_right: bool | None = None
    ignition_on: bool | None = None
    eng2_ignition_on: bool | None = None
    eng3_ignition_on: bool | None = None
    eng4_ignition_on: bool | None = None
    eng5_ignition_on: bool | None = None
    eng6_ignition_on: bool | None = None
    eng7_ignition_on: bool | None = None
    eng8_ignition_on: bool | None = None
    starter_active: bool | None = None
    # The fuel-pump, generator and alternator switches, per engine. On
    # X-Plane the one electrical switch per engine answers both the
    # generator's and the alternator's name.
    fuel_pump_on: bool | None = None
    eng2_fuel_pump_on: bool | None = None
    eng3_fuel_pump_on: bool | None = None
    eng4_fuel_pump_on: bool | None = None
    eng5_fuel_pump_on: bool | None = None
    eng6_fuel_pump_on: bool | None = None
    eng7_fuel_pump_on: bool | None = None
    eng8_fuel_pump_on: bool | None = None
    generator_on: bool | None = None
    eng2_generator_on: bool | None = None
    eng3_generator_on: bool | None = None
    eng4_generator_on: bool | None = None
    eng5_generator_on: bool | None = None
    eng6_generator_on: bool | None = None
    eng7_generator_on: bool | None = None
    eng8_generator_on: bool | None = None
    alternator_on: bool | None = None
    eng2_alternator_on: bool | None = None
    eng3_alternator_on: bool | None = None
    eng4_alternator_on: bool | None = None
    eng5_alternator_on: bool | None = None
    eng6_alternator_on: bool | None = None
    eng7_alternator_on: bool | None = None
    eng8_alternator_on: bool | None = None
    # The gauges a "check"/"green" item names: oil pressure engine one
    # and two, psi; the vacuum gauge, inHg; engine one's live fuel
    # flow, pounds an hour; the battery's charge current, amps --
    # positive charging.
    oil_pressure_psi: float | None = None
    eng2_oil_pressure_psi: float | None = None
    eng3_oil_pressure_psi: float | None = None
    eng4_oil_pressure_psi: float | None = None
    eng5_oil_pressure_psi: float | None = None
    eng6_oil_pressure_psi: float | None = None
    eng7_oil_pressure_psi: float | None = None
    eng8_oil_pressure_psi: float | None = None
    suction_inhg: float | None = None
    eng_fuel_flow_pph: float | None = None
    battery_amps: float | None = None
    # How open the most-open exit is, per cent, and the per-exit reads
    # it is the max of (0 closed .. 100 open).
    exits_open_pct: float | None = None
    exit1_open_pct: float | None = None
    exit2_open_pct: float | None = None
    exit3_open_pct: float | None = None
    exit4_open_pct: float | None = None
    # The toe brakes' live positions, per cent of travel.
    brake_left_pct: float | None = None
    brake_right_pct: float | None = None
    # Carb heat, per cent applied -- MSFS models it as the piston
    # engine's anti-ice position; and the de-ice family's switches:
    # engine inlets, wing boots or heat, windshield, props, and the
    # angle-of-attack/panel probe heat.
    carb_heat_pct: float | None = None
    engine_anti_ice_on: bool | None = None
    wing_deice_on: bool | None = None
    window_heat_on: bool | None = None
    prop_deice_on: bool | None = None
    aoa_heat_on: bool | None = None
    # The brakes' own systems: the anti-skid switch (which only MSFS
    # publishes), the autobrake dial's position (0 off, the rest
    # model-numbered), the speedbrake lever per cent out, and the yaw
    # damper.
    antiskid_on: bool | None = None
    autobrake_pos: int | None = None
    speedbrake_pct: float | None = None
    yaw_damper_on: bool | None = None
    # The APU: master switch, generator switch, bleed valve, and RPM
    # per cent of rated. And the packs' switches, which only X-Plane
    # publishes.
    apu_on: bool | None = None
    apu_pct: float | None = None
    apu_gen_on: bool | None = None
    apu_bleed_on: bool | None = None
    pack_left_on: bool | None = None
    pack_right_on: bool | None = None
    # The engines' bleed-air valves, per engine.
    bleed_air_on: bool | None = None
    eng2_bleed_air_on: bool | None = None
    eng3_bleed_air_on: bool | None = None
    eng4_bleed_air_on: bool | None = None
    eng5_bleed_air_on: bool | None = None
    eng6_bleed_air_on: bool | None = None
    eng7_bleed_air_on: bool | None = None
    eng8_bleed_air_on: bool | None = None
    # The hydraulic system's pressure (in the sim's own units) and its
    # electric pump's switch.
    hydraulic_pressure: float | None = None
    hydraulic_pump_on: bool | None = None
    # The cabin: its altitude, the pressurization controller's
    # altitude target, and the differential, psi.
    cabin_altitude_ft: float | None = None
    cabin_altitude_goal_ft: float | None = None
    pressurization_diff_psi: float | None = None
    # What the airframe is built with: a pressure hull, and a crew
    # oxygen bottle's capacity/contents in litres. Zeros mean no
    # system; ``pilot_felt_altitude_ft`` is the altitude X-Plane's
    # hypoxia model is actually exposing the pilot to after oxygen.
    pressurization_capable: bool = False
    oxygen_capacity_liters: float = 0.0
    oxygen_remaining_liters: float = 0.0
    oxygen_plugged_in: int = 0
    oxygen_flow_setting: int = 0
    pilot_felt_altitude_ft: float = 0.0
    # The radio-altimeter decision-height bug, feet -- what a
    # "minimums ... set" item names.
    minimums_ft: float | None = None
    # The signs and lamps past the usual six: the no-smoking sign
    # beside the seatbelts, and the logo, wing-inspection and
    # recognition lamps MSFS publishes (X-Plane offers only generic
    # lamp channels no standard name reaches, so they stay None there).
    no_smoking_sign: bool | None = None
    logo_light: bool | None = None
    wing_light: bool | None = None
    recog_light: bool | None = None
    # The wiper speed setting and the crew oxygen valve -- X-Plane
    # publishes both; on MSFS they stay None.
    wiper_pos: int | None = None
    oxygen_on: bool | None = None
    # The pushback service's own words for what it is doing: whether the
    # stand can have a tug at all, whether one has been asked for and is
    # still coming, and whether it is on the nosewheel now. ``available``
    # is three-state -- None where the simulator never says, which is not
    # a refusal; X-Plane publishes only the attachment, so the other two
    # stay at their defaults there.
    pushback_available: bool | None = None
    pushback_wait: bool = False
    pushback_attached: bool = False
    # MSFS's stock pushback enum: 0 straight, 1 left, 2 right, 3 off.
    # X-Plane does not publish the distinction and leaves it None.
    pushback_state: int | None = None

    # --- ambient conditions the sim is actually rendering ---
    ambient_wind_direction: float = 0.0
    ambient_wind_velocity: float = 0.0
    ambient_temperature_c: float = 15.0
    ambient_visibility_m: float = 16000.0
    ambient_humidity_pct: float = 60.0
    sea_level_pressure_hpa: float = 1013.25
    # What the weather is doing to the airframe, as the sim renders it:
    # in cloud or not, what is falling, how much ice the airframe has
    # picked up, and the temperature the probe sees moving -- TOTAL AIR
    # TEMPERATURE is warmer than ambient at speed, which is exactly the
    # figure an icing call wants.
    ambient_in_cloud: bool = False
    # 0 none, 2 frozen precipitation, 4 rain (bit 2 snow / bit 4 rain);
    # sources that use their own mask keep that mask and also publish
    # ``snow`` where they can tell us.
    ambient_precip_state: int = 0
    ambient_precip_rate_mmh: float = 0.0
    snow: bool | None = None
    structural_ice_pct: float = 0.0    # STRUCTURAL ICE PCT
    total_air_temperature_c: float = 15.0
    # Point evidence where the simulator publishes it: hail on the airframe,
    # the strongest cloud type blended toward cumulonimbus (0 cirrus, 1
    # stratus, 2 cumulus, 3 CB), and a 0-10 turbulence figure at the level.
    hail_ratio: float = 0.0
    cloud_type_max: float = 0.0
    turbulence_factor: float = 0.0
    # World-vertical wind, knots, where the simulator publishes it.  This is
    # distinct from aircraft_wind_y, which is in the aircraft's own axes and
    # is contaminated by pitch attitude.
    ambient_wind_y_kt: float = 0.0
    # The wind in the aeroplane's own axes, knots: X lateral (the
    # crosswind component on the nose), Y vertical in that axes system,
    # Z longitudinal (headwind +, tailwind -).
    aircraft_wind_x_kt: float = 0.0
    aircraft_wind_y_kt: float = 0.0
    aircraft_wind_z_kt: float = 0.0
    # PRESSURE ALTITUDE in feet: the density altitude's coarse part, which
    # with the temperature is the whole of "hot and high".
    pressure_altitude_ft: float = 0.0

    # --- the simulator's own clock ---
    # Seconds since Zulu and since local midnight as the sim keeps them
    # (X-Plane's sim/time/*_time_sec datarefs, MSFS's ZULU TIME and LOCAL
    # TIME). Every greeting, spawn rhythm, apt.dat flow window and
    # noise-abatement check keeps the field's time through these; None
    # where the source publishes none, which every reader takes as "no
    # sim clock" and answers with the host's instead.
    zulu_time_sec: float | None = None
    local_time_sec: float | None = None

    # --- bookkeeping ---
    timestamp: float = field(default_factory=time.monotonic)
    connected: bool = False
    source: str = "none"
    # Whether the simulator is paused or the user is in its menus -- which
    # is to say, whether anything is happening in the aeroplane at all.
    # Nothing that watches for a change should believe one while this is set:
    # the aircraft did not take off, it was moved by a menu.
    paused: bool = False
    # Set briefly after a menu/map teleport or slew: the position jumped
    # rather than was flown to, so change-watchers hold for the window.
    relocated: bool = False
    # Set while the simulator has stopped answering without having gone:
    # a long frame -- a scenery load, a hung draw -- silences it exactly
    # like a crash does. Everything holds, as it does for paused, until
    # either it answers or it stays silent long enough to be gone.
    stalled: bool = False
    unavailable: tuple[str, ...] = ()

    # ------------------------------------------------------------------

    @property
    def airborne(self) -> bool:
        return not self.on_ground

    @property
    def moving(self) -> bool:
        return self.ground_speed_kt > 1.0

    @property
    def climbing(self) -> bool:
        return self.vertical_speed_fpm > 300

    @property
    def descending(self) -> bool:
        return self.vertical_speed_fpm < -300

    @property
    def position(self) -> tuple[float, float]:
        return (self.latitude, self.longitude)

    @property
    def has_position(self) -> bool:
        """Whether the position looks real rather than an uninitialised zero."""
        return not (abs(self.latitude) < 1e-6 and abs(self.longitude) < 1e-6)

    def distance_to(self, lat: float, lon: float) -> float:
        from ..navdata.build import haversine_nm

        return haversine_nm(self.latitude, self.longitude, lat, lon)

    def bearing_to(self, lat: float, lon: float) -> float:
        from ..navdata.build import bearing_deg

        return bearing_deg(self.latitude, self.longitude, lat, lon)

    def relative_bearing(self, lat: float, lon: float) -> float:
        """Bearing to a point relative to the nose, 0-359."""
        return (self.bearing_to(lat, lon) - self.heading_true + 360.0) % 360.0

    def oclock(self, lat: float, lon: float) -> int:
        """Clock position of a point, as ATC gives traffic."""
        relative = self.relative_bearing(lat, lon)
        hour = int(round(relative / 30.0)) % 12
        return 12 if hour == 0 else hour


def engine_vars(var: str):
    """A state variable's per-engine names, engine one first.

    Engine one's figure keeps the scalar's name and engines two through
    sixteen carry it under the eng2_.../eng16_ prefix -- ``eng_itt_c``
    to ``eng2_itt_c`` like ``engines_running`` to ``eng2_combustion``,
    and ``throttle_pct`` to ``eng2_throttle_pct`` like ``fuel_pump_on``
    to ``eng2_fuel_pump_on``. An already indexed eng2_.../eng16_... name
    names that engine alone, never a double-prefixed field. A variable
    with no per-engine fields yields names that read back None, and a
    check against None is agreement: a single answers on engine one alone.
    """
    indexed = re.match(r"^eng([2-9]|1[0-6])_(.+)$", var)
    if indexed:
        yield var
        return
    yield var
    for n in range(2, 17):
        if var == "engines_running":
            yield f"eng{n}_combustion"
        else:
            stem = var[4:] if var.startswith("eng_") else var
            yield f"eng{n}_{stem}"


def combustion(state) -> tuple:
    """Every engine's combustion flag, engines one through sixteen.

    ``engines_running`` is engine one's; the rest carry theirs under
    ``eng2_combustion`` through ``eng16_combustion``. A slot the model
    does not publish reads back None, which is no engine -- the callers
    that treat "any lit" or "all out" judge on the not-None flags.
    """
    return (getattr(state, "engines_running", None),) + tuple(
        getattr(state, f"eng{n}_combustion", None) for n in range(2, 17))


def normalize_angle(value: float, source_is_radians: bool = False) -> float:
    """Return an angle in degrees ``[0, 360)``.

    Callers that receive radians (SimConnect headings, trig outputs) must pass
    ``source_is_radians=True``. Guessing from magnitude corrupted real headings
    between 000 and 006 degrees (``5.0`` deg became ``286.5`` deg).
    """
    if value is None:
        return 0.0
    value = float(value)
    if source_is_radians:
        value = math.degrees(value)
    return value % 360.0


_FLOAT_WORDS = ("float", "amphib", "seaplane", "pontoon")


def floats_said(title: str) -> bool:
    """Whether the aircraft's own title calls it float-fitted.

    The float variant of a landplane keeps the landplane's type code --
    a C172 on floats still says "C172" -- so the sim's own name for the
    airframe is what gives the floats away.
    """
    text = (title or "").lower()
    return any(word in text for word in _FLOAT_WORDS)
