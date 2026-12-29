"""X-Plane control translations: AP modes, switches, systems and raw axes.

Paths are from the DataRefs.txt and Commands.txt mirrors linked in xplane.py.
Mode commands are guarded by RREF status: AP buttons can toggle, rather than
behave like SimConnect's explicit ON/OFF events. See also Laminar's
developer.x-plane.com/article/accessing-the-x-plane-autopilot-from-datarefs/.

The hand-flown phases (taxi, rotation, flare, go-around, rollout) run on
the same joystick datarefs a plugin would write: each axis is pushed
through ``sim/joystick/yoke_*_ratio`` behind its matching
``sim/operation/override/*`` flag, which is how X-Plane says "the pilot's
stick is not on this axis any more". The overrides are released by
CENTER_AILER_RUDDER -- the handoff's last write -- so a manual handback
leaves a working yoke, not a dead one.
"""

from __future__ import annotations

import logging
import math
import time

log = logging.getLogger(__name__)

AP = "sim/cockpit2/autopilot/"
HSI = "sim/cockpit2/radios/actuators/HSI_source_select_pilot"
FLAPS = "sim/cockpit2/controls/flap_handle_request_ratio"
THROTTLE = "sim/cockpit2/engine/actuators/throttle_ratio"
ACT = "sim/cockpit2/engine/actuators/"
ICE = "sim/cockpit2/ice/"
JSTICK = "sim/joystick/"
OVR = "sim/operation/override/"

# key: (status dataref suffix, engage command, disengage command, axis, threshold)
MODES = {
    "AP_HDG_HOLD": ("heading_status", "heading", "wing_leveler", "lateral", 1),
    "AP_NAV1_HOLD": ("nav_status", "NAV", "NAV", "lateral", 1),
    "AP_LOC_HOLD": ("nav_status", "NAV", "NAV", "lateral", 1),
    "AP_APR_HOLD": ("approach_status", "approach", "approach", "approach", 1),
    "AP_ALT_HOLD": ("altitude_hold_status", "altitude_hold", "pitch_sync", "vertical", 2),
    # ``vertical_speed`` is X-Plane's synchronising button: it rewrites the
    # dial to whatever the VSI happens to be that frame. The FO has already
    # written the rate it wants flown, so engage the pre-selected dial instead.
    "AP_VS": ("vvi_status", "vertical_speed_pre_sel", "pitch_sync", "vertical", 2),
    "FLIGHT_LEVEL_CHANGE": ("speed_status", "level_change", "pitch_sync", "vertical", 2),
    "AP_BANK_HOLD": ("roll_status", "wing_leveler", "heading", "lateral", 1),
    "AP_WING_LEVELER": ("roll_status", "wing_leveler", "heading", "lateral", 1),
}
READS = {"control:" + mode[0]: AP + mode[0] for mode in MODES.values()}
READS["control:autothrottle"] = AP + "autothrottle_enabled"
READS["control:ap_on"] = AP + "autopilot_on"
READS["control:fuel_selector_left"] = "sim/cockpit2/fuel/fuel_tank_selector_left"
READS["control:fuel_selector_right"] = "sim/cockpit2/fuel/fuel_tank_selector_right"

# name: (path, minimum, maximum, scale)
VARIABLES = {
    "AUTOPILOT HEADING LOCK DIR": (AP + "heading_dial_deg_mag_pilot", 0, 360, 1),
    "AUTOPILOT ALTITUDE LOCK VAR": (AP + "altitude_dial_ft", -2000, 100000, 1),
    "AUTOPILOT VERTICAL HOLD VAR": (AP + "vvi_dial_fpm", -20000, 20000, 1),
    "AUTOPILOT AIRSPEED HOLD VAR": (AP + "airspeed_dial_kts", 0, 2000, 1),
    "AUTOPILOT MACH HOLD VAR": (AP + "airspeed_dial_kts_mach", 0, 5, 1),
    # The mode switch itself, not merely the command-bar display: the
    # bars can be visible while the FD mode remains off, and X-Plane's
    # servos refuse to engage from that state. Zero/one/two is the
    # cockpit switch's own enum (off / FD / FD plus servos).
    "AUTOPILOT FLIGHT DIRECTOR ACTIVE": (AP + "flight_director_mode", 0, 2, 1),
    "AUTOPILOT ELECTRIC TRIM": (AP + "electric_trim_on", 0, 1, 1),
}
BUGS = {
    "AP_HEADING_BUG_SET_EX1": ("AUTOPILOT HEADING LOCK DIR", 360 / 16384),
    "AP_HDG_VAR_SET": ("AUTOPILOT HEADING LOCK DIR", 1),
    "HEADING_BUG_SET": ("AUTOPILOT HEADING LOCK DIR", 1),
    "AP_ALT_VAR_SET_ENGLISH": ("AUTOPILOT ALTITUDE LOCK VAR", 1),
    "AP_VS_VAR_SET_ENGLISH": ("AUTOPILOT VERTICAL HOLD VAR", 1),
    "AP_SPD_VAR_SET": ("AUTOPILOT AIRSPEED HOLD VAR", 1),
    "AP_SPD_VAR_SET_EX1": ("AUTOPILOT AIRSPEED HOLD VAR", .01),
}
COMMANDS = {
    "AUTOPILOT_ON": "sim/autopilot/servos_on",
    # The full-disconnect, not just the servos: a mode left armed --
    # the TO/GA press's is the live example -- re-engages the servos
    # the next frame, and "autopilot off" that reads back `servos_on`
    # still set is the second hand on the pedals nobody asked for.
    # ``servos_fdir_off`` is the command the disconnect button itself
    # sends: flight director, servos and armed modes all down.
    "AUTOPILOT_OFF": "sim/autopilot/servos_fdir_off",
    "AP_MASTER": "sim/autopilot/servos_toggle",
    "TOGGLE_FLIGHT_DIRECTOR": "sim/autopilot/fdir_toggle",
    "ENGINE_AUTO_START": "sim/operation/auto_start",
    "ENGINE_AUTO_SHUTDOWN": "sim/starters/shut_down",
    "GEAR_DOWN": "sim/flight_controls/landing_gear_down",
    "GEAR_UP": "sim/flight_controls/landing_gear_up",
    "YAW_DAMPER_ON": "sim/systems/yaw_damper_on",
    "YAW_DAMPER_OFF": "sim/systems/yaw_damper_off",
    "PITOT_HEAT_ON": "sim/ice/pitot_heat0_on",
    "PITOT_HEAT_OFF": "sim/ice/pitot_heat0_off",
    "AUTO_THROTTLE_TO_GA": "sim/autopilot/take_off_go_around",
    "THROTTLE_REVERSE_THRUST_TOGGLE": "sim/engines/thrust_reverse_toggle",
    "TOGGLE_PUSHBACK": "sim/ground_ops/pushback_straight",
    # X-Plane's tug pushes until it is told to let go -- this is the
    # "let go". SimConnect's own push completes itself, so a source that
    # does not know the event answers False and nothing happens.
    "PUSHBACK_STOP": "sim/ground_ops/pushback_stop",
    "APU_STARTER": "sim/electrical/APU_start",
    "CABIN_SEATBELTS_ALERT_SWITCH_TOGGLE": "sim/systems/seatbelt_sign_toggle",
    "AP_ATT_HOLD_ON": "sim/autopilot/pitch_sync",
    "AP_PITCH_LEVELER_ON": "sim/autopilot/pitch_sync",
}
# The joystick-axis events (-16383..16384) onto X-Plane's -1..1 yoke
# ratios. The rotorcraft controller's cyclics and pedals are the same
# three axes on a helicopter, so its event names land here too.
AXES = {
    "AILERON_SET": ("yoke_roll_ratio", "override_joystick_roll"),
    "ELEVATOR_SET": ("yoke_pitch_ratio", "override_joystick_pitch"),
    "AXIS_RUDDER_SET": ("yoke_heading_ratio", "override_joystick_heading"),
    "RUDDER_SET": ("yoke_heading_ratio", "override_joystick_heading"),
    "AXIS_CYCLIC_LATERAL_SET": ("yoke_roll_ratio", "override_joystick_roll"),
    "AXIS_CYCLIC_LONGITUDINAL_SET": ("yoke_pitch_ratio", "override_joystick_pitch"),
    "ROTOR_AXIS_TAIL_ROTOR_SET": ("yoke_heading_ratio", "override_joystick_heading"),
    "AXIS_TAIL_ROTOR_SET": ("yoke_heading_ratio", "override_joystick_heading"),
}
# Every override flag an axis or ground write can latch: released
# together on close, so a dead stick is never what the handoff leaves
# behind. The engine levers latch theirs for the same reason the stick
# does: without it X-Plane re-reads the pilot's throttle quadrant into
# the actuator the frame a lever write stops -- the takeoff's "power to
# idle at liftoff" was exactly that. They are two different releases,
# though: CENTER_AILER_RUDDER hands back only the stick -- a stop or a
# hold is still the FO's flight, and releasing the quadrant every time
# the yoke centres is how the parked aeroplane's throttle lever ended up
# back on the pilot's idle hardware between taxi probes. The levers
# leave only on the handoff itself.
STICK_OVERRIDES = ("override_joystick_pitch", "override_joystick_roll",
                   "override_joystick_heading", "override_wheel_steer",
                   "override_toe_brakes", "override_artstab")
# Only the three levers X-Plane actually gives an override flag to, plus
# override_prop_mode -- never latched by the prop paths below (a latched
# prop override freezes the governor's requested speed outright) but
# released on handoff like the rest, because the flags outlive whichever
# backend set them. The flap, speedbrake and cowl-flap handles are plain
# writable datarefs on 12.4.5: `sim/operation/override/
# override_flap_handle` and friends are not registered, so their writes
# were discarded by the sim.
LEVER_OVERRIDES = ("override_throttles", "override_prop_pitch",
                   "override_mixture", "override_prop_mode")
OVERRIDES = STICK_OVERRIDES + LEVER_OVERRIDES
# The input channels each stick override hands to whoever latched it. The
# rewrite loops (the plugin's per-frame reapplication, the Web API's sticky
# rebroadcast) must stop re-applying them once the flag is released, or the
# released pedals stay frozen at the last value the FO wrote.
DIRECT_HEADING = "sim/flightmodel2/controls/heading_ratio"
OVERRIDE_CHANNELS = {
    "override_joystick_heading": ("sim/joystick/yoke_heading_ratio", DIRECT_HEADING),
    "override_joystick_pitch": ("sim/joystick/yoke_pitch_ratio",),
    "override_joystick_roll": ("sim/joystick/yoke_roll_ratio",),
}
OVERRIDE_CHANNELS["override_joystick"] = tuple(
    path for paths in list(OVERRIDE_CHANNELS.values()) for path in paths)
# What each lever override feeds the engine through, per DataRefs.txt:
# override_throttles -> "use ENGN_thro_use to control them",
# override_prop_pitch -> "use POINT_pitch_deg_use to edit",
# override_mixture -> "use ENGN_mixt to edit". The lever ratios are the
# cockpit's handle; with the flag latched these are what the engines
# actually run against -- the parked Baron had levers drawn at 66%
# and engines idling on a use value nobody had written.
THRO_USE = "sim/flightmodel/engine/ENGN_thro_use"
MIX_USE = "sim/flightmodel/engine/ENGN_mixt"
PITCH_USE = "sim/flightmodel/engine/POINT_pitch_deg_use"
COWL_USE = "sim/flightmodel/engine/ENGN_cowl"
# What actually kills the lever: a latched prop override suspends the
# whole lever->governor pipeline. Probed live on the stuck Baron --
# override_prop_mode latched, indicators/prop_speed_rsc frozen at
# min-governor (~122 rad/s) and blades pinned at the 45-degree max-pitch
# stop while every command channel (prop_ratio,
# prop_rotation_speed_rad_sec, ENGN_prop, ENGN_propmode) read back
# exactly as written. Releasing the flag snapped the blades to fine
# pitch inside a second and the request followed the lever again.
# override_prop_pitch does the same (the comment above it: "disables
# unfeathering and constant-speed governing"), which is why the
# helicopter collective's latch -- held across sessions and aircraft
# loads -- produced the identical rejected takeoffs. No prop-lever path
# below may latch either flag; both are released unconditionally on
# every write so a stale latch from any backend dies on first touch.
BRAKES = {
    "AXIS_LEFT_BRAKE_SET": "sim/cockpit2/controls/left_brake_ratio",
    "AXIS_RIGHT_BRAKE_SET": "sim/cockpit2/controls/right_brake_ratio",
}
# The nosewheel's steer command is degrees, both namespaces written so a
# build on the older API still turns: the gear's own authority (read as
# "steer_deg", acf_nw_steerdeg1) scales the -1..1 the caller means.
STEER_DREFS = ("sim/flightmodel2/gear/tire_steer_command_deg[0]",
               "sim/flightmodel/parts/tire_steer_cmd[0]")
# X-Plane's own castor fallback treats a nosewheel travel below half a
# degree as free-castering (meridianatc.sim.xplane does the same for
# state.castoring_wheel). Such a model's acf_nw_steerdeg1 is 0, so scaling
# the caller's -1..1 by it wrote tire_steer_command_deg[0] = 0 forever
# even with override_wheel_steer latched. Under the override the dataref
# is a tiller angle; give the castor a deliberate deflection instead.
CASTOR_STEER_DEG = 30.0
DEFAULT_STEER_DEG = 60.0


def steering_limit_deg(raw_limit) -> float:
    """Effective nosewheel/castor tiller authority in degrees."""
    if raw_limit is None:
        limit = DEFAULT_STEER_DEG
    else:
        try:
            limit = float(raw_limit)
        except (TypeError, ValueError, OverflowError):
            limit = DEFAULT_STEER_DEG
        if not math.isfinite(limit) or limit < 0.5:
            limit = CASTOR_STEER_DEG
    return max(0.5, min(75.0, limit))
# The trims, on the cockpit's own actuators -- the trim wheels and
# tabs, not the yoke's override inputs, so no override flag applies and
# a write holds until the pilot's own trim hardware next moves. Each
# event carries its own documented range, which is not the axes' 16K
# one: both AXIS_ELEV_TRIM_SET and ELEVATOR_TRIM_SET are bipolar
# (-16383..16383, matching the MSFS SDK), and the aileron and rudder trims
# are percent. name: (dataref, lo, hi); lo..hi maps onto the dataref's
# -1..1, nose up or right positive.
TRIMS = {
    "AXIS_ELEV_TRIM_SET": ("sim/cockpit2/controls/elevator_trim",
                           -16383.0, 16383.0),
    "ELEVATOR_TRIM_SET": ("sim/cockpit2/controls/elevator_trim",
                          -16383.0, 16383.0),
    "AILERON_TRIM_SET": ("sim/cockpit2/controls/aileron_trim",
                         -100.0, 100.0),
    "RUDDER_TRIM_SET": ("sim/cockpit2/controls/rudder_trim",
                        -100.0, 100.0),
}
SWITCHES = {
    "PARKING_BRAKE_SET": "BRAKE PARKING POSITION",
    "GEAR_SET": "GEAR HANDLE POSITION",
    "AVIONICS_MASTER_SET": "AVIONICS MASTER SWITCH",
}
LIGHTS = {"BEACON_LIGHTS": "LIGHT BEACON", "NAV_LIGHTS": "LIGHT NAV",
          "STROBES": "LIGHT STROBE", "TAXI_LIGHTS": "LIGHT TAXI",
          "LANDING_LIGHTS": "LIGHT LANDING"}


class XPlaneControls:
    def __init__(self, source):
        self.source = source
        self.pending = {}
        self.autothrottle = None
        # True only while a bare-airframe rotorcraft's Meridian-written
        # artstab gains are the inner loop and must not be overridden.
        self._xplane_artstab_flies = False
        self._latched_overrides: set[str] = set()
        self._last_collective_ratio: float | None = None
        # Active sustained starter holds keyed by 0-based engine index -> release deadline.
        self._starter_until: dict[int, float] = {}
        self._prop_lever_native: dict[int, float] = {}
        self._prop_gov: dict[int, float] = {}
        self._prop_lever_at = 0.0

    def clear(self):
        self.pending.clear()
        self.autothrottle = None
        if hasattr(self, "_vs_dial_written"):
            self._vs_dial_written = None
        self._release_starters()
        self._prop_lever_native.clear()
        self._prop_gov.clear()
        self._release_overrides()

    def release_override(self, flag: str) -> None:
        """Release one specific override only if this controller latched it."""
        if flag in self._latched_overrides:
            self.source._dref(OVR + flag, 0)
            self._latched_overrides.discard(flag)
            if flag == "override_prop_pitch":
                self._last_collective_ratio = None
                self._prop_gov.clear()

    def _release_heli_override(self, source, flag: str = "override_throttles") -> None:
        """The helicopter's levers go in raw: the override is released
        whether or not this controller latched it, because the sim's own
        flags outlive a backend restart -- the override a fixed-wing
        flight latched is still set when the helicopter loads, and with
        it up the native lever writes bypass nothing. The throttle's
        version idled the R22's engine against a use value nobody owns;
        the prop pitch's version held its blades flat at a collective
        lever drawn at eighty-five percent -- lever moving, blade angle
        zero, no lift and no tail-rotor mixing, the slow torque-turn on
        the deck exactly. Releasing again is a harmless write."""
        self._latched_overrides.discard(flag)
        source._dref(OVR + flag, 0)

    def _latch_override(self, flag: str) -> None:
        if flag == "override_artstab" and getattr(self, "_xplane_artstab_flies", False):
            # A bare-airframe rotorcraft whose gains Meridian wrote itself
            # WANTS X-Plane's frame-rate loop in the cascade; overriding
            # artstab here would switch the inner loop back off while the
            # outer loop believes it exists.
            return
        self._latched_overrides.add(flag)
        self.source._dref(OVR + flag, 1)
        # Artificial stability is not latched here merely because a
        # joystick axis is: fixed-wing models rarely use it, while the
        # helicopter's cyclic path below takes explicit control of it.

    def enable_xplane_artstab(self) -> None:
        """Hand the artificial-stability channel back to X-Plane's own loop.

        The default cyclic path overrides artstab because an equipped
        airframe's augmentation is additive with the FO's own feedback.
        A bare airframe is the opposite case: the gains Meridian writes
        are the ONLY frame-rate damping the cascade has, and the override
        that silences them is the difference between an inner loop and
        none.
        """
        self._xplane_artstab_flies = True
        self._latched_overrides.discard("override_artstab")
        self.source._dref(OVR + "override_artstab", 0)

    def reset_artstab_policy(self) -> None:
        """Forget the previous airframe's artstab latch policy.

        The bare-airframe override exemption belongs to that airframe's
        flight, not to the controller object: a subsequent equipped
        model (or a new leg after release) must latch ``override_artstab``
        again when its cyclic is written.
        """
        self._xplane_artstab_flies = False

    # Explicit aliases for callers (and older integration code) that hand
    # back an equipped airframe after a bare one.
    def disable_xplane_artstab(self) -> None:
        self.reset_artstab_policy()

    clear_xplane_artstab = reset_artstab_policy

    def _release_starters(self):
        for index in list(self._starter_until):
            self.source._dref(f"{ACT}ignition_key[{index}]", 3)
        self._starter_until.clear()

    def _release_overrides(self):
        """Hand every overridden channel back to the pilot's hardware."""
        for flag in OVERRIDES:
            self.source._dref(OVR + flag, 0)
        self._latched_overrides.clear()
        self._last_collective_ratio = None
        self.reset_artstab_policy()

    def _release_stick_overrides(self, release_brakes: bool = True):
        """Hand back the yoke, pedals, tiller and (optionally) toe brakes.

        The engine levers are not the stick's business: a stop centres
        the yoke without the quadrant leaving the FO's hands, so the
        levers' latches stay down until ``_release_overrides`` at the
        handoff.  Centring the yoke/rudder/tiller must not release the
        wheel brakes either -- a trapped-pressure aeroplane holding
        itself on the toe brakes would roll free the frame the controls
        are centred -- so callers that centre controls pass
        ``release_brakes=False``.
        """
        for flag in STICK_OVERRIDES:
            if flag == "override_toe_brakes" and not release_brakes:
                continue
            self.source._dref(OVR + flag, 0)
            self._latched_overrides.discard(flag)

    def center_controls(self, release_brakes: bool = False) -> bool:
        """Centre the stick, pedals and tiller, leaving brakes untouched.

        X-Plane's CENTER_AILER_RUDDER releases the manual flight-control
        overrides.  The wheel brakes are not flight controls: zeroing
        the brake ratios or releasing ``override_toe_brakes`` here erased
        a holding brake applied immediately before centring (the ground
        stop and trapped-pressure shutdown paths both do that).  Only
        an explicit ``release_brakes=True`` hands the brakes back too.
        """
        source = self.source
        for axis in {axis for axis, _flag in AXES.values()}:
            source._dref(JSTICK + axis, 0.0)
        source._dref(DIRECT_HEADING, 0.0)
        for path in STEER_DREFS:
            source._dref(path, 0.0)
        if release_brakes:
            for path in BRAKES.values():
                source._dref(path, 0.0)
        self._release_stick_overrides(release_brakes=release_brakes)
        return True

    def _throttle_use(self, ratio, index=None):
        """The engine's throttle under its override: every engine where
        no index is named -- the _all lever writes' match."""
        if index is None:
            return all(self.source._dref(f"{THRO_USE}[{i}]", ratio)
                       for i in range(16))
        return self.source._dref(f"{THRO_USE}[{index}]", ratio)

    def _prop_speed_range(self, index):
        """Constant-speed governing limits in radians/second."""
        with self.source._lock:
            lo = self.source._values.get("acf_rsc_mingov")
            hi = self.source._values.get("acf_rsc_redline")
            design_rpm = self.source._values.get(f"acf_des_rpm{index}")
        if lo is not None and hi is not None and 0.0 <= float(lo) < float(hi):
            return float(lo), float(hi)
        if design_rpm is not None and float(design_rpm) > 1.0:
            high = float(design_rpm) * math.tau / 60.0
            return high * 0.5, high
        return 100.0, 260.0

    def _native_prop_lever(self, index, ratio, prop_type):
        """Move a fixed-wing prop lever and govern its prop speed.

        Manual-pitch props and rotors keep their dedicated channels.
        Constant-speed props get the cockpit lever plus _govern_prop:
        XP12.4.4's native path maps the lever onto blade angle outright
        (the live Baron's full lever parked the blades at the 45-degree
        coarse stop and lugged the engine at ~1200 rpm), so blade pitch
        is owned in software under override_prop_pitch instead.
        """
        ok = self.source._dref(f"{ACT}prop_ratio[{index}]", ratio)
        if prop_type == 2:  # manual-pitch propeller
            lo, hi = self._pitch_range(index)
            deg = lo + ratio * (hi - lo)
            return self.source._dref(
                f"{ACT}prop_angle_degrees[{index}]", deg) and ok
        if prop_type in (3, 5, 6, 7):
            # Rotors, lift fans and cyclic VTOL props are not constant-speed
            # blue levers; their dedicated control paths own them.
            return ok
        # override_prop_mode latched suspends the lever's path to the
        # governor outright (the live-Baron freeze). Release it on every
        # pass -- the flag survives sessions and aircraft loads and
        # nobody in this backend ever wants it down. override_prop_pitch
        # is different: _govern_prop latches it on purpose below.
        self._release_heli_override(self.source, "override_prop_mode")
        with self.source._lock:
            engine_type = self.source._values.get("xp_engine_type")
        if ratio <= 0.01:
            self._prop_lever_native.pop(index, None)
            self._prop_gov.pop(index, None)
            self._release_heli_override(self.source, "override_prop_pitch")
            if int(engine_type or -1) not in (0, 1):
                ok = self.source._dref(
                    f"{ACT}prop_rotation_speed_rad_sec[{index}]",
                    0.0) and ok
                ok = self.source._dref(
                    f"{ACT}prop_mode[{index}]", 0) and ok
            return ok
        self._prop_lever_native[index] = ratio
        if int(engine_type or -1) not in (0, 1):
            self._write_prop_governor(index, ratio)
        return self._govern_prop(index, ratio) and ok

    # The governor servo's integrating gain: degrees of commanded pitch
    # per radian/second of speed error per pass, and the per-pass slew
    # cap that keeps the blade from snapping between stops.
    _PROP_GOV_GAIN = 0.1
    _PROP_GOV_STEP = 4.0

    def _govern_prop(self, index, ratio) -> bool:
        """Constant-speed governing, in software.

        XP12.4.4's native path maps the prop lever straight onto blade
        angle -- POINT_pitch_deg reads ~min_pitch + ratio*(max-min) --
        so a full lever parked the live Baron's blades on the 45-degree
        coarse stop and the engine lugged at ~1200 rpm whatever the
        request channels said. Own the blade instead: latch
        override_prop_pitch and write POINT_pitch_deg_use -- the same
        channel the helicopter collective already runs -- integrating
        the speed error into the pitch command until measured prop rpm
        meets the lever's request.
        """
        self._latch_override("override_prop_pitch")
        lo, hi = self._prop_speed_range(index)
        target = lo + ratio * (hi - lo)
        pmin, pmax = self._pitch_range(index)
        with self.source._lock:
            rpm = self.source._values.get(f"prop_rpm{index}")
            deg = self.source._values.get(f"pitch_deg_act{index}")
        prev = self._prop_gov.get(index)
        if prev is None:
            prev = deg if deg is not None else pmin
        if rpm is None:
            cmd = prev
        else:
            actual = float(rpm) * math.tau / 60.0
            # Slow prop -> flatten the blades toward the fine stop;
            # overspeed -> coarsen. The command integrates the error.
            step = self._PROP_GOV_GAIN * (actual - target)
            step = max(-self._PROP_GOV_STEP, min(self._PROP_GOV_STEP, step))
            cmd = max(pmin, min(pmax, prev + step))
        self._prop_gov[index] = cmd
        return self.source._dref(f"{PITCH_USE}[{index}]", cmd)

    def _write_prop_governor(self, index, ratio) -> bool:
        """The lever's half that the governor listens to: mode plus the
        requested speed in radians/second."""
        lo, hi = self._prop_speed_range(index)
        target = lo + ratio * (hi - lo)
        ok = self.source._dref(f"{ACT}prop_mode[{index}]", 1)
        written = self.source._dref(
            f"{ACT}prop_rotation_speed_rad_sec[{index}]", target) and ok
        if not written:
            # The write the governor listens to refused: say so once per
            # lever movement rather than discovering it from the blades.
            log.warning("prop lever %d: governor channel write failed "
                        "(mode/rad_sec, target %.0f rad/s)", index + 1, target)
        return written

    def _pitch_range(self, index):
        """The pitch stops for a prop, as the .acf publishes."""
        with self.source._lock:
            lo = self.source._values.get(f"acf_min_pitch{index}")
            hi = self.source._values.get(f"acf_max_pitch{index}")
        if lo is None or hi is None or not lo < hi:
            # A constant-speed prop's usual governed range.
            return 8.0, 45.0
        return float(lo), float(hi)

    def _pitch_use(self, index, ratio):
        """The direct blade angle a rotor collective writes under its override."""
        lo, hi = self._pitch_range(index)
        deg = lo + ratio * (hi - lo)
        return self.source._dref(f"{PITCH_USE}[{index}]", deg)

    def _main_rotor_indices(self) -> list[int]:
        if hasattr(self.source, "main_rotor_indices"):
            indices = self.source.main_rotor_indices()
            if indices:
                return list(indices)
        return [0]

    def _has_tail_rotor(self) -> bool:
        with self.source._lock:
            return any(
                int(round(val)) == 5
                for i in range(16)
                if (val := self.source._values.get(f"prop_type{i}")) is not None
            )

    def tick_prop_levers(self) -> None:
        """Re-write the lever channels while a constant-speed lever is set.

        prop_ratio sags between events -- the live Baron's read back
        ~0.85 mid-roll though written 1.0 -- so tracked positions are
        refreshed twice a second. The same pass runs the software
        governor's servo step and releases override_prop_mode: latched
        from anywhere it freezes the requested speed, which is the
        failure the rejected-takeoff watchdog kept seeing.
        """
        if not self._prop_lever_native:
            return
        now = time.monotonic()
        if now - self._prop_lever_at < 0.5:
            return
        self._prop_lever_at = now
        with self.source._lock:
            piston = int(self.source._values.get("xp_engine_type")
                         or -1) in (0, 1)
        for index, ratio in list(self._prop_lever_native.items()):
            try:
                if not piston:
                    self._write_prop_governor(index, ratio)
                self.source._dref(f"{ACT}prop_ratio[{index}]", ratio)
                self._release_heli_override(
                    self.source, "override_prop_mode")
                self._govern_prop(index, ratio)
            except Exception:
                log.debug("prop governor refresh failed", exc_info=True)

    def tick_starters(self) -> None:
        """Maintain active sustained starter cranks and release when running or expired."""
        if not self._starter_until:
            return
        now = time.monotonic()
        with self.source._lock:
            values = dict(self.source._values)
        for index, until in list(self._starter_until.items()):
            running = bool(values.get(f"running{index}", 0))
            if running or now >= until:
                self.source._dref(f"{ACT}ignition_key[{index}]", 3)
                self._starter_until.pop(index, None)
            else:
                self.source._dref(f"{ACT}ignition_key[{index}]", 4)

    def _pitch_use_all(self, ratio):
        return all(self._pitch_use(i, ratio) for i in self._main_rotor_indices())

    def _clear_axis_pending(self, axis, keep=None):
        for other, _engage, _disengage, other_axis, _threshold in MODES.values():
            if axis == other_axis and other != keep:
                self.pending.pop(other, None)

    def _mode(self, mode, on):
        status, engage, disengage, axis, threshold = mode
        source = self.source
        with source._lock:
            observed = source._values.get("control:" + status)
            if observed is None:
                return False
            current = observed >= threshold
            now = time.monotonic()
            pending = self.pending.get(status)
            if pending is not None:
                wanted, deadline = pending
                if current == wanted or now >= deadline:
                    self.pending.pop(status, None)
                else:
                    current = wanted
            if current == on:
                if on:
                    self._clear_axis_pending(axis, keep=status)
                return True
            command = engage if on else disengage
            if not source._command("sim/autopilot/" + command):
                return False
            self._clear_axis_pending(axis)
            self.pending[status] = on, now + 1.0
            return True

    def _guarded_button(self, key, observed, wanted, command) -> bool:
        """Press a possibly-toggling panel button only when the mode needs it.

        X-Plane labels several autopilot commands ``*_on`` but wires them as
        the panel button rather than an idempotent setter: a second
        ``servos_on`` while the servos are already live disconnects them,
        and ``fdir_on`` pressed in the combined FD+servo mode drops both.
        The control loop asks every tick while its telemetry catches up, so
        the readback and a short unconfirmed-command window are the guard.
        """
        now = time.monotonic()
        pending = self.pending.get(key)
        current = None if observed is None else bool(observed)
        if pending is not None:
            pending_want, deadline = pending
            if current == wanted or now >= deadline:
                self.pending.pop(key, None)
            elif pending_want == wanted:
                return True
        if current == wanted:
            return True
        if not self.source._command(command):
            return False
        self.pending[key] = wanted, now + 1.0
        return True

    def _clear_ap_pending(self) -> None:
        self.pending.pop("servos", None)
        self.pending.pop("fd_mode", None)
        for status, _engage, _disengage, _axis, _threshold in MODES.values():
            self.pending.pop(status, None)
        self._vs_dial_written = None

    def _autopilot_master(self, on: bool) -> bool:
        if not on:
            # The full-disconnect command also drops armed modes, so an
            # already-off servo readback is not proof there is nothing to
            # disconnect. Unlike the on-button, repeating it cannot engage
            # anything.
            ok = self.source._command(COMMANDS["AUTOPILOT_OFF"])
            if ok:
                self._clear_ap_pending()
            return ok
        with self.source._lock:
            observed = self.source._values.get("autopilot_mode")
        return self._guarded_button(
            "servos", observed, True, COMMANDS["AUTOPILOT_ON"])

    def _flight_director_on(self) -> bool:
        with self.source._lock:
            mode = self.source._values.get("fd_mode")
        # Wait for RREF to populate fd_mode: fdir_on toggles off when the
        # switch is actually already in combined FD+servo mode (2).
        if mode is None:
            return False
        # The cockpit switch is already in either FD-present position.
        if int(round(mode)) in (1, 2):
            self.pending.pop("fd_mode", None)
            return True
        return self._guarded_button(
            "fd_mode", 0, True, "sim/autopilot/fdir_on")

    def _autothrottle(self, mode):
        if self.source._dref(AP + "autothrottle_enabled", mode):
            self.autothrottle = mode, time.monotonic() + 1.0
            return True
        return False

    def _arm_autothrottle(self):
        with self.source._lock:
            mode = self.source._values.get("control:autothrottle")
        if self.autothrottle is not None and time.monotonic() < self.autothrottle[1]:
            mode = self.autothrottle[0]
        if mode is None:
            return False
        return True if mode >= 0 else self._autothrottle(0)

    def set_variable(self, name, value, unit=None):
        if unit is not None and str(unit).strip().lower() not in (
                "", "percent", "number", "bool", "boolean", "position", "ratio",
                "enum"):
            return False
        if name == "AUTOPILOT VERTICAL HOLD VAR":
            # The FO's capture shaping slews the demand continuously. Passing
            # every few-fpm step through is not a pilot flying the thumbwheel:
            # it is the autopilot's target being twisted under it twenty times
            # a second, and the stock X-Plane C172 answers with a pitch
            # oscillation and eventual disconnect. A real selector moves in
            # coarse steps. Keep the capture direction and every hundred-fpm
            # step, but do not rewrite the dial for noise between them.
            try:
                vs = float(value)
            except (TypeError, ValueError, OverflowError):
                return False
            last = getattr(self, "_vs_dial_written", None)
            if last is not None:
                same_side = (vs == 0.0) == (last == 0.0) and (vs >= 0.0) == (last >= 0.0)
                if same_side and abs(vs - last) < 100.0:
                    return True
            mapping = VARIABLES[name]
            path, minimum, maximum, factor = mapping
            if not minimum <= vs <= maximum:
                return False
            if self.source._dref(path, vs * factor):
                self._vs_dial_written = vs
                return True
            return False
        if name == "GPS DRIVES NAV1":
            return value in (0, 1) and self.source._dref(HSI, 2 if value else 0)
        if name == "AUTOPILOT FLIGHT DIRECTOR ACTIVE":
            if value not in (0, 1):
                return False
            if value:
                # The mode dataref is labelled writable, but the running
                # simulator does not honour the write on the custom light
                # autopilots; the explicit panel command does. It is still
                # a button, though, so it is pressed only while the switch
                # readback says the FD is absent.
                return self._flight_director_on()
            ok = self.source._command(COMMANDS["AUTOPILOT_OFF"])
            if ok:
                self._clear_ap_pending()
            return ok
        if name == "AUTOPILOT MASTER":
            return value in (0, 1) and self._autopilot_master(bool(value))
        if name == "AUTOPILOT THROTTLE ARM":
            return value in (0, 1) and (self._arm_autothrottle() if value else self._autothrottle(-1))
        if name.startswith("FUEL TANK SELECTOR:"):
            try:
                index = int(name.rsplit(":", 1)[1]) - 1
            except ValueError:
                return False
            if not (0 <= index < 16):
                return False
            # The cockpit2 selector datarefs are labelled writable but
            # the fuel system re-derives them every frame, so writes
            # silently vanish -- the live Baron cranked a full day of
            # attempts with the selector physically closed, fuel flow
            # exactly zero, because this SimConnect variable used to
            # fall through unhandled. The panel commands do move the
            # lever: the live probe opened both sides with them and the
            # engines fired within one crank window.
            side = ("control:fuel_selector_left",
                    "control:fuel_selector_right")[index % 2] \
                if getattr(self.source, "_values", None) is not None else None
            current = None
            eng_count = 1
            if getattr(self.source, "_values", None) is not None:
                with self.source._lock:
                    if side and side in self.source._values:
                        current = int(self.source._values.get(side) or 0)
                    eng_count = max(1, int(self.source._values.get("engine_count", 1) or 1))
            prefix = (
                ("sim/fuel/left_fuel_selector_", "sim/fuel/right_fuel_selector_")[index]
                if eng_count >= 2 and index in (0, 1)
                else "sim/fuel/fuel_selector_"
            )
            if value:
                pos = int(value)
                if pos in (3, 5, 11, 20):
                    return self.source._command(prefix + "rgt")
                if pos in (1, 16):
                    # Independent left/right selector systems usually have
                    # no ALL detent: the S-76 and Baron are examples. The
                    # operational equivalent of ALL/BOTH there is each
                    # engine on its own direct tank -- not both engines
                    # crossfeeding the left one because an ALL command the
                    # airframe blocks never happened.
                    if eng_count >= 2 and index in (0, 1):
                        return self.source._command(
                            prefix + ("lft" if index == 0 else "rgt"))
                    ok = self.source._command(prefix + "lft")
                    self.source._command(prefix + "all")
                    return ok
                if pos == 6:
                    return self.source._command(prefix + "ctr")
                return self.source._command(prefix + "lft")
            if current == 0:
                return True
            return self.source._command(prefix + "none")
        if name.startswith("GENERAL ENG THROTTLE LEVER POSITION:"):
            try:
                index = int(name.rsplit(":", 1)[1]) - 1
            except ValueError:
                return False
            if not (0 <= index < 16 and 0 <= value <= 100):
                return False
            self._latch_override("override_throttles")
            ok = self.source._dref(f"{THROTTLE}[{index}]", value / 100)
            # The override moves the engine's input from the lever to
            # ENGN_thro_use: write both or the handle moves and the
            # engine never hears it.
            return self._throttle_use(value / 100, index) and ok
        # The turboprop's condition lever, named as its SimConnect detents
        # (0 cut-off, 1 low idle, 2 high idle): X-Plane has no such dataref
        # because the model wires that lever to the mixture channel
        # outright, so the detent is the same lever at half its travel and
        # the write goes through the mixture path, override and all.
        if name.startswith("TURB ENG CONDITION LEVER POSITION:"):
            try:
                index = int(name.rsplit(":", 1)[1]) - 1
            except ValueError:
                return False
            if not (0 <= index < 16 and 0.0 <= value <= 2.0):
                return False
            return self.set_variable(
                f"GENERAL ENG MIXTURE LEVER POSITION:{index + 1}",
                value * 50.0)
        if name.startswith("GENERAL ENG FUEL VALVE:"):
            try:
                index = int(name.rsplit(":", 1)[1]) - 1
            except ValueError:
                return False
            if not (0 <= index < 16):
                return False
            # X-Plane has no separate jet fuel-valve actuator: the fuel
            # lever is the mixture channel on a turbine. MSFS's boolean
            # valve therefore becomes cutoff/full there, while remaining a
            # valve write on SimConnect.
            return self.set_variable(
                f"GENERAL ENG MIXTURE LEVER POSITION:{index + 1}",
                100.0 if value else 0.0)
        # The levers that are not the throttle, same 0..100 caller scale.
        # The mixture and prop levers latch their joystick override the way
        # the axes do; the cowl-flap handle has no override flag in X-Plane.
        lever = {"GENERAL ENG MIXTURE LEVER POSITION:":
                 (ACT + "mixture_ratio", "override_mixture"),
                 "GENERAL ENG PROPELLER LEVER POSITION:":
                 (ACT + "prop_ratio", "override_prop_pitch"),
                 "RECIP ENG COWL FLAP POSITION:":
                 (ACT + "cowl_flap_ratio", "")}
        for prefix, (path, flag) in lever.items():
            if name.startswith(prefix):
                try:
                    index = int(name.rsplit(":", 1)[1]) - 1
                except ValueError:
                    return False
                if not (0 <= index < 16 and 0 <= value <= 100):
                    return False
                if path == ACT + "prop_ratio":
                    with self.source._lock:
                        prop_type_raw = self.source._values.get(f"prop_type{index}")
                    prop_type = (int(round(prop_type_raw))
                                 if prop_type_raw is not None else None)
                    if prop_type == 0:
                        # A fixed-pitch propeller has no rpm lever.
                        return True
                    # override_prop_pitch stays: the software governor in
                    # _native_prop_lever latches it deliberately and owns
                    # POINT_pitch_deg_use while the lever is forward.
                    # One line per lever movement, not per tick: the live
                    # Baron lugged at 1300 rpm against coarse blades with
                    # every lever drawn forward, and the log said nothing
                    # about which channel the write had taken.
                    log.info("prop lever %d -> %.0f%% (prop_type %s)",
                             index + 1, value, prop_type)
                    return self._native_prop_lever(
                        index, value / 100, prop_type)
                if flag:
                    self._latch_override(flag)
                ok = self.source._dref(f"{path}[{index}]", value / 100)
                # Under each flag the engine's ear is the family's
                # "use" dataref, the way ENGN_thro_use is the
                # throttle's: the lever is what the cockpit draws.
                if path == ACT + "mixture_ratio":
                    ok = self.source._dref(
                        f"{MIX_USE}[{index}]", value / 100) and ok
                elif path == ACT + "cowl_flap_ratio":
                    # The actuator is only the cockpit handle; ENGN_cowl
                    # is what the engine actually cools against. Without
                    # this write the lever visibly opened while the
                    # cylinders kept the airflow they already had.
                    ok = self.source._dref(
                        f"{COWL_USE}[{index}]", value / 100) and ok
                return ok
        if name.startswith("TURB ENG IGNITION SWITCH:"):
            try:
                index = int(name.rsplit(":", 1)[1]) - 1
            except ValueError:
                return False
            if not (0 <= index < 16 and 0.0 <= value <= 2.0):
                return False
            on = 1 if value else 0
            # Keep ignition_on updated for readback and legacy models, and
            # also engage the turbine igniter actuator + continuous-ignition
            # command (engines 1-8 expose commands; 9-16 rely on the array
            # dataref). Turboprops like the XP12 King Air C90B have
            # acf/_starter_engages_igniter_on=0 and will crank without light-off
            # unless igniter_on is driven.
            ign_ok = self.source._dref(f"{ACT}ignition_on[{index}]", on)
            iter_ok = self.source._dref(f"{ACT}igniter_on[{index}]", on)
            cmd_ok = False
            if index < 8:
                verb = "on" if on else "off"
                cmd_ok = bool(self.source._command(
                    f"sim/igniters/igniter_contin_{verb}_{index + 1}"))
            return bool(ign_ok or iter_ok or cmd_ok)
        if name.startswith("GENERAL ENG ANTI ICE POSITION:"):
            try:
                index = int(name.rsplit(":", 1)[1]) - 1
            except ValueError:
                return False
            if not (0 <= index < 16):
                return False
            unit_norm = str(unit or "").strip().lower()
            if unit_norm == "percent":
                if not 0.0 <= value <= 100.0:
                    return False
                ratio = value / 100.0
            elif unit_norm in ("bool", "boolean", "position", "ratio"):
                if not 0.0 <= value <= 1.0:
                    return False
                ratio = value
            elif 0.0 <= value <= 1.0:
                ratio = value
            elif 1.0 < value <= 100.0:
                ratio = value / 100.0
            else:
                return False
            # The SimConnect variable serves carburettor heat on a piston
            # and inlet/cowl anti-ice on a turbine; the writes a model
            # does not carry are ignored, so all three go out and the
            # one that is wired answers.
            on = int(bool(ratio))
            return all([
                self.source._dref(f"{ACT}carb_heat_ratio[{index}]", ratio),
                self.source._dref(f"{ICE}ice_inlet_heat_on_per_engine[{index}]", on),
                self.source._dref(f"{ICE}cowling_thermal_anti_ice_per_engine[{index}]", on)])
        if name.startswith("PROP DEICE SWITCH:"):
            try:
                index = int(name.rsplit(":", 1)[1]) - 1
            except ValueError:
                return False
            if not (0 <= index < 16 and 0 <= value <= 1):
                return False
            on = int(bool(value))
            ok = self.source._dref(f"{ICE}ice_prop_heat_on_per_engine[{index}]", on)
            return self.source._dref(ICE + "ice_prop_heat_on", on) and ok \
                if index == 0 else ok
        if name == "STRUCTURAL DEICE SWITCH":
            on = int(bool(value))
            # Boots, bleed and TKS answer the same SimConnect switch; a
            # model carries at most one of them.
            return all([
                self.source._dref(ICE + "ice_surface_boot_on", on),
                self.source._dref(ICE + "ice_surface_hot_bleed_air_on", on),
                self.source._dref(ICE + "ice_surface_tks_on", on)])
        if name.startswith("WINDSHIELD DEICE SWITCH:"):
            try:
                index = int(name.rsplit(":", 1)[1]) - 1
            except ValueError:
                return False
            if not 0 <= index < 4:
                return False
            on = int(bool(value))
            ok = self.source._dref(f"{ICE}ice_window_heat_on_window[{index}]", on)
            return self.source._dref(ICE + "ice_window_heat_on", on) and ok \
                if index == 0 else ok
        if name == "WATER RUDDER HANDLE POSITION":
            return self.source._dref(
                "sim/cockpit2/controls/water_rudder_handle_ratio",
                max(0.0, min(1.0, float(value))),
            )
        if name == "TRANSPONDER STATE:1":
            # The SimConnect enum (0 off, 1 standby, 2 test, 3 on, 4 alt,
            # 5 ground) onto X-Plane's transponder_mode knob, whose order
            # differs (0 off, 1 stby, 2 on, 3 alt, 4 test, 5 gnd).
            mode = {0: 0, 1: 1, 2: 4, 3: 2, 4: 3, 5: 5}.get(int(value))
            if mode is None:
                return False
            return self.source._dref(
                "sim/cockpit2/radios/actuators/transponder_mode", mode)
        if name == "FLAPS HANDLE INDEX":
            with self.source._lock:
                detents = int(self.source._values.get("flap_detents", 0) or 0)
            # X-Plane's acf_flap_detents counts the stops above zero, so
            # `detents` is also the top handle index and the divisor:
            # 2 stops above zero means indices 0, 1, 2 and ratios 0, .5, 1.
            if not (detents >= 1 and 0 <= value <= detents
                    and value == int(value)):
                return False
            return self.source._dref(FLAPS, value / detents)
        mapping = VARIABLES.get(name)
        if mapping is None:
            return False
        path, minimum, maximum, factor = mapping
        if not minimum <= value <= maximum:
            return False
        if name == "AUTOPILOT MACH HOLD VAR" and not self.source._dref(AP + "airspeed_is_mach", 1):
            return False
        if name == "AUTOPILOT AIRSPEED HOLD VAR" and not self.source._dref(AP + "airspeed_is_mach", 0):
            return False
        return self.source._dref(path, value * factor)

    def send(self, name, value):
        source = self.source
        if not source.connected:
            return False
        try:
            name = name.decode("ascii") if isinstance(name, bytes) else str(name)
            value = float(value)
        except (UnicodeError, TypeError, ValueError, OverflowError):
            return False
        if not math.isfinite(value):
            return False
        if name in BUGS:
            variable, scale = BUGS[name]
            value *= scale
            if "HEADING" in variable:
                value %= 360
            return self.set_variable(variable, value)
        if name in ("AUTOPILOT_ON", "AUTOPILOT_OFF"):
            return self._autopilot_master(name == "AUTOPILOT_ON")
        if name == "PARKING_BRAKE_SET" and value in (0.0, 1.0):
            # X-Plane 12.2's brake model is hydraulic on some aircraft,
            # and on a trapped-pressure system the park_brake_set /
            # release commands are dead letters: probed live on the 12.4.4
            # Baron, neither the commands nor a write of the legacy
            # ratio ever released a brake the accumulator was holding --
            # the aeroplane then taxied at 60-80% throttle fighting its
            # own brakes and cooked the cylinders past redline. The
            # cockpit2 ratio, written directly, engages and releases
            # cleanly every time, pressure or no; that is the write the
            # commands were preferred over, and the preference was wrong.
            return source.set_variable("BRAKE PARKING POSITION", value)
        if name in ("PITOT_HEAT_ON", "PITOT_HEAT_OFF"):
            # The single heat event is the checklist's "the pitot heat",
            # not only the captain's probe: pilot, copilot and standby
            # heaters all go together where the airframe carries them.
            on = 1 if name.endswith("_ON") else 0
            ok = False
            for path in (
                    "sim/cockpit2/ice/ice_pitot_heat_on_pilot",
                    "sim/cockpit2/ice/ice_pitot_heat_on_copilot",
                    "sim/cockpit2/ice/ice_pitot_heat_on_standby",
                    "sim/cockpit/switches/pitot_heat_on",
                    "sim/cockpit/switches/pitot_heat_on2"):
                ok = source._dref(path, on) or ok
            return ok or source._command(COMMANDS[name])
        if name in ("GEAR_DOWN", "GEAR_UP"):
            # Command AND handle write together. The stock command is
            # what most airframes honour, but a custom gear model can
            # swallow it -- the validation C90 accepted the handle yet
            # flew four consecutive finals with the wheels physically
            # in the wells. The handle dataref is writable and sticks;
            # writing it directly is what the cockpit lever itself does.
            want = 1 if name == "GEAR_DOWN" else 0
            wrote = source._dref("sim/cockpit2/controls/gear_handle_down",
                                 want)
            return source._command(COMMANDS[name]) or bool(wrote)
        if name == "AP_ALT_HOLD_ARM":
            # Altitude arm is a panel button on X-Plane, not an idempotent
            # setter. Press it only while the vertical status says nothing
            # is armed or captured; 1 is armed and 2 already holds the level.
            with source._lock:
                status = source._values.get("control:altitude_hold_status")
            if status is None:
                return False
            return self._guarded_button(
                "altitude_armed", bool(status), True,
                "sim/autopilot/altitude_arm")
        if name in COMMANDS:
            return source._command(COMMANDS[name])
        # -- the hand-flown channels ----------------------------------------
        if name in ("ROTOR_AXIS_TAIL_ROTOR_SET", "AXIS_TAIL_ROTOR_SET"):
            # The helicopter tail rotor needs the flight model's own yaw
            # channel, not merely the joystick axis: the stock S76 clips
            # joystick-derived total yaw to about 0.81 while this channel
            # accepts the full travel. The pedal writes are continuous, so
            # the hardware input never gets a frame to add its own swing.
            if not -16384 <= value <= 16384:
                return False
            ratio = max(-1.0, min(1.0, value / 16383.0))
            self._latch_override("override_joystick_heading")
            self._latch_override("override_artstab")
            stick = source._dref(JSTICK + "yoke_heading_ratio", ratio)
            direct = source._dref(DIRECT_HEADING, ratio)
            return stick and direct
        if name in AXES:
            axis, flag = AXES[name]
            ratio = max(-1.0, min(1.0, value / 16383.0))
            # Latch the override first: a packet that writes the ratio
            # without it loses to the pilot's hardware the same frame.
            self._latch_override(flag)
            if "RUDDER" in name:
                # The heading axis is the one channel the roll cannot
                # lose: the joystick path alone leaves the flight
                # model's own clipping and the hardware mixer in the
                # way, and the live Baron's pedals never answered at
                # speed. The flight model's own channel is written with
                # it exactly as the rotorcraft tail rotor already is.
                stick = source._dref(JSTICK + axis, ratio)
                direct = source._dref(DIRECT_HEADING, ratio)
                return stick or direct
            if name.startswith("AXIS_CYCLIC"):
                # The stock S76's stability augmentation is additive rather
                # than transparent: a measured +0.5 cyclic input became
                # +0.75 after artstab. Meridian's liftoff loop is already
                # the attitude feedback; leaving the second loop active
                # gives the pair 1.5 times the authority each gain was
                # tuned for and couples them into the divergent pitch
                # rotation seen live. While the FO flies cyclic, the
                # cyclic is the whole input.
                self._latch_override("override_artstab")
            return source._dref(JSTICK + axis, ratio)
        if name in TRIMS:
            # No override latch: the cockpit2 trim actuators are the
            # wheel's own stops, writable beside the pilot's input.
            path, lo, hi = TRIMS[name]
            if not lo <= value <= hi:
                return False
            return source._dref(path, (value - lo) / (hi - lo) * 2.0 - 1.0)
        if name in BRAKES:
            if not -16384 <= value <= 16384:
                return False
            self._latch_override("override_toe_brakes")
            return source._dref(BRAKES[name],
                                max(0.0, min(1.0, (value + 16383.0) / 32766.0)))
        if name == "BRAKES":
            # The plain event presses both pedals together.
            self._latch_override("override_toe_brakes")
            ok = source._dref(BRAKES["AXIS_LEFT_BRAKE_SET"], 1.0)
            return source._dref(BRAKES["AXIS_RIGHT_BRAKE_SET"], 1.0) and ok
        if name in ("STEERING_SET", "AXIS_STEERING_SET"):
            if not -16384 <= value <= 16384:
                return False
            with source._lock:
                raw_limit = source._values.get("steer_deg")
            limit = steering_limit_deg(raw_limit)
            degrees = max(-1.0, min(1.0, value / 16383.0)) * limit
            self._latch_override("override_wheel_steer")
            source._dref("sim/cockpit2/controls/nosewheel_steer_on", 1)
            ok = False
            for path in STEER_DREFS:
                ok = source._dref(path, degrees) or ok
            return ok
        if name == "CENTER_AILER_RUDDER":
            # Centre the stick, then hand just those axes back: the
            # engine levers and the wheel brakes stay the FO's until the
            # handoff itself -- a stop or hold centres the yoke without
            # returning the quadrant or releasing a trapped-pressure
            # aeroplane's toe-brake hold.
            return self.center_controls()
        if name == "RELEASE_OVERRIDES":
            # The handoff's release: every latched channel back to the
            # pilot's hardware, engine levers included -- a quadrant the
            # sim keeps ignoring after the FO lets go is the worst
            # souvenir there is.
            self._release_overrides()
            return True
        # -- the rotorcraft's extra channels ---------------------------------
        if name == "AXIS_COLLECTIVE_SET":
            if not -16384 <= value <= 16384:
                return False
            # X-Plane carries the collective on the prop lever. The axis
            # is signed like a joystick's; -16383 is the floor.
            ratio = max(0.0, min(1.0, (value + 16383.0) / 32766.0))
            self._last_collective_ratio = ratio
            if self._has_tail_rotor():
                # A helicopter collective is an input, not a direct blade
                # angle. Overriding prop pitch bypasses both the model's
                # rotor governor and its collective-to-tail-rotor mixing;
                # the live S76 then had full correct pedal and still lost
                # the liftoff torque. X-Plane's documented helicopter
                # collective input is the all-engines prop handle: writing
                # only the main-rotor index moved the cockpit indication
                # without engaging the native collective path, so the live
                # S76 reached high lever/pitch indications and never lifted.
                self._release_heli_override(source, "override_prop_pitch")
                return source._dref(ACT + "prop_ratio_all", ratio)
            self._latch_override("override_prop_pitch")
            ok = source._dref(ACT + "prop_ratio_all", ratio)
            # Up on a collective is more blade angle, the prop lever's
            # other way round -- lo..hi of the rotor's own range.
            return self._pitch_use_all(ratio) and ok
        if name in ("HELICOPTER_COLLECTIVE_SET", "COLLECTIVE_SET"):
            # The named forms are unipolar, 0..16384.
            if not 0 <= value <= 16384:
                return False
            ratio = max(0.0, min(1.0, value / 16383.0))
            self._last_collective_ratio = ratio
            if self._has_tail_rotor():
                self._release_heli_override(source, "override_prop_pitch")
                return source._dref(ACT + "prop_ratio_all", ratio)
            self._latch_override("override_prop_pitch")
            ok = source._dref(ACT + "prop_ratio_all", ratio)
            return self._pitch_use_all(ratio) and ok
        if name in ("THRUST_VECTOR_SET", "NACELLE_TILT_SET", "AXIS_THRUST_VECTOR_SET"):
            if name == "AXIS_THRUST_VECTOR_SET":
                if not 0 <= value <= 16384:
                    return False
                ratio = max(0.0, min(1.0, value / 16383.0))
            else:
                if not 0.0 <= value <= 100.0:
                    return False
                ratio = float(value) / 100.0
            return source._dref("sim/cockpit2/controls/thrust_vector_ratio", ratio)
        if name == "AXIS_HELICOPTER_THROTTLE_SET":
            if not -16384 <= value <= 16384:
                return False
            # Helicopter throttles are condition levers into the model's
            # own rotor governor. Latching the override and writing
            # ENGN_thro_use bypasses that governor, which is why the live
            # S76 needed a fragile software fuel meter at all. Native input
            # is the correct integration here; fixed-wing throttles below
            # still use the override because they have no such governor.
            ratio = max(0.0, min(1.0, (value + 16383.0) / 32766.0))
            self._release_heli_override(source)
            return source._dref(THROTTLE + "_all", ratio)
        if name == "HELICOPTER_THROTTLE_SET":
            if not 0 <= value <= 16384:
                return False
            ratio = max(0.0, min(1.0, value / 16383.0))
            self._release_heli_override(source)
            return source._dref(THROTTLE + "_all", ratio)
        if name in ("HELICOPTER_THROTTLE_FULL", "HELICOPTER_THROTTLE_CUT"):
            ratio = float(name.endswith("FULL"))
            self._release_heli_override(source)
            return source._dref(THROTTLE + "_all", ratio)
        if name in ("ROTOR_GOV_SWITCH_SET", "ROTOR_GOV_SWITCH_ON",
                    "ROTOR_GOV_SWITCH_OFF"):
            if name == "ROTOR_GOV_SWITCH_SET":
                on = int(bool(value))
            else:
                on = int(name.endswith("_ON"))
            return all(
                source._dref(f"{ACT}governor_on[{i}]", on)
                for i in range(8))
        if name == "ROTOR_CLUTCH_SWITCH_SET":
            return value in (0, 1) and source._dref(
                "sim/cockpit2/switches/clutch_engage", int(value))
        if name == "ROTOR_CLUTCH_SWITCH_TOGGLE":
            with source._lock:
                cur = bool(source._values.get("rotor_clutch_active", 0))
            return source._dref("sim/cockpit2/switches/clutch_engage", 0 if cur else 1)
        if name in ("ROTOR_BRAKE", "ROTOR_BRAKE_ON", "ROTOR_BRAKE_OFF", "ROTOR_BRAKE_TOGGLE"):
            if name == "ROTOR_BRAKE":
                on = int(bool(value))
            elif name == "ROTOR_BRAKE_TOGGLE":
                with source._lock:
                    cur = bool(source._values.get("rotor_brake_active", 0))
                on = 0 if cur else 1
            else:
                on = int(name.endswith("_ON"))
            return source._dref("sim/cockpit2/switches/rotor_brake", on)
        if name == "ROTOR_BRAKE_SET":
            if not 0.0 <= value <= 100.0:
                return False
            ratio = float(value) / 100.0
            ok = source._dref("sim/cockpit2/switches/rotor_brake_ratio", ratio)
            return source._dref("sim/cockpit2/switches/rotor_brake", 1 if ratio > 0.05 else 0) and ok
        if name in ("PACK_LEFT_SET", "PACK_RIGHT_SET"):
            if value not in (0, 1):
                return False
            side = "pack_left" if name == "PACK_LEFT_SET" else "pack_right"
            return source._dref(f"sim/cockpit2/bleedair/actuators/{side}", int(value))
        # -- engine start -----------------------------------------------------
        if name in ("STARTER_SET", "TOGGLE_ALL_STARTERS"):
            if name == "TOGGLE_ALL_STARTERS" or value:
                # ignition_key sits spring-loaded at 4=starting: the write
                # buys a tick of crank, the command covers the rest. The
                # array numbers sixteen engines; the all-starters command
                # asks the sim which of them are really there.
                ok = source._command("sim/engines/engage_starters")
                return all(source._dref(f"{ACT}ignition_key[{i}]", 4)
                           for i in range(16)) and ok
            return all(source._dref(f"{ACT}ignition_key[{i}]", 3)
                       for i in range(16))
        if name.startswith("STARTER") and name.endswith("_SET"):
            try:
                index = int(name[7:-4]) - 1
            except ValueError:
                return False
            if not 0 <= index < 16:
                return False
            if value:
                # Commands.txt numbers starters one through eight only;
                # engines nine up start on the spring-loaded key write.
                # The command covers the initial crank and the key held
                # at 4 (maintained in tick_starters) keeps it engaged.
                self._starter_until[index] = time.monotonic() + 2.5
                ok = True
                if index < 8:
                    ok = source._command(f"sim/starters/engage_starter_{index + 1}")
                return source._dref(f"{ACT}ignition_key[{index}]", 4) and ok
            self._starter_until.pop(index, None)
            return source._dref(f"{ACT}ignition_key[{index}]", 3)
        # -- the rest ----------------------------------------------------------
        if name == "AP_MAX_BANK_ANGLE_SET":
            # X-Plane's bank limit is a 1..6 mode index over the model's
            # own degree steps, not an arbitrary angle: the nearest step
            # to what was asked for is what it gets.
            with source._lock:
                indexed = [
                    (i + 1, source._values.get(f"bank_angle{i}", 0))
                    for i in range(6)
                ]
            candidates = [(m, a) for m, a in indexed if a > 0]
            if not candidates:
                candidates = list(enumerate((5, 10, 15, 20, 25, 30), start=1))
            mode = min(candidates, key=lambda pair: abs(pair[1] - value))[0]
            return source._dref(AP + "bank_angle_mode", mode)
        if name in SWITCHES:
            return value in (0, 1) and source.set_variable(SWITCHES[name], value)
        for root, mode in MODES.items():
            if name in (root + "_ON", root + "_OFF"):
                if name == "AP_ALT_HOLD_OFF":
                    # Altitude hold is unusual: 1 is only armed, while the
                    # generic mode threshold treats anything under 2 as off.
                    # An armed capture still owns the future of the pitch
                    # axis -- on a visual final it levels the aeroplane high
                    # over the runway -- so both 1 and 2 need pitch-sync to
                    # release the axis before VS can fly the path.
                    with source._lock:
                        status = source._values.get("control:altitude_hold_status")
                    if status is None:
                        return False
                    if float(status or 0.0) <= 0.0:
                        self.pending.pop("alt_hold_release", None)
                        return True
                    now = time.monotonic()
                    pending = self.pending.get("alt_hold_release")
                    if pending is not None and now < pending:
                        return True
                    if not source._command("sim/autopilot/pitch_sync"):
                        return False
                    self.pending["alt_hold_release"] = now + 1.0
                    return True
                return self._mode(mode, name.endswith("_ON"))
        for root, variable in LIGHTS.items():
            if name in (root + "_ON", root + "_OFF"):
                return source.set_variable(variable, int(name.endswith("_ON")))
        if name in ("MASTER_BATTERY_SET", "BATTERY1_SET"):
            if value not in (0, 1):
                return False
            count = 8 if name == "MASTER_BATTERY_SET" else 1
            return all([source._dref(f"sim/cockpit2/electrical/battery_on[{i}]", value)
                        for i in range(count)])
        if name == "AP_NAV_SELECT_SET":
            return value in (1, 2) and source._dref(HSI, value - 1)
        if name == "AUTO_THROTTLE_ARM":
            return self._arm_autothrottle()
        if name in ("AP_AIRSPEED_ON", "AUTO_THROTTLE_DISCONNECT", "AP_AIRSPEED_OFF"):
            return self._autothrottle(1 if name == "AP_AIRSPEED_ON" else -1)
        if name in ("AP_MACH_ON", "AP_MACH_OFF"):
            on = name.endswith("_ON")
            return source._dref(AP + "airspeed_is_mach", int(on)) and (not on or self._autothrottle(1))
        if name in ("FLAPS_SET", "AXIS_FLAPS_SET", "SPOILERS_SET"):
            minimum = -16383 if name == "AXIS_FLAPS_SET" else 0
            if not minimum <= value <= 16383:
                return False
            ratio = (value - minimum) / (16383 - minimum)
            if "FLAPS" in name:
                with source._lock:
                    detents = int(source._values.get("flap_detents", 0) or 0)
                if detents >= 1:
                    top = detents
                    idx = max(0, min(top, int(math.floor(ratio * top + 0.5))))
                    ratio = idx / float(top)
            return source._dref(FLAPS if "FLAPS" in name else "sim/cockpit2/controls/speedbrake_ratio", ratio)
        if name in ("SPOILERS_ARM_ON", "SPOILERS_ARM_OFF"):
            return source._dref("sim/cockpit2/controls/speedbrake_ratio", -.5 if name.endswith("_ON") else 0)
        if name == "KOHLSMAN_SET":
            return source.set_variable("KOHLSMAN SETTING MB", value / 16)
        if name in ("THROTTLE_FULL", "THROTTLE_CUT", "THROTTLE_IDLE"):
            self._latch_override("override_throttles")
            ratio = float(name == "THROTTLE_FULL")
            ok = source._dref(THROTTLE + "_all", ratio)
            return self._throttle_use(ratio) and ok
        if name == "THROTTLE_SET":
            if not 0 <= value <= 16383:
                return False
            self._latch_override("override_throttles")
            ratio = value / 16383.0
            ok = source._dref(THROTTLE + "_all", ratio)
            return self._throttle_use(ratio) and ok
        if name.startswith("AXIS_THROTTLE") and name.endswith("_SET"):
            try:
                index = int(name[13:-4]) - 1
            except ValueError:
                return False
            if not (0 <= index < 16 and -16384 <= value <= 16384):
                return False
            self._latch_override("override_throttles")
            ratio = max(0.0, min(1.0, (value + 16383.0) / 32766.0))
            ok = source._dref(f"{THROTTLE}[{index}]", ratio)
            return self._throttle_use(ratio, index) and ok
        return False
