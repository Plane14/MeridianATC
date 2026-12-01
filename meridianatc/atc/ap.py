"""The First Officer's hands: every command the aeroplane is sent.

One place, so the phase machine in :mod:`meridianatc.atc.autonomous` never has
to know which of the three ways a command can reach the sim:

* **Events.** The SDK's key events (``AP_HDG_HOLD_ON``, ``GEAR_DOWN``,
  ``THROTTLE_IDLE`` ...), mapped once each and sent as a DWORD. What the
  autopilot's mode knobs and the aircraft's switches are.

* **Variables.** ``SimConnect_SetDataOnSimObject`` through
  :meth:`SimConnectSource.set_variable`, for what no event expresses: the
  throttle lever's per-cent, a control surface's position where an event
  would only step it.

* **Axes.** The ``*_SET`` control events (``ELEVATOR_SET``,
  ``AILERON_SET``, ``RUDDER_SET``), which take a position in the
  simulator's own -16383..16384 scale -- what the FO's hand-flying needs
  for the moments the autopilot cannot fly: rotation, the flare, the
  go-around's initial pitch.

Two autopilot styles, as ``immersion.autonomous_ap_mode`` sets them:

* ``managed`` -- what an airline flies: flight-level change for the climb
  and the descent (``FLIGHT_LEVEL_CHANGE_ON``), NAV for the route, APR for
  the approach, and the autothrottle where the model has one
  (``AUTO_THROTTLE_TO_GA`` for the go-around's power).

* ``direct`` -- what a light aeroplane's steam gauge AP does: heading
  hold, altitude hold, vertical speed, indicated airspeed, each set
  explicitly.

Every event name goes through :meth:`SimConnectSource._send`, which maps
it once and answers False for a name the simulator does not have, so an
aircraft or sim that lacks a mode simply keeps the previous one rather
than throwing mid-flight. Nothing here reads the state; the caller does,
and asks again next tick.
"""

from __future__ import annotations

import logging
import time

from ..sim.models import XP_READ_ALIASES

log = logging.getLogger(__name__)

# The simulator's own control scale: -16383 full negative, +16384 full
# positive, 0 centred. ELEVATOR_SET's -16K is full down, so a positive
# value here is a pull.
AXIS_MIN = -16383
AXIS_MAX = 16384


def _axis(position: float) -> int:
    """A -1..1 control position in the simulator's axis units."""
    return int(round(max(-1.0, min(1.0, position)) * AXIS_MAX))


class FlightDirector:
    """Sends the aeroplane where it is told, by the best means it has."""

    def __init__(self, sim, mode: str = "managed"):
        self.sim = sim
        self.mode = "managed" if mode == "managed" else "direct"
        # The logical modes already asked for, so a 1 Hz loop does not
        # resend what the sim already has. Cleared by ``reset`` between
        # legs; individual modes are also dropped when disengaged.
        self._sent: set[str] = set()
        # The last position each continuous axis was walked to: a
        # surface or lever that teleports between writes is a kick the
        # airframe answers with a swing of its own, in whichever sim --
        # each channel's demand is slewed to the call's step, the
        # continuous correction a hand makes.
        self._axis_pos: dict[bytes, float] = {}
        self._axis_at: dict[bytes, float] = {}
        # Toggle-driven add-ons cannot be asked blindly once a tick:
        # without a readable position the first press is remembered here,
        # so the next tick does not undo it. Once the add-on's own state
        # dataref answers, that answer wins again.
        self._colimata_sent: dict[str, bool] = {}

    @property
    def _model(self) -> str:
        return str(getattr(self.sim, "_model", "") or "")

    def _lvar(self, name: str, value: float) -> bool:
        """One MSFS local variable, for the add-on whose FCU is L: driven."""
        return self.write("L:" + name, float(value))

    def _xp_alias(self, attr: str):
        """The X-Plane add-on's subscribed custom value, when it answers."""
        values = getattr(self.sim, "_values", None)
        if not isinstance(values, dict):
            return None
        return values.get("alias:" + attr)

    def _colimata_path(self, attr: str) -> str:
        entry = XP_READ_ALIASES.get("colimata_concorde", {}).get(attr)
        return entry[0] if entry else ""

    def _colimata_write(self, attr: str, on: bool) -> bool:
        """Write one of Colimata's writable ``sw_`` switches directly.

        Only the switch-position family is a valid direct-write target:
        ``button_`` entries are the pushbuttons behind the toggle commands
        and ``lgt_`` entries are read-only lamps. X-Plane cannot tell us
        whether one fire-and-forget DREF write was accepted, so mistaking
        either of those for a writable switch would suppress the command
        that actually works.
        """
        path = self._colimata_path(attr)
        writer = getattr(self.sim, "_dref", None)
        if not path or "_sw_" not in path or not callable(writer):
            return False
        try:
            ok = bool(writer(path, 1.0 if on else 0.0))
        except Exception:
            return False
        if ok:
            self._colimata_sent[attr] = bool(on)
        return ok

    def _colimata_target(self, path: str, value: float) -> bool:
        """Write one Colimata selector window or instrument bug."""
        writer = getattr(self.sim, "_dref", None)
        if not callable(writer):
            return False
        try:
            return bool(writer(path, float(value)))
        except (TypeError, ValueError, OverflowError):
            return False

    def _colimata_toggle(self, attr: str, command: str, on: bool) -> bool:
        """Set one Colimata latching control to ``on``.

        The switch datarefs are subscribed as model aliases. A matching
        readback needs no write; a mismatch is written directly. The
        vendor's ``*_TOGGLE`` command remains the fallback for a control
        whose dataref does not accept direct writes.
        """
        current = self._xp_alias(attr)
        if current is not None and bool(current) == bool(on):
            self._colimata_sent[attr] = bool(on)
            return True
        if self._colimata_write(attr, on):
            return True
        if current is None and self._colimata_sent.get(attr) == bool(on):
            return True
        if current is None and not on and attr not in self._colimata_sent:
            # A blind "off" press on a toggle can be the press that turns
            # the mode on. Until a readback or an earlier press says the
            # mode was ever engaged, off is the safe assumption; the next
            # tick's subscription can still correct it.
            return True
        return self._colimata_press(attr, command, on)

    def _colimata_press(self, attr: str, command: str, on: bool) -> bool:
        sender = getattr(self.sim, "_command", None)
        if not callable(sender):
            return False
        try:
            ok = bool(sender(command))
        except Exception:
            return False
        if ok:
            self._colimata_sent[attr] = bool(on)
        return ok

    def _dcd_mode(self, variable: str, mode: int, on: bool = True) -> bool:
        """Set a DC Designs FCU mode variable, keeping its display in step."""
        return self._lvar(variable, mode if on else 0)

    def _dcd_write_bugs(self, *, heading=None, altitude=None, speed=None) -> None:
        if heading is not None:
            self._lvar("HDG_AP_VALUE", heading % 360.0)
        if altitude is not None:
            self._lvar("ALT_AP_VALUE", altitude)
        if speed is not None:
            self._lvar("IAS_AP_VALUE", speed)

    # The most a continuous axis may move per second. The original loop
    # ran four times a second and walked 0.2 a call; the control lane now
    # runs faster, so cadence must not make the aeroplane five times as
    # violent. Measuring the wall time keeps the same one-second-ish full
    # travel at every cadence.
    _AXIS_SLEW_PER_S = 0.8

    def _slewing(self, axis: bytes, position: float) -> float:
        """The demand walked toward, at most the elapsed time allows."""
        now = time.monotonic()
        prev = self._axis_pos.get(axis)
        if prev is None:
            pos = position
        else:
            elapsed = max(0.0, now - self._axis_at.get(axis, now))
            limit = self._AXIS_SLEW_PER_S * elapsed
            step = max(-limit, min(limit, position - prev))
            pos = prev + step
        self._axis_pos[axis] = pos
        self._axis_at[axis] = now
        return pos

    # -- plumbing ---------------------------------------------------------

    def reset(self) -> None:
        """A new leg: nothing is assumed engaged until it is asked for."""
        self._sent.clear()

    def send(self, name: bytes, value: int = 0) -> bool:
        """One event, through the source's map-once-and-probe path."""
        if self.sim is None or not getattr(self.sim, "connected", False):
            return False
        try:
            return bool(self.sim._send(name, value))
        except Exception as exc:
            self._warn_send(name, exc)
            return False

    def _warn_send(self, name, exc) -> None:
        """A failed send is worth one warning a name, not one a tick."""
        warned = getattr(self, "_send_warned", None)
        if warned is None:
            warned = self._send_warned = set()
        if name not in warned:
            warned.add(name)
            log.warning("sim event %s failed: %s", name, exc,
                        exc_info=True)

    def once(self, key: str, name: bytes, value: int = 0) -> bool:
        """An event sent at most once until ``reset`` or ``forget``."""
        if key in self._sent:
            return True
        if self.send(name, value):
            self._sent.add(key)
            return True
        return False

    def forget(self, *keys: str) -> None:
        for key in keys:
            self._sent.discard(key)

    def write(self, variable: str, value: float,
              unit: str | None = None) -> bool:
        """A sim variable, where the source can write one.

        ``unit`` is handed through where the source takes one -- the
        simulator's lever and surface variables live in named units, and
        the wrong one is a value off by a hundred.
        """
        if self._model == "colimata_concorde":
            # Checklist and weather code speaks the simulator-wide system
            # names. The Colimata aircraft does not wire those stock
            # actuators to its cockpit, so translate the system asks here
            # before they can disappear into unused X-Plane datarefs.
            from . import colimata
            name = str(variable).upper().replace("_", " ")
            base = name.rsplit(":", 1)[0] if ":" in name else name
            on = bool(value)
            if base in ("ENG ANTI ICE", "GENERAL ENG ANTI ICE POSITION"):
                return colimata.engine_anti_ice(self, on)
            if base == "WINDSHIELD DEICE SWITCH":
                return colimata.window_heat(self, on)
            if base in ("PANEL ANTI ICE SWITCH", "PITOT HEAT SWITCH"):
                return colimata.probe_heat(self, on)
            if base in ("CABIN NO SMOKING ALERT SWITCH",
                        "CABIN SEATBELTS ALERT SWITCH"):
                return colimata.signs(self, on)
            if base == "OXYGEN SWITCH":
                return colimata.oxygen(self, on)
            if base == "HYDRAULIC SWITCH":
                return colimata.hydraulic_pumps(self, on)
        if self.sim is None or not hasattr(self.sim, "set_variable"):
            return False
        try:
            if unit is None:
                return bool(self.sim.set_variable(variable, value))
            return bool(self.sim.set_variable(variable, value, unit=unit))
        except TypeError:
            try:
                return bool(self.sim.set_variable(variable, value))
            except Exception as exc:
                self._warn_send(variable, exc)
                return False
        except Exception as exc:
            self._warn_send(variable, exc)
            return False

    # -- the master --------------------------------------------------------

    def autopilot(self, on: bool = True) -> bool:
        """The AP master switch, set explicitly rather than toggled.

        ``AP_MASTER`` is a toggle: asking for "on" with the AP already
        engaged would switch it off. ``AUTOPILOT_ON``/``AUTOPILOT_OFF``
        are the explicit setters; the toggle stands as the last fallback
        for a sim that never mapped them.
        """
        if self._model == "dcd_concorde":
            self._lvar("XMLVAR_Autopilot_1_Status", 1.0 if on else 0.0)
        if self._model == "colimata_concorde":
            if on:
                if self._xp_alias("autopilot") or self._xp_alias("autopilot2"):
                    return True
                return self._colimata_toggle(
                    "autopilot", "Colimata/Concorde_FXP/AP/AP1_main_TOGGLE", True)
            ok = True
            if self._xp_alias("autopilot") or self._colimata_sent.get("autopilot"):
                ok = self._colimata_toggle(
                    "autopilot", "Colimata/Concorde_FXP/AP/AP1_main_TOGGLE", False) and ok
            if self._xp_alias("autopilot2") or self._colimata_sent.get("autopilot2"):
                ok = self._colimata_toggle(
                    "autopilot2", "Colimata/Concorde_FXP/AP/AP2_main_TOGGLE", False) and ok
            return ok
        ok = self.send(b"AUTOPILOT_ON" if on else b"AUTOPILOT_OFF", 0)
        return ok or self.send(b"AP_MASTER", 0)

    def flight_director(self, on: bool = True) -> bool:
        """The flight director, set rather than toggled where a variable
        or explicit event exists; ``TOGGLE_FLIGHT_DIRECTOR`` last."""
        if self._model == "colimata_concorde":
            return self._colimata_write("con_ap_fd1", on) or self._colimata_toggle(
                "con_ap_fd1", "Colimata/Concorde_FXP/AP/Flight_director_1", on)
        ok = self.write("AUTOPILOT FLIGHT DIRECTOR ACTIVE", 1.0 if on else 0.0)
        return ok or self.send(b"TOGGLE_FLIGHT_DIRECTOR", 0)

    def yaw_damper(self, on: bool = True) -> bool:
        return self.send(b"YAW_DAMPER_ON" if on else b"YAW_DAMPER_OFF", 0)

    # -- lateral -----------------------------------------------------------

    def heading(self, degrees: float) -> bool:
        """Command a heading through the heading bug and HDG hold.

        ``AP_HEADING_BUG_SET_EX1`` is the MSFS 2024 setter: the parameter
        is the heading scaled by 16384/360 with the slot index in [1],
        which this single-DWORD send leaves at its default. The older
        ``AP_HDG_VAR_SET`` name is tried after it for sims that still map
        it, and ``HEADING_BUG_SET`` last of all.
        """
        if self._model == "dcd_concorde":
            self._dcd_write_bugs(heading=degrees)
            self._dcd_mode("AP_LAT_MODE", 2, True)
        if self._model == "colimata_concorde":
            # Selected heading is TRK/HDG with the rotary pulled to HDG;
            # HDG HOLD only freezes the heading already being flown.
            target = round(degrees % 360.0)
            self._colimata_target(
                "Colimata/CON_AP_sw_ap1_hdg_trk_DISPLAY_i", target)
            self._colimata_target(
                "Colimata/CON_AP_sw_ap2_hdg_trk_DISPLAY_i", target)
            self._colimata_target(
                "Colimata/CON_AP_sw_ap1_hdg_trk_to_i", 1.0)
            self._colimata_target(
                "Colimata/CON_AP_sw_ap2_hdg_trk_to_i", 1.0)
            self._colimata_toggle(
                "con_ap_hdg", "Colimata/Concorde_FXP/AP/AP_HDG_hold_TOGGLE", False)
            self._colimata_toggle(
                "con_ap_trk_hdg", "Colimata/Concorde_FXP/AP/AP_TRK_HDG_TOGGLE", True)
        bug = int(round((degrees % 360.0) * AXIS_MAX / 360.0))
        ok = self.send(b"AP_HEADING_BUG_SET_EX1", bug)
        if not ok:
            ok = self.send(b"AP_HDG_VAR_SET", int(round(degrees)) % 360)
        if not ok:
            ok = self.send(b"HEADING_BUG_SET", int(round(degrees)) % 360)
        self.send(b"AP_HDG_HOLD_ON", 0)
        return ok

    def nav(self, on: bool = True) -> bool:
        """NAV1 lateral guidance: the flight plan, legs and all. A NAV
        hold with the receiver still following a VOR tracks the beacon,
        not the route -- ``GPS DRIVES NAV1`` puts the flight plan on the
        needle before the hold is asked to fly it."""
        if on:
            self.write("GPS DRIVES NAV1", 1.0)
        if self._model == "dcd_concorde":
            self._dcd_mode("AP_LAT_MODE", 7, on)
        if self._model == "colimata_concorde":
            self._colimata_toggle(
                "con_ap_ins", "Colimata/Concorde_FXP/AP/AP_INS_TOGGLE", on)
        return self.send(b"AP_NAV1_HOLD_ON" if on else b"AP_NAV1_HOLD_OFF", 0)

    def nav_source(self, index: int = 1) -> bool:
        """Which NAV receiver the holds follow (1 or 2)."""
        return self.send(b"AP_NAV_SELECT_SET", int(index))

    def bank_hold(self, on: bool = True) -> bool:
        return self.send(b"AP_BANK_HOLD_ON" if on else b"AP_BANK_HOLD_OFF", 0)

    def max_bank(self, degrees: float) -> bool:
        """The autopilot's own bank limit, degrees.

        ``AP_MAX_BANK_ANGLE_SET`` sets the angle directly, overriding the
        model's bank-mode index; the sim's answer is read back on
        ``AUTOPILOT MAX BANK``. UNVERIFIED on a running 2024 and ignored
        by models whose AP has no bank control at all -- a sim or a
        radio stack without the event answers False and nothing else
        changes, which is the failure this API asks for.
        """
        return self.send(b"AP_MAX_BANK_ANGLE_SET", int(round(degrees)))

    # -- vertical ----------------------------------------------------------

    def altitude(self, feet: float) -> bool:
        """The altitude bug, in feet (``AP_ALT_VAR_SET_ENGLISH``)."""
        if self._model == "dcd_concorde":
            self._dcd_write_bugs(altitude=feet)
        if self._model == "colimata_concorde":
            writer = getattr(self.sim, "_dref", None)
            if callable(writer):
                writer("Colimata/CON_AP_sw_ALT_select_ft_i", int(round(feet)))
        self.send(b"AP_ALT_VAR_SET_ENGLISH", int(round(feet)))
        return True

    def alt_hold(self, on: bool = True) -> bool:
        if self._model == "dcd_concorde":
            self._dcd_mode("AP_VERT_MODE", 1, on)
        if self._model == "colimata_concorde":
            if on:
                # ALT ACQ flies the selected altitude; ALT HOLD merely
                # freezes the altitude already being flown.
                self._colimata_toggle(
                    "con_ap_alt", "Colimata/Concorde_FXP/AP/AP_ALT_hold_TOGGLE", False)
                self._colimata_toggle(
                    "con_ap_alt_acq", "Colimata/Concorde_FXP/AP/AP_ALT_ACQ_TOGGLE", True)
            else:
                self._colimata_toggle(
                    "con_ap_alt_acq", "Colimata/Concorde_FXP/AP/AP_ALT_ACQ_TOGGLE", False)
                self._colimata_toggle(
                    "con_ap_alt", "Colimata/Concorde_FXP/AP/AP_ALT_hold_TOGGLE", False)
        return self.send(b"AP_ALT_HOLD_ON" if on else b"AP_ALT_HOLD_OFF", 0)

    def vertical_speed(self, fpm: float) -> bool:
        """A vertical-speed command, feet a minute."""
        if self._model == "dcd_concorde":
            self._lvar("AP_PIT_HOLD_FPM", fpm)
        if self._model == "colimata_concorde":
            self._colimata_target(
                "Colimata/CON_IP_VSI_BUG_1kft_p_min_f", fpm / 1000.0)
        self.send(b"AP_VS_VAR_SET_ENGLISH", int(round(fpm)))
        return True

    def vs_hold(self, on: bool = True) -> bool:
        if self._model == "dcd_concorde":
            self._dcd_mode("AP_VERT_MODE", 7, on)
        if self._model == "colimata_concorde":
            self._colimata_toggle(
                "con_ap_vs", "Colimata/Concorde_FXP/AP/AP_VERT_SPEED_TOGGLE", on)
        return self.send(b"AP_VS_ON" if on else b"AP_VS_OFF", 0)

    def level_change(self, on: bool = True) -> bool:
        """The managed climb/descent: power for the profile, airspeed held."""
        if self._model == "dcd_concorde":
            self._dcd_mode("AP_VERT_MODE", 5, on)
        if self._model == "colimata_concorde":
            self._colimata_toggle(
                "con_ap_max_climb", "Colimata/Concorde_FXP/AP/AP_MAX_CLIMB_TOGGLE", on)
        name = (b"FLIGHT_LEVEL_CHANGE_ON" if on
                else b"FLIGHT_LEVEL_CHANGE_OFF")
        return self.send(name, 0)

    def att_hold(self, on: bool = True) -> bool:
        """Wing leveler with pitch hold: wings level, attitude kept."""
        return self.send(b"AP_ATT_HOLD_ON" if on else b"AP_ATT_HOLD_OFF", 0)

    def wing_leveler(self, on: bool = True) -> bool:
        return self.send(b"AP_WING_LEVELER_ON" if on else b"AP_WING_LEVELER_OFF", 0)

    def pitch_leveler(self, on: bool = True) -> bool:
        if self._model == "colimata_concorde":
            self._colimata_toggle(
                "con_ap_pitch", "Colimata/Concorde_FXP/AP/AP_PITCH_hold_TOGGLE", on)
        return self.send(b"AP_PITCH_LEVELER_ON" if on else b"AP_PITCH_LEVELER_OFF", 0)

    def radio_altitude(self, on: bool = True) -> bool:
        return self.send(b"AP_ALT_RADIO_MODE_ON" if on else b"AP_ALT_RADIO_MODE_OFF", 0)

    # -- speed -------------------------------------------------------------

    def speed(self, knots: float) -> bool:
        """Indicated airspeed bug.

        The SDK documents ``AP_SPD_VAR_SET``'s value in whole knots and
        ``AP_SPD_VAR_SET_EX1``'s in hundredths of a knot -- the EX1
        variant keeps the decimal part the plain event would round
        away. Both are tried, the precise one first, because a sim
        without it should still get its 140 rather than 1.4.
        """
        if self._model == "dcd_concorde":
            self._dcd_write_bugs(speed=knots)
        if self._model == "colimata_concorde":
            self._colimata_target(
                "Colimata/CON_AP_sw_AT_knots_i", round(knots))
        self.send(b"AP_SPD_VAR_SET", int(round(knots)))
        self.send(b"AP_SPD_VAR_SET_EX1", int(round(knots * 100.0)))
        return True

    def airspeed_hold(self, on: bool = True) -> bool:
        if self._model == "dcd_concorde":
            self._dcd_mode("AP_LONG_MODE", 1, on)
        if self._model == "colimata_concorde":
            # The dialled speed is flown through the IAS hold: while the
            # aeroplane is away from it the mode is acquisition, at the
            # target the same control holds it.
            self._colimata_toggle(
                "con_ap_ias", "Colimata/Concorde_FXP/AP/AP_IAS_h_byap_TOGGLE", on)
        return self.send(b"AP_AIRSPEED_ON" if on else b"AP_AIRSPEED_OFF", 0)

    def mach_hold(self, on: bool = True) -> bool:
        if self._model == "dcd_concorde":
            self._dcd_mode("AP_LONG_MODE", 3, on)
        if self._model == "colimata_concorde":
            self._colimata_toggle(
                "con_ap_mach", "Colimata/Concorde_FXP/AP/AP_M_h_byap_TOGGLE", on)
        return self.send(b"AP_MACH_ON" if on else b"AP_MACH_OFF", 0)

    # -- approach ----------------------------------------------------------

    def localizer(self, on: bool = True) -> bool:
        if on:
            # The needles, not the flight plan: a GPS still driving NAV1
            # has the hold tracking legs instead of the localizer.
            self.write("GPS DRIVES NAV1", 0.0)
        if self._model == "dcd_concorde":
            self._dcd_mode("AP_LAT_MODE", 8, on)
        if self._model == "colimata_concorde":
            self._colimata_toggle(
                "con_ap_vorloc", "Colimata/Concorde_FXP/AP/AP_VOR_LOC_TOGGLE", on)
        return self.send(b"AP_LOC_HOLD_ON" if on else b"AP_LOC_HOLD_OFF", 0)

    def approach(self, on: bool = True) -> bool:
        """LOC and glideslope together, armed or engaged."""
        if on:
            # As the localizer: APR follows the CDI's source, and the
            # source is the radio, not the GPS flight plan.
            self.write("GPS DRIVES NAV1", 0.0)
        if self._model == "dcd_concorde":
            self._dcd_mode("AP_LAT_MODE", 9, on)
            self._dcd_mode("AP_VERT_MODE", 11, on)
        if self._model == "colimata_concorde":
            if on:
                # Concorde has no single modern APP mode: VOR/LOC is
                # lateral guidance and GLIDE is the vertical half.
                self._colimata_toggle(
                    "con_ap_trk_hdg", "Colimata/Concorde_FXP/AP/AP_TRK_HDG_TOGGLE", False)
                self._colimata_toggle(
                    "con_ap_ins", "Colimata/Concorde_FXP/AP/AP_INS_TOGGLE", False)
                self._colimata_toggle(
                    "con_ap_vorloc", "Colimata/Concorde_FXP/AP/AP_VOR_LOC_TOGGLE", True)
                self._colimata_toggle(
                    "con_ap_glide", "Colimata/Concorde_FXP/AP/AP_GLIDE_TOGGLE", True)
            else:
                self._colimata_toggle(
                    "con_ap_vorloc", "Colimata/Concorde_FXP/AP/AP_VOR_LOC_TOGGLE", False)
                self._colimata_toggle(
                    "con_ap_glide", "Colimata/Concorde_FXP/AP/AP_GLIDE_TOGGLE", False)
        return self.send(b"AP_APR_HOLD_ON" if on else b"AP_APR_HOLD_OFF", 0)

    # -- takeoff and go-around power ---------------------------------------

    def autothrottle_arm(self) -> bool:
        """Arm the autothrottle, once: ``AUTO_THROTTLE_ARM`` is a toggle,
        so asking twice is asking to disarm."""
        if self._model == "colimata_concorde":
            if self._xp_alias("con_ap_at1") or self._xp_alias("con_ap_at2"):
                return True
            return self._colimata_write("con_ap_at1", True) or self._colimata_toggle(
                "con_ap_at1", "Colimata/Concorde_FXP/AP/AT1_main_TOGGLE", True)
        return self.once("autothrottle_armed", b"AUTO_THROTTLE_ARM", 0)

    def autothrottle_disconnect(self) -> bool:
        """Disconnect, explicitly: the disconnect event only ever
        switches the autothrottle off."""
        self.forget("autothrottle_armed")
        if self._model == "colimata_concorde":
            ok = self._colimata_write("con_ap_at1", False)
            return self._colimata_write("con_ap_at2", False) or ok
        return self.send(b"AUTO_THROTTLE_DISCONNECT", 0)

    def toga(self, on: bool = True) -> bool:
        """Autothrottle takeoff/go-around mode where the model has one.

        ``AUTO_THROTTLE_TO_GA`` cycles ranges on every press, so it is
        pressed once per re-arm -- ``forget("toga")`` lets the next
        go-around press it again.
        """
        if on:
            return self.once("toga", b"AUTO_THROTTLE_TO_GA", 0)
        self.forget("toga")
        return True

    def go_around(self) -> bool:
        """The TO/GA press itself, where the model has the switch: the
        autopilot's go-around mode and the autothrottle's, together."""
        if self._model == "dcd_concorde":
            self._dcd_mode("AP_LAT_MODE", 11, True)
            self._dcd_mode("AP_VERT_MODE", 13, True)
            self._dcd_mode("AP_LONG_MODE", 10, True)
        if self._model == "colimata_concorde":
            # Go-around is the momentary mode press, not a latching
            # selector left held down.
            sender = getattr(self.sim, "_command", None)
            if callable(sender) and sender(
                    "Colimata/Concorde_FXP/AP/AP_GO_AROUND_TOGGLE"):
                return True
        return self.toga(True)

    def throttle(self, position: float) -> bool:
        """The thrust levers, 0..1 of travel: 0 idle, 1 takeoff. Every
        engine's lever variable first -- a twin whose second lever was
        never written runs at whatever the pilot left it -- the shared
        axis event after it, so a model that takes the variables does
        not also get the event's step."""
        # Throttle callers rate-limit in time, not per frame: a fixed
        # per-call step here made the same lever move several times faster
        # on a fast control loop and slammed a turboprop's fuel unit.
        position = max(0.0, min(1.0, position))
        if self._model == "colimata_concorde":
            # The stock actuator alone leaves Colimata's own quadrant at
            # idle; move the panel levers too, then keep the stock writes
            # below for the engine channel X-Plane does honour.
            from . import colimata
            colimata.throttles(self, position)
        ok = False
        for engine in range(1, 5):
            # The simulator's lever variable is "Percent over 100" --
            # the same fraction this method takes, so that unit is asked
            # for first. A source without named units (X-Plane's table
            # takes the 0..100 it always did) answers False and gets the
            # percent value it expects. Guessing the scale got a 0.57
            # lever read back as 5700% and the engine pinned to the
            # stop on every taxi call.
            name = f"GENERAL ENG THROTTLE LEVER POSITION:{engine}"
            if self.write(name, position, unit="Percent over 100") \
                    or self.write(name, position * 100.0):
                ok = True
        if ok:
            return True
        # ``AXIS_THROTTLE_SET`` puts the engine index in parameter [0],
        # which a one-DWORD send cannot reach -- the value would land in
        # the index slot. ``THROTTLE_SET``'s single value is the right
        # shape here; the numbered axes cover a model that takes only
        # per-engine commands -- and those axes are signed like a
        # joystick's, where the unipolar value asks 50% for idle.
        value = int(round(position * 16383.0))
        ok = self.send(b"THROTTLE_SET", value)
        axis = int(round(-16383.0 + position * 32766.0))
        for engine in range(1, 5):
            if self.send(f"AXIS_THROTTLE{engine}_SET".encode(), axis):
                ok = True
        return ok

    def prop(self, position: float) -> bool:
        """The propeller levers, 0..1 of travel: 0 feathered, 1 full
        forward. Written the way the throttles are -- every engine's
        lever variable, so a twin whose second prop was left at low
        pitch follows the first instead of governing that engine to a
        propeller that cannot make power. A model that takes no lever
        variable gets the events, like the throttles' fallback: without
        them the prop levers stay wherever the pilot's quadrant is
        parked and the engines make no thrust anyone can taxi on."""
        position = max(0.0, min(1.0, position))
        ok = False
        for engine in range(1, 5):
            name = f"GENERAL ENG PROPELLER LEVER POSITION:{engine}"
            if self.write(name, position, unit="Percent over 100") \
                    or self.write(name, position * 100.0):
                ok = True
        if ok:
            return True
        # The prop events are signed like the stick's axes: -16383 the
        # floor, +16383 full forward. At full forward -- the only place
        # a prop lever is ever asked to go -- either scale ends at the
        # same stop.
        axis = int(round(-16383.0 + position * 32766.0))
        ok = self.send(b"PROP_PITCH_SET", axis)
        for engine in range(1, 5):
            if self.send(f"PROP_PITCH{engine}_SET".encode(), axis):
                ok = True
        if self.send(b"AXIS_PROPELLER_SET", axis):
            ok = True
        return ok

    def mixture(self, position: float) -> bool:
        """The mixture levers, 0..1 of travel: 0 cut-off, 1 full rich.
        Every engine -- writing only the first leaves a twin's second
        engine on whatever the pilot's quadrant last said. The events
        stand under the variables for the same reason the throttle's
        do: a lever the variable cannot reach still has to move."""
        position = max(0.0, min(1.0, position))
        ok = False
        for engine in range(1, 5):
            name = f"GENERAL ENG MIXTURE LEVER POSITION:{engine}"
            if self.write(name, position, unit="Percent over 100") \
                    or self.write(name, position * 100.0):
                ok = True
        if ok:
            return True
        # ``MIXTURE_SET`` and its numbered forms take 0..16383.
        value = int(round(position * 16383.0))
        ok = self.send(b"MIXTURE_SET", value)
        for engine in range(1, 5):
            if self.send(f"MIXTURE{engine}_SET".encode(), value):
                ok = True
        return ok

    def condition(self, detent: float) -> bool:
        """The condition levers, as stops: 0 cut-off, 1 low idle, 2
        high idle -- the turboprop's third lever, fuel cock and idle
        speed select in one handle.

        Every engine, the way the throttles and mixtures do it: a twin
        whose second lever was left at cut-off starves the engine the
        first lever just started. The variable is an enum on the sims
        that publish it; where it does not reach the lever -- add-ons
        that drive it through their own variables, or models whose
        mixture channel doubles as the condition lever -- the fallbacks
        do the work the stop itself does: the fuel valve carries the
        cut-off edge, and a full-rich mixture write is high idle on the
        models where the red knob is the lever."""
        detent = max(0.0, min(2.0, float(detent)))
        ok = False
        for engine in range(1, 5):
            name = f"TURB ENG CONDITION LEVER POSITION:{engine}"
            if self.write(name, detent, unit="Enum") \
                    or self.write(name, detent):
                ok = True
        if ok:
            return True
        ok = False
        for engine in range(1, 5):
            if self.send(f"SET_FUEL_VALVE_ENG{engine}".encode(),
                         1 if detent > 0 else 0):
                ok = True
        return self.mixture(detent / 2.0) or ok

    def throttle_idle(self) -> bool:
        return self.throttle(0.0)

    def throttle_cut(self) -> bool:
        ok = self.throttle(0.0)
        self.send(b"THROTTLE_CUT", 0)
        return ok

    def takeoff_power(self) -> bool:
        """Full forward, once per re-arm: ``THROTTLE_FULL`` re-reads the
        throttle ranges on every press on the models that honour it, and
        a 4 Hz loop would keep re-flooring the levers."""
        return self.once("takeoff_power", b"THROTTLE_FULL", 0)

    # -- flight controls, for the moments the AP cannot fly -----------------

    def aileron(self, position: float) -> bool:
        """-1 full left .. +1 full right."""
        return self.send(b"AILERON_SET",
                         _axis(self._slewing(b"AILERON", position)))

    def elevator(self, position: float) -> bool:
        """-1 full down .. +1 full up (a pull is positive)."""
        return self.send(b"ELEVATOR_SET",
                         _axis(self._slewing(b"ELEVATOR", position)))

    def rudder(self, position: float) -> bool:
        """-1 full left .. +1 full right; ignored where gyro controls
        are enabled, which is the pilot's own business then."""
        return self.send(b"AXIS_RUDDER_SET",
                         _axis(self._slewing(b"RUDDER", position)))

    def trim_elevator(self, position: float) -> bool:
        """-1 full nose-down .. +1 full nose-up.

        ``AXIS_ELEV_TRIM_SET`` is the bipolar form both SDK eras
        document; the named ``ELEVATOR_TRIM_SET`` is the legacy
        unipolar 0..16383 event, kept as the fallback. A positive value
        trims the nose up -- the convention the sims' indicators and
        this app's yoke demand share, so unlike a yoke write the value
        is not turned round at the wire.
        """
        position = max(-1.0, min(1.0, position))
        return (self.send(b"AXIS_ELEV_TRIM_SET",
                          int(round(position * 16383.0)))
                or self.send(b"ELEVATOR_TRIM_SET",
                             int(round((position + 1.0) * 8191.5))))

    def trim_aileron(self, position: float) -> bool:
        """-1 full left .. +1 full right.

        The trim's own percent variable is the settable path; the
        event the SimConnect ABI names takes -100..100, not the 16K
        scale the surfaces use, and the X-Plane link translates that
        for its own actuators.
        """
        position = max(-1.0, min(1.0, position))
        value = int(round(position * 100.0))
        return (self.write("AILERON TRIM PCT", position * 100.0,
                           unit="Percent")
                or self.send(b"AILERON_TRIM_SET", value))

    def trim_rudder(self, position: float) -> bool:
        """-1 full left .. +1 full right, same percent plumbing as the
        aileron trim."""
        position = max(-1.0, min(1.0, position))
        value = int(round(position * 100.0))
        return (self.write("RUDDER TRIM PCT", position * 100.0,
                           unit="Percent")
                or self.send(b"RUDDER_TRIM_SET", value))

    def steering(self, position: float) -> bool:
        """The nosewheel, -1 full left .. +1 full right.

        Rudder alone cannot turn a stopped aeroplane: on most singles
        the nosewheel is steered by ``STEERING_SET`` (-16383..16383),
        not by the rudder axis -- which is why taxi tracks wandered.
        """
        position = self._slewing(b"STEERING", position)
        value = int(round(max(-1.0, min(1.0, position)) * 16383.0))
        ok = self.send(b"STEERING_SET", value)
        return self.send(b"AXIS_STEERING_SET", _axis(position)) or ok

    def center_controls(self) -> bool:
        ok = self.send(b"CENTER_AILER_RUDDER", 0)
        self.send(b"ELEVATOR_SET", 0)
        return ok

    # -- configuration ------------------------------------------------------

    def flaps(self, position: float) -> bool:
        """Flap handle, 0 retracted .. 1 full, nearest detent.

        ``FLAPS_SET`` takes 0..16383 up-to-down; the signed axis event
        ``AXIS_FLAPS_SET`` (-16383 up .. +16383 down) is the fallback,
        and the old code's unsigned value left the retracted end of it
        sitting at mid-flap.
        """
        if self._model == "colimata_concorde":
            # Concorde has no flaps. The profile's flap numbers are nose
            # positions: 0 retracted is visor up / nose up in cruise,
            # takeoff is visor down / nose 5°, landing is nose 12.5°.
            from . import colimata
            return colimata.nose_for_flap_position(self, position)
        position = max(0.0, min(1.0, position))
        ok = self.send(b"FLAPS_SET", int(round(position * 16383.0)))
        if not ok:
            ok = self.send(b"AXIS_FLAPS_SET",
                           int(round(-16383.0 + position * 32766.0)))
        return ok

    def gear(self, down: bool) -> bool:
        if self._model == "colimata_concorde":
            # The plugin publishes explicit up/down commands, which
            # cannot be misread as a toggle the way the stock events can.
            from . import colimata
            if colimata.gear(self, down):
                return True
        return self.send(b"GEAR_DOWN" if down else b"GEAR_UP", 0)

    def gear_set(self, position: float) -> bool:
        """``GEAR_SET`` takes 0 up or 1 down, not an axis value: the old
        ``position * 16384`` asked the gear for position 16384, which no
        gear understands. Callers pass a fraction; the handle is binary.
        """
        return self.send(b"GEAR_SET", 1 if position >= 0.5 else 0)

    def spoilers(self, position: float) -> bool:
        """Speedbrake handle, 0 retracted .. 1 deployed
        (``SPOILERS_SET``: 0..16383)."""
        position = max(0.0, min(1.0, position))
        return self.send(b"SPOILERS_SET", int(round(position * 16383.0)))

    def cowl_flaps(self, position: float, engine: int | None = None) -> bool:
        """The cowl-flap levers, 0 closed .. 1 full open.

        Per-engine ``RECIP ENG COWL FLAP POSITION:n`` percent first --
        the variable exists only on air-cooled piston models that carry
        the levers, which is exactly the set the caller wants to reach --
        then the ``COWLFLAPn_SET`` axis events (0..16383) for a model
        that maps only those. ``engine=None`` writes all four lever
        slots; a model with fewer engines ignores the rest.
        """
        position = max(0.0, min(1.0, position))
        ok = False
        engines = range(engine, engine + 1) if engine is not None \
            else range(1, 5)
        for index in engines:
            name = f"RECIP ENG COWL FLAP POSITION:{index}"
            # MSFS publishes this one in Percent -- unlike the throttle
            # levers' Percent over 100 -- so half-open is 50, not 0.5.
            if self.write(name, position * 100.0, unit="Percent") \
                    or self.write(name, position * 100.0):
                ok = True
        if ok:
            return True
        value = int(round(position * 16383.0))
        engines = range(engine, engine + 1) if engine is not None \
            else range(1, 5)
        for index in engines:
            if self.send(f"COWLFLAP{index}_SET".encode(), value):
                ok = True
        return ok

    def spoilers_arm(self, on: bool = True) -> bool:
        return self.send(b"SPOILERS_ARM_ON" if on else b"SPOILERS_ARM_OFF", 0)

    def colimata_control(self, selector: str, position: float) -> bool:
        """Operate a catalogued Colimata panel control by key or full path."""
        if self._model != "colimata_concorde":
            return False
        from . import colimata
        return colimata.panel_control(self, selector, position)

    # -- ground --------------------------------------------------------------

    def parking_brake(self, on: bool) -> bool:
        if self._model == "colimata_concorde":
            from . import colimata
            if colimata.parking_brake(self, on):
                return True
        return self.send(b"PARKING_BRAKE_SET", 1 if on else 0)

    def brakes(self, position: float) -> bool:
        """The toe brakes, 0 released .. 1 held hard.

        ``BRAKES_LEFT``/``BRAKES_RIGHT`` are step events -- they take no
        value, so the old axis-style ``16384`` was noise and the brakes
        stayed wherever they happened to be. The absolute positions go
        through ``AXIS_LEFT_BRAKE_SET``/``AXIS_RIGHT_BRAKE_SET``
        (-16383 released .. +16383 full), and where a model maps neither
        the plain ``BRAKES`` event at least presses both together.
        """
        position = max(0.0, min(1.0, position))
        return self.brakes_split(position, position)

    def brakes_split(self, left_pos: float, right_pos: float) -> bool:
        """The toe brakes, independently -- differential braking.

        0 released .. 1 held hard on each pedal. Equal demands are what
        :meth:`brakes` already does; the split exists for the work only
        one wheel can do: a castered tailwheel's tight turn is flown on
        the inside brake, and a correction on rollout wants one pedal,
        not both (meridianatc.atc.tailwheel.brake_assist).
        """
        left_pos = max(0.0, min(1.0, left_pos))
        right_pos = max(0.0, min(1.0, right_pos))
        left = self.send(b"AXIS_LEFT_BRAKE_SET",
                         int(round(-16383.0 + left_pos * 32766.0)))
        right = self.send(b"AXIS_RIGHT_BRAKE_SET",
                          int(round(-16383.0 + right_pos * 32766.0)))
        if not (left or right):
            # No absolute brake axes: a hold can still be asked for by
            # stepping, which is better than rolling through the stop.
            for _ in range(0 if max(left_pos, right_pos) < 0.5 else 6):
                self.send(b"BRAKES", 0)
        return left or right

    def pushback(self, direction="straight", heading=None) -> bool:
        """Start the tug, nose-left/nose-right where the source knows how."""
        start = getattr(self.sim, "pushback", None)
        if callable(start):
            try:
                return bool(start(direction=direction, heading=heading))
            except TypeError:
                # A scripted or older source with the zero-argument surface
                # still owes the straight push rather than no push at all.
                try:
                    return bool(start())
                except Exception:
                    return False
            except Exception:
                return False
        return self.send(b"TOGGLE_PUSHBACK", 0)

    def pushback_stop(self) -> bool:
        """Let the tug go. A source with a push that lets go on its own
        has no stop to send and answers False; where the push is
        open-ended the source's own method ends it -- SimConnect's
        ``TOGGLE_PUSHBACK`` sent again, X-Plane's command below."""
        stop = getattr(self.sim, "pushback_stop", None)
        if callable(stop):
            try:
                return bool(stop())
            except Exception:
                log.debug("the simulator refused the pushback stop",
                          exc_info=True)
                return False
        return self.send(b"PUSHBACK_STOP", 0)

    # -- electrics and switches ------------------------------------------------

    def battery(self, on: bool = True) -> bool:
        """Every battery, the all-units setter first so a second bus
        is not left dead where the model has one."""
        if self._model == "colimata_concorde":
            from . import colimata
            if colimata.batteries(self, on):
                return True
        ok = self.send(b"MASTER_BATTERY_SET", 1 if on else 0)
        return self.send(b"BATTERY1_SET", 1 if on else 0) or ok

    def avionics(self, on: bool = True) -> bool:
        return self.send(b"AVIONICS_MASTER_SET", 1 if on else 0)

    def pitot_heat(self, on: bool = True) -> bool:
        """Every pitot/probe heat switch, not only the pilot-side one."""
        if self._model == "colimata_concorde":
            from . import colimata
            if colimata.probe_heat(self, on):
                return True
        value = 1.0 if on else 0.0
        ok = self.write("PITOT HEAT SWITCH:0", value)
        for index in range(1, 5):
            ok = self.write(f"PITOT HEAT SWITCH:{index}", value) or ok
        ok = self.write("PITOT HEAT SWITCH", value) or ok
        return self.send(b"PITOT_HEAT_ON" if on else b"PITOT_HEAT_OFF", 0) or ok

    def seatbelts(self, on: bool = True) -> bool:
        if self._model == "colimata_concorde":
            from . import colimata
            if colimata.signs(self, on):
                return True
        return self.send(b"CABIN_SEATBELTS_ALERT_SWITCH_TOGGLE", 0)

    def _light(self, variable: str, root: bytes, on: bool) -> bool:
        """Every circuit of one exterior light, not only the first.

        The MSFS electrical model indexes light circuits per type; index
        zero addresses all of them where the model is new enough, with
        the numbered writes covering the legacy indexing. X-Plane maps
        the unindexed SimConnect name onto its own switch path (and, for
        landing lights, the sixteen-way array) in ``XPlaneSource``. The
        explicit event remains the fallback for models whose switches are
        only event-driven.
        """
        value = 1.0 if on else 0.0
        ok = self.write(f"{variable}:0", value)
        for index in range(1, 17):
            ok = self.write(f"{variable}:{index}", value) or ok
        ok = self.write(variable, value) or ok
        return self.send(root + (b"_ON" if on else b"_OFF"), 0) or ok

    def beacon(self, on: bool = True) -> bool:
        if self._model == "colimata_concorde":
            from . import colimata
            if colimata.exterior_light(self, "beacon", on):
                return True
        return self._light("LIGHT BEACON", b"BEACON_LIGHTS", on)

    def nav_lights(self, on: bool = True) -> bool:
        if self._model == "colimata_concorde":
            from . import colimata
            if colimata.exterior_light(self, "nav", on):
                return True
        return self._light("LIGHT NAV", b"NAV_LIGHTS", on)

    def strobes(self, on: bool = True) -> bool:
        # Concorde's anti-collision light is the high-intensity white
        # flashing light; the plugin does not model a separate wingtip
        # strobe switch, so use the anti-collision control for the
        # simulator-facing strobe ask.
        if self._model == "colimata_concorde":
            from . import colimata
            if colimata.exterior_light(self, "beacon", on):
                return True
        return self._light("LIGHT STROBE", b"STROBES", on)

    def taxi_light(self, on: bool = True) -> bool:
        if self._model == "colimata_concorde":
            from . import colimata
            if colimata.exterior_light(self, "taxi", on):
                return True
        return self._light("LIGHT TAXI", b"TAXI_LIGHTS", on)

    def landing_light(self, on: bool = True) -> bool:
        if self._model == "colimata_concorde":
            from . import colimata
            if colimata.exterior_light(self, "landing", on):
                return True
        return self._light("LIGHT LANDING", b"LANDING_LIGHTS", on)

    def transponder(self, code: str) -> bool:
        """Squawk through the source's own BCD packing."""
        if self._model == "colimata_concorde":
            from . import colimata
            if colimata.transponder(self, code=code):
                return True
        if hasattr(self.sim, "set_squawk"):
            try:
                return bool(self.sim.set_squawk(code))
            except Exception:
                log.debug("the simulator refused squawk %s", code,
                          exc_info=True)
                return False
        return False

    def transponder_mode(self, mode: int) -> bool:
        """Transponder mode on models whose panel is not the stock radio."""
        if self._model == "colimata_concorde":
            from . import colimata
            return colimata.transponder(self, mode=mode)
        return False

    def anti_ice(self, on: bool = True) -> bool:
        """Engine/inlet anti-ice where the add-on owns the switches."""
        if self._model == "colimata_concorde":
            from . import colimata
            return colimata.engine_anti_ice(self, on)
        return False

    def window_heat(self, on: bool = True) -> bool:
        """Windshield/visor heat and demist where the add-on owns them."""
        if self._model == "colimata_concorde":
            from . import colimata
            return colimata.window_heat(self, on)
        return False

    def wipers(self, mode: int, side: str = "both") -> bool:
        """Windshield wipers: 0 off, 1 slow, 2 fast."""
        if self._model == "colimata_concorde":
            from . import colimata
            return colimata.wipers(self, mode, side)
        return False

    def oxygen(self, on: bool = True) -> bool:
        """Crew oxygen supply where the add-on owns the control."""
        if self._model == "colimata_concorde":
            from . import colimata
            return colimata.oxygen(self, on)
        return False

    def brake_fans(self, on: bool = True) -> bool:
        """Brake cooling fans where the add-on owns the control."""
        if self._model == "colimata_concorde":
            from . import colimata
            return colimata.brake_fans(self, on)
        return False

    def kohlsman(self, hpa: float) -> bool:
        """The altimeter setting. ``KOHLSMAN_SET``'s value is millibars
        times 16 -- 1013.25 hPa goes in as 16212 -- so a bare 1013 would
        set 63 hPa, not "close enough"."""
        return self.send(b"KOHLSMAN_SET", int(round(hpa * 16.0)))

    def starter(self, on: bool = True, engine: int = 1) -> bool:
        return self.send(f"STARTER{engine}_SET".encode(), 1 if on else 0)

    def all_starters(self, on: bool = True) -> bool:
        """Every engine's starter, the explicit ``SET`` forms only:
        ``TOGGLE_ALL_STARTERS`` would flip a starter already cranking
        back off as readily as it turns stopped ones on -- never a
        fallback for a start that has to hold. The per-engine names
        carry the ask because ``STARTER_SET``, the old all-engines
        name, is not on every simulator; it stays as the last resort
        for a sim that has only the generic."""
        ok = False
        for engine in range(1, 5):
            ok = self.starter(on, engine) or ok
        return ok or self.send(b"STARTER_SET", 1 if on else 0)


__all__ = ["FlightDirector", "AXIS_MAX", "AXIS_MIN"]
