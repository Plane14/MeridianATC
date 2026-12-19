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

from ..sim.adapters import adapter_for

log = logging.getLogger(__name__)

# The simulator's own control scale: -16383 full negative, +16384 full
# positive, 0 centred. ELEVATOR_SET's -16K is full down, so a positive
# value here is a pull.
AXIS_MIN = -16383
AXIS_MAX = 16384


def _axis(position: float) -> int:
    """A -1..1 control position in the simulator's axis units."""
    raw = int(round(max(-1.0, min(1.0, position)) * AXIS_MAX))
    return max(AXIS_MIN, min(-AXIS_MIN, raw))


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

    @property
    def _adapter(self):
        return adapter_for(self._model, self)

    def _lvar(self, name: str, value: float) -> bool:
        """One MSFS local variable, for the add-on whose FCU is L: driven."""
        return self.write("L:" + name, float(value))

    def _xp_alias(self, attr: str):
        """The X-Plane add-on's subscribed custom value, when it answers."""
        values = getattr(self.sim, "_values", None)
        if not isinstance(values, dict):
            return None
        return values.get("alias:" + attr)

    def _engine_slots(self) -> range:
        """1-based engine slots: at least 4 (legacy multi-engine), up to max_engines."""
        cap = getattr(getattr(self.sim, "capabilities", None), "max_engines", 16) or 16
        state_count = int(getattr(getattr(self.sim, "_state", None), "engine_count", 0) or 0)
        if not state_count:
            with_lock = getattr(self.sim, "_values", None)
            if isinstance(with_lock, dict):
                state_count = int(with_lock.get("engine_count", 0) or 0)
        return range(1, max(4, min(int(cap), state_count or 4)) + 1)

    # The most a continuous axis may move per second. The original loop
    # ran four times a second and walked 0.2 a call; the control lane now
    # runs faster, so cadence must not make the aeroplane five times as
    # violent. Measuring the wall time keeps the same one-second-ish full
    # travel at every cadence.
    _AXIS_SLEW_PER_S = 0.8

    def _slewing(self, axis: bytes, position: float,
                 immediate: bool = False) -> float:
        """The demand walked toward, at most the elapsed time allows."""
        now = time.monotonic()
        prev = self._axis_pos.get(axis)
        if immediate or prev is None:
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
        self._axis_pos.clear()
        self._axis_at.clear()
        self._colimata_sent.clear()
        adapter = self._adapter
        if adapter is not None:
            adapter.reset()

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
        adapter = self._adapter
        if adapter is not None:
            res = adapter.write_system(variable, value)
            if res is not None:
                return res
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
        adapter = self._adapter
        if adapter is not None:
            res = adapter.autopilot(on)
            if res is not None:
                return res
        if on:
            # X-Plane's servos refuse to engage while its flight-director
            # mode is fully off; the FD is the mode's prerequisite, not a
            # cosmetic pair of bars. On the other sims this is the normal
            # engagement state as well.
            self.flight_director(True)
        ie = self._ie(1.0 if on else 0.0, "AUTOPILOT_AP_1", "AUTOPILOT_AP*")
        ok = self.send(b"AUTOPILOT_ON" if on else b"AUTOPILOT_OFF", 0)
        return ie or ok or self.send(b"AP_MASTER", 0)

    def flight_director(self, on: bool = True) -> bool:
        """The flight director, set rather than toggled where a variable
        or explicit event exists; ``TOGGLE_FLIGHT_DIRECTOR`` last."""
        adapter = self._adapter
        if adapter is not None:
            res = adapter.flight_director(on)
            if res is not None:
                return res
        ie = self._ie(1.0 if on else 0.0, "AUTOPILOT_FD_1_MODE", "AUTOPILOT_FD*")
        ok = self.write("AUTOPILOT FLIGHT DIRECTOR ACTIVE", 1.0 if on else 0.0)
        return ie or ok or self.send(b"TOGGLE_FLIGHT_DIRECTOR", 0)

    def yaw_damper(self, on: bool = True) -> bool:
        ie = self._ie(1.0 if on else 0.0, "AUTOPILOT_YD_BUTTON")
        return ie or self.send(b"YAW_DAMPER_ON" if on else b"YAW_DAMPER_OFF", 0)

    # -- lateral -----------------------------------------------------------

    def heading_bug(self, degrees: float) -> bool:
        """Set the heading bug WITHOUT engaging HDG hold mode."""
        adapter = self._adapter
        if adapter is not None:
            res = adapter.heading_bug(degrees)
            if res is not None:
                return bool(res)
        bug = int(round((degrees % 360.0) * AXIS_MAX / 360.0))
        ok = self.send(b"AP_HEADING_BUG_SET_EX1", bug)
        if not ok:
            ok = self.send(b"AP_HDG_VAR_SET", int(round(degrees)) % 360)
        if not ok:
            ok = self.send(b"HEADING_BUG_SET", int(round(degrees)) % 360)
        return ok

    def heading(self, degrees: float) -> bool:
        """Command a heading through the heading bug and HDG hold."""
        adapter = self._adapter
        if adapter is not None:
            res = adapter.heading(degrees)
            if res is not None:
                return bool(res)
        ie_bug = self._ie(degrees % 360.0, "AUTOPILOT_HEADING")
        ie_hold = self._ie(1.0, "AUTOPILOT_HEADING_MODE")
        ok = self.heading_bug(degrees)
        self.send(b"AP_HDG_HOLD_ON", 0)
        return ok or ie_bug or ie_hold

    def nav(self, on: bool = True) -> bool:
        """NAV1 lateral guidance: the flight plan, legs and all. A NAV
        hold with the receiver still following a VOR tracks the beacon,
        not the route -- ``GPS DRIVES NAV1`` puts the flight plan on the
        needle before the hold is asked to fly it."""
        if on:
            self.write("GPS DRIVES NAV1", 1.0)
        adapter = self._adapter
        if adapter is not None:
            res = adapter.nav(on)
            if res is not None:
                return bool(res)
        ie = self._ie(1.0 if on else 0.0, "AUTOPILOT_NAV_MODE")
        return ie or self.send(b"AP_NAV1_HOLD_ON" if on else b"AP_NAV1_HOLD_OFF", 0)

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
        adapter = self._adapter
        if adapter is not None:
            res = adapter.altitude(feet)
            if res is not None:
                return bool(res)
        self._ie(float(feet), "AUTOPILOT_ALTITUDE")
        self.send(b"AP_ALT_VAR_SET_ENGLISH", int(round(feet)))
        return True

    def alt_hold(self, on: bool = True) -> bool:
        adapter = self._adapter
        if adapter is not None:
            res = adapter.alt_hold(on)
            if res is not None:
                return bool(res)
        ie = self._ie(1.0 if on else 0.0, "AUTOPILOT_ALTITUDE_BUTTON")
        return ie or self.send(b"AP_ALT_HOLD_ON" if on else b"AP_ALT_HOLD_OFF", 0)

    def vertical_speed(self, fpm: float) -> bool:
        """A vertical-speed command, feet a minute."""
        adapter = self._adapter
        if adapter is not None:
            res = adapter.vertical_speed(fpm)
            if res is not None:
                return bool(res)
        self._ie(float(fpm), "AUTOPILOT_VERTICALSPEED")
        self.send(b"AP_VS_VAR_SET_ENGLISH", int(round(fpm)))
        return True

    def vs_hold(self, on: bool = True) -> bool:
        adapter = self._adapter
        if adapter is not None:
            res = adapter.vs_hold(on)
            if res is not None:
                return bool(res)
        ie = self._ie(1.0 if on else 0.0, "AUTOPILOT_VS_MODE")
        return ie or self.send(b"AP_VS_ON" if on else b"AP_VS_OFF", 0)

    def level_change(self, on: bool = True) -> bool:
        """The managed climb/descent: power for the profile, airspeed held."""
        adapter = self._adapter
        if adapter is not None:
            res = adapter.level_change(on)
            if res is not None:
                return bool(res)
        ie = self._ie(1.0 if on else 0.0, "AUTOPILOT_FLC_BUTTON")
        name = (b"FLIGHT_LEVEL_CHANGE_ON" if on
                else b"FLIGHT_LEVEL_CHANGE_OFF")
        return ie or self.send(name, 0)

    def att_hold(self, on: bool = True) -> bool:
        """Wing leveler with pitch hold: wings level, attitude kept."""
        return self.send(b"AP_ATT_HOLD_ON" if on else b"AP_ATT_HOLD_OFF", 0)

    def wing_leveler(self, on: bool = True) -> bool:
        return self.send(b"AP_WING_LEVELER_ON" if on else b"AP_WING_LEVELER_OFF", 0)

    def pitch_leveler(self, on: bool = True) -> bool:
        adapter = self._adapter
        if adapter is not None:
            res = adapter.pitch_leveler(on)
            if res is not None:
                return bool(res)
        return self.send(b"AP_PITCH_LEVELER_ON" if on else b"AP_PITCH_LEVELER_OFF", 0)

    def radio_altitude(self, on: bool = True) -> bool:
        return self.send(b"AP_ALT_RADIO_MODE_ON" if on else b"AP_ALT_RADIO_MODE_OFF", 0)

    # -- speed -------------------------------------------------------------

    def speed(self, knots: float) -> bool:
        """Indicated airspeed bug."""
        adapter = self._adapter
        if adapter is not None:
            res = adapter.speed(knots)
            if res is not None:
                return bool(res)
        self._ie(float(knots), "AUTOPILOT_SPEED")
        if abs(knots - round(knots)) > 0.05:
            ok = self.send(b"AP_SPD_VAR_SET_EX1", int(round(knots * 100.0)))
            if not ok:
                ok = self.send(b"AP_SPD_VAR_SET", int(round(knots)))
            return ok
        ok = self.send(b"AP_SPD_VAR_SET", int(round(knots)))
        if not ok:
            ok = self.send(b"AP_SPD_VAR_SET_EX1", int(round(knots * 100.0)))
        return True

    def airspeed_hold(self, on: bool = True) -> bool:
        adapter = self._adapter
        if adapter is not None:
            res = adapter.airspeed_hold(on)
            if res is not None:
                return bool(res)
        if on:
            controls = getattr(self.sim, "_controls", None)
            if controls is not None and hasattr(controls, "release_override"):
                controls.release_override("override_throttles")
        ie = self._ie(1.0 if on else 0.0, "AUTOPILOT_SPEEDMACH_MODE")
        return ie or self.send(b"AP_AIRSPEED_ON" if on else b"AP_AIRSPEED_OFF", 0)

    def mach_hold(self, on: bool = True) -> bool:
        adapter = self._adapter
        if adapter is not None:
            res = adapter.mach_hold(on)
            if res is not None:
                return bool(res)
        return self.send(b"AP_MACH_ON" if on else b"AP_MACH_OFF", 0)

    # -- approach ----------------------------------------------------------

    def localizer(self, on: bool = True) -> bool:
        if on:
            # The needles, not the flight plan: a GPS still driving NAV1
            # has the hold tracking legs instead of the localizer.
            self.write("GPS DRIVES NAV1", 0.0)
        adapter = self._adapter
        if adapter is not None:
            res = adapter.localizer(on)
            if res is not None:
                return bool(res)
        ie = self._ie(1.0 if on else 0.0, "AUTOPILOT_NAV_MODE")
        return ie or self.send(b"AP_LOC_HOLD_ON" if on else b"AP_LOC_HOLD_OFF", 0)

    def approach(self, on: bool = True) -> bool:
        """LOC and glideslope together, armed or engaged."""
        if on:
            # As the localizer: APR follows the CDI's source, and the
            # source is the radio, not the GPS flight plan.
            self.write("GPS DRIVES NAV1", 0.0)
        adapter = self._adapter
        if adapter is not None:
            res = adapter.approach(on)
            if res is not None:
                return bool(res)
        ie = self._ie(1.0 if on else 0.0, "AUTOPILOT_APPROACH_BUTTON")
        return ie or self.send(b"AP_APR_HOLD_ON" if on else b"AP_APR_HOLD_OFF", 0)

    # -- takeoff and go-around power ---------------------------------------

    def autothrottle_arm(self) -> bool:
        """Arm the autothrottle, once: ``AUTO_THROTTLE_ARM`` is a toggle,
        so asking twice is asking to disarm."""
        adapter = self._adapter
        if adapter is not None:
            res = adapter.autothrottle_arm()
            if res is not None:
                return res
        return self.once("autothrottle_armed", b"AUTO_THROTTLE_ARM", 0)

    def autothrottle_disconnect(self) -> bool:
        """Disconnect, explicitly: the disconnect event only ever
        switches the autothrottle off."""
        self.forget("autothrottle_armed")
        adapter = self._adapter
        if adapter is not None:
            res = adapter.autothrottle_disconnect()
            if res is not None:
                return res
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
        adapter = self._adapter
        if adapter is not None:
            res = adapter.go_around()
            if res is not None:
                return res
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
        adapter = self._adapter
        if adapter is not None:
            res = adapter.throttle(position)
            if res is not None:
                return bool(res)
        slots = self._engine_slots()
        ie = False
        for engine in slots:
            # Verified live on the C90GTX: percent domain, but the bottom
            # of the travel is beta/reverse -- inputs 0..4 drive the lever
            # negative, 6..15 is the idle plateau, 20+ the forward range.
            # Map 0..1 onto 10..100 so an idle write sits in the plateau.
            if self._ie(10.0 + position * 90.0,
                        f"C90_IE_THROTTLE_LEVER_{engine}"):
                ie = True
        ok = ie
        for engine in slots:
            name = f"GENERAL ENG THROTTLE LEVER POSITION:{engine}"
            if self.write(name, position, unit="Percent over 100") \
                    or self.write(name, position * 100.0):
                ok = True
        if ok:
            return True
        value = int(round(position * 16383.0))
        ok = self.send(b"THROTTLE_SET", value)
        # The plain per-engine events before the axis family: live probing
        # on MSFS 2024's native aircraft showed the AXIS_THROTTLE events
        # silently dead there -- the lever never moved -- while
        # THROTTLE1_SET drives it. Fire-and-forget means a dead event
        # still "sends", so the order is the whole fix.
        axis = int(round(-16383.0 + position * 32766.0))
        for engine in slots:
            if self.send(f"THROTTLE{engine}_SET".encode(), value):
                ok = True
        for engine in slots:
            if self.send(f"AXIS_THROTTLE{engine}_SET".encode(), axis):
                ok = True
        return ok

    def prop(self, position: float) -> bool:
        """The propeller levers, 0..1 of travel: 0 feathered, 1 full forward."""
        position = max(0.0, min(1.0, position))
        slots = self._engine_slots()
        ie = False
        for engine in slots:
            if self._ie(position, f"ENGINE_PROPELLER_{engine}"):
                ie = True
        ok = ie
        for engine in slots:
            name = f"GENERAL ENG PROPELLER LEVER POSITION:{engine}"
            if self.write(name, position, unit="Percent over 100") \
                    or self.write(name, position * 100.0):
                ok = True
        if ok:
            return True
        axis = int(round(-16383.0 + position * 32766.0))
        ok = self.send(b"PROP_PITCH_SET", axis)
        for engine in slots:
            if self.send(f"PROP_PITCH{engine}_SET".encode(), axis):
                ok = True
        if self.send(b"AXIS_PROPELLER_SET", axis):
            ok = True
        return ok

    def mixture(self, position: float) -> bool:
        """The mixture levers, 0..1 of travel: 0 cut-off, 1 full rich."""
        position = max(0.0, min(1.0, position))
        slots = self._engine_slots()
        ok = False
        for engine in slots:
            name = f"GENERAL ENG MIXTURE LEVER POSITION:{engine}"
            if self.write(name, position, unit="Percent over 100") \
                    or self.write(name, position * 100.0):
                ok = True
        if ok:
            return True
        value = int(round(position * 16383.0))
        ok = self.send(b"MIXTURE_SET", value)
        for engine in slots:
            if self.send(f"MIXTURE{engine}_SET".encode(), value):
                ok = True
        return ok

    def condition(self, detent: float) -> bool:
        """The condition levers, as stops: 0 cut-off, 1 low idle, 2 high idle."""
        detent = max(0.0, min(2.0, float(detent)))
        slots = self._engine_slots()
        ie = False
        for engine in slots:
            # Verified live: the input event's domain is the raw detent
            # 0/1/2 (clamped at 2.0), matching our own convention.
            if self._ie(detent, f"FUEL_{engine}_CONDITION_LEVER"):
                ie = True
        if ie:
            return True
        ok = False
        for engine in slots:
            name = f"TURB ENG CONDITION LEVER POSITION:{engine}"
            if self.write(name, detent, unit="Enum") \
                    or self.write(name, detent):
                ok = True
        if ok:
            return True
        ok = False
        for engine in slots:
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

    def _ie(self, value: float, *patterns: str) -> bool:
        """Write an aircraft-published MSFS input event, when there is one.

        MSFS 2024's native modular aircraft ignore most of the legacy
        event/simvar surface -- live probing on the default C90GTX showed
        the lights, mixture and axis-control events all silently dead --
        and publish their cockpit controls as ``B:`` input events instead.
        Where the aircraft publishes one, it is the write that actually
        lands. Where it publishes nothing -- every legacy aircraft -- the
        answer is False and the caller's own path carries on.
        """
        from ..sim.input_events import find_input_event, write_input_event
        event = find_input_event(self, *patterns)
        if not event:
            return False
        return write_input_event(self, event, value)

    # -- flight controls, for the moments the AP cannot fly -----------------

    def aileron(self, position: float, immediate: bool = False) -> bool:
        """-1 full left .. +1 full right."""
        return self.send(b"AILERON_SET",
                         _axis(self._slewing(b"AILERON", position,
                                             immediate=immediate)))

    def elevator(self, position: float, immediate: bool = False) -> bool:
        """-1 full down .. +1 full up (a pull is positive)."""
        return self.send(b"ELEVATOR_SET",
                         _axis(self._slewing(b"ELEVATOR", position,
                                             immediate=immediate)))

    def rudder(self, position: float, immediate: bool = False) -> bool:
        """-1 full left .. +1 full right; ignored where gyro controls
        are enabled, which is the pilot's own business then.

        RUDDER_SET, not the axis variant: live probing on MSFS 2024's
        native aircraft (the default C90GTI at Malaga, December 2026)
        showed every AXIS_* control event silently dead there -- aileron,
        elevator and rudder positions never moved -- while the plain
        *_SET events drive the surfaces. A roll steered through a dead
        event is the takeoff that weathercocked off the side of the
        runway at ninety knots without a single correction landing."""
        return self.send(b"RUDDER_SET",
                         _axis(self._slewing(b"RUDDER", position,
                                             immediate=immediate)))

    def offload_elevator_trim(self, elevator_cmd: float,
                              trim_now: float | None = None,
                              step_scale: float = 0.15) -> bool:
        """Gradually transfer sustained elevator stick force to pitch trim."""
        if abs(elevator_cmd) < 0.06:
            return False
        base = float(trim_now) if trim_now is not None else 0.0
        target = max(-1.0, min(1.0, base + elevator_cmd * step_scale))
        return self.trim_elevator(target)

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
        return (self.send(b"STEERING_SET", value)
                or self.send(b"AXIS_STEERING_SET", _axis(position)))

    def center_controls(self) -> bool:
        now = time.monotonic()
        for axis in (b"ELEVATOR", b"AILERON", b"RUDDER", b"STEERING"):
            self._axis_pos[axis] = 0.0
            self._axis_at[axis] = now
        ok = self.send(b"CENTER_AILER_RUDDER", 0)
        centres_pitch = bool(getattr(
            self.sim, "center_event_centres_elevator", False))
        if not ok or not centres_pitch:
            # X-Plane's translated centre event already zeroes and releases
            # the stick axes; sending the elevator there relatches its pitch
            # override frozen at zero. MSFS's own CENTER_AILER_RUDDER is
            # documented as ailerons and rudder only, so it still owes the
            # elevator its explicit centre.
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
        ie = False  # HANDLING_FLAPS probed inert at every value on the
        # C90GTX; succeeding fire-and-forget it would shadow the working
        # legacy step events below.
        if ie:
            return True
        adapter = self._adapter
        if adapter is not None:
            res = adapter.flaps(position)
            if res is not None:
                return res
        position = max(0.0, min(1.0, position))
        ok = self.send(b"FLAPS_SET", int(round(position * 16383.0)))
        if not ok:
            ok = self.send(b"AXIS_FLAPS_SET",
                           int(round(-16383.0 + position * 32766.0)))
        return ok

    def gear(self, down: bool) -> bool:
        adapter = self._adapter
        if adapter is not None:
            res = adapter.gear(down)
            if res is not None:
                return res
        ie = self._ie(1.0 if down else 0.0, "LANDING_GEAR_GEAR")
        return ie or self.send(b"GEAR_DOWN" if down else b"GEAR_UP", 0)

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
        """The cowl-flap levers, 0 closed .. 1 full open."""
        position = max(0.0, min(1.0, position))
        ok = False
        engines = range(engine, engine + 1) if engine is not None \
            else self._engine_slots()
        for index in engines:
            name = f"RECIP ENG COWL FLAP POSITION:{index}"
            if self.write(name, position * 100.0, unit="Percent") \
                    or self.write(name, position * 100.0):
                ok = True
        if ok:
            return True
        value = int(round(position * 16383.0))
        for index in engines:
            if self.send(f"COWLFLAP{index}_SET".encode(), value):
                ok = True
        return ok

    def collective(self, position_pct: float) -> bool:
        """Rotorcraft collective, 0..100%."""
        adapter = self._adapter
        if adapter is not None:
            res = adapter.collective(position_pct)
            if res is not None:
                return bool(res)
        pct = max(0.0, min(100.0, float(position_pct)))
        signed = int(round((pct / 50.0 - 1.0) * 16383.0))
        return (self.send(b"AXIS_COLLECTIVE_SET", signed)
                or self.send(b"HELICOPTER_COLLECTIVE_SET", int(round(pct * 163.83))))

    def thrust_vector(self, ratio: float) -> bool:
        """Powered-lift nacelle tilt / thrust vector, 0.0 (cruise) .. 1.0 (vertical)."""
        ratio = max(0.0, min(1.0, float(ratio)))
        adapter = self._adapter
        if adapter is not None:
            res = adapter.thrust_vector(ratio)
            if res is not None:
                return bool(res)
        return (self.write("THRUST VECTOR RATIO", ratio)
                or self.send(b"THRUST_VECTOR_SET", int(round(ratio * 100.0)))
                or self.send(b"NACELLE_TILT_SET", int(round(ratio * 100.0))))

    def rotor_clutch(self, on: bool = True) -> bool:
        return (self.send(b"ROTOR_CLUTCH_SWITCH_SET", 1 if on else 0)
                or self.write("ROTOR CLUTCH SWITCH", 1.0 if on else 0.0))

    def rotor_brake(self, on: bool = True) -> bool:
        return (self.send(b"ROTOR_BRAKE_SET", 100 if on else 0)
                or self.send(b"ROTOR_BRAKE", 1 if on else 0))

    def spoilers_arm(self, on: bool = True) -> bool:
        return self.send(b"SPOILERS_ARM_ON" if on else b"SPOILERS_ARM_OFF", 0)

    def colimata_control(self, selector: str, position: float) -> bool:
        """Operate a catalogued Colimata panel control by key or full path."""
        adapter = self._adapter
        return adapter.panel_control(selector, position) if adapter is not None else False

    # -- ground --------------------------------------------------------------

    def parking_brake(self, on: bool) -> bool:
        ie = self._ie(1.0 if on else 0.0, "LANDING_GEAR_PARKINGBRAKE")
        if ie:
            return True
        adapter = self._adapter
        if adapter is not None:
            res = adapter.parking_brake(on)
            if res is not None:
                return res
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
        # The position simvars first: MSFS 2024's native aircraft ignore
        # the AXIS brake events entirely -- live probing showed the pedal
        # positions never moving for them, while writing BRAKE LEFT/RIGHT
        # POSITION lands. Fire-and-forget means the dead events still
        # "send", so without the simvar path the step fallback below
        # never fired either and the aeroplane had no toe brakes at all.
        left = self.write("BRAKE LEFT POSITION", left_pos)             or self.write("BRAKE LEFT POSITION", left_pos * 100.0)
        right = self.write("BRAKE RIGHT POSITION", right_pos)             or self.write("BRAKE RIGHT POSITION", right_pos * 100.0)
        if not (left or right):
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

    def remove_chocks(self) -> bool:
        """Chocks off before the aeroplane moves. A source without chocks
        answers False, which is the same as never having them."""
        method = getattr(self.sim, "remove_chocks", None)
        if callable(method):
            try:
                return bool(method())
            except Exception:
                return False
        return False

    def install_chocks(self) -> bool:
        """Chocks on at the stand, where the sim knows what they are."""
        method = getattr(self.sim, "install_chocks", None)
        if callable(method):
            try:
                return bool(method())
            except Exception:
                return False
        return False

    def gpu(self, on: bool) -> bool:
        """Ground power connected or taken away, where the sim has one."""
        method = getattr(self.sim, "gpu", None)
        if callable(method):
            try:
                return bool(method(on))
            except Exception:
                return False
        return False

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
        ie = self._ie(1.0 if on else 0.0, "ELECTRICAL_BATTERY*")
        if ie:
            return True
        adapter = self._adapter
        if adapter is not None:
            res = adapter.batteries(on)
            if res is not None:
                return res
        ok = self.send(b"MASTER_BATTERY_SET", 1 if on else 0)
        return self.send(b"BATTERY1_SET", 1 if on else 0) or ok

    def avionics(self, on: bool = True) -> bool:
        ie = self._ie(1.0 if on else 0.0, "ELECTRICAL_AVIONICS*")
        if ie:
            return True
        return self.send(b"AVIONICS_MASTER_SET", 1 if on else 0)

    def pitot_heat(self, on: bool = True) -> bool:
        """Every pitot/probe heat switch, not only the pilot-side one."""
        ie = self._ie(1.0 if on else 0.0, "DEICE_PITOT*")
        if ie:
            return True
        adapter = self._adapter
        if adapter is not None:
            res = adapter.pitot_heat(on)
            if res is not None:
                return res
        value = 1.0 if on else 0.0
        ok = self.write("PITOT HEAT SWITCH:0", value)
        for index in range(1, 5):
            ok = self.write(f"PITOT HEAT SWITCH:{index}", value) or ok
        ok = self.write("PITOT HEAT SWITCH", value) or ok
        return self.send(b"PITOT_HEAT_ON" if on else b"PITOT_HEAT_OFF", 0) or ok

    def seatbelts(self, on: bool = True, current_on: bool | None = None) -> bool:
        adapter = self._adapter
        if adapter is not None:
            res = adapter.seatbelts(on)
            if res is not None:
                return res
        if current_on is None:
            state = getattr(self.sim, "_state", None)
            if state is not None and hasattr(state, "seatbelt_sign"):
                current_on = bool(state.seatbelt_sign)
        if self._ie(1.0 if on else 0.0, "INSTRUMENT_CARSWITCH_IE_SEATBELTFSB",
                    "SAFETY_SEATBELT*"):
            return True
        if self.write("CABIN SEATBELTS ALERT SWITCH", 1.0 if on else 0.0):
            return True
        if current_on is not None and bool(current_on) == bool(on):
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
        ie = self._ie(1.0 if on else 0.0, "LIGHTING_BEACON*")
        if ie:
            return True
        adapter = self._adapter
        if adapter is not None:
            res = adapter.exterior_light("beacon", on)
            if res is not None:
                return res
        return self._light("LIGHT BEACON", b"BEACON_LIGHTS", on)

    def nav_lights(self, on: bool = True) -> bool:
        ie = self._ie(1.0 if on else 0.0, "LIGHTING_NAV*")
        if ie:
            return True
        adapter = self._adapter
        if adapter is not None:
            res = adapter.exterior_light("nav", on)
            if res is not None:
                return res
        return self._light("LIGHT NAV", b"NAV_LIGHTS", on)

    def strobes(self, on: bool = True) -> bool:
        ie = self._ie(1.0 if on else 0.0, "LIGHTING_STROBE*")
        if ie:
            return True
        adapter = self._adapter
        if adapter is not None:
            res = adapter.exterior_light("strobe", on)
            if res is not None:
                return res
        return self._light("LIGHT STROBE", b"STROBES", on)

    def taxi_light(self, on: bool = True) -> bool:
        ie = self._ie(1.0 if on else 0.0, "LIGHTING_TAXI*")
        if ie:
            return True
        adapter = self._adapter
        if adapter is not None:
            res = adapter.exterior_light("taxi", on)
            if res is not None:
                return res
        return self._light("LIGHT TAXI", b"TAXI_LIGHTS", on)

    def landing_light(self, on: bool = True) -> bool:
        ie = self._ie(1.0 if on else 0.0, "LIGHTING_LANDING*")
        if ie:
            return True
        adapter = self._adapter
        if adapter is not None:
            res = adapter.exterior_light("landing", on)
            if res is not None:
                return res
        return self._light("LIGHT LANDING", b"LANDING_LIGHTS", on)

    def transponder(self, code: str) -> bool:
        """Squawk through the source's own BCD packing."""
        adapter = self._adapter
        if adapter is not None:
            res = adapter.transponder(code)
            if res is not None:
                return res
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
        adapter = self._adapter
        if adapter is not None:
            res = adapter.transponder_mode(mode)
            if res is not None:
                return res
        return False

    def anti_ice(self, on: bool = True) -> bool:
        """Engine/inlet anti-ice where the add-on owns the switches."""
        adapter = self._adapter
        if adapter is not None:
            res = adapter.anti_ice(on)
            if res is not None:
                return res
        return False

    def window_heat(self, on: bool = True) -> bool:
        """Windshield/visor heat and demist where the add-on owns them."""
        adapter = self._adapter
        if adapter is not None:
            res = adapter.window_heat(on)
            if res is not None:
                return res
        return False

    def wipers(self, mode: int, side: str = "both") -> bool:
        """Windshield wipers: 0 off, 1 slow, 2 fast."""
        adapter = self._adapter
        if adapter is not None:
            res = adapter.wipers(mode, side)
            if res is not None:
                return res
        return False

    def oxygen(self, on: bool = True) -> bool:
        """Crew oxygen supply where the add-on owns the control."""
        adapter = self._adapter
        if adapter is not None:
            res = adapter.oxygen(on)
            if res is not None:
                return res
        return False

    def brake_fans(self, on: bool = True) -> bool:
        """Brake cooling fans where the add-on owns the control."""
        adapter = self._adapter
        if adapter is not None:
            res = adapter.brake_fans(on)
            if res is not None:
                return res
        return False

    def kohlsman(self, hpa: float) -> bool:
        """The altimeter setting. ``KOHLSMAN_SET``'s value is millibars
        times 16 -- 1013.25 hPa goes in as 16212 -- so a bare 1013 would
        set 63 hPa, not "close enough"."""
        return self.send(b"KOHLSMAN_SET", int(round(hpa * 16.0)))

    def starter(self, on: bool = True, engine: int = 1) -> bool:
        ie = self._ie(1.0 if on else 0.0, f"ENGINE_STARTER_IGNITION_{engine}")
        return ie or self.send(f"STARTER{engine}_SET".encode(), 1 if on else 0)

    def all_starters(self, on: bool = True) -> bool:
        """Every engine's starter, explicit per-engine SET forms across all slots."""
        ok = False
        for engine in self._engine_slots():
            ok = self.starter(on, engine) or ok
        return ok or self.send(b"STARTER_SET", 1 if on else 0)


__all__ = ["FlightDirector", "AXIS_MAX", "AXIS_MIN"]
