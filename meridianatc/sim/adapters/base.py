"""Base aircraft adapter protocol for add-on and rotorcraft/powered-lift overrides."""

from __future__ import annotations


class AircraftAdapter:
    """Base protocol for model-specific autopilot, propulsion, and system overrides.

    Methods returning ``bool | None`` follow a two-state convention:
    - Return ``True`` / ``False`` when the adapter handled the control completely
      and generic simulator events must be suppressed.
    - Return ``None`` when the adapter did nothing (or supplementary writes only)
      and the caller should proceed with generic simulator controls.
    """

    continuous_start: bool = False

    def __init__(self, director) -> None:
        self.director = director
        self._sent: dict[str, bool] = {}

    def reset(self) -> None:
        """Reset any per-flight cached adapter toggle state."""
        self._sent.clear()

    # -- source plumbing ---------------------------------------------------

    @property
    def _sim(self):
        return getattr(self.director, "sim", None)

    def _state(self):
        """The simulator's current aircraft state, when it exposes one."""
        return getattr(self._sim, "_state", None)

    def _command(self, name: str) -> bool:
        """Send one X-Plane command through the source, if it has one."""
        sender = getattr(self._sim, "_command", None)
        if not callable(sender):
            return False
        try:
            return bool(sender(name))
        except Exception:
            return False

    def _dref(self, path: str, value: float) -> bool:
        """Write one X-Plane dataref through the source."""
        writer = getattr(self._sim, "_dref", None)
        if not callable(writer):
            return False
        try:
            return bool(writer(path, float(value)))
        except Exception:
            return False

    def _send(self, event: bytes, value: int = 0) -> bool:
        """Send one simulator event through the director or the source."""
        sender = getattr(self.director, "send", None)
        if not callable(sender):
            sender = getattr(self._sim, "_send", None)
        if not callable(sender):
            return False
        try:
            return bool(sender(event, value))
        except Exception:
            return False

    def _write(self, name: str, value: float) -> bool:
        """Write one simulator variable (L:, H: or stock name)."""
        writer = getattr(self.director, "write", None)
        if not callable(writer):
            return False
        try:
            return bool(writer(name, float(value)))
        except Exception:
            return False

    def _lvar(self, name: str, value: float) -> bool:
        """Write one MSFS local variable."""
        return self._write("L:" + name, value)

    def _alias(self, attr: str):
        """Read an add-on's subscribed alias from the director or source."""
        getter = getattr(self.director, "_xp_alias", None)
        if callable(getter):
            try:
                return getter(attr)
            except Exception:
                return None
        values = getattr(self._sim, "_values", None)
        if isinstance(values, dict):
            return values.get("alias:" + attr)
        return None

    def write_system(self, variable: str, value: float) -> bool | None:
        return None

    def on_phase(self, phase_name: str, state=None) -> None:
        return None

    def ensure_systems(self, state=None, *, powered: bool = False) -> bool | None:
        return None

    def start_engines(self, state=None) -> bool | None:
        return None

    def shutdown_engines(self, state=None) -> bool | None:
        return None

    def starter(self, on: bool, engine: int) -> bool | None:
        return None

    def on_takeoff_power(self, state=None) -> bool | None:
        return None

    def on_approach(self, state=None) -> None:
        return None

    def on_rollout(self, state=None, *, reverse_on: bool = True) -> bool | None:
        return None

    def autopilot(self, on: bool) -> bool | None:
        return None

    def flight_director(self, on: bool) -> bool | None:
        return None

    def heading_bug(self, degrees: float) -> bool | None:
        return None

    def heading(self, degrees: float) -> bool | None:
        return None

    def nav(self, on: bool) -> bool | None:
        return None

    def altitude(self, feet: float) -> bool | None:
        return None

    def altitude_arm(self) -> bool | None:
        return None

    def altitude_capture_done(self, state, target: float) -> bool | None:
        """Explicit captured/holding readback for a custom vertical mode.

        ``None`` means the adapter has no authoritative answer yet and the
        caller should fall back to the simulator mode or physical gate.
        """
        return None

    def alt_hold(self, on: bool) -> bool | None:
        return None

    def vertical_speed(self, fpm: float) -> bool | None:
        return None

    def vs_hold(self, on: bool) -> bool | None:
        return None

    def level_change(self, on: bool) -> bool | None:
        return None

    def pitch_leveler(self, on: bool) -> bool | None:
        return None

    def speed(self, knots: float) -> bool | None:
        return None

    def airspeed_hold(self, on: bool) -> bool | None:
        return None

    def mach_hold(self, on: bool) -> bool | None:
        return None

    def localizer(self, on: bool) -> bool | None:
        return None

    def approach(self, on: bool) -> bool | None:
        return None

    def autothrottle_arm(self) -> bool | None:
        return None

    def autothrottle_disconnect(self) -> bool | None:
        return None

    def go_around(self) -> bool | None:
        return None

    def throttle(self, position: float) -> bool | None:
        return None

    def collective(self, position: float) -> bool | None:
        return None

    def thrust_vector(self, ratio: float) -> bool | None:
        return None

    def flaps(self, position: float) -> bool | None:
        return None

    def gear(self, down: bool) -> bool | None:
        return None

    def panel_control(self, selector: str, position: float) -> bool:
        return False

    def parking_brake(self, on: bool) -> bool | None:
        return None

    def batteries(self, on: bool) -> bool | None:
        return None

    def avionics(self, on: bool) -> bool | None:
        return None

    def pitot_heat(self, on: bool) -> bool | None:
        return None

    def seatbelts(self, on: bool) -> bool | None:
        return None

    def exterior_light(self, kind: str, on: bool) -> bool | None:
        return None

    def transponder(self, code: str) -> bool | None:
        return None

    def transponder_mode(self, mode: int) -> bool | None:
        return None

    def anti_ice(self, on: bool) -> bool | None:
        return None

    def window_heat(self, on: bool) -> bool | None:
        return None

    def wipers(self, mode: int, side: str) -> bool | None:
        return None

    def oxygen(self, on: bool) -> bool | None:
        return None

    def brake_fans(self, on: bool) -> bool | None:
        return None


__all__ = ["AircraftAdapter"]
