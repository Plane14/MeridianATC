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
