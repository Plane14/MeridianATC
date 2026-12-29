"""A profile-driven aircraft adapter: control writes through the bindings of
``profile_data`` (the ported LocalTC profiles) for add-ons whose switches the
stock sim events do not move.

Covers the deterministic write kinds: L:vars (one or several comma-separated,
each written), MSFS input events by name, and encoder L:vars turned a click at
a time. The push/pull FCU input events are exposed as ``fcu_mode``. What the
profile marks ``cannot`` is left to the answer ``True`` -- handled, as a
deliberate no-op -- so the generic write never fights the add-on's own systems.
"""

from __future__ import annotations

import logging

from .base import AircraftAdapter
from .profile_data import Profile

log = logging.getLogger(__name__)


class ProfiledAdapter(AircraftAdapter):
    def __init__(self, director, profile: Profile) -> None:
        super().__init__(director)
        self.profile = profile
        self._fcu: dict[str, float] = {}

    # -- write primitives ---------------------------------------------------

    def _write_binding(self, name: str, on: bool) -> bool:
        """One boolean action through its binding; False when unbound."""
        binding = self.profile.write_for(name)
        if binding is None:
            return False
        value = binding.on if on else binding.off
        wrote = False
        if binding.lvar:
            for lvar in binding.lvar.split(","):
                lvar = lvar.strip()
                if not lvar:
                    continue
                target = lvar[2:] if lvar.upper().startswith("L:") else lvar
                wrote = self._lvar(target, value) or wrote
        if binding.input:
            wrote = self._input_event(binding.input, value) or wrote
        if binding.event:
            wrote = self._send(binding.event.encode("ascii", "replace"),
                               int(binding.value if binding.value is not None else value)) or wrote
        return wrote

    def _input_event(self, name: str, value: float) -> bool:
        """An MSFS 2024 input event (B:) by name, through the source's
        InputEventBridge where one is attached."""
        sim = self._sim
        bridge = getattr(sim, "_input_event_bridge", None) if sim is not None else None
        writer = getattr(bridge, "write", None)
        if not callable(writer):
            return False
        try:
            return bool(writer(name, float(value)))
        except Exception:
            return False

    # -- lights and signs ---------------------------------------------------

    _LIGHTS = {"beacon": "light_beacon", "strobe": "light_strobe",
               "nav": "light_nav", "logo": "light_logo", "taxi": "light_taxi",
               "landing": "light_landing", "wing": "light_wing",
               "recognition": "light_recognition"}

    def exterior_light(self, kind: str, on: bool) -> bool | None:
        action = self._LIGHTS.get(kind, f"light_{kind}")
        if self.profile.write_for(action) is not None:
            return True if self._write_binding(action, on) else None
        return None

    def seatbelts(self, on: bool) -> bool | None:
        if self.profile.write_for("seatbelt") is not None:
            return True if self._write_binding("seatbelt", on) else None
        return None

    # -- flaps ----------------------------------------------------------------

    def flaps(self, position: float) -> bool | None:
        """The flap lever by detent index, where the profile binds them."""
        detents = self.profile.detents
        if not detents:
            return None
        index = max(0, min(len(detents) - 1, round(position * (len(detents) - 1))))
        binding = self.profile.write_for(f"flaps_{index}")
        if binding is not None and binding.lvar:
            # The lever is the handle index itself ("0 up, 1, 2, 3, 4 full"),
            # not the binding's on/off pair.
            wrote = False
            for lvar in binding.lvar.split(","):
                lvar = lvar.strip()
                if lvar:
                    wrote = self._lvar(lvar.lstrip("L:"), float(index)) or wrote
            return True if wrote else None
        return None

    # -- the FCU --------------------------------------------------------------

    def _fcu_write(self, control: str, value: float) -> bool | None:
        """An FCU window (speed/heading/altitude) through the profile's encoder
        or input-event binding."""
        binding = self.profile.write_for(control)
        if binding is None:
            return None
        if binding.encoder and binding.lvar:
            # The encoder turns by how much it changes. The window is tracked
            # here from the last write the adapter made; a step is one click.
            have = self._fcu.get(control)
            if have is None:
                have = self._read_fcu(binding) or 0.0
            clicks = int(round((value - have) / max(1.0, binding.step)))
            if clicks == 0:
                return True
            if not self._lvar(binding.lvar.lstrip("L:"), clicks):
                return None
            self._fcu[control] = have + clicks * binding.step
            return True
        if binding.input:
            return True if self._input_event(binding.input, value) else None
        if binding.lvar:
            wrote = False
            for lvar in binding.lvar.split(","):
                lvar = lvar.strip()
                if lvar:
                    wrote = self._lvar(lvar.lstrip("L:"), value) or wrote
            return True if wrote else None
        return None

    def _read_fcu(self, binding) -> float:
        """The window's own reading where the profile names one."""
        if not binding.var:
            return 0.0
        reader = getattr(self._sim, "_values", None)
        if isinstance(reader, dict):
            try:
                return float(reader.get("alias:" + binding.var, 0.0) or 0.0)
            except (TypeError, ValueError):
                return 0.0
        return 0.0

    def speed(self, knots: float) -> bool | None:
        return self._fcu_write("speed", knots)

    def heading(self, degrees: float) -> bool | None:
        return self._fcu_write("heading", degrees)

    def altitude(self, feet: float) -> bool | None:
        return self._fcu_write("altitude", feet)

    def fcu_mode(self, control: str, action: str) -> bool | None:
        """Push or pull an FCU knob (managed/open), as input events."""
        binding = self.profile.write_for(f"{control}_{action}")
        if binding is not None and binding.input:
            return True if self._input_event(binding.input, 1.0) else None
        return None

    # -- what the profile says cannot be done ---------------------------------

    def autopilot(self, on: bool) -> bool | None:
        if "autopilot" in self.profile.cannot:
            return True  # handled: nothing the sim exposes moves it
        return None

    def vertical_speed(self, fpm: float) -> bool | None:
        if "vs" in self.profile.cannot:
            return True
        return None
