"""Airbus family adapters (FBW A32NX/A380X, Fenix, ToLiss, iniBuilds, MAD A320)."""

from __future__ import annotations

from .base import AircraftAdapter


class AirbusAdapter(AircraftAdapter):
    """Best-effort adapter hooks for Airbus study-level add-ons across MSFS & X-Plane."""

    def __init__(self, director, model: str = "") -> None:
        super().__init__(director)
        self.model = model

    def seatbelts(self, on: bool) -> bool | None:
        # Verified in FBW A380_COCKPIT.xml: 0=ON, 1=AUTO, 2=OFF (inverted 3-pos enum).
        if self.model == "fbw_a380x":
            if self.director.write(
                "L:XMLVAR_SWITCH_OVHD_INTLT_SEATBELT_Position",
                0.0 if on else 2.0,
            ):
                return True
        elif self.model in ("fbw_a32nx", "mad_a320") and self.director.write(
            "CABIN SEATBELTS ALERT SWITCH", 1.0 if on else 0.0
        ):
            return True
        return None

    def ensure_systems(self, state=None, *, powered: bool = False) -> bool | None:
        if self.model in ("fbw_a32nx", "fbw_a380x"):
            self.director.write("L:A32NX_OVHD_ELEC_BAT_1_PB_IS_AUTO", 1.0)
            if self.model == "fbw_a380x":
                self.director.write("L:A32NX_OVHD_ELEC_BAT_ESS_PB_IS_AUTO", 1.0)
                self.director.write("L:A32NX_OVHD_ELEC_BAT_2_PB_IS_AUTO", 1.0)
                self.director.write("L:A32NX_OVHD_ELEC_BAT_APU_PB_IS_AUTO", 1.0)
                self.director.write("L:A32NX_OVHD_COND_PACK_1_PB_IS_ON", 1.0)
                self.director.write("L:A32NX_OVHD_COND_PACK_2_PB_IS_ON", 1.0)
                for ir in (1, 2, 3):
                    self.director.write(
                        f"L:A32NX_OVHD_ADIRS_IR_{ir}_MODE_SELECTOR_KNOB", 1.0
                    )
                self.director.write("L:XMLVAR_SWITCH_OVHD_INTLT_NOSMOKING_POSITION", 1.0)
                self.director.write("L:XMLVAR_SWITCH_OVHD_INTLT_EMEREXIT_POSITION", 1.0)
            self.director.write("L:A32NX_OVHD_APU_MASTER_SW_PB_IS_ON", 1.0)
            if self.model == "fbw_a380x" and not powered:
                self.director.write("L:A32NX_OVHD_APU_START_PB_IS_ON", 1.0)
        return None

    def autopilot(self, on: bool) -> bool | None:
        if self.model != "fbw_a380x":
            return None
        state = getattr(self.director.sim, "_state", None)
        current = getattr(state, "autopilot", None) if state is not None else None
        if current is not None and bool(current) == bool(on):
            return True
        if on or current is True:
            return True if self.director.write("H:A320_Neo_FCU_AP_1_PUSH", 1.0) else None
        return None

    def flight_director(self, on: bool) -> bool | None:
        if self.model != "fbw_a380x":
            return None
        state = getattr(self.director.sim, "_state", None)
        current = getattr(state, "flight_director", None) if state is not None else None
        if current is not None and bool(current) == bool(on):
            return True
        if self.director.send(b"TOGGLE_FLIGHT_DIRECTOR", 1):
            self.director.send(b"TOGGLE_FLIGHT_DIRECTOR", 2)
            return True
        return None

    def fcu_mode(self, control: str, action: str) -> bool | None:
        """Push/pull verified FBW A380X FCU H-events."""
        if self.model != "fbw_a380x":
            return None
        table = {
            ("speed", "push"): "H:A320_Neo_FCU_SPEED_PUSH",
            ("speed", "pull"): "H:A320_Neo_FCU_SPEED_PULL",
            ("heading", "push"): "H:A320_Neo_FCU_HDG_PUSH",
            ("heading", "pull"): "H:A320_Neo_FCU_HDG_PULL",
            ("altitude", "push"): "H:A320_Neo_FCU_ALT_PUSH",
            ("altitude", "pull"): "H:A320_Neo_FCU_ALT_PULL",
            ("vs", "pull"): "H:A320_Neo_FCU_VS_PULL",
            ("exped", "push"): "H:A320_Neo_FCU_EXPED_PUSH",
        }
        ev = table.get((control.lower(), action.lower()))
        if not ev:
            return None
        return True if self.director.write(ev, 1.0) else None

    def kccu_key(self, side: str, key: str) -> bool | None:
        """Send a verified A380X KCCU H-event (template PLANE_NAME is A32NX)."""
        if self.model != "fbw_a380x":
            return None
        side_up = str(side or "").strip().upper()
        key_up = str(key or "").strip().upper()
        if side_up not in ("L", "R") or not key_up:
            return None
        return True if self.director.write(f"H:A32NX_KCCU_{side_up}_{key_up}", 1.0) else None

    def engine_start(self, index: int, on: bool) -> bool | None:
        """Drive verified A380X engine mode selector + fuel system valve (1..4)."""
        if self.model != "fbw_a380x" or index not in (1, 2, 3, 4):
            return None
        # 2 = IGN/START, 1 = NORM; verified in aircraft_preset_procedures.xml.
        self.director.write("L:XMLVAR_ENG_MODE_SEL", 2.0 if on else 1.0)
        self.director.send(f"TURBINE_IGNITION_SWITCH_SET{index}".encode(), 2 if on else 1)
        valve = b"FUELSYSTEM_VALVE_OPEN" if on else b"FUELSYSTEM_VALVE_CLOSE"
        return bool(self.director.send(valve, index))

    def localizer(self, on: bool) -> bool | None:
        if self.model == "fbw_a380x" and on:
            self.director.write("H:A320_Neo_FCU_LOC_PUSH", 1.0)
            return True
        return None

    def approach(self, on: bool) -> bool | None:
        if self.model == "fbw_a380x" and on:
            self.director.write("H:A320_Neo_FCU_APPR_PUSH", 1.0)
            return True
        return None

    def anti_ice(self, on: bool) -> bool | None:
        if self.model == "fbw_a380x":
            return None
        return None


__all__ = ["AirbusAdapter"]
