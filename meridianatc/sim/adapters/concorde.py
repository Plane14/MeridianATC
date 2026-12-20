"""Add-on-specific flight control adapters for Colimata and DC Designs Concorde."""

from __future__ import annotations

from ..models import XP_READ_ALIASES
from .base import AircraftAdapter


class ConcordeAdapter(AircraftAdapter):
    """Base protocol for Concorde-specific autopilot/system overrides."""


class DcdConcordeAdapter(ConcordeAdapter):
    """MSFS DC Designs Concorde LVAR/FCU mode overrides."""

    def _lvar(self, name: str, value: float) -> bool:
        return self.director.write("L:" + name, float(value))

    def _mode(self, variable: str, mode: int, on: bool = True) -> bool:
        return self._lvar(variable, mode if on else 0)

    def _bugs(self, *, heading=None, altitude=None, speed=None) -> None:
        if heading is not None:
            self._lvar("HDG_AP_VALUE", heading % 360.0)
        if altitude is not None:
            self._lvar("ALT_AP_VALUE", altitude)
        if speed is not None:
            self._lvar("IAS_AP_VALUE", speed)

    def autopilot(self, on: bool) -> bool | None:
        self._lvar("XMLVAR_Autopilot_1_Status", 1.0 if on else 0.0)
        return None

    def heading(self, degrees: float) -> None:
        self._bugs(heading=degrees)
        self._mode("AP_LAT_MODE", 2, True)

    def nav(self, on: bool) -> None:
        self._mode("AP_LAT_MODE", 7, on)

    def altitude(self, feet: float) -> None:
        self._bugs(altitude=feet)

    def alt_hold(self, on: bool) -> None:
        self._mode("AP_VERT_MODE", 1, on)

    def vertical_speed(self, fpm: float) -> None:
        # Verified in installed DC Designs Concorde XML (AP_PIT_HOLD_FPM does not exist).
        self._lvar("AP_VS_SEL_VALUE", fpm)

    def vs_hold(self, on: bool) -> None:
        self._mode("AP_VERT_MODE", 7, on)

    def level_change(self, on: bool) -> None:
        self._mode("AP_VERT_MODE", 5, on)

    def speed(self, knots: float) -> None:
        self._bugs(speed=knots)

    def airspeed_hold(self, on: bool) -> None:
        self._mode("AP_LONG_MODE", 1, on)

    def mach_hold(self, on: bool) -> None:
        self._mode("AP_LONG_MODE", 3, on)

    def localizer(self, on: bool) -> None:
        self._mode("AP_LAT_MODE", 8, on)

    def approach(self, on: bool) -> None:
        self._mode("AP_LAT_MODE", 9, on)
        self._mode("AP_VERT_MODE", 11, on)

    def go_around(self) -> bool | None:
        self._mode("AP_LAT_MODE", 11, True)
        self._mode("AP_VERT_MODE", 13, True)
        self._mode("AP_LONG_MODE", 10, True)
        return None


class ColimataConcordeAdapter(ConcordeAdapter):
    """X-Plane Colimata Concorde FXP dataref/command translation."""

    continuous_start: bool = True

    def on_phase(self, phase_name: str, state=None) -> None:
        from ...atc import colimata
        colimata.trim_for_phase(self.director, phase_name.lower())
        if phase_name.lower() == "climb":
            colimata.wheelbrakes(self.director, "HALF")

    def ensure_systems(self, state=None, *, powered: bool = False) -> bool | None:
        from ...atc import colimata
        if not powered:
            colimata.startup(self.director)
        colimata.align_ins(self.director)
        return True

    def start_engines(self, state=None) -> bool | None:
        from ...atc import colimata
        colimata.start_engines(self.director, state)
        return True

    def shutdown_engines(self, state=None) -> bool | None:
        from ...atc import colimata
        colimata.shutdown(self.director)
        colimata.reversers(self.director, False)
        return True

    def on_takeoff_power(self, state=None) -> bool | None:
        from ...atc import colimata
        colimata.reheat(self.director, True)
        colimata.wheelbrakes(self.director, "FULL")
        return True

    def on_approach(self, state=None) -> None:
        from ...atc import colimata
        colimata.wheelbrakes(self.director, "HALF")

    def on_rollout(self, state=None, *, reverse_on: bool = True) -> bool | None:
        from ...atc import colimata
        ok = colimata.reversers(self.director, reverse_on)
        if reverse_on:
            colimata.wheelbrakes(self.director, "HALF")
        return bool(ok)

    def _xp_alias(self, attr: str):
        values = getattr(self.director.sim, "_values", None)
        if not isinstance(values, dict):
            return None
        return values.get("alias:" + attr)

    @staticmethod
    def _path(attr: str) -> str:
        entry = XP_READ_ALIASES.get("colimata_concorde", {}).get(attr)
        return entry[0] if entry else ""

    def _write_switch(self, attr: str, on: bool) -> bool:
        path = self._path(attr)
        writer = getattr(self.director.sim, "_dref", None)
        if not path or "_sw_" not in path or not callable(writer):
            return False
        try:
            ok = bool(writer(path, 1.0 if on else 0.0))
        except Exception:
            return False
        if ok:
            self.director._colimata_sent[attr] = bool(on)
        return ok

    def _write_target(self, path: str, value: float) -> bool:
        writer = getattr(self.director.sim, "_dref", None)
        if not callable(writer):
            return False
        try:
            return bool(writer(path, float(value)))
        except (TypeError, ValueError, OverflowError):
            return False

    def _press(self, attr: str, command: str, on: bool) -> bool:
        sender = getattr(self.director.sim, "_command", None)
        if not callable(sender):
            return False
        try:
            ok = bool(sender(command))
        except Exception:
            return False
        if ok:
            self.director._colimata_sent[attr] = bool(on)
        return ok

    def _toggle(self, attr: str, command: str, on: bool) -> bool:
        current = self._xp_alias(attr)
        if current is not None and bool(current) == bool(on):
            self.director._colimata_sent[attr] = bool(on)
            return True
        if self._write_switch(attr, on):
            return True
        if current is None and self.director._colimata_sent.get(attr) == bool(on):
            return True
        if current is None and not on and attr not in self.director._colimata_sent:
            return True
        return self._press(attr, command, on)

    def write_system(self, variable: str, value: float) -> bool | None:
        from ...atc import colimata
        name = str(variable).upper().replace("_", " ")
        base = name.rsplit(":", 1)[0] if ":" in name else name
        on = bool(value)
        mapping = {
            "ENG ANTI ICE": colimata.engine_anti_ice,
            "GENERAL ENG ANTI ICE POSITION": colimata.engine_anti_ice,
            "WINDSHIELD DEICE SWITCH": colimata.window_heat,
            "PANEL ANTI ICE SWITCH": colimata.probe_heat,
            "PITOT HEAT SWITCH": colimata.probe_heat,
            "CABIN NO SMOKING ALERT SWITCH": colimata.signs,
            "CABIN SEATBELTS ALERT SWITCH": colimata.signs,
            "OXYGEN SWITCH": colimata.oxygen,
            "HYDRAULIC SWITCH": colimata.hydraulic_pumps,
        }
        fn = mapping.get(base)
        return fn(self.director, on) if fn is not None else None

    def autopilot(self, on: bool) -> bool | None:
        sent = self.director._colimata_sent
        if on:
            if self._xp_alias("autopilot") or self._xp_alias("autopilot2"):
                return True
            return self._toggle("autopilot", "Colimata/Concorde_FXP/AP/AP1_main_TOGGLE", True)
        ok = True
        if self._xp_alias("autopilot") or sent.get("autopilot"):
            ok = self._toggle("autopilot", "Colimata/Concorde_FXP/AP/AP1_main_TOGGLE", False) and ok
        if self._xp_alias("autopilot2") or sent.get("autopilot2"):
            ok = self._toggle("autopilot2", "Colimata/Concorde_FXP/AP/AP2_main_TOGGLE", False) and ok
        return ok

    def flight_director(self, on: bool) -> bool | None:
        return (self._write_switch("con_ap_fd1", on)
                or self._toggle("con_ap_fd1", "Colimata/Concorde_FXP/AP/Flight_director_1", on))

    def heading(self, degrees: float) -> None:
        target = round(degrees % 360.0)
        self._write_target("Colimata/CON_AP_sw_ap1_hdg_trk_DISPLAY_i", target)
        self._write_target("Colimata/CON_AP_sw_ap2_hdg_trk_DISPLAY_i", target)
        self._write_target("Colimata/CON_AP_sw_ap1_hdg_trk_to_i", 1.0)
        self._write_target("Colimata/CON_AP_sw_ap2_hdg_trk_to_i", 1.0)
        self._toggle("con_ap_hdg", "Colimata/Concorde_FXP/AP/AP_HDG_hold_TOGGLE", False)
        self._toggle("con_ap_trk_hdg", "Colimata/Concorde_FXP/AP/AP_TRK_HDG_TOGGLE", True)

    def nav(self, on: bool) -> None:
        self._toggle("con_ap_ins", "Colimata/Concorde_FXP/AP/AP_INS_TOGGLE", on)

    def altitude(self, feet: float) -> None:
        self._write_target("Colimata/CON_AP_sw_ALT_select_ft_i", int(round(feet)))

    def alt_hold(self, on: bool) -> None:
        if on:
            self._toggle("con_ap_alt", "Colimata/Concorde_FXP/AP/AP_ALT_hold_TOGGLE", False)
            self._toggle("con_ap_alt_acq", "Colimata/Concorde_FXP/AP/AP_ALT_ACQ_TOGGLE", True)
        else:
            self._toggle("con_ap_alt_acq", "Colimata/Concorde_FXP/AP/AP_ALT_ACQ_TOGGLE", False)
            self._toggle("con_ap_alt", "Colimata/Concorde_FXP/AP/AP_ALT_hold_TOGGLE", False)

    def vertical_speed(self, fpm: float) -> None:
        self._write_target("Colimata/CON_IP_VSI_BUG_1kft_p_min_f", fpm / 1000.0)

    def vs_hold(self, on: bool) -> None:
        self._toggle("con_ap_vs", "Colimata/Concorde_FXP/AP/AP_VERT_SPEED_TOGGLE", on)

    def level_change(self, on: bool) -> None:
        self._toggle("con_ap_max_climb", "Colimata/Concorde_FXP/AP/AP_MAX_CLIMB_TOGGLE", on)

    def pitch_leveler(self, on: bool) -> None:
        self._toggle("con_ap_pitch", "Colimata/Concorde_FXP/AP/AP_PITCH_hold_TOGGLE", on)

    def speed(self, knots: float) -> None:
        self._write_target("Colimata/CON_AP_sw_AT_knots_i", round(knots))

    def airspeed_hold(self, on: bool) -> None:
        self._toggle("con_ap_ias", "Colimata/Concorde_FXP/AP/AP_IAS_h_byap_TOGGLE", on)

    def mach_hold(self, on: bool) -> None:
        self._toggle("con_ap_mach", "Colimata/Concorde_FXP/AP/AP_M_h_byap_TOGGLE", on)

    def localizer(self, on: bool) -> None:
        self._toggle("con_ap_vorloc", "Colimata/Concorde_FXP/AP/AP_VOR_LOC_TOGGLE", on)

    def approach(self, on: bool) -> None:
        if on:
            self._toggle("con_ap_trk_hdg", "Colimata/Concorde_FXP/AP/AP_TRK_HDG_TOGGLE", False)
            self._toggle("con_ap_ins", "Colimata/Concorde_FXP/AP/AP_INS_TOGGLE", False)
            self._toggle("con_ap_vorloc", "Colimata/Concorde_FXP/AP/AP_VOR_LOC_TOGGLE", True)
            self._toggle("con_ap_glide", "Colimata/Concorde_FXP/AP/AP_GLIDE_TOGGLE", True)
        else:
            self._toggle("con_ap_vorloc", "Colimata/Concorde_FXP/AP/AP_VOR_LOC_TOGGLE", False)
            self._toggle("con_ap_glide", "Colimata/Concorde_FXP/AP/AP_GLIDE_TOGGLE", False)

    def autothrottle_arm(self) -> bool | None:
        if self._xp_alias("con_ap_at1") or self._xp_alias("con_ap_at2"):
            return True
        return (self._write_switch("con_ap_at1", True)
                or self._toggle("con_ap_at1", "Colimata/Concorde_FXP/AP/AT1_main_TOGGLE", True))

    def autothrottle_disconnect(self) -> bool | None:
        ok = self._write_switch("con_ap_at1", False)
        return self._write_switch("con_ap_at2", False) or ok

    def go_around(self) -> bool | None:
        sender = getattr(self.director.sim, "_command", None)
        if callable(sender) and sender("Colimata/Concorde_FXP/AP/AP_GO_AROUND_TOGGLE"):
            return True
        return None

    def throttle(self, position: float) -> None:
        from ...atc import colimata
        colimata.throttles(self.director, position)

    def flaps(self, position: float) -> bool | None:
        from ...atc import colimata
        return colimata.nose_for_flap_position(self.director, position)

    def gear(self, down: bool) -> bool | None:
        from ...atc import colimata
        return True if colimata.gear(self.director, down) else None

    def panel_control(self, selector: str, position: float) -> bool:
        from ...atc import colimata
        return colimata.panel_control(self.director, selector, position)

    def parking_brake(self, on: bool) -> bool | None:
        from ...atc import colimata
        return True if colimata.parking_brake(self.director, on) else None

    def batteries(self, on: bool) -> bool | None:
        from ...atc import colimata
        return True if colimata.batteries(self.director, on) else None

    def pitot_heat(self, on: bool) -> bool | None:
        from ...atc import colimata
        return True if colimata.probe_heat(self.director, on) else None

    def seatbelts(self, on: bool) -> bool | None:
        from ...atc import colimata
        return True if colimata.signs(self.director, on) else None

    def exterior_light(self, kind: str, on: bool) -> bool | None:
        from ...atc import colimata
        return True if colimata.exterior_light(self.director, kind, on) else None

    def transponder(self, code: str) -> bool | None:
        from ...atc import colimata
        return True if colimata.transponder(self.director, code=code) else None

    def transponder_mode(self, mode: int) -> bool | None:
        from ...atc import colimata
        return colimata.transponder(self.director, mode=mode)

    def anti_ice(self, on: bool) -> bool | None:
        from ...atc import colimata
        return colimata.engine_anti_ice(self.director, on)

    def window_heat(self, on: bool) -> bool | None:
        from ...atc import colimata
        return colimata.window_heat(self.director, on)

    def wipers(self, mode: int, side: str) -> bool | None:
        from ...atc import colimata
        return colimata.wipers(self.director, mode, side)

    def oxygen(self, on: bool) -> bool | None:
        from ...atc import colimata
        return colimata.oxygen(self.director, on)

    def brake_fans(self, on: bool) -> bool | None:
        from ...atc import colimata
        return colimata.brake_fans(self.director, on)


__all__ = ["ConcordeAdapter", "ColimataConcordeAdapter", "DcdConcordeAdapter"]
