"""Lightweight autonomous flight laws for specialty airframes.

Uses only documented flight axes/controls already exposed by FlightDirector
(no fabricated burner, winch, tow-release, ballonet, or prerotator vars).
"""

from __future__ import annotations

import logging
import time

from ...sim.state import AircraftState, combustion
from ..adaptive_axis import heading_error_deg
from ._shared import AutonomousPhase

log = logging.getLogger(__name__)

_LIFTING_BODY_TYPES = frozenset({"X15", "STS", "SHU"})


class _BaseSpecialtyFlight:
    """Shared lifecycle helpers for lightweight specialty controllers."""

    TICK_S = 0.25
    MODE_NAME = "specialty"

    def __init__(self, owner):
        self.owner = owner
        self.config = owner.config
        self.session = owner.session
        self.sim = owner.sim
        self.get_state = owner.get_state
        self.crew = owner.crew
        self.on_event = owner.on_event
        self.stage = "ground"
        self.stage_entered_at = time.monotonic()
        self._last_tick = 0.0
        self._hdg_hold: float | None = None
        self._icao = ""

    @property
    def _director(self):
        return self.owner.director

    def _goto(self, stage: str, phase: AutonomousPhase | None = None) -> None:
        self.stage = stage
        self.stage_entered_at = time.monotonic()
        if phase is not None and phase != self.owner.state.phase:
            self.owner._transition(phase)
        log.info("%s stage: %s", self.MODE_NAME, stage)

    def _elapsed(self) -> float:
        return time.monotonic() - self.stage_entered_at

    def _dist_nm(self, state) -> float | None:
        dest = getattr(self.session, "destination", None)
        if dest is None or not getattr(state, "has_position", False):
            return None
        lat = float(getattr(dest, "lat", 0.0) or 0.0)
        lon = float(getattr(dest, "lon", 0.0) or 0.0)
        if not lat and not lon:
            return None
        return float(state.distance_to(lat, lon))

    def _dest_bearing_true(self, state) -> float | None:
        dest = getattr(self.session, "destination", None)
        if dest is None or not getattr(state, "has_position", False):
            return None
        lat = float(getattr(dest, "lat", 0.0) or 0.0)
        lon = float(getattr(dest, "lon", 0.0) or 0.0)
        if not lat and not lon:
            return None
        return float(state.bearing_to(lat, lon))

    def _want_heading_true(self, state) -> float:
        assigned = getattr(self.session, "assigned_heading", None)
        if assigned is not None:
            if getattr(state, "has_position", False):
                from ...navdata.magvar import to_true, variation
                return to_true(float(assigned),
                               variation(state.latitude, state.longitude))
            return float(assigned) % 360.0
        brg = self._dest_bearing_true(state)
        if brg is not None:
            return brg
        if self._hdg_hold is None:
            self._hdg_hold = float(getattr(state, "heading_true", 0.0) or 0.0)
        return self._hdg_hold

    def _steer_wings(self, state, want_hdg_true: float, max_bank: float = 20.0) -> None:
        hdg = float(getattr(state, "heading_true", 0.0) or 0.0)
        bank = float(getattr(state, "bank_deg", 0.0) or 0.0)
        err = heading_error_deg(want_hdg_true, hdg)
        want_bank = max(-max_bank, min(max_bank, err * 0.6))
        self._director.aileron(max(-0.4, min(0.4, (want_bank - bank) * 0.03)))

    def begin(self, session) -> None:
        self.session = session
        self._icao = (getattr(getattr(session, "aircraft", None), "type_code", "") or "").upper()
        try:
            st = self.get_state()
        except Exception:
            st = None
        if st is not None and getattr(st, "connected", False) and not getattr(st, "on_ground", True):
            self._goto("airborne", AutonomousPhase.CRUISE)
        else:
            self._goto("ground", AutonomousPhase.TAKEOFF)

    def handoff(self) -> None:
        d = self._director
        try:
            d.elevator(0.0)
            d.aileron(0.0)
            d.rudder(0.0)
            d.center_controls()
            if self.sim is not None and hasattr(self.sim, "release_overrides"):
                self.sim.release_overrides()
            else:
                d.send(b"RELEASE_OVERRIDES", 0)
        except Exception:
            log.debug("%s handoff raised", self.MODE_NAME, exc_info=True)

    def tick(self, state: AircraftState) -> None:
        if state is None or not getattr(state, "connected", False):
            return
        if getattr(state, "paused", False) or getattr(state, "stalled", False):
            return
        if getattr(state, "relocated", False):
            self._hdg_hold = None
            self._last_tick = 0.0
            return
        if getattr(getattr(self.owner, "state", None), "phase", None) == AutonomousPhase.ERROR:
            return
        now = time.monotonic()
        if now - self._last_tick < self.TICK_S:
            return
        self._last_tick = now
        try:
            self._step(state)
        except Exception as exc:
            log.exception("%s tick failed: %s", self.MODE_NAME, exc)
            self.owner._set_error(f"{self.MODE_NAME}: {exc}")

    def _step(self, state: AircraftState) -> None:
        raise NotImplementedError


class GliderFlight(_BaseSpecialtyFlight):
    """Unpowered soaring and lifting-body recovery controller.

    Winch/aerotow launch remains manual (no tow/winch sim events exist).
    Once airborne, flies speed-to-fly pitch hold with zero throttle and
    modulates spoilers on final approach and landing.
    """

    MODE_NAME = "glider"

    def _speeds(self) -> tuple[float, float, float]:
        if self._icao in _LIFTING_BODY_TYPES:
            return 190.0, 220.0, 12.0   # vbg/approach kt, max flare deg
        return 49.0, 54.0, 7.0

    def _step(self, state: AircraftState) -> None:
        d = self._director
        on_ground = bool(getattr(state, "on_ground", True))
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        pitch = float(getattr(state, "pitch_deg", 0.0) or 0.0)
        vbg, vapp, max_flare = self._speeds()
        if self.stage == "done":
            return
        if self.stage != "ground" and (
            any(flag is True for flag in combustion(state))
            or (int(getattr(state, "engine_count", 0) or 0) > 0
                and float(getattr(state, "throttle_pct", 0.0) or 0.0) > 1.0)
        ):
            d.throttle(0.0)

        if self.stage == "ground":
            # Wait for pilot/sim winch or aerotow launch until safely airborne.
            d.aileron(max(-0.25, min(0.25, -float(getattr(state, "bank_deg", 0.0) or 0.0) * 0.03)))
            if not on_ground and agl >= 50.0 and ias >= vbg * 0.75:
                self._goto("airborne", AutonomousPhase.CRUISE)
            return

        if self.stage == "rollout" or (on_ground and self.stage in ("approach", "flare", "airborne")):
            self.stage = "rollout"
            gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
            d.spoilers(1.0)
            d.elevator(0.0)
            d.aileron(0.0)
            if gs > 1.0:
                d.brakes(min(0.8, 0.25 + gs * 0.02))
            else:
                d.brakes(0.0)
                d.parking_brake(True)
                d.spoilers(0.0)
                self.handoff()
                self._goto("done", AutonomousPhase.COMPLETE)
            return

        dist = self._dist_nm(state)
        if agl <= 30.0:
            if self.stage != "flare":
                self._goto("flare", AutonomousPhase.LANDING)
            d.spoilers(0.5)
            want_pitch = max(0.0, min(max_flare, 4.0 + (30.0 - agl) * 0.15))
            d.elevator(max(-0.3, min(0.45, (want_pitch - pitch) * 0.05)))
            self._steer_wings(state, self._want_heading_true(state), max_bank=5.0)
            return

        want_spd = vapp if (agl <= 1200.0 or (dist is not None and dist < 3.0)) else vbg
        if agl <= 1200.0 or (dist is not None and dist < 3.0):
            if self.stage != "approach":
                self._goto("approach", AutonomousPhase.APPROACH)
            # Modulate spoilers for glidepath energy rather than throttle.
            spd_excess = max(0.0, ias - want_spd)
            spoiler = min(1.0, max(0.0, (spd_excess / 20.0) + (0.25 if agl > 600.0 else 0.0)))
            d.spoilers(spoiler)
            if self._icao in _LIFTING_BODY_TYPES and agl < 800.0 and not getattr(state, "gear_down", True):
                d.gear(True)
        else:
            d.spoilers(0.0)

        # Speed-to-fly pitch loop: pitch down when slow, pitch up when fast.
        want_pitch = max(-10.0, min(8.0, (ias - want_spd) * 0.25))
        d.elevator(max(-0.4, min(0.4, (want_pitch - pitch) * 0.05)))
        self._steer_wings(state, self._want_heading_true(state), max_bank=25.0)


class AirshipFlight(_BaseSpecialtyFlight):
    """Lighter-than-air controller using only throttle, elevator trim, and rudder."""

    MODE_NAME = "airship"
    CRUISE_KT = 42.0
    CRUISE_AGL_FT = 1500.0

    def _step(self, state: AircraftState) -> None:
        d = self._director
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        pitch = float(getattr(state, "pitch_deg", 0.0) or 0.0)
        vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        dist = self._dist_nm(state)
        target_agl = float(getattr(self.session, "cruise_altitude_ft", 0.0) or self.CRUISE_AGL_FT)
        target_agl = max(500.0, min(3000.0, target_agl))

        if self.stage == "done":
            return
        if self.stage != "ground" and dist is not None and dist < 1.0 and agl < 80.0:
            d.throttle(0.0)
            d.elevator(0.0)
            d.rudder(0.0)
            d.parking_brake(True)
            self.handoff()
            self._goto("done", AutonomousPhase.COMPLETE)
            return

        if dist is not None and dist < 4.0:
            target_agl = max(0.0, dist * 250.0)
            want_kt = max(10.0, min(self.CRUISE_KT, dist * 12.0))
        else:
            want_kt = self.CRUISE_KT

        d.parking_brake(False)
        thr = max(0.0, min(0.85, 0.35 + (want_kt - ias) * 0.03))
        d.throttle(thr)
        want_vs = max(-350.0, min(350.0, (target_agl - agl) * 0.8))
        want_pitch = max(-6.0, min(6.0, (want_vs - vs) * 0.015))
        d.elevator(max(-0.3, min(0.3, (want_pitch - pitch) * 0.05)))
        err = heading_error_deg(self._want_heading_true(state),
                                float(getattr(state, "heading_true", 0.0) or 0.0))
        d.rudder(max(-0.5, min(0.5, err / 40.0)))
        d.aileron(0.0)
        if self.stage == "ground" and agl >= 100.0:
            self._goto("airborne", AutonomousPhase.CRUISE)


class GyroplaneFlight(_BaseSpecialtyFlight):
    """Gyrocopter law: rolling takeoff, forward flight, steep idle-power approach, no hover."""

    MODE_NAME = "gyroplane"
    VR_KT = 40.0
    CRUISE_KT = 70.0
    APPROACH_KT = 55.0

    def _step(self, state: AircraftState) -> None:
        d = self._director
        on_ground = bool(getattr(state, "on_ground", True))
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        pitch = float(getattr(state, "pitch_deg", 0.0) or 0.0)
        vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        dist = self._dist_nm(state)

        if self.stage == "ground":
            d.parking_brake(False)
            d.brakes(0.0)
            d.throttle(0.95)
            want_pitch = 6.0 if ias >= self.VR_KT * 0.85 else 0.0
            d.elevator(max(-0.2, min(0.35, (want_pitch - pitch) * 0.05)))
            err = heading_error_deg(self._want_heading_true(state),
                                    float(getattr(state, "heading_true", 0.0) or 0.0))
            d.rudder(max(-0.4, min(0.4, err / 30.0)))
            if not on_ground and agl >= 50.0:
                self._goto("airborne", AutonomousPhase.CLIMB)
            return

        if self.stage == "rollout" or (on_ground and self.stage != "ground"):
            if self.stage != "rollout":
                self._goto("rollout", AutonomousPhase.LANDING)
            d.throttle(0.0)
            d.elevator(0.0)
            d.aileron(0.0)
            if gs > 1.0:
                d.brakes(min(0.7, 0.2 + gs * 0.02))
            else:
                d.brakes(0.0)
                d.parking_brake(True)
                self.handoff()
                self._goto("done", AutonomousPhase.COMPLETE)
            return

        if self.stage == "done":
            return

        target_alt = float(getattr(self.session, "cruise_altitude_ft", 0.0) or 2500.0)
        alt = float(getattr(state, "altitude_ft", 0.0) or 0.0)
        if dist is not None and dist < 3.0:
            if self.stage != "approach":
                self._goto("approach", AutonomousPhase.APPROACH)
            # Steep idle-power approach; short flare below 25 ft AGL.
            d.throttle(0.15 if agl > 25.0 else 0.0)
            want_pitch = 8.0 if agl <= 25.0 else max(-6.0, min(6.0, (ias - self.APPROACH_KT) * 0.2))
            d.elevator(max(-0.35, min(0.45, (want_pitch - pitch) * 0.05)))
        else:
            d.throttle(max(0.25, min(0.95, 0.65 + (self.CRUISE_KT - ias) * 0.015)))
            want_vs = max(-500.0, min(700.0, (target_alt - alt) * 0.8))
            want_pitch = max(-6.0, min(10.0, (want_vs - vs) * 0.012))
            d.elevator(max(-0.35, min(0.35, (want_pitch - pitch) * 0.05)))
        self._steer_wings(state, self._want_heading_true(state), max_bank=25.0)


def make_specialty_flight(mode: str, owner) -> _BaseSpecialtyFlight | None:
    if mode == "glider":
        return GliderFlight(owner)
    if mode == "airship":
        return AirshipFlight(owner)
    if mode == "gyroplane":
        return GyroplaneFlight(owner)
    return None


__all__ = [
    "AirshipFlight",
    "GliderFlight",
    "GyroplaneFlight",
    "make_specialty_flight",
]
