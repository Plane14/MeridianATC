"""Autonomous flight controller for powered-lift, tiltrotor, eVTOL, and STOVL aircraft."""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass

from ...sim.state import AircraftState
from ..adaptive_axis import heading_error_deg, slew_toward
from ._shared import AutonomousPhase

log = logging.getLogger(__name__)

STAGES = (
    "preflight",
    "start",
    "hover",
    "transition_outbound",
    "climb",
    "cruise",
    "descent",
    "transition_inbound",
    "landing",
    "shutdown",
    "done",
)

_STAGE_PHASE = {
    "preflight": AutonomousPhase.PREFLIGHT,
    "start": AutonomousPhase.PREFLIGHT,
    "hover": AutonomousPhase.TAXI_OUT,
    "transition_outbound": AutonomousPhase.TAKEOFF,
    "climb": AutonomousPhase.CLIMB,
    "cruise": AutonomousPhase.CRUISE,
    "descent": AutonomousPhase.DESCENT,
    "transition_inbound": AutonomousPhase.APPROACH,
    "landing": AutonomousPhase.LANDING,
    "shutdown": AutonomousPhase.SHUTDOWN,
}


@dataclass
class PoweredLiftState:
    stage: str = "preflight"
    stage_entered_at: float = 0.0
    vtol_kind: str = "lift_cruise"
    is_electric: bool = False
    transition_kt: float = 95.0
    cruise_kt: float = 135.0
    cruise_alt_ft: float = 5000.0
    dest_lat: float = 0.0
    dest_lon: float = 0.0
    dest_elev_ft: float = 0.0
    dest_ident: str = ""
    vector_ratio: float = 1.0   # 0.0 = forward wingborne cruise, 1.0 = vertical lift
    ap_engaged: bool = False
    systems_sent: bool = False
    start_sent: bool = False
    shutdown_sent: bool = False
    shutdown_at: float = 0.0


class PoweredLiftFlight:
    """Autonomous lifecycle controller for lift+cruise eVTOL, tiltrotor, and STOVL types."""

    TICK_S = 0.25

    def __init__(self, owner):
        self.owner = owner
        self.config = owner.config
        self.session = owner.session
        self.sim = owner.sim
        self.get_state = owner.get_state
        self.crew = owner.crew
        self.on_event = owner.on_event
        self.state = PoweredLiftState()
        self._last_tick = 0.0
        self._vector_at = 0.0
        self._hover_hdg: float | None = None
        self._land_hdg: float | None = None
        self._profile = None

    @property
    def _director(self):
        return self.owner.director

    def _emit(self, kind: str, text: str, key: str = "") -> None:
        self.owner._emit(kind, text, key=key)

    def _goto(self, stage: str) -> None:
        self.state.stage = stage
        self.state.stage_entered_at = time.monotonic()
        self._land_hdg = None
        if stage != "hover":
            self._hover_hdg = None
        shown = _STAGE_PHASE.get(stage)
        if shown is not None and shown != self.owner.state.phase:
            self.owner._transition(shown)
        log.info("powered-lift stage: %s", stage)

    def _elapsed(self) -> float:
        return time.monotonic() - self.state.stage_entered_at

    def _checklist(self, name: str) -> None:
        done = self.owner.state.checklists_completed
        if name in done:
            return
        runner = getattr(self.crew, "checklists", None)
        active = bool(getattr(self.owner, "_checklist_active", ""))
        if runner is not None and (runner.waiting or active):
            deferred = list(getattr(self.owner.state, "checklist_deferred", []))
            if name not in deferred:
                deferred.append(name)
            self.owner.state.checklist_deferred = deferred
            return
        if runner is not None:
            runner.start(name)
            self.owner._checklist_active = name
            self.owner._checklist_active_since = time.monotonic()
            self.owner._checklist_seen_running = False
        done.add(name)

    def _set_vector(self, target_ratio: float, rate_per_s: float = 0.20) -> float:
        now = time.monotonic()
        dt = 0.25 if not self._vector_at else max(0.0, min(1.0, now - self._vector_at))
        self._vector_at = now
        ratio = slew_toward(
            self.state.vector_ratio,
            target_ratio,
            dt,
            rate_per_s,
            rate_per_s,
            0.0,
            1.0,
        )
        self.state.vector_ratio = ratio
        self._director.thrust_vector(ratio)
        return ratio

    def begin(self, session) -> None:
        """Plan the powered-lift leg and detect mid-air engagement if already airborne."""
        from .. import aircraft_catalog, vspeeds

        self.session = session
        try:
            state_now = self.get_state()
        except Exception:
            state_now = None
        icao = getattr(getattr(session, "aircraft", None), "type_code", "") or ""
        title = getattr(getattr(session, "aircraft", None), "title", "") or ""
        profile = aircraft_catalog.profile_for(icao, title, state=state_now)
        self._profile = profile
        speeds = vspeeds.speeds_for(icao, profile.aircraft_class)

        vtol = profile.vtol_kind if profile.vtol_kind != "none" else "lift_cruise"
        if vtol == "tiltrotor":
            trans_kt, def_cruise = 115.0, 230.0
        elif vtol == "stovl":
            trans_kt, def_cruise = 125.0, 320.0
        else:
            trans_kt, def_cruise = 95.0, 145.0

        dest = getattr(session, "destination", None)
        cruise_alt = float(getattr(session, "cruise_altitude_ft", 0.0) or 5000.0)
        self.state = PoweredLiftState(
            vtol_kind=vtol,
            is_electric=(profile.propulsion == "electric"),
            transition_kt=float(getattr(speeds, "v2", 0.0) or trans_kt),
            cruise_kt=float(getattr(speeds, "cruise", 0.0) or def_cruise),
            cruise_alt_ft=cruise_alt,
            dest_lat=float(getattr(dest, "lat", 0.0) or 0.0),
            dest_lon=float(getattr(dest, "lon", 0.0) or 0.0),
            dest_elev_ft=float(getattr(dest, "elev_ft", 0.0) or 0.0),
            dest_ident=getattr(dest, "ident", "") or "",
        )
        self._vector_at = time.monotonic()

        if state_now is not None and getattr(state_now, "connected", False) \
                and getattr(state_now, "on_ground", True) is False:
            ias = float(getattr(state_now, "indicated_airspeed_kt", 0.0) or 0.0)
            alt = float(getattr(state_now, "altitude_ft", 0.0) or 0.0)
            s_phase = str(getattr(getattr(session, "phase", None), "value", "") or "").lower()
            # 0.0 = forward wingborne cruise, 1.0 = vertical hover lift
            vec = float(getattr(state_now, "thrust_vector_ratio", 0.0) or 0.0)
            if ias >= self.state.transition_kt * 0.85 or vec <= 0.3:
                self.state.vector_ratio = 0.0
                if s_phase in ("approach", "landing"):
                    self._goto("transition_inbound")
                elif s_phase == "descent" or alt > self.state.cruise_alt_ft + 400.0:
                    self._goto("descent")
                elif abs(alt - self.state.cruise_alt_ft) <= 400.0:
                    self._goto("cruise")
                else:
                    self._goto("climb")
            else:
                self.state.vector_ratio = max(0.0, min(1.0, vec))
                if s_phase in ("approach", "landing"):
                    self._goto("landing")
                else:
                    self._goto("transition_outbound")
            return

        self._goto("preflight")

    def handoff(self) -> None:
        """Center surfaces, disengage AP holds owned here, and release sim overrides."""
        d = self._director
        try:
            d.elevator(0.0)
            d.aileron(0.0)
            d.rudder(0.0)
            d.center_controls()
            if self.state.ap_engaged:
                d.autopilot(False)
                d.vs_hold(False)
                d.airspeed_hold(False)
                self.state.ap_engaged = False
            if self.sim is not None and hasattr(self.sim, "release_overrides"):
                self.sim.release_overrides()
            else:
                d.send(b"RELEASE_OVERRIDES", 0)
        except Exception:
            log.debug("powered-lift handoff raised", exc_info=True)

    def tick(self, state: AircraftState) -> None:
        """Execute one control pass."""
        if state is None or not getattr(state, "connected", False):
            return
        if getattr(state, "paused", False) or getattr(state, "stalled", False):
            return
        if getattr(state, "relocated", False):
            self._vector_at = 0.0
            self._hover_hdg = None
            self._land_hdg = None
            return
        if self.owner.state.phase == AutonomousPhase.ERROR:
            return
        now = time.monotonic()
        if now - self._last_tick < self.TICK_S:
            return
        self._last_tick = now

        if self.state.stage == "done":
            if self.owner._chained:
                if self.owner.state.phase != AutonomousPhase.CHAIN_NEXT:
                    self.owner._transition(AutonomousPhase.CHAIN_NEXT)
                self.owner._phase_chain_next(state, now)
                if self.owner.state.phase == AutonomousPhase.PREFLIGHT:
                    self.begin(self.session)
            elif self.owner.state.phase != AutonomousPhase.COMPLETE:
                self._emit("info", "Autonomous powered-lift flight completed", "autonomous.completed")
                self.owner._transition(AutonomousPhase.COMPLETE)
            return

        handlers = {
            "preflight": self._preflight,
            "start": self._start,
            "hover": self._hover,
            "transition_outbound": self._transition_outbound,
            "climb": self._climb,
            "cruise": self._cruise,
            "descent": self._descent,
            "transition_inbound": self._transition_inbound,
            "landing": self._landing,
            "shutdown": self._shutdown,
        }
        fn = handlers.get(self.state.stage)
        if fn is None:
            return
        try:
            fn(state)
        except Exception as exc:
            log.exception("powered-lift stage %s failed: %s", self.state.stage, exc)
            self.owner._set_error(f"powered_lift {self.state.stage}: {exc}")

    def _desired_hdg_mag(self, state) -> float:
        assigned = getattr(self.session, "assigned_heading", None)
        if assigned is not None:
            return float(assigned) % 360.0
        if getattr(state, "has_position", False) and self.state.dest_lat:
            hdg_true = state.bearing_to(self.state.dest_lat, self.state.dest_lon)
            return self.owner._magnetic(hdg_true, state) % 360.0
        return float(getattr(state, "heading_magnetic", 0.0) or getattr(state, "heading_true", 0.0) or 0.0)

    def _dist_nm(self, state) -> float | None:
        if not getattr(state, "has_position", False) or not self.state.dest_lat:
            return None
        return float(state.distance_to(self.state.dest_lat, self.state.dest_lon))

    def _steer_heading_hover(self, state, want_true: float) -> None:
        hdg = float(getattr(state, "heading_true", 0.0) or 0.0)
        err = heading_error_deg(want_true, hdg)
        rudder = max(-0.5, min(0.5, err / 45.0))
        self._director.rudder(rudder)

    def _preflight(self, state) -> None:
        self._checklist("preflight")
        self._checklist("before_start")
        # Vertical hover configuration: 1.0 = vertical lift, 0.0 = forward wingborne.
        self._set_vector(1.0, rate_per_s=1.0)
        self._goto("start")

    def _start(self, state) -> None:
        d = self._director
        d.parking_brake(True)
        if not self.state.systems_sent:
            self.state.systems_sent = True
            d.battery(True)
            d.avionics(True)
            d.nav_lights(True)
            d.beacon(True)
            if not self.state.is_electric:
                eng_count = max(2, min(16, int(getattr(state, "engine_count", 0) or 2)))
                for idx in range(1, eng_count + 1):
                    d.write(f"GENERAL ENG FUEL PUMP SWITCH:{idx}", 1.0)
        if not self.state.start_sent:
            self.state.start_sent = True
            if self.state.is_electric:
                d.throttle(0.0)
            else:
                self.owner._send_event(b"ENGINE_AUTO_START", 1)
                d.all_starters(True)
        running = bool(getattr(state, "engines_running", False))
        # Electric eVTOLs may report propulsion active at idle without combustion flag.
        if running or self.state.is_electric and self._elapsed() >= 3.0:
            self._checklist("after_start")
            d.parking_brake(False)
            d.strobes(True)
            d.landing_light(True)
            self._goto("hover")

    def _hover(self, state) -> None:
        d = self._director
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        self._set_vector(1.0, rate_per_s=0.4)
        want_vs = max(-200.0, min(500.0, (45.0 - agl) * 15.0))
        coll = max(0.25, min(0.95, 0.55 + (want_vs - vs) * 0.0005))
        d.throttle(coll)
        d.collective(coll * 100.0)
        d.elevator(0.0)
        d.aileron(0.0)
        if self._hover_hdg is None:
            self._hover_hdg = float(getattr(state, "heading_true", 0.0) or 0.0)
        self._steer_heading_hover(state, self._hover_hdg)
        if agl >= 30.0 or (self._elapsed() > 15.0 and not getattr(state, "on_ground", True)):
            self._checklist("before_takeoff")
            self._goto("transition_outbound")

    def _transition_outbound(self, state) -> None:
        d = self._director
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        ratio = self._set_vector(0.0, rate_per_s=0.15)
        d.throttle(0.90)
        if getattr(self._profile, "retractable_gear", False) and agl > 150.0 and vs > 0.0:
            d.gear(False)
        # Level acceleration to safe wingborne speed, slight nose-up once wing carries lift (1 - ratio).
        pitch = float(getattr(state, "pitch_deg", 0.0) or 0.0)
        pitch_want = 4.0 * (1.0 - ratio)
        d.elevator(max(-0.3, min(0.3, (pitch_want - pitch) * 0.04)))
        d.aileron(max(-0.3, min(0.3, -float(getattr(state, "bank_deg", 0.0) or 0.0) * 0.03)))
        if (ias >= self.state.transition_kt and ratio <= 0.05) or self._elapsed() > 90.0:
            self._checklist("after_takeoff")
            self._goto("climb")

    def _engage_wingborne_ap(self, state, alt_ft: float, speed_kt: float, vs_fpm: float) -> None:
        d = self._director
        if not self.state.ap_engaged:
            d.center_controls()
            d.autopilot(True)
            self.state.ap_engaged = True
        d.altitude(alt_ft)
        d.heading(self._desired_hdg_mag(state))
        d.vertical_speed(vs_fpm)
        d.vs_hold(True)
        d.speed(speed_kt)
        d.airspeed_hold(True)
        self._set_vector(0.0, rate_per_s=0.25)

    def _climb(self, state) -> None:
        target = float(getattr(self.session, "assigned_altitude_ft", 0.0) or self.state.cruise_alt_ft)
        alt = float(getattr(state, "altitude_ft", 0.0) or 0.0)
        self._engage_wingborne_ap(state, target, self.state.cruise_kt, 800.0)
        if alt >= target - 150.0:
            self._goto("cruise")

    def _cruise(self, state) -> None:
        self._checklist("cruise")
        target = float(getattr(self.session, "assigned_altitude_ft", 0.0) or self.state.cruise_alt_ft)
        speed = float(getattr(self.session, "assigned_speed_kt", 0.0) or self.state.cruise_kt)
        self._engage_wingborne_ap(state, target, speed, 0.0)
        dist = self._dist_nm(state)
        if dist is not None and dist < 6.0:
            self._checklist("descent")
            self._goto("descent")

    def _descent(self, state) -> None:
        target = self.state.dest_elev_ft + 500.0
        alt = float(getattr(state, "altitude_ft", 0.0) or 0.0)
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        self._engage_wingborne_ap(state, target, max(self.state.transition_kt + 10.0, 100.0), -600.0)
        dist = self._dist_nm(state)
        if (agl <= 700.0 or alt <= target + 150.0) and (dist is None or dist < 2.5):
            self._checklist("approach")
            self._goto("transition_inbound")

    def _transition_inbound(self, state) -> None:
        d = self._director
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        if self.state.ap_engaged:
            d.autopilot(False)
            d.vs_hold(False)
            d.airspeed_hold(False)
            d.center_controls()
            self.state.ap_engaged = False
        if getattr(self._profile, "retractable_gear", False) and not getattr(state, "gear_down", True):
            d.gear(True)
        ratio = self._set_vector(1.0, rate_per_s=0.15)
        d.throttle(0.45 if ias > 40.0 else 0.52)
        d.elevator(max(-0.25, min(0.25, (ias - 45.0) * 0.005)))
        d.aileron(max(-0.25, min(0.25, -float(getattr(state, "bank_deg", 0.0) or 0.0) * 0.03)))
        if (ias <= 45.0 and ratio >= 0.90) or agl <= 80.0 or self._elapsed() > 75.0:
            self._checklist("before_landing")
            self._goto("landing")

    def _landing(self, state) -> None:
        d = self._director
        if getattr(state, "on_ground", False):
            d.throttle(0.0)
            d.collective(0.0)
            d.brakes(1.0)
            d.parking_brake(True)
            d.center_controls()
            self._checklist("after_landing")
            self._goto("shutdown")
            return
        self._set_vector(1.0, rate_per_s=0.4)
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        want_vs = -300.0 if agl > 25.0 else -100.0
        coll = max(0.15, min(0.85, 0.52 + (want_vs - vs) * 0.0006))
        d.throttle(coll)
        d.collective(coll * 100.0)
        d.elevator(0.0)
        d.aileron(0.0)
        if self._land_hdg is None:
            self._land_hdg = float(getattr(state, "heading_true", 0.0) or 0.0)
        self._steer_heading_hover(state, self._land_hdg)

    def _shutdown(self, state) -> None:
        d = self._director
        if not self.state.shutdown_at:
            self.state.shutdown_at = time.monotonic()
            d.throttle(0.0)
            d.throttle_idle()
            self._checklist("shutdown")
        if not self.state.shutdown_sent:
            self.state.shutdown_sent = True
            d.strobes(False)
            d.landing_light(False)
            if not self.state.is_electric:
                self.owner._send_event(b"ENGINE_AUTO_SHUTDOWN", 1)
            d.avionics(False)
            d.battery(False)
        if not getattr(state, "engines_running", False) or time.monotonic() - self.state.shutdown_at > 5.0:
            self._goto("done")


__all__ = ["PoweredLiftFlight", "PoweredLiftState", "STAGES"]
