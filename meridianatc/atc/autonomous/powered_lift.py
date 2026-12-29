"""Autonomous flight controller for powered-lift, tiltrotor, eVTOL, and STOVL aircraft."""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass

from ...sim.adapters.rotorcraft import send_collective, source_is_xplane
from ...sim.state import AircraftState
from ..adaptive_axis import heading_error_deg, slew_toward
from ..session import Phase
from ._shared import AutonomousPhase

log = logging.getLogger(__name__)

# Last-resort bound on shutting down a combustion powered-lift model that
# publishes no engine-combustion state at all; matches the rotorcraft.
SHUTDOWN_SECURE_TIMEOUT_S = 180.0

STAGES = (
    "preflight",
    "clearance",
    "start",
    "hover",
    "rolling_takeoff",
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
    "clearance": AutonomousPhase.REQUEST_CLEARANCE,
    "start": AutonomousPhase.PREFLIGHT,
    "hover": AutonomousPhase.HOLDING_SHORT,
    "rolling_takeoff": AutonomousPhase.TAKEOFF,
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
    shutdown_warned: bool = False


class PoweredLiftFlight:
    """Autonomous lifecycle controller for lift+cruise eVTOL, tiltrotor, gyrodyne, and STOVL types."""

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
        self._envelope = None
        self._departure_release = False
        self._final_announced = False
        self._corridor_warned = False
        self._gov_throttle_set = False

    @property
    def _director(self):
        return self.owner.director

    def _emit(self, kind: str, text: str, key: str = "") -> None:
        self.owner._emit(kind, text, key=key)

    def _goto(self, stage: str) -> None:
        self.state.stage = stage
        self.state.stage_entered_at = time.monotonic()
        self._land_hdg = None
        self._corridor_warned = False
        if stage not in ("hover", "rolling_takeoff"):
            self._hover_hdg = None
        if stage not in ("hover", "landing"):
            self._gov_throttle_set = False
        shown = _STAGE_PHASE.get(stage)
        if shown is not None and shown != self.owner.state.phase:
            self.owner._transition(shown)
        log.info("powered-lift stage: %s", stage)

    def _elapsed(self) -> float:
        return time.monotonic() - self.state.stage_entered_at

    def _checklist(self, name: str) -> None:
        request = getattr(self.owner, '_run_checklist_for_phase', None)
        if request is not None:
            request(name)
            return
        done = self.owner.state.checklists_completed
        if name in done:
            return
        runner = getattr(self.crew, "checklists", None)
        active = bool(getattr(self.owner, "_checklist_active", ""))
        hw = getattr(runner, "has_work", None) if runner is not None else None
        busy = hw if isinstance(hw, bool) else bool(getattr(runner, "waiting", False))
        if runner is not None and (busy or active):
            deferred = list(getattr(self.owner.state, "checklist_deferred", []))
            if name not in deferred:
                deferred.append(name)
            self.owner.state.checklist_deferred = deferred
            return
        if runner is not None:
            runner.start(name)
            self.owner._checklist_active = name
        done.add(name)

    def _checklist_ready(self, name: str) -> bool:
        ready = getattr(self.owner, "_checklist_ready", None)
        return bool(ready(name)) if callable(ready) else True

    def _checklists_settled(self) -> bool:
        settled = getattr(self.owner, "_checklists_settled", None)
        return bool(settled()) if callable(settled) else True

    def _readback_pending(self) -> bool:
        pending = getattr(self.session, "pending", None)
        return bool(pending is not None
                    and getattr(pending, "readback_required", False)
                    and not getattr(pending, "read_back", False))

    def _broadcast_release(self, what: str) -> bool:
        station = getattr(self.session, "current_station", None)
        now = time.monotonic()
        if now - getattr(self, "_bc_trace_at", 0.0) >= 10.0:
            self._bc_trace_at = now
            owner_state = getattr(self.owner, "state", None)
            entered = float(getattr(owner_state, "phase_entered_at", 0.0) or 0.0) if owner_state else 0.0
            last_radio = float(getattr(owner_state, "last_radio_at", 0.0) or 0.0) if owner_state else 0.0
            try:
                clears = self.owner.brain.issues_clearances(station) if station else None
            except Exception:
                clears = "exc"
            log.info(
                "broadcast-release trace: what=%s station=%s pos=%s clears=%s "
                "entered=%.0f last_radio=%.0f now=%.0f",
                what, getattr(station, "ident", None), getattr(station, "position", None),
                clears, entered, last_radio, now)
        if station is None:
            # A strip with no published frequency at all has nobody to
            # announce to and nobody to release it: after the usual settle
            # the departure is the pilot's, the same as a glider field or a
            # ranch strip in the real thing.
            if self._no_radio_field() and self._settled_enough():
                if what == "departure":
                    self.session.cleared_takeoff = True
                    self.session.cleared_takeoff_at = time.monotonic()
                    self._emit("info", "No published frequency at this "
                               "field; departing at the pilot's discretion",
                               "autonomous.powered_lift.depart.no_radio")
                else:
                    self.session.cleared_landing = True
                    self._emit("info", "No published frequency at this "
                               "field; landing at the pilot's discretion",
                               "autonomous.powered_lift.land.no_radio")
                return True
            return False
        try:
            if self.owner.brain.issues_clearances(station):
                return False
        except Exception:
            pass
        if getattr(station, "position", "") not in (
                "CTAF", "UNICOM", "INFO", "AFIS", "RDO"):
            return False
        if what == "landing" and not self._final_announced:
            say = getattr(self.owner, "_fo_say", None)
            if callable(say) and say("final"):
                self._final_announced = True
        if what == "landing" and self._final_announced:
            self.session.cleared_landing = True
            self._emit("info", "No landing clearance on this frequency; "
                       "landing after the final call",
                       "autonomous.powered_lift.land.broadcast")
            return True
        owner_state = getattr(self.owner, "state", None)
        if owner_state is None:
            return False
        entered = float(getattr(owner_state, "phase_entered_at", 0.0) or 0.0)
        last_radio = float(getattr(owner_state, "last_radio_at",
                                   float("-inf")) or float("-inf"))
        elapsed = time.monotonic() - entered if entered > 0.0 else self._elapsed()
        radio_ready = last_radio >= entered if entered > 0.0 else self._elapsed() >= 20.0
        if not radio_ready or elapsed < 20.0:
            return False
        if what == "departure":
            self.session.cleared_takeoff = True
            self.session.cleared_takeoff_at = time.monotonic()
            self._emit("info", "No tower on this frequency; departing after "
                       "self-announcement",
                       "autonomous.powered_lift.depart.broadcast")
        else:
            self.session.cleared_landing = True
            self._emit("info", "No landing clearance on this frequency; "
                       "landing after the final call",
                       "autonomous.powered_lift.land.broadcast")
        return True

    def _settled_enough(self) -> bool:
        """The same settle the broadcast release asks: twenty seconds in the
        phase with the radio work done, so a frequency that exists has its
        chance to be tuned and answered first."""
        owner_state = getattr(self.owner, "state", None)
        if owner_state is None:
            return self._elapsed() >= 20.0
        entered = float(getattr(owner_state, "phase_entered_at", 0.0) or 0.0)
        elapsed = time.monotonic() - entered if entered > 0.0 else self._elapsed()
        return elapsed >= 20.0

    def _no_radio_field(self) -> bool:
        """The field beneath has no published station of any kind.

        Position, not the flight plan, decides: a chain that turned round
        at a strip is sitting on it whatever the plan says.
        """
        try:
            navdb = getattr(self.owner.brain, "navdb", None)
            state_now = self.get_state() if callable(self.get_state) else None
            if navdb is None or state_now is None:
                return False
            found = navdb.nearest_airports(
                float(getattr(state_now, "latitude", 0.0) or 0.0),
                float(getattr(state_now, "longitude", 0.0) or 0.0),
                limit=1, max_nm=3.0)
            if not found:
                return False
            airport = found[0][0]
            return not navdb.stations(getattr(airport, "ident", "") or "")
        except Exception:
            log.debug("no-radio field check raised", exc_info=True)
            return False

    def _departure_authorized(self) -> bool:
        if self._departure_release:
            return True
        released = (getattr(self.session, "cleared_takeoff", False)
                    or getattr(self.session, "phase", None) is Phase.TAKEOFF)
        if released:
            if not self._readback_pending():
                self._departure_release = True
                return True
            return False
        if self._broadcast_release("departure"):
            self._departure_release = True
            return True
        return False

    def _landing_authorized(self) -> bool:
        if getattr(self.session, "cleared_landing", False):
            return not self._readback_pending()
        return self._broadcast_release("landing")

    def _corridor_points(self) -> list[tuple[float, float, float]]:
        corr = getattr(self._envelope, "conversion_corridor", ()) or ()
        if corr:
            return sorted(
                [(float(r), float(mn), float(mx)) for r, mn, mx in corr],
                key=lambda item: -item[0],
            )
        tr = max(60.0, float(self.state.transition_kt or 95.0))
        cr_max = max(float(self.state.cruise_kt or 135.0) * 1.3, tr + 50.0)
        return [(1.0, 0.0, tr), (0.0, tr * 0.85, cr_max)]

    def _corridor_entry_kt(self) -> float:
        pts = self._corridor_points()
        # Speed where full hover (ratio 1.0) is permitted.
        return pts[0][2]

    def _corridor_max_ratio(self, ias_kt: float, *, outbound: bool) -> float:
        """Continuous corridor boundary at this IAS.

        The envelope's points are discrete samples of a conversion
        corridor. Reading the boundary as a step function left a
        full-hover tilt allowed at low speed and refused any tilt at all
        below the next point's min IAS, so the aircraft sat at ratio 1.0
        unable to accelerate and convert. Interpolate between adjacent
        points instead: a partial nacelle tilt is allowed at low speed and
        decreases continuously as IAS builds.
        """
        pts = self._corridor_points()
        if not pts:
            return 0.0 if outbound else 1.0
        if len(pts) == 1:
            return max(0.0, min(1.0, pts[0][0]))
        if outbound:
            # Smallest ratio whose min_ias <= current speed. min_ias is
            # highest at the lowest ratio (full wingborne needs speed).
            if ias_kt >= pts[-1][1]:
                return max(0.0, min(1.0, pts[-1][0]))
            if ias_kt <= pts[0][1]:
                return max(0.0, min(1.0, pts[0][0]))
            for hi, lo in zip(pts, pts[1:], strict=False):
                r_hi, mn_hi = hi[0], hi[1]
                r_lo, mn_lo = lo[0], lo[1]
                if mn_hi <= ias_kt < mn_lo:
                    span = mn_lo - mn_hi
                    frac = (ias_kt - mn_hi) / span if span > 0.0 else 1.0
                    return max(0.0, min(1.0, r_hi + frac * (r_lo - r_hi)))
            return max(0.0, min(1.0, pts[-1][0]))
        # Inbound: largest ratio whose max_ias >= current speed. max_ias
        # is lowest at the highest ratio (hover is slow).
        if ias_kt <= pts[0][2]:
            return max(0.0, min(1.0, pts[0][0]))
        if ias_kt >= pts[-1][2]:
            return max(0.0, min(1.0, pts[-1][0]))
        for hi, lo in zip(pts, pts[1:], strict=False):
            r_hi, mx_hi = hi[0], hi[2]
            r_lo, mx_lo = lo[0], lo[2]
            if mx_hi < ias_kt <= mx_lo:
                span = mx_lo - mx_hi
                frac = (mx_lo - ias_kt) / span if span > 0.0 else 0.0
                return max(0.0, min(1.0, r_lo + frac * (r_hi - r_lo)))
        return max(0.0, min(1.0, pts[-1][0]))

    def _corridor_clamp(self, target_ratio: float, ias_kt: float | None,
                        agl_ft: float | None = None) -> float:
        if self.state.vtol_kind == "multicopter":
            # No wing ever carries a multicopter, so the conversion
            # corridor -- "the wing cannot hold you below this speed at
            # this tilt" -- constrains nothing. Lift is rotor thrust at
            # every attitude; the vector may go anywhere at any speed.
            cur = max(0.0, min(1.0, self.state.vector_ratio))
            if (target_ratio < 0.5 and agl_ft is not None
                    and agl_ft < 30.0):
                target_ratio = max(target_ratio, 0.5)
            return max(0.0, min(1.0, target_ratio))
        if ias_kt is None:
            return max(0.0, min(1.0, target_ratio))
        cur = max(0.0, min(1.0, self.state.vector_ratio))
        # Enforce vertical clearance before full forward conversion on VTOL lift-off.
        if (target_ratio < 0.5 and self.state.vtol_kind != "stovl"
                and agl_ft is not None and agl_ft < 30.0):
            target_ratio = max(target_ratio, 0.5)
        if target_ratio < cur:
            # Outbound: never drop below a vector ratio whose min_ias exceeds current IAS.
            allowed = self._corridor_max_ratio(float(ias_kt), outbound=True)
            return max(target_ratio, min(cur, allowed))
        if target_ratio > cur:
            # Inbound: never tilt above a vector ratio whose max_ias is below current IAS.
            allowed = self._corridor_max_ratio(float(ias_kt), outbound=False)
            return min(target_ratio, max(cur, allowed))
        return max(0.0, min(1.0, target_ratio))

    def _vector_available(self, state=None) -> bool:
        if self.state.vtol_kind == "gyrodyne":
            return False
        if state is None:
            return True
        unavail = set(getattr(state, "unavailable", ()) or ())
        if "thrust_vector_ratio" in unavail:
            return False
        return bool(getattr(state, "is_vtol", True))

    def _uses_collective(self, state) -> bool:
        if self.state.vtol_kind in ("tiltrotor", "gyrodyne"):
            unavail = set(getattr(state, "unavailable", ()) or ())
            return "collective_position" not in unavail
        return int(getattr(state, "num_main_rotors", 0) or 0) > 0 \
            and "collective_position" not in set(getattr(state, "unavailable", ()) or ())

    @staticmethod
    def _engine_flags(state) -> list[bool]:
        """Every reported combustion flag for the engine roster."""
        count = max(0, int(getattr(state, "engine_count", 0) or 0))
        slots = max(1, count)
        flags: list[bool] = []
        for i in range(1, slots + 1):
            name = "engines_running" if i == 1 else f"eng{i}_combustion"
            flag = getattr(state, name, None)
            if flag is not None:
                flags.append(bool(flag))
        return flags

    def _engines_lit(self, state) -> bool:
        """Whether every reported engine is combusting.

        A twin is not ready on engine one's flag alone: engine_count
        selects the slots inspected and any reported False holds the
        start until that engine lights too.
        """
        flags = self._engine_flags(state)
        return bool(flags) and all(flags)

    def _all_engines_out(self, state) -> bool:
        """Whether no reported engine is still combusting."""
        check = getattr(self.owner, "_all_engines_out", None)
        if callable(check):
            try:
                result = check(state)
                if isinstance(result, bool):
                    return result
            except Exception:
                log.debug("powered-lift engine-out check raised", exc_info=True)
        return not any(self._engine_flags(state))

    def _vertical_thrust(self, state, demand: float) -> None:
        d = self._director
        val = max(0.0, min(1.0, demand))
        xplane = source_is_xplane(d, state)
        if self._uses_collective(state):
            if val <= 0.0 and getattr(state, "on_ground", False):
                send_collective(d.send, 0.0, xplane=xplane)
                self._gov_throttle_set = False
            else:
                if not self._gov_throttle_set:
                    d.throttle(1.0)
                    self._gov_throttle_set = True
                send_collective(d.send, val * 100.0, xplane=xplane)
        else:
            d.throttle(val)
            self._gov_throttle_set = False

    def _set_vector(self, target_ratio: float, rate_per_s: float = 0.20,
                    *, state=None, enforce_corridor: bool = False) -> float:
        now = time.monotonic()
        dt = 0.25 if not self._vector_at else max(0.0, min(1.0, now - self._vector_at))
        self._vector_at = now
        clamped = target_ratio
        if enforce_corridor and state is not None:
            clamped = self._corridor_clamp(
                target_ratio,
                float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0),
                float(getattr(state, "altitude_agl_ft", 0.0) or 0.0),
            )
        ratio = slew_toward(
            self.state.vector_ratio,
            clamped,
            dt,
            rate_per_s,
            rate_per_s,
            0.0,
            1.0,
        )
        self.state.vector_ratio = ratio
        if self._vector_available(state):
            self._director.thrust_vector(ratio)
        return ratio

    def begin(self, session) -> None:
        """Plan the powered-lift leg and detect mid-air engagement if already airborne."""
        from .. import aircraft_catalog, vspeeds
        from ..envelope_model import resolve_envelope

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
        try:
            self._envelope = resolve_envelope(
                icao=icao, state=state_now, profile=profile, speeds=speeds,
            )
        except Exception:
            self._envelope = None

        vtol = profile.vtol_kind if profile.vtol_kind != "none" else "lift_cruise"
        if vtol == "tiltrotor":
            trans_kt, def_cruise = 115.0, 230.0
        elif vtol == "stovl":
            trans_kt, def_cruise = 125.0, 320.0
        elif vtol == "gyrodyne":
            trans_kt, def_cruise = 85.0, 145.0
        elif vtol == "multicopter":
            trans_kt, def_cruise = 35.0, 60.0
        else:
            trans_kt, def_cruise = 95.0, 145.0

        dest = getattr(session, "destination", None)
        cruise_alt = float(getattr(session, "cruise_altitude_ft", 0.0) or 5000.0)
        self.state = PoweredLiftState(
            vtol_kind=vtol,
            is_electric=(profile.propulsion == "electric"),
            transition_kt=float(getattr(speeds, "v2", 0.0) or trans_kt),
            cruise_kt=float(getattr(state_now, "estimated_cruise_kt", 0.0) or def_cruise),
            cruise_alt_ft=cruise_alt,
            dest_lat=float(getattr(dest, "lat", 0.0) or 0.0),
            dest_lon=float(getattr(dest, "lon", 0.0) or 0.0),
            dest_elev_ft=float(getattr(dest, "elev_ft", 0.0) or 0.0),
            dest_ident=getattr(dest, "ident", "") or "",
        )
        if vtol == "multicopter":
            # A multicopter has no wing and no wingborne speed: the lift
            # comes from the rotors at every attitude, so conversion is
            # only the thrust reallocating forward as the frame pitches.
            # Completion on speed must therefore sit inside the type's
            # actual cruise envelope, not at a wingborne V2.
            self.state.transition_kt = min(
                self.state.transition_kt,
                max(30.0, self.state.cruise_kt * 0.7))
        self._vector_at = time.monotonic()
        self._departure_release = False
        self._final_announced = False
        self._gov_throttle_set = False

        if state_now is not None and getattr(state_now, "connected", False) \
                and getattr(state_now, "on_ground", True) is False:
            ias = float(getattr(state_now, "indicated_airspeed_kt", 0.0) or 0.0)
            alt = float(getattr(state_now, "altitude_ft", 0.0) or 0.0)
            s_phase = str(getattr(getattr(session, "phase", None), "value", "") or "").lower()
            # 0.0 = forward wingborne cruise, 1.0 = vertical hover lift.
            # When thrust_vector_ratio is unpublished it defaults to 0.0, so
            # only trust vec <= 0.3 when actually published.
            unavail = set(getattr(state_now, "unavailable", ()) or ())
            vec = float(getattr(state_now, "thrust_vector_ratio", 0.0) or 0.0)
            vec_known = "thrust_vector_ratio" not in unavail
            if ias >= self.state.transition_kt * 0.85 or (vec_known and vec <= 0.3):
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
            if self.state.start_sent and not self.state.is_electric:
                d.all_starters(False)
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
                self.handoff()
                self._emit("info", "Autonomous powered-lift flight completed", "autonomous.completed")
                self.owner._transition(AutonomousPhase.COMPLETE)
            return

        handlers = {
            "preflight": self._preflight,
            "clearance": self._clearance,
            "start": self._start,
            "hover": self._hover,
            "rolling_takeoff": self._rolling_takeoff,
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
        hdg_mag = getattr(state, "heading_magnetic", None)
        if hdg_mag is not None:
            return float(hdg_mag) % 360.0
        hdg_true = getattr(state, "heading_true", None)
        if hdg_true is not None:
            val = float(hdg_true)
            if getattr(state, "has_position", False) and hasattr(self.owner, "_magnetic"):
                val = self.owner._magnetic(val, state)
            return val % 360.0
        return 0.0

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
        # Vertical hover configuration: 1.0 = vertical lift, 0.0 = forward wingborne.
        self._set_vector(1.0, rate_per_s=1.0, state=state)
        self._checklist("preflight")
        if not self._checklist_ready("preflight"):
            return
        self._checklist("before_start")
        if self._checklist_ready("before_start"):
            self._goto("clearance")

    def _clearance(self, state) -> None:
        owner = self.owner
        if not (hasattr(owner, "_clearance_position") and hasattr(owner, "_clearance_done")):
            self._goto("start")
            return
        if getattr(self.session, "destination", None) is None:
            self._goto("start")
            return
        now = time.monotonic()
        self.session.ifr = owner._ifr_required(state)
        flight_cfg = getattr(getattr(owner, "config", None), "flight", None)
        if flight_cfg is not None:
            flight_cfg.ifr = self.session.ifr
        needs = self.session.ifr or owner._clearance_position() is not None
        if not needs or owner._clearance_done():
            self._goto("start")
            return
        if hasattr(owner, "_ensure_systems_on"):
            owner._ensure_systems_on(state)
        if (owner._radio_quiet()
                and (not owner.state.has_ifr_clearance
                     or now - owner.state.last_radio_at >= 15.0)
                and owner._request_clearance_via_fo()):
            owner.state.has_ifr_clearance = True
            if not owner.state.clearance_asked_at:
                owner.state.clearance_asked_at = now
        if owner._clearance_position() is None:
            if (owner.state.last_radio_at > 0.0
                    and now - owner.state.last_radio_at >= 12.0) \
                    or now - owner.state.phase_entered_at > getattr(owner, "CLEARANCE_TIMEOUT", 120.0):
                # The broadcast departure the fixed-wing path already
                # makes: nobody assigns a squawk here, so the transponder
                # carries the field's VFR conspicuity code and the
                # checklist's transponder item is satisfiable at all.
                departure = getattr(self.session, "departure", None)
                ident = getattr(departure, "ident", "")
                code = str(getattr(self.session, "squawk", "") or "")
                if not code or code in ("1200", "1400", "7000"):
                    from ...navdata.db import vfr_squawk_code
                    self.session.squawk = vfr_squawk_code(ident)
                self.session.clearance_broadcast_departure = True
                self._goto("start")
            return
        timeout = getattr(owner, "CLEARANCE_TIMEOUT", 120.0)
        if owner.state.clearance_asked_at \
                and now - owner.state.clearance_asked_at > timeout:
            owner._phase_overdue(
                "clearance", now - owner.state.clearance_asked_at, 0.0,
                "Still waiting for the powered-lift clearance; asking again")

    def _start(self, state) -> None:
        if not (self._checklist_ready("preflight")
                and self._checklist_ready("before_start")):
            return
        d = self._director
        d.parking_brake(True)
        if not self.state.systems_sent:
            self.state.systems_sent = True
            d.battery(True)
            d.avionics(True)
            d.nav_lights(True)
            d.beacon(True)
            if not self.state.is_electric:
                eng_count = max(1, min(16, int(getattr(state, "engine_count", 0) or 1)))
                for idx in range(1, eng_count + 1):
                    d.write(f"GENERAL ENG FUEL PUMP SWITCH:{idx}", 1.0)
        if not self.state.start_sent:
            self.state.start_sent = True
            if self.state.is_electric:
                d.throttle(0.0)
                self._gov_throttle_set = False
            else:
                self.owner._send_event(b"ENGINE_AUTO_START", 1)
                d.all_starters(True)
        if self.state.is_electric:
            unavail = set(getattr(state, "unavailable", ()) or ())
            bat_ok = ("battery_master" in unavail
                      or bool(getattr(state, "battery_master", False)))
            bus_v = float(getattr(state, "main_bus_volts", 0.0) or 0.0)
            bus_ok = ("main_bus_volts" in unavail
                      or bus_v > 1.0
                      or (bus_v == 0.0 and self._elapsed() >= 3.0))
            ready = (bool(getattr(state, "engines_running", False))
                     or self._elapsed() >= 3.0) and bat_ok and bus_ok
        else:
            ready = self._engines_lit(state)
        if ready:
            if not self.state.is_electric:
                d.all_starters(False)
            self._checklist("after_start")
            if not self._checklist_ready("after_start"):
                return
            d.strobes(True)
            d.landing_light(True)
            if self.state.vtol_kind == "stovl":
                self._goto("rolling_takeoff")
            else:
                self._goto("hover")

    def _rolling_takeoff(self, state) -> None:
        """STOVL short/rolling takeoff using intermediate nozzle vector and runway steering."""
        d = self._director
        self._checklist("before_takeoff")
        if not self._checklist_ready("before_takeoff") or not self._departure_authorized():
            d.parking_brake(True)
            d.throttle(0.0)
            self._gov_throttle_set = False
            return
        d.parking_brake(False)
        d.brakes(0.0)
        self._set_vector(0.5, rate_per_s=0.4, state=state, enforce_corridor=True)
        d.throttle(0.95)
        self._gov_throttle_set = False
        if self._hover_hdg is None:
            rw_hdg = float(getattr(self.owner.state, "runway_heading", 0.0) or 0.0)
            self._hover_hdg = rw_hdg if rw_hdg > 0.0 else float(
                getattr(state, "heading_true", 0.0) or 0.0)
        hdg = float(getattr(state, "heading_true", 0.0) or 0.0)
        err = heading_error_deg(self._hover_hdg, hdg)
        rud = max(-0.5, min(0.5, err / 30.0))
        d.rudder(rud)
        d.steering(rud * max(0.0, 1.0 - float(getattr(state, "ground_speed_kt", 0.0) or 0.0) / 50.0))
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        pitch = float(getattr(state, "pitch_deg", 0.0) or 0.0)
        bank = float(getattr(state, "bank_deg", 0.0) or 0.0)
        want_pitch = 6.0 if ias >= 0.6 * self.state.transition_kt else 0.0
        d.elevator(max(-0.25, min(0.35, (want_pitch - pitch) * 0.05)))
        d.aileron(max(-0.25, min(0.25, -bank * 0.03)))
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        if (not getattr(state, "on_ground", True) or agl >= 30.0) \
                and (ias >= 0.65 * self.state.transition_kt or self._elapsed() > 45.0):
            self._goto("transition_outbound")

    def _hover(self, state) -> None:
        d = self._director
        self._checklist("before_takeoff")
        if not self._checklist_ready("before_takeoff") or not self._departure_authorized():
            if getattr(state, "on_ground", True):
                d.parking_brake(True)
                self._vertical_thrust(state, 0.0)
            return
        if self.owner.state.phase != AutonomousPhase.TAKEOFF:
            self.owner._transition(AutonomousPhase.TAKEOFF)
        d.parking_brake(False)
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        self._set_vector(1.0, rate_per_s=0.4, state=state)
        want_vs = max(-200.0, min(500.0, (45.0 - agl) * 15.0))
        coll = max(0.25, min(0.95, 0.55 + (want_vs - vs) * 0.0005))
        self._vertical_thrust(state, coll)
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        bank = float(getattr(state, "bank_deg", 0.0) or 0.0)
        d.elevator(max(-0.2, min(0.2, (ias - 5.0) * 0.005)) if ias > 10.0 else 0.0)
        d.aileron(max(-0.2, min(0.2, -bank * 0.03)))
        if self._hover_hdg is None:
            self._hover_hdg = float(getattr(state, "heading_true", 0.0) or 0.0)
        self._steer_heading_hover(state, self._hover_hdg)
        if agl >= 30.0 or (self._elapsed() > 15.0 and not getattr(state, "on_ground", True)):
            self._goto("transition_outbound")

    def _transition_outbound(self, state) -> None:
        d = self._director
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        ratio = self._set_vector(0.0, rate_per_s=0.15, state=state,
                                 enforce_corridor=True)
        # Full takeoff thrust while converting: a partially tilted vector
        # splits it between lift and the forward component that builds
        # wingborne airspeed, rather than hovering at ratio 1.0 forever.
        d.throttle(0.95 if ias < self.state.transition_kt else 0.90)
        self._gov_throttle_set = False
        if getattr(self._profile, "retractable_gear", False) and agl > 150.0 and vs > 0.0:
            d.gear(False)
        # Level acceleration to safe wingborne speed, slight nose-up once wing carries lift (1 - ratio).
        pitch = float(getattr(state, "pitch_deg", 0.0) or 0.0)
        pitch_want = 4.0 * (1.0 - ratio)
        d.elevator(max(-0.3, min(0.3, (pitch_want - pitch) * 0.04)))
        d.aileron(max(-0.3, min(0.3, -float(getattr(state, "bank_deg", 0.0) or 0.0) * 0.03)))
        if ias >= self.state.transition_kt and ratio <= 0.05:
            self._checklist("after_takeoff")
            self._goto("climb")
        elif self._elapsed() > 90.0 and not self._corridor_warned:
            self._corridor_warned = True
            self._emit("warning",
                       f"Outbound conversion still holding at vector {ratio:.2f} ({ias:.0f} kt)",
                       "autonomous.powered_lift.corridor")

    def _wingborne_capture_done(self, state, target: float) -> bool:
        """Whether wingborne vertical capture has completed."""
        try:
            err = abs(float(target) - float(getattr(state, "altitude_ft", 0.0) or 0.0))
            rate = abs(float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0))
        except (TypeError, ValueError):
            return False
        if err > 200.0:
            return False
        adapter = getattr(self._director, "_adapter", None)
        capture = getattr(adapter, "altitude_capture_done", None)
        if callable(capture):
            try:
                done = capture(state, target)
            except Exception:
                done = None
            if done is not None:
                return bool(done)
        read = getattr(self.sim, "value", None)
        if callable(read):
            try:
                status = read("control:altitude_hold_status")
            except Exception:
                status = None
            try:
                mode = float(status) if status is not None else None
            except (TypeError, ValueError):
                mode = None
            if mode is not None and mode >= 1.0:
                return mode >= 2.0
        return err <= 50.0 and rate <= 100.0

    def _engage_wingborne_ap(self, state, alt_ft: float, speed_kt: float, vs_fpm: float) -> None:
        d = self._director
        if not self.state.ap_engaged:
            d.center_controls()
            d.autopilot(True)
            self.state.ap_engaged = True
            self._last_ap_cmd = None
        hdg_mag = self._desired_hdg_mag(state)
        now = time.monotonic()
        captured = self._wingborne_capture_done(state, alt_ft)
        cmd = (round(alt_ft, -1), round(hdg_mag, 0), round(speed_kt, 0),
               round(vs_fpm, -1), captured)
        if getattr(self, "_last_ap_cmd", None) != cmd or now - getattr(self, "_last_ap_at", 0.0) >= 2.0:
            self._last_ap_cmd = cmd
            self._last_ap_at = now
            d.altitude(alt_ft)
            d.heading(hdg_mag)
            if captured:
                # VS and altitude hold share X-Plane's vertical axis. Do
                # not reassert a zero-rate VS leg every two seconds once
                # capture owns the level; that re-engagement cancels it.
                d.vs_hold(False)
                d.alt_hold(True)
            else:
                d.alt_hold(False)
                d.vertical_speed(vs_fpm)
                d.vs_hold(True)
                # Powered-lift conversion uses the same rate-mode capture
                # path as fixed-wing X-Plane aircraft: without the separate
                # arm it reaches the selected level and keeps going.
                d.altitude_arm()
            d.speed(speed_kt)
            d.airspeed_hold(True)
        self._set_vector(0.0, rate_per_s=0.25, state=state)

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
        alt = float(getattr(state, "altitude_ft", 0.0) or 0.0)
        vs = 0.0
        if target and not self._wingborne_capture_done(state, target):
            err = target - alt
            if abs(err) > 25.0:
                # The climb hands over a little early; zero rate here is not
                # level capture, only stopping short of the cleared level.
                vs = max(-400.0, min(400.0, err * 3.0))
        self._engage_wingborne_ap(state, target, speed, vs)
        dist = self._dist_nm(state)
        alt = float(getattr(state, "altitude_ft", 0.0) or 0.0)
        tod_nm = max(6.0, max(0.0, (alt - (self.state.dest_elev_ft + 500.0)) / 1000.0) * 3.0)
        if dist is not None and dist < tod_nm:
            self._checklist("descent")
            self._goto("descent")

    def _descent(self, state) -> None:
        target = self.state.dest_elev_ft + 500.0
        alt = float(getattr(state, "altitude_ft", 0.0) or 0.0)
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        entry_kt = min(max(self.state.transition_kt + 10.0, 100.0), self._corridor_entry_kt())
        self._engage_wingborne_ap(state, target, entry_kt, -600.0)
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
        ratio = self._set_vector(1.0, rate_per_s=0.15, state=state, enforce_corridor=True)
        d.throttle(0.45 if ias > 40.0 else 0.52)
        self._gov_throttle_set = False
        d.elevator(max(-0.25, min(0.25, (ias - 45.0) * 0.005)))
        d.aileron(max(-0.25, min(0.25, -float(getattr(state, "bank_deg", 0.0) or 0.0) * 0.03)))
        if getattr(state, "on_ground", False):
            # Touchdown during the conversion or the clearance hold is a
            # landing that has already happened: the landing stage owns
            # the rollout and shutdown from here, whatever the radio
            # state is.
            self._goto("landing")
            return
        ready_to_land = (
            (ias <= 45.0 and ratio >= 0.90)
            or (agl <= 80.0 and ratio >= 0.70)
            or self._elapsed() > 75.0
        )
        if ready_to_land:
            self._checklist("before_landing")
            if not self._checklist_ready("before_landing"):
                return
            if not self._landing_authorized():
                # Hold safe hover/slow approach until landing clearance arrives.
                if agl < 150.0:
                    self._vertical_thrust(state, 0.56)
                return
            self._goto("landing")

    def _landing(self, state) -> None:
        d = self._director
        if getattr(state, "on_ground", False):
            self._vertical_thrust(state, 0.0)
            if self._uses_collective(state):
                # Flat pitch on the deck is idle throttle, not the full
                # throttle the hover vertical-thrust path latched.
                d.throttle_idle()
                self._gov_throttle_set = False
            d.brakes(1.0)
            d.parking_brake(True)
            d.center_controls()
            self._checklist("after_landing")
            self._goto("shutdown")
            return
        self._set_vector(1.0, rate_per_s=0.4, state=state)
        agl = float(getattr(state, "altitude_agl_ft", 0.0) or 0.0)
        vs = float(getattr(state, "vertical_speed_fpm", 0.0) or 0.0)
        ias = float(getattr(state, "indicated_airspeed_kt", 0.0) or 0.0)
        bank = float(getattr(state, "bank_deg", 0.0) or 0.0)

        # The vertical landing is a positioning problem before it is a
        # descent: the pad is the airport reference, and the aircraft
        # slows onto it the way a helicopter flies a spot approach --
        # height held while there is still horizontal business, the
        # descent only once slow over the spot. Descending regardless,
        # which the first no-sim proof did, was a twenty-foot skim past
        # the field that settled in the countryside beyond it.
        dist_m = self._dist_nm(state)
        dist_m = dist_m * 1852.0 if dist_m is not None else None
        brg = None
        if getattr(state, "has_position", False) and self.state.dest_lat:
            try:
                brg = float(state.bearing_to(self.state.dest_lat,
                                             self.state.dest_lon))
            except Exception:
                brg = None
        closing = dist_m is not None
        # Deceleration schedule: thirty knots well out, walking pace over
        # the pad, zero inside thirty metres.
        tgt_kt = 0.0
        if closing:
            tgt_kt = max(0.0, min(30.0, dist_m / 15.0))
        over_spot = bool(closing and dist_m < 120.0)
        # The descent gate must not hover-lock on the last knots: the
        # pitch brake's authority fades as the speed decays, so a strict
        # floor holds the aircraft at altitude over the pad indefinitely.
        # Fifteen knots over the spot is still a vertical landing -- the
        # horizontal stop is the flare's work near the ground, not a
        # reason to never come down.
        slow = ias <= max(15.0, tgt_kt + 5.0)
        if closing and not over_spot:
            # Height is the brake's friend: skimming lower while still
            # fast is the exposure the H-V curve exists for.
            want_vs = 0.0 if agl > 60.0 else 60.0
        elif slow or not closing:
            want_vs = -300.0 if agl > 25.0 else -100.0
        elif ias <= 22.0 and closing and over_spot:
            # Faster than the flare likes but over the pad: come down
            # gently rather than hold height forever.
            want_vs = -150.0 if agl > 40.0 else 0.0
        else:
            want_vs = 0.0
        coll = max(0.15, min(0.85, 0.52 + (want_vs - vs) * 0.0006))
        self._vertical_thrust(state, coll)
        # Pitch is the horizontal brake and accelerator in the vertical
        # mode: nose-up bleeds speed, nose-down builds it. The target
        # comes from the distance still to run, so the aircraft arrives
        # over the pad at walking pace rather than carrying the
        # conversion's last forty knots past it.
        speed_err = ias - tgt_kt
        elev = max(-0.15, min(0.30, speed_err * 0.012))
        if ias <= 2.0 and (not closing or dist_m < 30.0):
            elev = 0.0
        d.elevator(elev)
        d.aileron(max(-0.2, min(0.2, -bank * 0.03)))
        if closing and brg is not None and dist_m > 60.0:
            self._steer_heading_hover(state, brg)
        else:
            if self._land_hdg is None:
                self._land_hdg = float(getattr(state, "heading_true", 0.0) or 0.0)
            self._steer_heading_hover(state, self._land_hdg)

    def _shutdown(self, state) -> None:
        d = self._director
        if not self.state.shutdown_at:
            self.state.shutdown_at = time.monotonic()
            d.throttle(0.0)
            d.throttle_idle()
            self._gov_throttle_set = False
        # Re-asked every tick like the fixed-wing parked phase: the request
        # is idempotent, and the pump is what restarts the card if it was
        # deferred behind after-landing at the one-shot entry.
        self._checklist("shutdown")
        if not self.state.shutdown_sent:
            self.state.shutdown_sent = True
            d.strobes(False)
            d.landing_light(False)
            if not self.state.is_electric:
                d.all_starters(False)
                self.owner._send_event(b"ENGINE_AUTO_SHUTDOWN", 1)
        # Electrics are removed only after the engines are actually out
        # and the shutdown checklist has settled. Never on a short clock: a
        # turbine that has not wound down must hold the stage and be
        # reported, not have its battery and avionics cut out from under it.
        elapsed = time.monotonic() - self.state.shutdown_at
        if self.state.is_electric:
            all_out = True
        elif self._engine_flags(state):
            all_out = self._all_engines_out(state)
        else:
            # No combustion flag was published at all: absence is not
            # evidence the engines stopped. Trust a published stationary
            # rotor, and only time out a model that reports neither.
            unavailable = set(getattr(state, "unavailable", ()) or ())
            rpm = getattr(state, "rotor_rpm_pct", None)
            rotor_stopped = (
                rpm is not None and "rotor_rpm_pct" not in unavailable
                and float(rpm) <= 1.0 and elapsed >= 2.0
            )
            all_out = rotor_stopped \
                or elapsed >= SHUTDOWN_SECURE_TIMEOUT_S
        if all_out and self._checklists_settled():
            d.avionics(False)
            d.battery(False)
            self._goto("done")
            return
        if not all_out and elapsed > 5.0 and not self.state.shutdown_warned:
            self.state.shutdown_warned = True
            self._emit("warning",
                       "Engine still running; holding electrical shutdown",
                       "autonomous.powered_lift.shutdown")


__all__ = ["PoweredLiftFlight", "PoweredLiftState", "STAGES"]
