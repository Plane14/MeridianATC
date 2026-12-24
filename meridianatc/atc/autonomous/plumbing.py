from __future__ import annotations

import math

from ._shared import (
    _SUB_RESETS,
    FlightDirector,
    fly,
    time,
    vspeeds,
)


class PlumbingMixin:
    def _ground_brake(self, state, on: bool) -> None:
        """Set the parking brake -- or, on a trapped-pressure hydraulic
        aeroplane, hold the toe brakes instead. The hydraulic valve is a
        ratchet: once it parks with the accumulator pressurised nothing
        reachable from outside releases it (probed live on the 12.4.4
        Baron -- valve writes, ratio writes, commands all dead), and the
        aeroplane then fights its own brakes at full power until the
        cylinders cook or the gear fails. The toe brakes vent the moment
        they are released, so they are the only safe holding brake on
        those aeroplanes anywhere in ground operations."""
        # There is no safe moment for the handle at all: set it before
        # the start and the engines pressurise the system while it is
        # parked -- the ratchet closes with the flight still ahead, which
        # is exactly how the 22:51 roll came to be run against a brake
        # that could never again release. The toe brakes hold everything
        # the chain ever needs held; a parked aeroplane rolling away
        # after shutdown is the small price beside a takeoff run against
        # full braking.
        if getattr(state, "parking_brake_trap", False):
            if on:
                self.director.brakes(0.6)
            else:
                # The substitute must release what it set: the toe brakes
                # the ratchet guard applied are still brake, and a release
                # that only moves the handle leaves the aeroplane held at
                # sixty percent pedal while the chain powers against it --
                # the line-up wedge the heartbeat caught, throttle a third
                # open and the airframe standing still.
                self.director.brakes(0.0)
            # On a trap aeroplane the handle is written off no matter what
            # was asked: the valve is a ratchet, and the handle left set
            # while the engines pressurise the system is the brake that
            # never releases again -- the spawn state carries it set, and
            # every start that follows closes the ratchet before the roll.
            self.director.parking_brake(False)
            return True
        self.director.parking_brake(on)
        return True


    # -- plumbing ---------------------------------------------------------

    def _type_code_now(self) -> str:
        """The ICAO type the session currently believes the model is.

        Read live: the identification settles a read or two after the
        first state arrives -- a BE58 answer corrected to the C172 the
        ramp actually holds is a normal session start. Caches stamped
        with the early guess are dropped when the code changes, so the
        figures a takeoff is flown with belong to the aeroplane's own
        name, not the first guess's.
        """
        return getattr(getattr(getattr(self, "session", None),
                               "aircraft", None), "type_code", "") or ""

    @property
    def director(self) -> FlightDirector:
        """The hands, made on first use so a missing sim is not an error.

        The engine swaps ``self.sim`` when the simulator reconnects, so a
        director holding the old source is remade rather than kept.
        """
        cur = getattr(self, "_dir", None)
        sim = getattr(self, "sim", None)
        if cur is None or cur.sim is not sim:
            self._dir = FlightDirector(sim, getattr(self, "_ap_mode", "managed"))
        return self._dir

    @property
    def performance(self) -> fly.Performance:
        code = self._type_code_now()
        # An unstamped figure is trusted -- it was put there on purpose.
        # Only a figure this property computed for another code is a
        # wrong-aeroplane cache, dropped when the code moves on.
        perf_stale = getattr(self, "_perf_computed", False) \
            and getattr(self, "_perf_code", None) != code
        if getattr(self, "_perf", None) is None or perf_stale:
            session = getattr(self, "session", None)
            light = getattr(getattr(session, "profile", None),
                            "kind", "") in ("piston_single", "piston_twin",
                                            "light")
            base = fly.performance_for(code, light=light)
            title = getattr(getattr(session, "aircraft", None),
                            "title", "") or ""
            # What the model says about itself, for a borrowed profile to
            # be retuned by: the profile nearest this aeroplane is flown
            # at this aeroplane's own speeds, not the profile's donor's.
            declared: dict = {}
            try:
                state = self.get_state()
            except Exception:
                state = None
            if state is not None:
                # A negative answer is the sim's "not set", not a speed:
                # it must not stand in front of the takeoff fallback.
                min_rot = float(getattr(state, "min_rotation_kt", 0.0)
                                or 0.0)
                takeoff = float(getattr(state, "design_takeoff_kt", 0.0)
                                or 0.0)
                declared = {
                    # A design takeoff figure is the climb-away speed,
                    # not the unstick: rotating at it flies the ground
                    # run on. Borrowed, it is pulled back to the rotate
                    # speed the aeroplane's own number is nearest to.
                    "rotate_kt": (min_rot if min_rot > 0.0
                                  else takeoff * 0.9),
                    # A design figure is the model's Vno, not its cruise
                    # speed: borrowed at face value a profile's owner was
                    # cruised at the top of the green arc. Pulled back to
                    # a cruise setting it is the aeroplane's own figure.
                    "cruise_kt": float(getattr(state, "estimated_cruise_kt",
                                               0.0)
                                       or 0.75
                                       * float(getattr(state,
                                                       "design_vc_kt",
                                                       0.0) or 0.0)),
                    "approach_kt": float(getattr(state, "design_vs0_kt", 0.0)
                                         or 0.0) * 1.3,
                    "descend_fpm": float(
                        getattr(state, "typical_descent_fpm", 0.0) or 0.0),
                }
                declared = {k: v for k, v in declared.items() if v > 0}
            from ..autofly import override
            self._perf = override(
                code, title, base,
                aircraft_class=getattr(self, "_aircraft_class", "") or "",
                declared=declared)
            self._perf_computed = True
        self._perf_code = code
        return self._perf

    @property
    def _use_pids(self) -> bool:
        """Whether the hand-flown axes run the closed-loop laws.

        Read live rather than remembered: a model that misbehaves under a
        loop can be handed back to the open-loop rules mid-flight, and a
        test harness that never ran ``__init__`` gets the default rather
        than an AttributeError.
        """
        return bool(getattr(
            getattr(self, "config", None), "immersion", None)
            and getattr(self.config.immersion, "autonomous_pid", True))

    @property
    def _adaptive(self) -> bool:
        """Whether the loops may learn and remember this model's
        peculiarities, read live like ``_use_pids``."""
        return bool(getattr(
            getattr(self, "config", None), "immersion", None)
            and getattr(self.config.immersion, "autonomous_adaptive", True))

    @property
    def gains(self):
        """The closed-loop gains for what is being flown.

        Resolved where the performance figures are: the class bundle,
        refined channel by channel where an autofly profile's handling
        block matches this add-on's title.
        """
        code = self._type_code_now()
        gains_stale = getattr(self, "_gains_computed", False) \
            and getattr(self, "_gains_code", None) != code
        if getattr(self, "_gains", None) is None or gains_stale:
            from ..autofly import handling
            from ..control_gains import fixed_wing_gains
            title = getattr(getattr(self.session, "aircraft", None),
                            "title", "") or ""
            self._gains = handling(
                code, title, fixed_wing_gains(self.performance),
                aircraft_class=getattr(self, "_aircraft_class", "") or "")
            self._gains_computed = True
        self._gains_code = code
        return self._gains

    def _pid(self, channel: str):
        """The loop on one hand-flown axis, made on first use."""
        pids = getattr(self, "_pids", None)
        if pids is None:
            pids = self._pids = {}
        pid = pids.get(channel)
        if pid is None:
            adapt = getattr(self, "_adapt", None)
            if adapt is not None:
                from ..adaptation import AdaptivePid
                pid = AdaptivePid(channel, adapt,
                                  getattr(self.gains, channel))
            else:
                from ..control import Pid
                pid = Pid(getattr(self.gains, channel))
            pids[channel] = pid
        return pid

    def _stated_speeds(self):
        """The V-speeds the pilot stated for this flight, or None."""
        stated = getattr(getattr(self, "crew", None), "_stated", None)
        if stated is None:
            return None
        values = {}
        for name in ("v1", "vr", "v2", "vapp"):
            raw = getattr(stated, name, None)
            if raw is None:
                continue
            if isinstance(raw, bool) or not isinstance(raw, (int, float)):
                return None
            value = float(raw)
            if not math.isfinite(value) or value <= 0.0:
                continue
            values[name] = value
        return vspeeds.Stated(**values) if values else None

    def _refresh_speeds(self, state=None) -> None:
        """Recompute the cached V-speeds when the pilot stated new ones.

        A no-op until the takeoff has resolved the flight's speeds, or
        when the crew have no stated speeds to contribute -- so the
        manual figures a test or panel may have placed on the state are
        left alone.
        """
        if not getattr(self, "_speeds_computed", False) \
                and self._stated_speeds() is None:
            return
        try:
            self._compute_speeds(state)
        except Exception:
            return

    def _compute_speeds(self, state=None) -> vspeeds.Speeds:
        """This leg's V-speeds, once: the model's own where it declares
        them, the table where it does not, and the pilot's stated
        figures over either where they gave them."""
        code = self._type_code_now()
        stated = self._stated_speeds()
        stated_key = (None if stated is None else
                      (stated.v1, stated.vr, stated.v2, stated.vapp))
        # As with ``performance``: an unstamped figure is trusted, only a
        # figure computed under another code or from different stated
        # speeds is a stale cache.
        speeds_stale = (
            getattr(self, "_speeds_computed", False)
            and (getattr(self, "_speeds_code", None) != code
                 or getattr(self, "_speeds_stated", None) != stated_key))
        if getattr(self, "_speeds", None) is not None and not speeds_stale:
            return self._speeds
        if state is None:
            state = self.get_state()
        cls = getattr(self, "_aircraft_class", "") or "airliner"
        self._speeds = vspeeds.speeds_for(
            code, cls, stated=stated,
            min_rotation_kt=float(getattr(state, "min_rotation_kt", 0.0) or 0.0),
            design_takeoff_kt=float(getattr(state, "design_takeoff_kt", 0.0)
                                    or 0.0))
        s = self.state
        s.v1_kt = float(self._speeds.v1 or 0.0)
        s.vr_kt = float(self._speeds.vr or 0.0)
        s.v2_kt = float(self._speeds.v2 or 0.0)
        s.vapp_kt = float(self._speeds.vapp or 0.0)
        # The model's own landing-configuration stall speed is a floor
        # under the approach speed: Vapp is the 1.3 Vso margin, not a
        # margin over the clean Vs1. X-Plane's SR22 publishes the clean
        # figure high enough that the old Vs1 floor turned the handbook's
        # 80-knot final into 92.5 knots -- far too much energy for a
        # 1,500 ft strip.
        # The stall floor under Vapp uses the envelope-resolved figure,
        # not the sim's raw design label: X-Plane's C90B publishes 90 kt
        # where the real aeroplane's Vso is 76, and trusting the label
        # inflated every approach target to 117 (the live LECO runs).
        env = self._airframe_envelope(state)
        vs0 = env.vs0_kt or float(getattr(state, "design_vs0_kt", 0.0) or 0.0)
        if vs0 > 0 and (not s.vapp_kt or s.vapp_kt < vs0 * 1.3):
            s.vapp_kt = vs0 * 1.3
        s.climb_kt = self.performance.climb_kt
        self._speeds_code = code
        self._speeds_stated = stated_key
        self._speeds_computed = True
        return self._speeds

    # The sub-step each phase starts in when its transition leaves
    # ``state.sub`` blank.  Used to run the same hand-state resets as an
    # explicit ``_goto_sub`` into that default sub.
    _PHASE_ENTRY_SUB = {
        "preflight": "systems",
        "request_clearance": "clearance",
        "pushback": "engines",
        "taxi_out": "taxi",
        "holding_short": "hold",
        "line_up": "align",
        "takeoff": "wait_clearance",
        "landing": "flare",
        "taxi_in": "taxi",
        "parked": "park",
        "shutdown": "secure",
        "turnaround": "pick",
    }

    def _apply_sub_resets(self, sub: str) -> None:
        """Reset hand-flown memory for a new sub-step.

        Shared by ``_goto_sub`` and ``_transition``: a phase transition
        clears ``state.sub`` and the handler reads the blank as its
        default sub without calling ``_goto_sub``, so the reset has to
        happen at the transition as well or taxi's wound pedal/tiller/
        S-turn state leaks into line-up and the takeoff roll.
        """
        # The hand-flown axes start each sub clean: a flare does not want
        # the integrator the taxi wound, and a new rotation does not want
        # the rejected one's.
        for channel in _SUB_RESETS.get(sub, ()):
            pid = getattr(self, "_pids", {}).get(channel)
            if pid is not None:
                pid.reset()
        # A roll starts with the foot it is given, not the one the last
        # roll ended on: the rejected roll's saturated demand walked
        # back in as the next roll's opening ask if the memory carried.
        # The heading bug's write is a one-shot per roll the same way.
        if sub == "roll":
            self._roll_pedal_out = 0.0
            self._takeoff_pedal_out = 0.0
            self._roll_integral = 0.0
            self._roll_bug_sent = False
        if sub in ("taxi", "roll", "rollout", "align", "abort"):
            self._pedal_out = 0.0
            self._roll_pedal_out = 0.0
            self._takeoff_pedal_out = 0.0
            self._roll_integral = 0.0
            self._steer_want = None
            self._turn_commit = 0
            self._turn_rate_dps = 0.0
            self._steer_last_hdg = None
            self._steer_hdg_at = 0.0
            self._pedal_demand = 0.0
            self._demand_streak = 0
            self._weak_streak = 0
            self._brake_demand = 0.0
            s_turn = getattr(self, "_s_turn", None)
            if s_turn is not None and hasattr(s_turn, "reset"):
                s_turn.reset()

    def _sync_blank_sub_reset(self, default_sub: str) -> None:
        """Run a default-sub reset once when a handler sees a blank sub.

        ``_transition`` already does this for phases entered through it;
        this covers manually-seeded or spawned states whose handler
        reads ``state.sub or "align"`` without calling ``_goto_sub``.
        """
        if getattr(self.state, "sub", ""):
            return
        key = (getattr(self.state, "phase", None), default_sub)
        if getattr(self, "_blank_sub_reset_key", None) == key:
            return
        self._blank_sub_reset_key = key
        self._apply_sub_resets(default_sub)

    def _goto_sub(self, sub: str) -> None:
        """A new sub-step inside the phase."""
        self.state.sub = sub
        self.state.sub_entered_at = time.monotonic()
        self._apply_sub_resets(sub)

    def _sub_age(self) -> float:
        return time.monotonic() - self.state.sub_entered_at

    def _phase_overdue(self, key: str, age_s: float,
                       limit_s: float, text: str) -> None:
        """Say once that a phase is running long, and carry on with it.

        A phase is done when the aeroplane gets there, not when a clock
        says so: a descent held high by ATC, a climb the weight makes
        slow, an approach sequenced behind the field's traffic all run
        past any honest number, and an error there lands the FO's hands
        off a flight that was fine. The warning is logged once; the
        work goes on.
        """
        if key in self.state.overdue or age_s <= limit_s:
            return
        self.state.overdue.add(key)
        self._emit("warning", text, f"autonomous.{key}.overdue")

