from __future__ import annotations

import contextlib

from ..navdata import simspace
from ._shared import (
    AircraftState,
    Future,
    ManualSource,
    autofly_limit,
    capabilities,
    log,
    open_source,
    replace,
    threading,
    time,
)


class SimLinkMixin:
    # ------------------------------------------------------------------
    # the simulator link, watched rather than assumed
    # ------------------------------------------------------------------

    def attach_simulator(self) -> bool:
        """Try to take the aircraft state from the simulator, now.

        Returns whether it worked. Safe to call repeatedly: a failed attempt
        leaves whatever source was already in place, so a flight that started
        without a simulator carries on rather than losing its position to a
        half-built connection.
        """
        return self._adopt_simulator(open_source(**self._simulator_options()))

    def _simulator_options(self) -> dict:
        poll = self.config.sim.poll_interval_s
        if getattr(self.config.immersion, "autonomous_flight", False):
            # The control lane runs at twenty hertz by design. Letting the
            # simulator subscription default to four hertz turns that into
            # a sample-and-hold loop; in a light helicopter the quarter-
            # second stale measurement is itself the limit cycle.
            poll = min(poll, 0.05)
        return dict(poll_interval=poll,
                    simulator=self.config.sim.simulator,
                    xplane_host=self.config.sim.xplane_host,
                    xplane_port=self.config.sim.xplane_port,
                    xplane_web_port=self.config.sim.xplane_web_port,
                    dll_path=self.config.sim.simconnect_dll)

    def _adopt_simulator(self, sim) -> bool:
        if isinstance(sim, ManualSource):
            sim.close()
            return False

        try:
            state = sim.read()
            if not state.connected:
                sim.close()
                return False
        except Exception:
            log.warning("could not read the candidate simulator source", exc_info=True)
            try:
                sim.close()
            except Exception:
                log.warning("could not close the rejected simulator source", exc_info=True)
            return False

        io_lock = getattr(self, "_source_io_lock", None)
        if io_lock is not None:
            with io_lock:
                previous = self.source
                self.source = sim
                self._sim_source = sim
                self._sim_was_connected = True
                if previous is not sim:
                    try:
                        previous.close()
                    except Exception:
                        log.debug("could not close the previous state source",
                                  exc_info=True)
        else:
            previous = self.source
            self.source = sim
            self._sim_source = sim
            self._sim_was_connected = True
            if previous is not sim:
                try:
                    previous.close()
                except Exception:
                    log.debug("could not close the previous state source",
                              exc_info=True)
        # Read once before anything is told the sim is here, so the first
        # thing that asks gets the aeroplane's real position rather than the
        # placeholder the manual source was holding.
        self._publish_state(state)
        if not capabilities(self.state.source).lvars:
            self._detach_simulator_integrations()
            self.emit("info", "X-Plane connected. Airport data uses apt.dat/CIFP; "
                      "GSX is MSFS-only (use BetterPushback or native tug on X-Plane).",
                      key="log.xplane_limits")

        # Update autonomous flight with the new sim source
        if self.autonomous_flight and hasattr(self.autonomous_flight, 'sim'):
            # Do not let a control tick finish a write through the source
            # being replaced. The FO's own lock makes the handoff atomic.
            control_lock = getattr(self.autonomous_flight, "_control_lock", None)
            if hasattr(control_lock, "__enter__"):
                with control_lock:
                    self.autonomous_flight.sim = sim
            else:
                self.autonomous_flight.sim = sim
            if self.config.immersion.autonomous_flight and not autofly_limit(self.state):
                self.autonomous_flight.enable()

        simulator = capabilities(self.state.source).name
        self.emit("info", f"Connected to {simulator}.",
                  key="log.sim_connected_name", simulator=simulator)
        # The ground handling, which needs the simulator to be there before
        # it can open a channel of its own. It used to be written and never
        # called, which is the whole of why GSX appeared to do nothing: the
        # variables were never read and the menu was never reachable.
        try:
            self.attach_lvar_bridge()
        except Exception:
            log.debug("could not attach the local variable bridge",
                      exc_info=True)
        if self.attach_simulator_traffic():
            self.emit("info", "Traffic will be visible in the simulator.",
                      key="log.traffic_visible")
        self.open_simulator_frequencies()
        # The airports whose frequencies were read from the last session are
        # not this session's; ask again.
        self._reset_caches_for_source(self.state.source)
        # The sim's own airspace: X-Plane's files start parsing, MSFS's
        # panel starts feeding back the boundaries it finds.
        simspace.attach(self.state.source)
        return True

    def _reset_caches_for_source(self, source_name: str = "") -> None:
        """Invalidate per-simulator caches, sticky flags, and in-flight IO workers."""
        self._source_gen = getattr(self, "_source_gen", 0) + 1
        self._facilities_done.clear()
        for set_attr in ("_ground_asked", "_ground_dead", "_procedures_asked",
                         "_approaches_asked", "_stairs_said"):
            coll = getattr(self, set_attr, None)
            if isinstance(coll, set):
                coll.clear()
        for dict_attr in ("_ground_ready", "_runways_said"):
            mapping = getattr(self, dict_attr, None)
            if isinstance(mapping, dict):
                mapping.clear()
        if hasattr(self, "_weather_lock"):
            with self._weather_lock:
                self._weather_cache.clear()
                self._weather_checked.clear()
        if hasattr(self, "_atis_lock"):
            with self._atis_lock:
                self._atis.clear()
                self._atis_letters.clear()
                self._atis_stale.clear()
        self._sim_plan_requested = False
        self._sim_plan_at = 0.0
        self._sim_plan_seen = ""
        self._sim_plan_path = ""
        self._sim_plan_mtime = 0.0
        self._sim_plan_stat_at = 0.0
        self._sim_plan_fp = None
        self._ground_seen = None
        self._ground_disagrees = 0
        self._last_com1 = 0.0
        self._last_com2 = 0.0
        self._xplane_csl_fallback = False
        self._xptraffic_notice = False
        self._xp_msfs_notice = False
        self._followme_on = False
        self._route_sent = None
        if hasattr(self, "_refresh_live_feed"):
            try:
                self._refresh_live_feed()
            except Exception:
                log.debug("live feed re-evaluation failed during source reset",
                          exc_info=True)
        if source_name == "xplane" and hasattr(self, "traffic"):
            self.traffic.has_livery = None
        elif source_name != "xplane":
            src = getattr(self, "source", None)
            for attr in ("fms_reader", "fms_cruise_prober", "fms_cycle_reader"):
                if src is not None and hasattr(src, attr):
                    setattr(src, attr, None)
            if src is not None and hasattr(src, "set_plugin_bridge"):
                with contextlib.suppress(Exception):
                    src.set_plugin_bridge(None)

    def _detach_simulator_integrations(self) -> None:
        self._source_gen = getattr(self, "_source_gen", 0) + 1
        simspace.detach()
        for integration in (self.simvehicles, self.simdoors, self.simsystems,
                            self.servicepoints, self.simtraffic, self.simwatch):
            integration.detach()
        self.facilities.close()
        bridge = self.gsx.bridge
        if bridge is not None:
            bridge.close()
        self.gsx.attach(None)
        self.traffic.await_observed = False
        self.traffic.has_livery = None
        self._followme_on = False
        self._route_sent = None

    def _start_simulator_attempt(self) -> None:
        options = self._simulator_options()
        attempt = self._sim_attempt = Future()

        def connect():
            try:
                attempt.set_result(open_source(**options))
            except Exception as exc:
                attempt.set_exception(exc)

        threading.Thread(target=connect, name="MeridianATC-simulator", daemon=True).start()

    def _discard_simulator_attempt(self) -> None:
        with self._sim_lock:
            self._discard_simulator_attempt_locked()

    def _discard_simulator_attempt_locked(self) -> None:
        attempt = self._sim_attempt
        self._sim_attempt = None
        if attempt is not None:
            def close(result):
                try:
                    result.result().close()
                except Exception:
                    log.debug("discarded simulator attempt", exc_info=True)
            attempt.add_done_callback(close)

    def want_simulator(self, wanted: bool) -> None:
        """Start or stop looking for the simulator, without a restart.

        Turning it on tries immediately rather than waiting out the
        reconnect interval, because a pilot who has just flicked the switch
        is watching for something to happen.
        """
        with self._sim_lock:
            self._want_simulator_locked(wanted)

    def _drop_simulator_to_manual(self, link, held: AircraftState) -> None:
        """Close ``link``, switch FO and engine back to a manual source."""
        auto = getattr(self, "autonomous_flight", None)
        control_lock = getattr(auto, "_control_lock", None) if auto is not None else None
        manual = ManualSource(held)

        def _swap():
            io_lock = getattr(self, "_source_io_lock", None)
            if io_lock is not None:
                with io_lock:
                    try:
                        link.close()
                    except Exception:
                        log.debug("could not close the simulator source", exc_info=True)
                    self.source = manual
                    self._sim_source = None
            else:
                try:
                    link.close()
                except Exception:
                    log.debug("could not close the simulator source", exc_info=True)
                self.source = manual
                self._sim_source = None
            if auto is not None:
                auto.sim = manual

        if control_lock is not None:
            with control_lock:
                _swap()
        else:
            _swap()
        self.refresh_state()

    def _want_simulator_locked(self, wanted: bool) -> None:
        self._sim_wanted = bool(wanted)
        if not self._sim_wanted:
            self._discard_simulator_attempt()
            if self._sim_source is not None and self.source is self._sim_source:
                self._detach_simulator_integrations()
                self._drop_simulator_to_manual(
                    self.source,
                    replace(self.state, paused=False, stalled=False))
            self._next_sim_try = 0.0
            return
        self._next_sim_try = 0.0
        self._watch_simulator()

    # The shortest the engine will wait between attempts, whatever the
    # config says. Asking SimConnect for a connection it cannot give costs a
    # library call and a timeout, and doing that four times a second while
    # the simulator loads is how a panel becomes unresponsive waiting for the
    # thing it is waiting for.
    MIN_SIM_RETRY_S = 2.0

    def _retry_interval(self) -> float:
        return max(self.MIN_SIM_RETRY_S, self.config.sim.reconnect_interval_s)

    def _watch_simulator(self) -> None:
        """Connect when the simulator appears, and notice when it goes.

        This is the whole of the fix for a panel that sat at the departure
        airport with numbers that never moved. The old code connected once,
        during startup, and a pilot who opened this before the simulator had
        finished loading -- which is nearly everybody -- got the manual source
        for the entire flight with no way back.
        """
        with self._sim_lock:
            self._watch_simulator_locked()

    def _watch_simulator_locked(self) -> None:
        if not self._sim_wanted:
            return
        now = time.monotonic()

        link = self._sim_source
        if link is not None and self.source is link:
            # ``alive`` answers "still there" where ``connected`` answers
            # "fresh data this moment": a simulator deep in a stutter --
            # a scenery load, a frozen draw -- goes silent for seconds
            # without having gone, and a teardown here used to throw away
            # the session and every integration over it.
            if getattr(link, "alive", link.connected):
                return
            # It was there and has gone. Say so once, drop back to a manual
            # source holding the last known position, and start looking
            # again. The position is kept rather than zeroed: it is the best
            # guess there is, and zeroing it puts the aeroplane in the
            # Atlantic and every frequency out of range.
            self._sim_was_connected = False
            # The loss was announced, so a failed reconnect does not get a
            # second "not detected" -- that message is for never-having-been.
            self._sim_waiting_said = True
            self.emit("info", "Lost the simulator. Looking for it again.",
                      key="log.sim_lost")
            held = replace(self.state)
            held.connected = True
            held.source = "manual"
            held.paused = False
            held.stalled = False
            self._detach_simulator_integrations()
            self._drop_simulator_to_manual(link, held)
            self._next_sim_try = now + self._retry_interval()
            return

        if now < self._next_sim_try:
            return
        if self._sim_attempt is None:
            self._start_simulator_attempt()
            return
        if not self._sim_attempt.done():
            return
        attempt = self._sim_attempt
        self._sim_attempt = None
        self._next_sim_try = now + self._retry_interval()
        try:
            sim = attempt.result()
        except Exception:
            log.debug("simulator connection attempt failed", exc_info=True)
            self._note_simulator_waiting()
            return
        # ``open_source`` normally reports "no simulator" by returning a
        # ManualSource rather than raising. Treat that exactly like a failed
        # attempt: say once that the simulator is not detected, leave the
        # retry timer running, and never adopt the placeholder as the sim.
        if not self._adopt_simulator(sim):
            self._note_simulator_waiting()
            return
        self._sim_waiting_said = False
        # A flight built around a typed departure field is not the flight
        # the simulator is holding. Rebuild it from what is actually
        # there, which is what stops the panel insisting on the old
        # airport once the aeroplane is somewhere else.
        self.begin_session()

    def _note_simulator_waiting(self) -> None:
        """Say once that no simulator has answered yet."""
        if getattr(self, "_sim_waiting_said", False):
            return
        # Said here and not at start(): a connect attempt already in
        # flight is not a missing simulator, only an unanswered one.
        self._sim_waiting_said = True
        self.emit(
            "info",
            "Simulator not detected. Waiting for it, and flying from "
            "the manually set aircraft state until it appears.",
            key="log.sim_waiting",
        )

    # ------------------------------------------------------------------

    def rebind_ptt(self) -> None:
        """Move push-to-talk onto whatever the settings now say.

        Picking a different button used to save the number and change
        nothing: the listener was built once at startup, so the old button
        went on keying the microphone and the new one did nothing at all.
        From the pilot's side that is indistinguishable from the setting
        being ignored, because it was.

        Also the way a controller plugged in after startup gets used, and the
        way a failed binding recovers -- both leave no listener running, and
        both are fixed by building a new one.
        """
        if self._situation_thread is None or self._stop.is_set():
            return          # not running yet: start() will do this properly
        if self._ptt is not None:
            try:
                self._ptt.stop()
            except Exception as exc:
                log.debug("could not stop push-to-talk: %s", exc)
            self._ptt = None
        # A transmission keyed on the old button has nothing left to unkey
        # it, and would otherwise record until the microphone's own limit.
        self.end_transmission()
        self._start_ptt()

