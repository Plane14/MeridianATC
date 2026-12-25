from __future__ import annotations

from ._shared import log, threading, time, timed


class RuntimeMixin:
    """The runtime's two lane threads.

    Telemetry owns simulator reads and publishes immutable AircraftState
    snapshots. The First Officer owns aircraft control and runs at control
    cadence rather than waiting behind radio, traffic, weather or database
    work. The situation loop remains the ATC sequencer and consumes the
    newest published snapshot.
    """

    # Closed-loop control wants a control cadence, not the radio loop's
    # four passes a second. Twenty hertz is quick enough for rotorcraft
    # cyclic work and cheap when the FO is disengaged (tick returns at once).
    CONTROL_INTERVAL_S = 0.05
    TELEMETRY_MIN_INTERVAL_S = 0.02

    def _start_runtime_threads(self) -> None:
        if self._telemetry_thread is None or not self._telemetry_thread.is_alive():
            self._telemetry_thread = threading.Thread(
                target=self._telemetry_loop,
                name="MeridianATC-telemetry", daemon=True)
            self._telemetry_thread.start()
        if self._autonomous_thread is None or not self._autonomous_thread.is_alive():
            self._autonomous_thread = threading.Thread(
                target=self._autonomous_loop,
                name="MeridianATC-controls", daemon=True)
            self._autonomous_thread.start()

    def _telemetry_interval(self) -> float:
        interval = max(self.TELEMETRY_MIN_INTERVAL_S,
                       float(self.config.sim.poll_interval_s))
        autonomous = self.autonomous_flight
        active = bool(
            getattr(autonomous, "enabled", False)
            or getattr(self.config.immersion, "autonomous_flight", False))
        if autonomous is not None and active:
            # Closed-loop control may not fly quarter-second-old
            # measurements. The simulator subscription is opened at the
            # same cadence; this lane must not then sit on the reads.
            interval = min(interval, self.CONTROL_INTERVAL_S)
        return interval

    def _telemetry_loop(self) -> None:
        failed = False
        while not self._stop.is_set():
            started = time.monotonic()
            src = self.source
            io_lock = getattr(self, "_source_io_lock", None)
            try:
                with timed("telemetry.read", warn_over_ms=500):
                    if io_lock is not None:
                        # Reading and publishing under the IO lock keeps an
                        # adopted source's first snapshot from being overtaken
                        # by an older read that was already in flight.
                        with io_lock:
                            if self.source is src:
                                self._publish_state(src.read())
                    else:
                        self._publish_state(src.read())
            except Exception as exc:
                if not failed:
                    log.warning("telemetry read failed; flying on the last "
                                "numbers: %s", exc, exc_info=True)
                failed = True
            else:
                if failed:
                    log.info("telemetry reads recovered")
                failed = False
            interval = self._telemetry_interval()
            elapsed = time.monotonic() - started
            self._stop.wait(max(self.TELEMETRY_MIN_INTERVAL_S,
                                interval - elapsed))

    def _autonomous_loop(self) -> None:
        failed = False
        while not self._stop.is_set():
            autonomous = self.autonomous_flight
            if autonomous is not None:
                try:
                    with timed("controls.tick", warn_over_ms=100):
                        autonomous.tick()
                except Exception:
                    if not failed:
                        log.warning("autonomous flight raised", exc_info=True)
                    failed = True
                else:
                    if failed:
                        log.info("autonomous flight recovered")
                    failed = False
            self._stop.wait(self.CONTROL_INTERVAL_S)

    def _join_lane(self, attribute: str, label: str) -> None:
        thread = getattr(self, attribute, None)
        if thread is None or thread is threading.current_thread():
            return
        thread.join(timeout=2.0)
        if thread.is_alive():
            log.warning("the %s thread is still finishing during shutdown", label)

    def _stop_runtime_threads(self) -> None:
        self._join_lane("_telemetry_thread", "telemetry")
        self._join_lane("_autonomous_thread", "control")

    def runtime_threads(self) -> dict[str, bool]:
        """Lane liveness, for diagnostics and tests."""
        return {
            "telemetry": bool(self._telemetry_thread
                              and self._telemetry_thread.is_alive()),
            "controls": bool(self._autonomous_thread
                             and self._autonomous_thread.is_alive()),
            "situation": bool(self._situation_thread
                              and self._situation_thread.is_alive()),
        }
