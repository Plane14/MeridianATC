from __future__ import annotations

from queue import Empty

from ..final import course_over_ground
from ..pilot import PilotSpeech
from ..trafficinfo import closest_approach
from ._shared import AutonomousPhase, log, time

_ESTIMATED_RA_FLOOR_FT = 1500.0


def _tcas_rate(message: int, current_fpm: float) -> float:
    if message in (1, 2, 3, 4):
        return 2500.0 if message == 3 else 1500.0
    if message in (6, 7, 8, 9):
        return -2500.0 if message == 8 else -1500.0
    return current_fpm if message in (11, 12) else 0.0


class _Safety_alerts:
    def receive_safety_alert(self, session, station, instruction) -> None:
        if self._enabled:
            self._safety_inbox.put((session, station, instruction))

    def _safety_transmit(self, text: str) -> bool:
        if not text or not self._radio_quiet() or not self._unkeyed():
            return False
        transmit = getattr(getattr(self, "crew", None), "transmit", None)
        if transmit is None:
            return False
        try:
            transmit(text)
        except Exception:
            log.debug("first officer safety transmission failed", exc_info=True)
            return False
        self.state.last_radio_at = time.monotonic()
        return True

    def _fly_safety_alert(self, state, now: float) -> bool:
        inbox = getattr(self, "_safety_inbox", None)
        active = getattr(self.state, "safety_target", None)
        if inbox is not None:
            while True:
                try:
                    session, station, instruction = inbox.get_nowait()
                except Empty:
                    break
                if session is not self.session or now - instruction.issued_at > 15.0:
                    continue
                if active is not None and active[1].kind == "low_altitude_alert":
                    continue
                values = instruction.values
                altitude = 0.0
                if instruction.kind == "low_altitude_alert":
                    altitude = max(values["minimum_ft"], state.altitude_ft
                                   + max(500.0, 1500.0 - state.altitude_agl_ft))
                active = (station, instruction, altitude, now, False)
        if active is None:
            return False
        station, instruction, altitude, started, acknowledged = active
        if state.on_ground:
            self.state.safety_target = None
            return False
        self.state.safety_target = active
        if not altitude and (getattr(state, "tcas_advisory", None) == 2
                             or getattr(self.state, "collision_resolution", None)
                             or getattr(self.session, "tcas_ra_active", False)):
            return False
        if now - started > 120.0:
            self.state.safety_target = None
            return False
        values = instruction.values
        heading = values.get("heading", -1.0)
        vertical_target = values.get("altitude_ft")
        vertical_rate = values.get("vertical_speed_fpm")
        if not acknowledged:
            p = self.brain.for_station(station, instruction.language)
            aircraft = self.session.aircraft
            speech = PilotSpeech(instruction.language, p)
            if altitude:
                reply = speech.level(aircraft, altitude)
            elif vertical_target is not None:
                reply = speech.level(aircraft, vertical_target,
                                     climbing=vertical_target >= state.altitude_ft)
            elif heading >= 0:
                reply = speech.heading(aircraft, heading)
            else:
                reply = speech.report(aircraft, instruction.text)
            if self._safety_transmit(reply):
                self.state.safety_target = (station, instruction, altitude, started, True)
                acknowledged = True
        if altitude:
            error = altitude - state.altitude_ft
            level = error <= 0 and abs(state.vertical_speed_fpm) < 200
            if level and acknowledged:
                p = self.brain.for_station(station, instruction.language)
                report = PilotSpeech(instruction.language, p).report(
                    self.session.aircraft, p.alt(altitude))
                if self._safety_transmit(report):
                    self.state.safety_target = None
            target = altitude + 100.0
            rate = min(2000.0, max(0.0, (target - state.altitude_ft) * 5))
            self._fly_safety_command(state, target, rate=0.0 if level else rate)
        else:
            if now - started >= 35.0:
                self.state.safety_target = None
                return False
            if vertical_target is None:
                vertical_target = state.altitude_ft
            error = vertical_target - state.altitude_ft
            rate = vertical_rate if vertical_rate is not None else max(-2000, min(2000, error * 5))
            self._fly_safety_command(state, vertical_target, rate=rate, heading=heading)
        return True

    def _fly_safety_command(self, state, altitude, rate=0.0, heading=-1.0) -> None:
        self._sim_ai_release(state)
        self._end_avoidance()
        if self._heli is not None:
            self._heli.fly_safety_command(state, altitude, rate, heading)
        else:
            if getattr(self.state, "ap_apr_mode", False):
                self.director.approach(False)
                self.state.ap_apr_mode = False
            self._apply_flight_director(state, altitude=altitude, vs_fpm=rate,
                                        heading=heading, prefer_vs=True)

    def _estimated_resolution(self, state, tracked: str) -> tuple[float, str] | None:
        if self._heli is not None or (not tracked and state.altitude_agl_ft < _ESTIMATED_RA_FLOOR_FT) \
                or self.state.phase not in (AutonomousPhase.CLIMB, AutonomousPhase.CRUISE,
                                           AutonomousPhase.DESCENT):
            return None
        course = course_over_ground(state)
        if not state.has_position or course is None or state.ground_speed_kt < 40:
            return None
        threats = []
        for contact in self._surface_contacts():
            if contact.on_ground or contact.altitude_ft == 0 or not contact.written \
                    or contact.written == self.session.aircraft.callsign.written:
                continue
            miss, seconds, gap = closest_approach(
                state.latitude, state.longitude, state.altitude_ft,
                course, state.ground_speed_kt, contact.latitude, contact.longitude,
                contact.altitude_ft, contact.heading, contact.ground_speed_kt,
                own_vs_fpm=state.vertical_speed_fpm, vs_fpm=contact.vertical_rate_fpm,
                horizon_s=25.0)
            if contact.written == tracked and seconds > 0 and miss < 0.55:
                threats.append((seconds, miss, contact.written, 0.0))
            elif 0 < seconds < 25 and miss < 0.35 and gap < 350:
                relative = (contact.altitude_ft - state.altitude_ft
                            + seconds * (contact.vertical_rate_fpm
                                         - state.vertical_speed_fpm) / 60)
                available = max(0.0, state.altitude_agl_ft - _ESTIMATED_RA_FLOOR_FT)
                rate = -min(1500.0, available * 60 / seconds) if relative > 0 else 1500.0
                threats.append((seconds, miss, contact.written, rate))
        if threats:
            _, _, contact, rate = min(threats)
            return rate, contact
        return None

    def _fly_collision_resolution(self, state) -> bool:
        active = getattr(self.state, "collision_resolution", None)
        if state.on_ground:
            if active is not None:
                self.state.collision_resolution = None
            return False
        advisory = getattr(state, "tcas_advisory", None)
        if advisory is not None:
            estimate = ((_tcas_rate(state.tcas_message, state.vertical_speed_fpm), "")
                        if advisory == 2 else None)
        else:
            tracked = active[3] if active is not None else ""
            estimate = self._estimated_resolution(state, tracked)
        if active is None and estimate is None:
            return False
        indicated = self._flown_altitude_ft(state)
        if active is None:
            altitude = self.session.assigned_altitude_ft or indicated
            heading = self.session.assigned_heading
            active = (altitude, heading, estimate[0], estimate[1], False, False, None)
        altitude, heading, rate, tracked, reported, returning, hold = active
        aircraft = self.session.aircraft
        name = aircraft.spoken(True)
        if estimate is not None:
            new_rate, contact = estimate
            if advisory is not None or new_rate or contact != tracked:
                rate = new_rate
            if not reported or returning:
                reported = self._safety_transmit(f"TCAS RA, {name}.")
            hold = indicated if hold is None or rate else hold
            self.state.collision_resolution = (altitude, heading, rate, contact,
                                               reported, False, hold)
            target = indicated + (1200 if rate > 0 else -1200) if rate else hold
            command_rate = rate
            if advisory is None and rate < 0:
                available = max(0.0, state.altitude_agl_ft - _ESTIMATED_RA_FLOOR_FT)
                target = max(target, indicated - available)
                command_rate = max(rate, -available * 3)
            self._fly_safety_command(state, target, command_rate)
            return True
        clearance = f"{altitude:.0f} feet"
        if heading is not None:
            clearance += f", heading {round(heading) % 360:03}"
        if not returning:
            returning = not reported or self._safety_transmit(
                f"Clear of conflict, returning to {clearance}, {name}.")
            self.state.collision_resolution = (altitude, heading, rate, tracked,
                                               reported, returning, hold)
            return True
        error = altitude - indicated
        heading_error = (abs((heading - state.heading_magnetic + 180) % 360 - 180)
                         if heading is not None else 0.0)
        if returning and abs(error) < 100 and heading_error < 8 and (
                not reported or self._safety_transmit(
                    f"Clear of conflict, {clearance} resumed, {name}.")):
            self.state.collision_resolution = None
            return False
        self.state.collision_resolution = (altitude, heading, rate, tracked,
                                           reported, returning, hold)
        rate = max(-1500, min(1500, error * 3)) if abs(error) >= 100 else 0.0
        self._fly_safety_command(state, altitude, rate,
                                 heading if heading is not None else -1.0)
        return True
