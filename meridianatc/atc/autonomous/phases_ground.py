from __future__ import annotations

import logging
import time

from ._shared import (
    AutonomousPhase,
    Phase,
    capabilities,
    random,
    real_adapter,
)

log = logging.getLogger(__name__)


class PhasesGroundMixin:
    # -- the phase machine ----------------------------------------------------

    # How far down the runway the entry is before getting to the departure
    # end counts as a backtrack rather than a line-up -- an intersection
    # this near the numbers is just a lineup; and how close to the end the
    # backtrack turns round: enough pavement for the turn, none wasted.
    BACKTRACK_MIN_M = 250.0
    BACKTRACK_TURN_M = 60.0

    # The chance this crew asks for an intersection departure rather
    # than the full length -- a habit some pilots have and others
    # never take up.
    INTERSECTION_ASK = 0.30

    def _phase_preflight(self, state, now: float) -> None:
        """Preflight: aircraft configured, checks done, clearance next."""
        d = self.director
        sub = self.state.sub or "systems"

        if sub == "systems":
            on_water = hasattr(self, "_on_water") and self._on_water(state)
            from .. import aircraft_class as _ac
            cls = getattr(self, "_aircraft_class", "")
            wants_gpu = (not on_water and cls not in (
                _ac.PISTON_SINGLE, _ac.POWERED_LIFT,
            ) and getattr(self, "_flight_mode", "") not in (
                "glider", "lighter_than_air", "airship", "gyroplane", "manual_only",
            ))
            if wants_gpu and not getattr(self.state, "gpu_connected", False):
                # External power before the battery does the work: only mark
                # connected when the simulator accepted the GPU request.
                self.state.gpu_connected = bool(self.director.gpu(True))
            # Battery first, avionics still off: the light-aircraft
            # sequences deliberately protect the avionics buses until
            # after engine start, except for the brief fan/radio checks
            # the cards themselves perform.
            self._ensure_systems_on(state, avionics=False)
            # The outside checks a FO runs before the before-start list:
            # the assigned squawk in a standby transponder, the altimeter
            # set, the lights that belong on for the phase. ALT belongs
            # only to the runway/before-takeoff portion of the procedure.
            d.transponder(self.session.squawk or "1200")
            if getattr(state, "transponder_state", -1) in (0, 2):
                d.write("TRANSPONDER STATE:1", 1.0)
            if getattr(state, "kohlsman_hpa", 0.0) > 0 and self.session.altimeter:
                d.kohlsman(self._altimeter_hpa(self.session.altimeter))
            d.beacon(True)
            d.nav_lights(True)
            # The seatbelt event is a toggle, not a set: asking for "on"
            # where it is already on would switch it off.
            if not getattr(state, "seatbelt_sign", False):
                d.seatbelts(True)
            if not (hasattr(self, "_on_water") and self._on_water(state)):
                self._ground_brake(state, True)
            self._goto_sub("checklist")

        elif sub == "checklist":
            # A matched type card's exterior/interior preflight is a
            # separate POH card before the before-start one. The type
            # files name it "preflight"; leaving it out here meant those
            # cards loaded but were never read. Where a type has none the
            # runner simply has nothing to start, and the class's
            # before-start card still follows.
            self._run_checklist_for_phase("preflight")
            self._run_checklist_for_phase("before_start")
            self._goto_sub("clearance")

        elif sub == "clearance":
            # A crew's habits are settled once, the way the filing below
            # is: this one will take an intersection entry over the long
            # taxi to the numbers, where the runway has a legal one to
            # give. A helicopter departs from wherever it sits and has
            # no intersection to ask for.
            self.session.intersection_preferred = (
                not self._is_helicopter
                and random.random() < self.INTERSECTION_ASK)
            if not self.session.destination:
                self._continue_departure_from_clearance(state)
                return
            # What the flight is flown under is decided here, the way a
            # crew files it: the aircraft's operation and the weather
            # reported at both ends. A transport files IFR whatever the
            # sky; a light aeroplane goes VFR only where VMC lets it.
            self.session.ifr = self._ifr_required(state)
            flight_cfg = getattr(getattr(self, "config", None),
                                 "flight", None)
            if flight_cfg is not None:
                flight_cfg.ifr = self.session.ifr
            if self.session.ifr or self._clearance_position() is not None:
                # IFR always has a clearance to collect -- even where the
                # field cannot issue one, the ask is the filing. A VFR
                # departure only needs the release where somebody can
                # give one; on a broadcast field there is nothing to
                # collect before the push.
                self._transition(AutonomousPhase.REQUEST_CLEARANCE)
            else:
                self._continue_departure_from_clearance(state)

    def _phase_request_clearance(self, state, now: float) -> None:
        """Request the clearance or the release the rules need, and hold
        it read back before the push."""
        # An issued clearance is not a held one: every clearance here is
        # written down as an instruction owed a readback, and
        # ``clearance_read_back`` is set by the readback the controller
        # accepts -- not by the transmission that asked. Moving on the
        # issued flag is how a flight pushed back still owing delivery
        # its readback. A VFR release is held to the same standard: it is
        # remembered as the session's last instruction and its read_back
        # is the acceptance.
        if self._clearance_done():
            self._continue_departure_from_clearance(state)
            return
        # A VFR release refused below minima is the weather changing the
        # flight's mind for it: it re-files IFR, exactly what a pilot
        # does who cannot have VFR -- where IFR is allowed at all.
        last = getattr(self.session, "last_instruction", None)
        if not self.session.ifr and self._request_ifr \
                and getattr(last, "kind", "") == "below_minima":
            self.session.ifr = True
            self.state.has_ifr_clearance = False
            self.state.clearance_asked_at = 0.0
            self._emit("info", "VFR refused below minima; filing IFR",
                       "autonomous.clearance.re_filed")
        # The radio is what the ask goes out on: a flight that reached
        # this phase still dark has nothing to call on, and the clock
        # below must not punish silence it could not help.
        self._ensure_systems_on(state)
        # A call the first officer could not make is not a call made: the
        # frequency may be busy or a readback may be owed first, so the ask
        # is retried until one goes out -- and again after that while the
        # answer stays away, the way a pilot repeats a call nobody heard.
        if self._radio_quiet() and (
                not self.state.has_ifr_clearance
                or now - self.state.last_radio_at >= 15.0
        ) and self._request_clearance_via_fo():
            self.state.has_ifr_clearance = True
            if not self.state.clearance_asked_at:
                self.state.clearance_asked_at = now
        if self._clearance_position() is None:
            # Nobody here issues anything -- a broadcast frequency or an
            # advisory service: the call is the announcement, and after a
            # moment for it on the air the departure is the flight's own
            # under whatever rules it is filed. A call that never goes
            # out at all is still bounded by the phase clock.
            if (self.state.last_radio_at > 0.0
                    and now - self.state.last_radio_at >= 12.0) \
                    or now - self.state.phase_entered_at > self.CLEARANCE_TIMEOUT:
                self._emit("info",
                           "No clearance delivery on this field; "
                           "departing after the announcement",
                           "autonomous.clearance.broadcast")
                session = getattr(self, "session", None)
                if session is not None:
                    departure = getattr(session, "departure", None)
                    ident = getattr(departure, "ident", "")
                    code = str(getattr(session, "squawk", "") or "")
                    if not code or code in ("1200", "1400", "7000"):
                        from ...navdata.db import vfr_squawk_code
                        session.squawk = vfr_squawk_code(ident)
                    session.clearance_broadcast_departure = True
                self._continue_departure_from_clearance(state)
            return
        if self.state.clearance_asked_at \
                and now - self.state.clearance_asked_at > self.CLEARANCE_TIMEOUT:
            # Somebody who issues is working the field: the wait for the
            # paper is real, and a flight that never gets it is not
            # quietly re-filed VFR to leave on time. The clock is the
            # first ask's and not the phase's -- a radio that took a
            # minute to come alive has not been refused anything yet.
            # The asks keep going out; the wait is said about, once.
            rules = "IFR clearance" if self.session.ifr else "VFR release"
            self._phase_overdue(
                "clearance", now - self.state.clearance_asked_at, 0.0,
                f"Still waiting for the {rules}; asking again")

    def _phase_pushback(self, state, now: float) -> None:
        """Engine start, pushback, brakes back on."""
        d = self.director
        sub = self.state.sub or "engines"
        if not self.state.sub and hasattr(self, "_sync_blank_sub_reset"):
            self._sync_blank_sub_reset("engines")

        if sub == "engines":
            # Keep engines off against an attached fuel hose / active service.
            clear_stand, why_stand = self._stand_clear() if hasattr(self, "_stand_clear") else (True, "")
            gstate_chk = getattr(getattr(self.brain, "ground", None), "state", None)
            if not clear_stand and (
                getattr(gstate_chk, "fuel_hose", False)
                or getattr(gstate_chk, "service_active", False)
                or getattr(gstate_chk, "being_serviced", False)
            ):
                if hasattr(self, "_free_the_stand"):
                    self._free_the_stand(why_stand)
                return
            # Preflight and before-start are hard gates: a card with open
            # items is not done, time never substitutes for it, and a type
            # whose source keeps the before-start items in its preflight
            # card does not make the gate vacuous.
            if (hasattr(self, "_checklists_ready")
                    and not self._checklists_ready("preflight", "before_start")):
                if not (hasattr(self, "_on_water") and self._on_water(state)):
                    self._ground_brake(state, True)
                return
            # The start happens on the brake: an idling twin creeps on
            # its own thrust, and it stays on until the tug is attached.
            if not (hasattr(self, "_on_water") and self._on_water(state)):
                self._ground_brake(state, True)
            self._run_checklist_for_phase("engine_start")
            out, seen = self._engines_out(state)
            if out or not seen:
                adapter = real_adapter(d)
                adapter_handles_start = bool(
                    adapter is not None and getattr(adapter, "continuous_start", False))
                if adapter_handles_start:
                    self._start_engines(state)
                    if self.state.engines_started_at == 0.0:
                        self.state.engines_started_at = now
                        self.state.start_asked_at = now
                elif self.state.engines_started_at == 0.0:
                    self._start_engines(state)
                    self.state.engines_started_at = now
                    self.state.start_asked_at = now
                else:
                    # The start is asked every pass, not on a thirty-
                    # second clock: the cranking itself is metered by
                    # the duty cycle inside it, and a starter command
                    # the simulator expires in seconds only stays on
                    # for the renewing pass. A model that needs its own
                    # event or a cold-soaked engine is still cranked
                    # until it lights -- said once, below.
                    self._start_engines(state)
                    self._phase_overdue(
                        "start", now - self.state.engines_started_at,
                        self.ENGINE_START_TIMEOUT,
                        "Engine start is taking a while; still trying")
            else:
                # The episode is over: the cranking bookkeeping is the
                # episode's, and a restart years of taxi later must not
                # inherit the attempts the departure spent. A typed
                # procedure is different: combustion is only light-off,
                # so it keeps ticking through stabilization and the
                # starter cut even though every engine now reports running.
                procedure_active = isinstance(
                    getattr(self, "_engine_start_procedure", None), dict)
                self.state.crank_attempts = 0
                self.state.crank_engaged = False
                self.state.crank_cycle_at = 0.0
                if getattr(self, "_crank_throttle_cracked", False):
                    # The crack's cleanup lives in _start_engines' own
                    # completion pass, but the phase leaves this sub
                    # through here -- one tick earlier -- so the cleanup
                    # never runs and the crack stays written: the live
                    # Baron rolled across the ELLX apron at eighteen
                    # knots on a quarter throttle on both engines, and
                    # the pushback failsafe quite correctly refused the
                    # wreck that was already moving.
                    d.throttle(0.0)
                    self._crank_throttle_cracked = False
                if procedure_active:
                    self._start_engines(state)
                    return
                if hasattr(self, "_checklist_ready") \
                        and not self._checklist_ready("engine_start"):
                    return
                self._goto_sub("after_start")

        elif sub == "after_start":
            self._run_checklist_for_phase("after_start")
            if not (hasattr(self, "_on_water") and self._on_water(state)):
                self._ground_brake(state, True)  # set for the push
            self._goto_sub("request")

        elif sub == "request":
            # The after-start card is a hard gate before stand equipment
            # is sent away or the aircraft is moved.
            if (hasattr(self, "_checklist_ready")
                    and not self._checklist_ready("after_start")):
                return
            # The stand is let go before the aeroplane asks to be: a
            # jetway, stairs, a hose or the cable is physically incompatible
            # with pushback. No clock ever overrides that; the equipment is
            # asked away and the crew waits for the stand to be clear.
            clear, why = self._stand_clear()
            if not clear:
                self._free_the_stand(why)
                return
            if not getattr(self.state, "chocks_removed", False):
                # Chocks off before the tug or the powerout is asked to
                # move the aeroplane: against them the push stalls
                # exactly as if the brake were still on, and the crew
                # waiting on momentum that never comes is the validation
                # reading "nothing" at the stand.
                if not (hasattr(self, "_on_water") and self._on_water(state)):
                    self.director.remove_chocks()
                self.state.chocks_removed = True
            if getattr(self.state, "gpu_connected", False):
                self.director.gpu(False)
                self.state.gpu_connected = False
            self.state.stand_hold_said = False
            if self._pushback_skippable() and self._sub_age() < 20.0:
                airport = (getattr(self.session, "departure", None)
                           or self._get_current_airport())
                brain = getattr(self, "brain", None)
                layout_for = getattr(brain, "ground_layout", None)
                pending = getattr(brain, "ground_pending", None)
                ident = getattr(airport, "ident", "")
                if ident and callable(layout_for) and callable(pending)                         and layout_for(ident) is None and pending(ident):
                    return
            # Brief the direction before the radio call: where ground's
            # approval itself dispatches the tug, the ramp needs the same
            # plan whether or not this FO ever presses the simulator event.
            self._plan_pushback(state)
            if self._powerout_possible(state):
                self._emit("info", "Powering out of the stand",
                           "autonomous.pushback.powerout")
                self._goto_sub("taxi")
                self._transition(AutonomousPhase.TAXI_OUT)
                return
            # A stand the simulator says has no pushback will never send
            # a tug: rather than ask into silence, an aeroplane that can
            # drive out just does. ``pushback_available`` unread -- None
            # -- is not a refusal. A nose-in gate or a geometry with no
            # forward way out is not a power-out, however light the type.
            if getattr(state, "pushback_available", None) is False \
                    and self._pushback_skippable():
                clear_now, why_now = (True, "")
                if hasattr(self, "_stand_clear"):
                    clear_now, why_now = self._stand_clear()
                if not clear_now:
                    if hasattr(self, "_free_the_stand"):
                        self._free_the_stand(why_now)
                    return
                if self._powerout_possible(state):
                    self._emit("info", "No pushback at this stand; "
                                       "taxiing out",
                               "autonomous.pushback.skipped")
                    self._goto_sub("taxi")
                    self._transition(AutonomousPhase.TAXI_OUT)
                    return
                message = ("No pushback at this stand and no forward "
                           "power-out path; manual recovery required")
                if getattr(self.state, "_push_error_latched", "") != message:
                    self.state._push_error_latched = message
                    if hasattr(self, "_set_error"):
                        self._set_error(message)
                    else:
                        self._emit("warning", message,
                                   "autonomous.pushback.skipped")
                return
            # Where somebody works the surface the push is theirs to
            # approve: the FO asks for it, and the tug the approval sends
            # is what the wait below watches for. The call only counts
            # once it has gone out -- a busy frequency or an owed readback
            # defers it. Silence never becomes permission to push at a
            # controlled field, however long the wait.
            self.state.push_radio = self._pushback_by_radio()
            if self.state.push_radio:
                if self._radio_quiet() and self._fo_say("pushback"):
                    self.state.push_requested = True
                    self._goto_sub("wait")
            else:
                self._request_pushback(state)
                self.state.push_requested = True
                self._goto_sub("wait")

        elif sub == "wait":
            # An open-ended tug (both sims' push events are toggles that
            # push until told to let go) is released at the briefed point
            # on the ground. No seconds-long shove is substituted for that
            # judgement: a slow tug still finishes the push, and a fast one
            # is not dragged past the taxi line. A broken stand layout must
            # never turn that open-ended release into an unbounded backwards
            # roll: excessive speed, travel or elapsed pushing is a rejected
            # pushback, so the tug is stopped and the brake set directly.
            failsafe = False
            gs = float(getattr(state, "ground_speed_kt", 0.0) or 0.0)
            travelled = 0.0
            lat = getattr(state, "latitude", None)
            lon = getattr(state, "longitude", None)
            p_lat0 = getattr(self.state, "push_start_lat", None)
            p_lon0 = getattr(self.state, "push_start_lon", None)
            if (lat is not None and lon is not None and p_lat0 is not None
                    and p_lon0 is not None and (p_lat0 != 0.0 or p_lon0 != 0.0)):
                try:
                    from ...navdata.build import haversine_nm
                    travelled = haversine_nm(
                        self.state.push_start_lat,
                        self.state.push_start_lon,
                        float(lat), float(lon)) * 1852.0
                except Exception:
                    travelled = 0.0
            # The movement latch is only a convenience cache here, never the
            # evidence itself: if it is missed or reset, thirty knots backwards
            # or a hundred metres travelled is still a runaway push. Likewise
            # use the wait's own age rather than a first-movement timestamp
            # that depends on the same latch.
            # Require on_ground + sustained speed exceedance (or extreme jump /
            # excessive displacement / timeout) so single-tick hitches don't
            # falsely trip failsafe, while real catapults and forward runaways
            # still trip cleanly.
            on_gnd = bool(getattr(state, "on_ground", True))
            spike_since = float(getattr(self.state, "_push_spike_since", 0.0) or 0.0)
            if on_gnd and gs > 8.0:
                if not spike_since:
                    spike_since = self.state._push_spike_since = now
            else:
                spike_since = self.state._push_spike_since = 0.0
            moving_evidence = (self.state.moved_since_push
                               or (on_gnd and gs > 2.0)
                               or travelled > 20.0)
            if moving_evidence and not self.state.push_stop_sent:
                moved_at = float(getattr(self.state, "push_moved_at", 0.0) or 0.0)
                planned = max(12.0, float(
                    getattr(self.state, "push_distance_m", 0.0) or 0.0))
                speed_runaway = (gs > 15.0) or (spike_since > 0.0 and now - spike_since >= 2.0)
                airborne = (not on_gnd
                            and float(getattr(state, "altitude_agl_ft", 0.0) or 0.0) > 10.0)
                overtime = bool(moved_at and now - moved_at > 240.0)
                overtravel = bool(travelled > max(80.0, planned * 2.0))
                hazardous = speed_runaway or airborne
                failsafe = hazardous or overtime or overtravel
                if failsafe:
                    self.state.push_stop_sent = True
                    ground = getattr(getattr(self, "brain", None), "ground", None)
                    gstate_fs = getattr(ground, "state", None) if ground is not None else None
                    if ground is not None and getattr(gstate_fs, "being_pushed", False):
                        try:
                            ground.request("stop_pushback")
                        except Exception:
                            log.debug("GSX stop_pushback failed", exc_info=True)
                    self.director.pushback_stop()
                    if not (hasattr(self, "_on_water") and self._on_water(state)):
                        self._ground_brake(state, True)
                    log.warning(
                        "pushback failsafe: gs %.1f travelled %.0f planned %.0f age %.0f moved %s hazardous %s",
                        gs, travelled, planned, self._sub_age(),
                        self.state.moved_since_push, hazardous)
                    if hazardous:
                        self.state.push_failed = True
                        self._emit("warning",
                                   "Pushback rejected: excessive speed or unsafe motion",
                                   "autonomous.pushback.failsafe")
                        message = "Pushback aborted after failsafe; manual recovery required"
                        if hasattr(self, "_set_error") \
                                and getattr(self.state, "_push_error_latched", "") != message:
                            self.state._push_error_latched = message
                            self._set_error(message)
                        return
                    # A slow, ground-bound overshoot is not a wreck and is not
                    # manual-recovery terminal. It is usually a tug that cannot
                    # capture the exact briefed heading (or never received it):
                    # stop the push where it is, hold the brake, and let the
                    # normal stationary-push completion below hand the aeroplane
                    # to taxi, whose off-route logic can re-plan from reality.
                    self.state.push_recovery = True
                    self.state.moved_since_push = True
                    self._emit("warning",
                               "Pushback overshot its brief; stopping the tug and recovering to taxi",
                               "autonomous.pushback.overshoot")
                    return
            # Once failsafe latched, NEVER fall through to brake release,
            # retry, powerout, or TAXI_OUT.
            if getattr(self.state, "push_failed", False):
                if not (hasattr(self, "_on_water") and self._on_water(state)):
                    self._ground_brake(state, True)
                message = "Pushback aborted after failsafe; manual recovery required"
                if hasattr(self, "_set_error") \
                        and getattr(self.state, "_push_error_latched", "") != message:
                    self.state._push_error_latched = message
                    self._set_error(message)
                return
            if self.state.moved_since_push and not self.state.push_stop_sent \
                    and capabilities(state.source).pushback_open_ended \
                    and self._pushback_complete(state):
                # The release is a toggle or tug-disable on both sims:
                # sent once when complete, never gated out by a >2 s pause.
                self.state.push_stop_sent = True
                self.director.pushback_stop()
            # The aeroplane moved under the tug, then stopped: the push is
            # done. The parking brake goes on before anything moves under
            # its own power -- but not while the tug or the stand is still
            # on the aeroplane; a push paused for the flight deck's
            # "ready?" is a push that has not finished.
            if self.state.moved_since_push and self.state.still_since \
                    and now - self.state.still_since > 5.0:
                clear, _why = self._stand_clear()
                tug_attached = bool(
                    getattr(state, "pushback_attached", False)
                    or getattr(state, "better_pushback_active", False))
                if not tug_attached and clear:
                    if not (hasattr(self, "_on_water") and self._on_water(state)):
                        self._ground_brake(state, True)
                    self._goto_sub("taxi")
                    self._transition(AutonomousPhase.TAXI_OUT)
                    return
                self._ground_confirm_push()
            if not self.state.moved_since_push:
                # The tug on the nosewheel is what lets the brake off:
                # PUSHBACK ATTACHED, or GSX's own word for "on the tug".
                # A tug still on its way (PUSHBACK WAIT -- X-Plane never
                # sets it) is not a reason to release, because an idling
                # aeroplane creeps forward the moment the brake is.
                attached = bool(getattr(state, "pushback_attached", False)
                                or getattr(state, "better_pushback_active", False))
                coming = attached or getattr(state, "pushback_wait", False)
                gstate = getattr(getattr(self.brain, "ground", None),
                                 "state", None)
                if getattr(gstate, "tug_attached", False):
                    attached = coming = True
                elif getattr(gstate, "being_pushed", False):
                    coming = True
                # A dispatch that never becomes an attachment -- the
                # tug's WAIT flag stuck on a spawn that failed -- is the
                # tug that never came; ``being_pushed`` and ``attached``
                # both say it is physically there, so they wait as long
                # as they say so.
                stale = coming and not attached and self._sub_age() > 300.0
                # The powerout is the answer to a tug that is not
                # coming, not a race against one that is: a dispatch
                # gets its first half minute to attach or move before
                # the stand's own power is even considered. X-Plane
                # 12.4's dead service is taken over by the plugin
                # inside that window.
                if not attached and not coming \
                        and self._sub_age() > 30.0 \
                        and self._powerout_possible(state):
                    self._emit("info", "Powering out of the stand",
                               "autonomous.pushback.powerout")
                    self._goto_sub("taxi")
                    self._transition(AutonomousPhase.TAXI_OUT)
                    return
                if attached:
                    # Release using _ground_brake so parking_brake_trap toe
                    # brakes are cleared too, not left locked at 0.6.
                    self._ground_brake(state, False)
                    if self._sub_age() > 15.0:
                        self._ground_confirm_push()
                elif coming and not stale:
                    # Dispatched but not on the nosewheel yet: hold brake,
                    # avoiding spam on already-set or trap-brake aircraft.
                    if (not (hasattr(self, "_on_water") and self._on_water(state))
                            and not getattr(state, "parking_brake", False)
                            and not getattr(state, "parking_brake_trap", False)):
                        self._ground_brake(state, True)
                elif stale:
                    self.director.pushback_stop()
                    self.state.sub_entered_at = now
                    self.state.push_retries = 0
                    stale_count = getattr(self.state, "_push_stale_count", 0) + 1
                    self.state._push_stale_count = stale_count
                    if stale_count >= 2 and self._powerout_possible(state):
                        self._emit("info", "Powering out of the stand",
                                   "autonomous.pushback.powerout")
                        self._goto_sub("taxi")
                        self._transition(AutonomousPhase.TAXI_OUT)
                        return
                    if stale_count >= 3:
                        self._emit("warning",
                                   "Pushback tug repeatedly failed to attach",
                                   "autonomous.pushback.stale")
                        message = "Pushback tug failed to attach after 3 tries"
                        if hasattr(self, "_set_error")                                 and getattr(self.state, "_push_error_latched", "") != message:
                            self.state._push_error_latched = message
                            self._set_error(message)
                        return
                else:
                    if self.state.push_radio and getattr(
                            getattr(self, "session", None), "phase", None) \
                            not in (None, Phase.PREFLIGHT, Phase.CLEARED):
                        self.state.push_radio = False
                        self.state.push_retries = 0
                    retry_after = 40.0 if self.state.push_radio else 170.0
                    if self._sub_age() > retry_after \
                            and abs(float(getattr(
                                state, "ground_speed_kt", 0.0) or 0.0)) \
                            < 0.3:
                        if self.state.push_radio:
                            # Never bypass ATC pushback approval silently on a
                            # controlled frequency: keep asking / warn instead.
                            if self.state.push_retries < 3:
                                # A call the frequency never let out is not
                                # one of the three unanswered asks.
                                if self._fo_say("pushback"):
                                    self.state.push_retries += 1
                            elif not getattr(self.state, "push_timeout_said", False):
                                self.state.push_timeout_said = True
                                self._emit(
                                    "warning",
                                    "Still waiting for ATC pushback approval",
                                    "autonomous.pushback.waiting",
                                )
                        else:
                            if self.state.push_retries >= 3:
                                clear_now, why_now = (True, "")
                                if hasattr(self, "_stand_clear"):
                                    clear_now, why_now = self._stand_clear()
                                if not clear_now:
                                    if hasattr(self, "_free_the_stand"):
                                        self._free_the_stand(why_now)
                                    return
                                if self._pushback_skippable() \
                                        and self._powerout_possible(state):
                                    self._emit(
                                        "info",
                                        "No pushback tug responded; taxiing out",
                                        "autonomous.pushback.skipped",
                                    )
                                    self._goto_sub("taxi")
                                    self._transition(AutonomousPhase.TAXI_OUT)
                                    return
                                if self._pushback_skippable():
                                    # Light aeroplane, but a nose-in gate
                                    # or a stand with no forward way out:
                                    # driving through the stand is worse
                                    # than holding until a tug or pilot
                                    # intervenes.
                                    message = (
                                        "No pushback tug at a stand with no "
                                        "power-out path; manual recovery required")
                                    if not getattr(self.state, "push_timeout_said", False):
                                        self.state.push_timeout_said = True
                                        self._emit(
                                            "warning", message,
                                            "autonomous.pushback.waiting",
                                        )
                                    if getattr(self.state, "_push_error_latched", "") != message:
                                        self.state._push_error_latched = message
                                        if hasattr(self, "_set_error"):
                                            self._set_error(message)
                                    return
                                if not getattr(self.state, "push_timeout_said", False):
                                    self.state.push_timeout_said = True
                                    self._emit(
                                        "warning",
                                        "Waiting on pushback tug after 3 requests",
                                        "autonomous.pushback.waiting",
                                    )
                                return
                            self._request_pushback(state)
                            self.state.push_retries += 1
                        self.state.sub_entered_at = now

    def _phase_taxi_out(self, state, now: float) -> None:
        """Taxi to the departure runway along the planned route."""
        out, seen = self._engines_out(state)
        if seen and out >= seen and getattr(self, "_flight_mode", "") != "glider":
            from .. import aircraft_catalog
            _prof = aircraft_catalog.profile_for(
                getattr(state, "type_code", "") or "",
                getattr(state, "title", "") or "",
                state=state,
            )
            if _prof.propulsion == "glider":
                seen = 0
        if seen and out >= seen:
            # A turbine lit at spawn or in the start can still die on the
            # ramp -- fuel, a condition lever knocked to cut-off, a flameout
            # -- and the pushback's start sub is already behind it. Nothing
            # that taxies an aeroplane is written against dead engines: it
            # is held where it sits and the start is run again, the way the
            # crew would, rather than a full-throttle lever against no
            # thrust for the rest of the day.
            self.director.throttle(0.0)
            if not getattr(self.state, "taxi_relight_said", False):
                self.state.taxi_relight_said = True
                self._emit("warning",
                           "Engines out on the taxi; holding and re-starting",
                           "autonomous.taxi.relight")
            if now - getattr(self.state, "taxi_relight_at", 0.0) > 30.0:
                self.state.taxi_relight_at = now
                self._start_engines(state)
            return
        self.state.taxi_relight_said = False
        self._run_checklist_for_phase("taxi")
        if self._runway_crossing_ahead():
            # A crossing runway's bars are a hold inside the taxi
            # clearance, not the departure runway's holding point. If a
            # position estimate already made the wrong mark, correct the
            # session rather than hand the stop to the tower as a ready
            # aircraft.
            if self.session.phase is Phase.HOLDING_SHORT:
                self.session.phase = Phase.TAXI_OUT
        elif self.session.phase == Phase.HOLDING_SHORT:
            self._transition(AutonomousPhase.HOLDING_SHORT)
            return

        sub = self.state.sub or "taxi"
        if not self.state.sub and hasattr(self, "_sync_blank_sub_reset"):
            self._sync_blank_sub_reset("taxi")
        if sub == "taxi":
            # The wheels turn when the instruction to move has been
            # issued -- or where nobody issues one, once the FO's own
            # announcement has had its moment on the frequency.
            if self._cleared_to_taxi():
                self._taxi_along_path(state, outbound=True)
            else:
                self._stop(state)
        elif sub == "hold_point":
            self._stop(state)
            if (state.ground_speed_kt or 0.0) <= 1.0:
                if self._runway_crossing_ahead():
                    # This hold is discharged by the crossing clearance
                    # and its readback, after which the taxi continues.
                    self._goto_sub("taxi")
                    return
                if self._held_at_split:
                    # Held at the taxiway a cut clearance was split at,
                    # not the runway's holding point: the rest of the
                    # route resumes the taxi where HOLDING_SHORT would
                    # sit waiting for a takeoff clearance instead. The
                    # radios keep asking for it while it is owed.
                    if self.session.taxi_split_at is not None:
                        return
                    self._held_at_split = False
                    self._goto_sub("taxi")
                    return
                self._goto_sub("taxi")
                self._transition(AutonomousPhase.HOLDING_SHORT)
                return

    def _departure_engines_ready(self, state, now: float) -> bool:
        """Whether every reported engine is lit for the departure.

        A runway quick-start is not necessarily a prepared aeroplane:
        X-Plane can put a cold-and-dark model on the numbers. Treating
        the runway spawn itself as "already prepared" skipped the whole
        pushback phase -- the only place the engines were started -- and
        the takeoff then correctly rejected itself below V1, forever.
        Wherever the spawn put it, a departure does not leave the bars
        until the engines are running.
        """
        out, seen = self._engines_out(state)
        if seen and not out:
            return True
        self._ground_brake(state, True)
        self._stop(state)
        if self.state.engines_started_at == 0.0:
            self.state.engines_started_at = now
            self.state.start_asked_at = now
            self._emit("info", "Engines cold at the runway; starting",
                       "autonomous.departure.cold_start")
        # Every pass, exactly as the pushback phase does it: X-Plane
        # releases the spring-loaded starter 2.5 s after the last write,
        # so a crank renewed every 30 s is 2.5 s of cranking in each
        # half-minute -- the four attempts then exhaust without the
        # engine ever having turned at combustion speed for a second.
        self._start_engines(state)
        return False

    def _phase_holding_short(self, state, now: float) -> None:
        """Holding short of runway, run before-takeoff checklist."""
        if self._runway_crossing_ahead():
            # A crossing runway is not the strip the flight is leaving
            # from. The hold belongs to the taxi out: ask for the crossing,
            # read the clearance back, and continue past it before the
            # before-takeoff checklist and the ready call belong here.
            if self.session.phase is Phase.HOLDING_SHORT:
                self.session.phase = Phase.TAXI_OUT
            self._transition(AutonomousPhase.TAXI_OUT)
            return
        # Stopped at the bars is itself the report the session's position
        # guess could not make: a hold reached on the route can sit far
        # from the published end, and the tower works off the session --
        # a flight still "taxiing" is sent the taxi instruction forever.
        if self.session.phase in (Phase.PREFLIGHT, Phase.CLEARED,
                                  Phase.PUSHBACK, Phase.TAXI_OUT):
            self.session.phase = Phase.HOLDING_SHORT
        # The clearance is the switch: a "line up and wait" or a takeoff
        # while the nose is still at the bars is strobes on already.
        self._clearance_strobes(state)
        if (state.ground_speed_kt or 0.0) > 1.0:
            self._stop(state)
            return
        # Stopped at the bars with the engines running is still a hold:
        # assert the holding brake every tick, including the toe-brake
        # substitute on trapped-pressure aircraft, until released by a
        # line-up/takeoff clearance or a crossing grant.
        if hasattr(self, "_maintain_hold_brake"):
            self._maintain_hold_brake(state)
        if not self._departure_engines_ready(state, now):
            return
        # A runway quick-start skips the taxi phase, but not the taxi
        # checklist: the before-taxi card is the one that turns avionics
        # back on after the start. The after-start card itself belongs
        # only behind a start this phase actually performed; a quick-start
        # already represents an aeroplane whose start is complete, and
        # replaying that card at the bars switches avionics back off.
        if self.state.engines_started_at:
            self._run_checklist_for_phase("after_start")
        self._run_checklist_for_phase("taxi")
        self._run_checklist_for_phase("before_takeoff")

        # "Line up and wait" puts the aeroplane on the runway; the takeoff
        # clearance is what starts the roll. The aeroplane only goes if it
        # is light enough and the pavement is long enough for it.
        if self.session.lined_up or self.session.cleared_takeoff \
                or self.session.phase in (Phase.LINED_UP, Phase.TAKEOFF):
            pending = getattr(self.session, "pending", None)
            if pending is not None and pending.readback_required \
                    and not pending.read_back:
                # The bars are crossed after the line-up or takeoff
                # clearance has been acknowledged, not while that
                # readback is still owed to the tower.
                return
            if not self._departure_possible(state):
                return
            if (hasattr(self, "_checklist_ready")
                    and not self._checklist_ready("before_takeoff")):
                return
            self._backtrack_turned = False
            self._transition(AutonomousPhase.LINE_UP)
            return

        # On a broadcast frequency nobody answers: the first officer's
        # "ready" call was the announcement, and the pilot approves the
        # departure themselves once it has had time to go out and any
        # final to be looked at. ``cleared_takeoff`` is the state
        # machine's name for "the runway may be taken", and on CTAF the
        # person granting that is the one flying.
        station = getattr(self.session, "current_station", None)
        airport = getattr(self.session, "departure", None)
        rows = None
        try:
            rows = self.navdb.stations(getattr(airport, "ident", "") or "")
        except Exception:
            rows = None
        if station is None and rows:
            # The logical handoff can be missing after a chained leg even
            # though COM1 is still physically on the field's broadcast
            # channel. Re-resolve the station from the tuned frequency;
            # otherwise a correct INFO/CTAF channel is mistaken for a
            # staffed frequency and the departure never releases itself.
            try:
                from ...navdata.channels import same_channel
                active = float(getattr(state, "com1_active", 0.0) or 0.0)
                station = next((row for row in rows
                                if active and same_channel(
                                    active, float(getattr(row, "mhz", 0.0) or 0.0))),
                               None)
            except Exception:
                station = None
        no_published_frequency = False
        if station is None:
            # A field with no published frequency in the navigation data
            # has nobody to wait for and no CTAF the radio can ever tune.
            # Treat the pilot's own collision-avoidance scan as the release
            # rather than fail-closing forever on ``station is None``.
            no_published_frequency = rows is not None and not rows
        broadcast = no_published_frequency or getattr(
            station, "position", "") in (
                "CTAF", "UNICOM", "INFO", "AFIS", "RDO")
        radio_ready = no_published_frequency \
            or self.state.last_radio_at >= self.state.phase_entered_at
        if broadcast and radio_ready \
                and now - self.state.phase_entered_at > 20.0:
            if not self._departure_possible(state):
                return
            if self._runway_blocked() or self._runway_inbound():
                return
            self.session.cleared_takeoff = True
            self.session.cleared_takeoff_at = now
            self._emit("info",
                       "No tower on this frequency; departing after "
                       "self-announcement", "autonomous.depart.broadcast")
            self._transition(AutonomousPhase.LINE_UP)

    def _departure_possible(self, state) -> bool:
        """Whether the aeroplane may be taken onto the runway at all.

        The weight the sim reports against the gross the model declares,
        and the pavement against the takeoff run the model suggests. A
        model that publishes neither is taken on trust; one that does is
        held to it -- an overweight aeroplane does not get flown off.
        """
        mtow = float(getattr(state, "max_gross_weight_lb", 0.0) or 0.0)
        weight = float(getattr(state, "total_weight_lb", 0.0) or 0.0)
        if mtow > 0.0 and weight > mtow * 1.02:
            self._set_error(f"Overweight: {weight:.0f} lb for a "
                            f"{mtow:.0f} lb maximum takeoff weight")
            return False
        if self.state.runway_heading <= 0:
            self._find_runway(state)
        need = float(getattr(state, "suggested_runway_takeoff_ft", 0.0)
                     or 0.0)
        have = float(self.state.runway_length_ft or 0.0)
        if need > 0.0 and have > 0.0 and have < need * 0.9 \
                and not self.state.mtow_warned:
            # Warned rather than refused: the model's suggestion is a
            # book figure, not a measured run, and the runway data can
            # equally be the one that is off.
            self.state.mtow_warned = True
            self._emit("info",
                       f"Runway {have:.0f} ft for a suggested {need:.0f} "
                       "ft takeoff run", "autonomous.limits.runway")
        if self._weather_reactions and not self._departure_wind_ok(state):
            return False
        return self._departure_fuel_ok(state)

    def _departure_fuel_ok(self, state) -> bool:
        """Whether the tanks cover the leg with its diversion and reserve.

        What a crew signs for: enough to reach the destination, divert to
        the alternate and land with the reserve. The diversion figure is
        the aim -- under it is said once and flown with care; under the
        leg with the reserve alone is not a departure.
        """
        needed = self._fuel_needed_gal(state, estimate=True)
        if needed is None:
            return True
        fuel_gal = float(getattr(state, "fuel_total_gal", 0.0) or 0.0)
        if fuel_gal <= 0.0:
            return True
        # A crew does not sign for the bare legal minimum: they fuel the
        # aeroplane to the dispatch figure -- the leg, the diversion, the
        # reserve -- and only a leg the airframe cannot physically carry
        # is refused. The live Baron maydayed two minutes after takeoff
        # because the sim loaded a hundred gallons against a
        # hundred-and-thirteen-gallon leg, and the departure check waved
        # it through with a hair over the leg-and-reserve floor.
        capacity = float(getattr(state, "fuel_capacity_gal", 0.0) or 0.0)
        if capacity > 0.0 and capacity < needed["leg_gal"]                 + needed["reserve_gal"]:
            self._set_error(
                f"Not enough fuel capacity: {capacity:.0f} gal for a "
                f"leg needing {needed['leg_gal'] + needed['reserve_gal']:.0f} "
                "with the reserve")
            return False
        # A crew facing a leg priced anywhere near the tanks does not
        # fuel to the figure: they fill them. The estimate is a planning
        # number with the weather and the routing folded flat -- the live
        # Baron was written exactly its computed need, a hundred and four
        # gallons, and the reality of the leg was worse than the
        # estimate, which is what estimates are. Fuelling to the figure
        # designs the mayday in; the margin IS the fuel.
        target = needed["total_gal"]
        if capacity > 0.0 and target > capacity * 0.35:
            target = capacity
        elif capacity > 0.0:
            target = min(target * 1.2, capacity)
        if fuel_gal < target - 0.5:
            wrote = getattr(self, "_depart_fuel_wrote_at", 0.0)
            if not wrote:
                if self._write_fuel(target):
                    self._depart_fuel_wrote_at = time.monotonic()
                    return False
                # A negative stamp is the write the model never takes:
                # it is not asked again every tick.
                self._depart_fuel_wrote_at = -1.0
            elif wrote > 0.0 and time.monotonic() - wrote < 30.0:
                # The write is on its way to the gauges: hold the
                # departure for the tanks to say so.
                return False
        floor = needed["leg_gal"] + needed["reserve_gal"]
        if fuel_gal < floor:
            self._set_error(
                f"Not enough fuel: {fuel_gal:.0f} gal for a leg needing "
                f"{needed['total_gal']:.0f} with the diversion")
            return False
        if fuel_gal < needed["total_gal"]                 and not self.state.depart_fuel_warned:
            self.state.depart_fuel_warned = True
            alt = needed.get("alternate")
            self._emit("info",
                       f"Departing short of the diversion figure: "
                       f"{fuel_gal:.0f} gal, {needed['total_gal']:.0f} "
                       f"planned via {alt.ident if alt else 'no alternate'}",
                       "autonomous.fuel.short")
        return True

    def _runway_half_m(self) -> float:
        """How far off the centreline still counts as on the pavement:
        half the runway's own width, minus the metres the gear tracking
        keeps in hand. Without a width -- one the database or the
        simulator never gave -- a conservative strip's worth."""
        width_m = (self.state.runway_width_ft or 100.0) * 0.3048
        return max(6.0, width_m / 2.0 - 3.0)

    def _vacate_without_route(self, state, now: float) -> bool:
        """Vacate a small field's runway when no charted stand route exists.

        Grass strips and many small airfields have no taxiway graph at all:
        the aeroplane still does not remain a runway blockage for four
        minutes. The fallback is the pilot's uncontrolled-field manoeuvre --
        a gentle turn off the centreline at walking/taxi speed, then a stop
        once the runway is clear. It is deliberately slow and bounded, and
        is only a fallback after route planning has already failed.
        """
        started = getattr(self, "_unmapped_vacate_at", None)
        if started is None:
            self._unmapped_vacate_at = now
            # Turn toward the side the aeroplane is already on. The old
            # fixed right turn could first carry a left-of-centreline
            # arrival back across the pavement it was meant to leave.
            off0 = self._centreline_offset_m(state)
            side = 1.0 if off0 is None or off0 >= 0.0 else -1.0
            self._unmapped_vacate_hdg = (
                (state.heading_true or 0.0) + side * 65.0) % 360.0
            self._emit("info", "No stand route at the field; vacating the "
                       "runway clear of the centreline",
                       "autonomous.taxi_in.unmapped_vacate")
            started = now
        elapsed = now - started
        if elapsed < 180.0:
            # Hold one fixed vacate heading until the centreline margin is
            # made. Restarting the manoeuvre after a timer added another
            # 65 degrees every minute, so the aeroplane wound a tightening
            # circle beside the strip instead of taxiing away from it.
            # Six knots is still a cautious off-runway taxi speed but buys
            # enough lateral distance inside a real-time validation leg.
            self._steer(state, float(getattr(
                self, "_unmapped_vacate_hdg", state.heading_true or 0.0)),
                6.0)
        else:
            self._stop(state)
            if hasattr(self.director, "steering"):
                self.director.steering(0.0)
            self._unmapped_vacate_at = None
            return False
        off = self._centreline_offset_m(state)
        clear_m = self._clear_of_runway_m() if hasattr(self, "_clear_of_runway_m") else 45.0
        if off is not None and abs(off) > clear_m \
                and (state.ground_speed_kt or 0.0) > 0.5:
            # Keep moving for a few metres after crossing the edge; judging
            # the exact centreline offset while turning is not a parking
            # criterion, and stopping on the boundary leaves the tail over
            # the strip.
            self._unmapped_vacate_clear_since = now
        if off is not None and abs(off) > clear_m + 15.0:
            self._stop(state)
            if hasattr(self.director, "steering"):
                self.director.steering(0.0)
            self._ground_brake(state, True)
            self.state.parked_off_stand = True
            self._unmapped_vacate_at = None
            self._transition(AutonomousPhase.PARKED)
            return False
        return True

    def _phase_taxi_in(self, state, now: float) -> None:
        """Taxi to the stand after landing."""
        self._run_checklist_for_phase("after_landing")
        out, seen = self._engines_out(state)
        if seen and out >= seen and getattr(self, "_flight_mode", "") != "glider":
            from .. import aircraft_catalog
            _prof = aircraft_catalog.profile_for(
                getattr(state, "type_code", "") or "",
                getattr(state, "title", "") or "",
                state=state,
            )
            if _prof.propulsion == "glider":
                seen = 0
        if seen and out >= seen:
            # A taxi-in is not over because the engine quit at the end of
            # the rollout. A crew whose aeroplane is still on the movement
            # area restarts it and vacates; only PARKED begins the shutdown.
            asked = getattr(self, "_taxi_engine_restart_at", None)
            if asked is None or now - asked > 30.0:
                self._taxi_engine_restart_at = now
                self._emit("warning", "Engine out during taxi-in; restarting",
                           "autonomous.taxi_in.engine_restart")
                self._start_engines(state)
            return
        self._taxi_engine_restart_at = None
        if self.session.phase == Phase.LANDED and not getattr(
                self, "_arrival_taxi_reset", False):
            # A path left from the departure is not a taxi-in route. Clear
            # that inheritance exactly once: the self-planned vacate the
            # crew then builds is an arrival route, and clearing it again
            # on the next tick made an uncontrolled-field arrival replan
            # the same few metres forever without releasing the brake.
            self._arrival_taxi_reset = True
            if (getattr(self.session, "taxi_path", None)
                    or getattr(self.session, "taxi_route", None)):
                self.session.taxi_route = []
                self.session.taxi_nodes = []
                self.session.taxi_path = []
                self.session.taxi_crossings = []
                self.session.taxi_rest = []
                self.session.taxi_split_at = None
                self.session.taxi_stand = None
                self.session.hold_short_of = ""
                self.session.crossing_index = 0
                self.session.crossing_granted = ""
                if hasattr(self.session, "hold_position"):
                    self.session.hold_position = False
                if hasattr(self.session, "expedite_until"):
                    self.session.expedite_until = 0.0
        # Off the runway: the tower, and after it whoever the frequency
        # belongs to, hears the vacated call it expects. It is retried
        # until it has actually gone out -- a call marked made on a
        # frequency that never let it through was the report nobody
        # heard.
        if not self.state.vacated_call and self._manage_radio \
                and self._radio_quiet():
            off = self._centreline_offset_m(state)
            clear_m = self._clear_of_runway_m() if hasattr(self, "_clear_of_runway_m") else 45.0
            if off is None or abs(off) > clear_m:
                if not self.state.vacated:
                    # The turn-off after a backtrack lands here: the
                    # rollout's branch only marks the runway left when
                    # the centreline is already behind it.
                    self.state.vacated = True
                    self.director.strobes(False)
                    self.director.landing_light(False)
                # Still on the strip is not vacated, whatever the phase
                # says -- a stopped aeroplane reporting clear is the
                # runway left blocked with nobody told.
                self.state.vacated_call = self._fo_say("vacated")
        sub = self.state.sub or "taxi"
        if sub == "taxi":
            # The runway-vacate fallback owns the controls once the route
            # has failed. Running the path taxi servo first in the same tick
            # re-applied its stop/brake demand after the fallback released
            # it, which left the no-sim aeroplane turning in place on the
            # runway but never rolling clear.
            fallback_blocked = False
            if (state.ground_speed_kt or 0.0) <= 1.0 \
                    and self._sub_age() > 90.0:
                off = self._centreline_offset_m(state)
                clear_m = self._clear_of_runway_m() if hasattr(
                    self, "_clear_of_runway_m") else 45.0
                has_path = bool(getattr(self.session, "taxi_path", None))
                still_since = float(getattr(
                    self, "_taxi_in_still_since", 0.0) or 0.0)
                still_long = bool(still_since) and now - still_since > 240.0
                fallback_blocked = off is not None and abs(off) <= clear_m \
                    and (not has_path or still_long)
            # The after-landing flow a pilot runs on the taxi: flaps
            # back up once the rollout is done with them.
            if self._flaps_out(state):
                self._set_flaps(state, 0.0)
            if not fallback_blocked:
                self._taxi_along_path(state, outbound=False)
        elif sub == "park":
            on_water = hasattr(self, "_on_water") and self._on_water(state)
            if on_water:
                self.director.throttle(0.0)
                self.director.throttle_idle()
                if (state.ground_speed_kt or 0.0) > 1.0 and hasattr(self.director, "water_rudder"):
                    self.director.water_rudder(
                        True, current_down=getattr(state, "water_rudder_down", None))
                if (state.ground_speed_kt or 0.0) <= 1.5:
                    self.state.parked_off_stand = False
                    self._transition(AutonomousPhase.PARKED)
            else:
                self._stop(state)
                if (state.ground_speed_kt or 0.0) <= 1.0:
                    # Reaching the stand is a stand parking again. The off-stand
                    # chain flag belongs only to the fallback where the route
                    # never finished; it must not skip every later pushback.
                    self.state.parked_off_stand = False
                    self._ground_brake(state, True)
                    self._transition(AutonomousPhase.PARKED)

        if (state.ground_speed_kt or 0.0) > 1.0:
            self._taxi_in_still_since = 0.0
        if self.session.phase == Phase.PARKED:
            self._transition(AutonomousPhase.PARKED)
        elif sub == "taxi" \
                and (state.ground_speed_kt or 0.0) <= 1.0:
            # Stopped on the movement area with nowhere left to go:
            # the flight is done where it stands rather than held on
            # the taxi phase for ever. A stand route that exists but
            # never finishes -- a blocked last fifty feet, a stand the
            # path never quite reaches -- gets a longer say before the
            # same answer.
            still_since = float(getattr(self, "_taxi_in_still_since", 0.0) or 0.0)
            if not still_since:
                still_since = self._taxi_in_still_since = now
            still = now - still_since
            has_path = bool(getattr(self.session, "taxi_path", None))
            if self._sub_age() > 90.0 and (not has_path or still > 240.0):
                off = self._centreline_offset_m(state)
                clear_m = self._clear_of_runway_m() if hasattr(self, "_clear_of_runway_m") else 45.0
                if off is not None and abs(off) <= clear_m:
                    # A runway is never a parking stand. Where the issued
                    # route could not be followed, the charted layout is
                    # used to vacate; without one the aeroplane remains a
                    # runway blockage to be resolved, not a parked aircraft
                    # to shut down and chain.
                    if self._self_plan_arrival(state):
                        return
                    if self._vacate_without_route(state, now):
                        return
                    self._stop(state)
                    return
                if not (hasattr(self, "_on_water") and self._on_water(state)):
                    self._ground_brake(state, True)
                self.state.parked_off_stand = True
                self._emit("info", "Parked where it stands: the stand "
                           "route never finished" if has_path else
                           "Parked where it stands: no stand route came",
                           "autonomous.taxi_in.parked")
                self._transition(AutonomousPhase.PARKED)

    def _phase_parked(self, state, now: float) -> None:
        """At parking position: the shutdown checklist, then the sequence."""
        on_water = hasattr(self, "_on_water") and self._on_water(state)
        if not on_water:
            self._ground_brake(state, True)
            if not getattr(self.state, "chocks_installed", False):
                self.state.chocks_installed = bool(self.director.install_chocks())
        if not getattr(self.state, "shutdown_at", 0.0):
            self.state.shutdown_at = now
        self._run_checklist_for_phase("shutdown")

        if self._chained:
            self._transition(AutonomousPhase.CHAIN_NEXT)
        else:
            self._transition(AutonomousPhase.SHUTDOWN)

    def _phase_shutdown(self, state, now: float) -> None:
        """Shutdown sequence: secure, cool, engines off, electrics off."""
        d = self.director
        sub = self.state.sub or "secure"

        if sub == "secure":
            if (hasattr(self, "_checklists_settled")
                    and not self._checklists_settled()):
                return
            # The walk-around items the FO does: lights off except the
            # beacon, pitot heat off, controls centred. The autopilot
            # comes off too -- a parked aeroplane has no flight director.
            d.autopilot(False)
            d.airspeed_hold(False)
            d.approach(False)
            d.vs_hold(False)
            self.state.ap_master = False
            self.state.ap_speed_mode = False
            self.state.ap_apr_mode = False
            self.state.ap_vs_mode = False
            d.strobes(False)
            d.landing_light(False)
            d.taxi_light(False)
            d.nav_lights(False)
            d.pitot_heat(False)
            d.center_controls()
            # Center first, then reassert the holding brake: an X-Plane
            # CENTER_AILER_RUDDER zeroes the toe-brake datarefs and drops
            # its override, which would otherwise release a trapped-
            # pressure aeroplane's only holding brake at shutdown.
            if state is not None and getattr(state, "on_ground", True) \
                    and hasattr(self, "_maintain_hold_brake"):
                self._maintain_hold_brake(state)
            # Cooling is done at idle power. The fuel cutoff itself belongs
            # to ``engines_off`` after the POH/FCOM cooling clock; shutting
            # the engine here made that clock theatre.
            d.throttle(0.0)
            self.state.shutdown_at = now
            self._goto_sub("cooldown")

        elif sub == "cooldown":
            # While the engines finish down the stand gets its asks: a
            # bridge or the stairs to the aeroplane, then the passengers
            # off -- one GSX ask at a time, at the menu's own pace.
            self._ask_the_ramp(state)
            # Turbines cool at idle before shutdown. The clock starts at
            # the transition to taxi-in thrust because the POH/FCOM says
            # ordinary taxi time counts; the secure-stage clock is only the
            # fallback for a flight whose landing was not observed.
            d.throttle(0.0)
            if self._is_turbine(state) and hasattr(
                    self, "_fixed_turbine_shutdown_cooled") \
                    and not self._fixed_turbine_shutdown_cooled(state):
                return
            self._goto_sub("engines_off")

        elif sub == "engines_off":
            self._ask_the_ramp(state)
            if (hasattr(self, "_shutdown_checklist_allows_cutoff")
                    and not self._shutdown_checklist_allows_cutoff()):
                return
            if self._any_engine_running(state):
                self._shutdown_engines()
                # A lever that stays live is asked again, not errored on:
                # the shutdown keeps cutting until the engine is out.
                self._phase_overdue(
                    "shutdown", self._sub_age(), 60.0,
                    "An engine is still running; still shutting down")
            else:
                self._goto_sub("electrics_off")

        elif sub == "electrics_off":
            self._ask_the_ramp(state)
            # The type's shutdown card owns the end of the flight. Do
            # not take the battery and avionics away while an item it
            # is still working through needs them powered, and do not
            # treat a card completed with open items as a secure aeroplane.
            if hasattr(self, "_checklist_ready") \
                    and not self._checklist_ready("shutdown"):
                return
            if not self._checklists_settled():
                return
            if self._sub_age() < 5.0:
                d.avionics(False)
                d.battery(False)
                d.beacon(False)
                return
            self._emit("info", "Autonomous flight completed",
                       "autonomous.completed")
            self._transition(AutonomousPhase.COMPLETE)

    def _phase_chain_next(self, state, now: float) -> None:
        """Turn the aeroplane around and load the next leg of the chain.

        ``pick`` chooses the destination, ``delay`` gives the stand its
        moment, ``service`` shuts the engines down and fuels for the leg
        with its diversion, and ``load`` files the leg and starts it.
        """
        sub = self.state.sub or "pick"

        if sub == "pick":
            if self.state.chain_flight_index >= len(self.state.chain_flights):
                self._select_next_destination()
            if self.state.chain_flight_index >= len(self.state.chain_flights):
                self._emit("info",
                           "No suitable destination found for next flight",
                           "autonomous.chain.no_destination")
                # The turnaround is already cold and dark: with nowhere
                # left to file, the flight is over, not shut down a
                # second time. Shutdown here also bounced -- the
                # powered-lift done stage re-entered chain_next every
                # tick, and the two phases oscillated forever.
                self._transition(AutonomousPhase.COMPLETE)
                return
            self.state.plan_flight = self.state.chain_flights[
                self.state.chain_flight_index]
            self._goto_sub("delay")
            return

        if sub == "delay":
            # The stand's delay is run with the engines off -- they are
            # shut at blocks in the real job, not idled through the
            # turnaround, and the fuelling below wants them cold anyway.
            if self._any_engine_running(state):
                turbine_wait = self._is_turbine(state) and hasattr(
                    self, "_fixed_turbine_shutdown_cooled") \
                    and not self._fixed_turbine_shutdown_cooled(state)
                rotor_wait = hasattr(self, "_is_rotorcraft_state") \
                    and self._is_rotorcraft_state(state) \
                    and hasattr(self, "_rotor_shutdown_allowed") \
                    and not self._rotor_shutdown_allowed(state)
                if not (turbine_wait or rotor_wait):
                    if (hasattr(self, "_shutdown_checklist_allows_cutoff")
                            and not self._shutdown_checklist_allows_cutoff()):
                        return
                    self._shutdown_engines()
            if now - self.state.phase_entered_at < self._chain_delay:
                return
            self._goto_sub("service")

        if sub == "service":
            # Fuelling and the rest of the turnaround begin after the
            # shutdown card, not beside it: a checklist item may still
            # need the electrics the service would otherwise secure.
            if (hasattr(self, "_checklist_ready")
                    and not self._checklist_ready("shutdown")):
                return
            if not self._checklists_settled():
                return
            if self._service_turnaround(state, now):
                self._goto_sub("load")
            return

        if sub == "load":
            self.state.chain_flight_index += 1
            self._load_next_flight(self.state.plan_flight)
            self.state.plan_flight = None
            self._transition(AutonomousPhase.PREFLIGHT)

