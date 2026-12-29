"""A small aeroplane the First Officer can actually fly in a test.

Not a flight model: a point mass with first-order answers to the
autopilot bugs and the hand-flown axes, enough for the FO's guidance to
be run closed-loop -- so "does it reach the runway" is asserted against
motion, not against which events were sent.
"""
from __future__ import annotations

import math

from meridianatc.navdata.build import project
from meridianatc.navdata.magvar import to_magnetic, variation
from meridianatc.sim.state import AircraftState

FT_PER_NM = 6076.12


class Plant:
    def __init__(self, lat, lon, alt_ft, heading, ias_kt, field_elev_ft=0.0,
                 wind_from=0.0, wind_kt=0.0, stall_kt=50.0,
                 autothrottle=False):
        self.lat, self.lon, self.alt = lat, lon, alt_ft
        self.hdg, self.ias, self.vs = heading, ias_kt, 0.0
        self.elev = field_elev_ft
        self.wind_from, self.wind_kt = wind_from, wind_kt
        self.stall_kt = stall_kt
        self.vref = ias_kt
        self.alt_bug = None
        self.autothrottle = autothrottle
        self.on_ground = False
        self.ap = False
        self.hdg_bug = heading
        self.vs_bug = 0.0
        self.vs_mode = False
        self.spd_bug = ias_kt
        self.lever = 0.4
        self.elev_cmd = 0.0
        self.aileron_cmd = 0.0
        self.rudder_cmd = 0.0
        self.steer_cmd = 0.0
        self.collective = 0.0
        self.collective_used = False
        self.vector_ratio = 0.0
        self.powered_lift = False
        self.brake = 0.0
        self.brake_left = 0.0
        self.brake_right = 0.0
        self.flaps = 0
        self.gear = True
        self.bank = 0.0
        self.yaw_rate = 0.0
        self.touchdown_fpm = None
        self.touchdown_offset_m = None
        self.min_agl_airborne = 1e9
        self.min_ias_airborne = 1e9
        self.t = 0.0
        self.var = variation(lat, lon)
        self.source_name = "simconnect"
        self.propulsion = "piston"
        self.engine_count = 1
        self.engines_running = False
        self.fuel_total_gal = 0.0
        self.fuel_capacity_gal = 0.0
        self.fuel_flow_pph = 0.0
        self.fuel_density_lb_per_gal = 6.0
        self.est_fuel_flow_pph = 0.0
        self.systems = {
            "battery_master": False,
            "avionics_master": False,
            "beacon_light": False,
            "nav_light": False,
            "strobe_light": False,
            "taxi_light": False,
            "landing_light": False,
            "seatbelt_sign": False,
            "pitot_heat": False,
            "fuel_pump_on": False,
            "fuel_selector": 1,
            "magneto_pos": 0,
            "ignition_on": False,
            "transponder_state": 1,
            "kohlsman_hpa": 1013.25,
            "exits_open_pct": 0.0,
            "apu_on": False,
            "apu_pct": 0.0,
            "apu_gen_on": False,
            "apu_bleed_on": False,
            "oxygen_on": False,
            "pack_left_on": False,
            "pack_right_on": False,
            "spoilers_armed": False,
            "speedbrake_pct": 0.0,
            "generator_on": False,
            "alternator_on": False,
            "rotor_brake_active": False,
            "rotor_governor_on": True,
            "window_heat_on": False,
            "engine_anti_ice_on": False,
            "wiper_pos": 0,
            "hydraulic_pump_on": False,
            "hydraulic_pressure": 0.0,
            "elevator_trim_pct": 0.0,
            "aileron_trim_pct": 0.0,
            "rudder_trim_pct": 0.0,
            "elev_trim_control": True,
        }
        self.engines = []
        self.configure_powerplant(1, "piston")

    def configure_powerplant(self, count: int, propulsion: str) -> None:
        """Size the simple powerplant fixture for the aircraft under test."""
        self.engine_count = max(1, int(count or 1))
        self.propulsion = propulsion or "piston"
        self.engines_running = False
        self.engines = []
        for _ in range(self.engine_count):
            self.engines.append({
                "combustion": False, "starter": False, "n1": 0.0,
                "n2": 0.0, "rpm": 0.0, "throttle": 0.0,
                "mixture": 0.0, "prop": 100.0, "condition": 0.0,
                "cowl": 0.0, "ignition": False, "fuel_valve": False,
                "fuel_pump": False, "fuel_selector": 1,
                "magneto_pos": 0, "generator": False,
                "alternator": False,
            })

    def engine(self, index: int) -> dict:
        index = max(1, min(self.engine_count, int(index or 1)))
        while len(self.engines) < index:
            self.engines.append(dict(self.engines[-1]) if self.engines else {
                "combustion": False, "starter": False, "n1": 0.0,
                "n2": 0.0, "rpm": 0.0, "throttle": 0.0,
                "mixture": 0.0, "prop": 100.0, "condition": 0.0,
                "cowl": 0.0, "ignition": False, "fuel_valve": False,
                "fuel_pump": False, "fuel_selector": 1,
                "magneto_pos": 0, "generator": False,
                "alternator": False,
            })
        return self.engines[index - 1]

    def any_engines_running(self) -> bool:
        return any(eng["combustion"] for eng in self.engines)

    def power_ratio(self) -> float:
        """How much of the lever is useful thrust in the simple plant."""
        if not self.any_engines_running():
            return 0.0
        running = sum(1 for eng in self.engines if eng["combustion"])
        return max(0.15, running / max(1, self.engine_count))

    def step_powerplant(self, dt: float) -> None:
        """A deliberately simple but control-sensitive powerplant.

        The point is not engine thermodynamics; it is that the FO cannot
        cheat past the start or shutdown. Starters motor turbine spools,
        piston RPM answers cranking, combustion requires fuel/ignition in
        the shape the class checklist uses, and cutting fuel stops the
        engine again.
        """
        for eng in self.engines:
            throttle = max(0.0, min(1.0, self.lever))
            eng["throttle"] = throttle * 100.0
            if self.propulsion == "piston":
                fuel_on = (eng["fuel_selector"] != 0
                           and eng["mixture"] >= 20.0
                           and (self.fuel_capacity_gal <= 0.0 or self.fuel_total_gal > 0.0))
                ignition = eng["magneto_pos"] in (3, 4) or eng["ignition"]
                if eng["combustion"] and (not fuel_on or eng["magneto_pos"] == 0):
                    eng["combustion"] = False
                elif not eng["combustion"] and eng["starter"] \
                        and fuel_on and ignition and eng["rpm"] > 180.0:
                    eng["combustion"] = True
                if eng["combustion"]:
                    target = 650.0 + throttle * 1900.0
                elif eng["starter"] and ignition:
                    target = 430.0
                else:
                    target = 0.0
                eng["rpm"] += (target - eng["rpm"]) * min(1.0, dt / 1.8)
                eng["n1"] = eng["rpm"] / 27.0
                eng["n2"] = eng["n1"]
            elif self.propulsion in ("turboprop", "turboshaft"):
                fuel_on = (eng["condition"] > 0.0 or eng["fuel_valve"]) \
                    and (self.fuel_capacity_gal <= 0.0 or self.fuel_total_gal > 0.0)
                if eng["combustion"] and not fuel_on:
                    eng["combustion"] = False
                elif not eng["combustion"] and eng["starter"] and fuel_on \
                        and eng["n1"] >= 10.0:
                    eng["combustion"] = True
                if eng["combustion"]:
                    target_n1 = 55.0 + throttle * 45.0
                elif eng["starter"] and eng["ignition"]:
                    target_n1 = 28.0
                else:
                    target_n1 = 0.0
                eng["n1"] += (target_n1 - eng["n1"]) * min(1.0, dt / 4.0)
                eng["n2"] = eng["n1"]
                eng["rpm"] = eng["n1"] * 20.0
            elif self.propulsion in ("jet", "electric"):
                # In a jet the mixture/start lever is the fuel control
                # lever. A separate tank/spar valve left open upstream
                # must not keep combustion alive after that lever is cut.
                fuel_on = eng["mixture"] >= 50.0 \
                    and (self.fuel_capacity_gal <= 0.0 or self.fuel_total_gal > 0.0)
                if self.propulsion == "electric":
                    fuel_on = bool(self.systems.get("battery_master"))
                if eng["combustion"] and not fuel_on:
                    eng["combustion"] = False
                elif not eng["combustion"] and fuel_on \
                        and (eng["ignition"] or eng["starter"]
                             or self.propulsion == "electric"):
                    eng["combustion"] = True
                if eng["combustion"]:
                    target_n1 = 22.0 + throttle * 78.0
                    # Idle N2 must sit above the highest stock starter-cut
                    # threshold the typed procedures use (the LEAP-1B's 63%);
                    # at full power the percentage is capped rather than
                    # allowed past a hundred.
                    target_n2 = min(100.0, 66.0 + throttle * 42.0)
                elif eng["starter"] and eng["ignition"]:
                    target_n1 = 24.0
                    target_n2 = 30.0
                else:
                    target_n1 = target_n2 = 0.0
                eng["n1"] += (target_n1 - eng["n1"]) * min(1.0, dt / 4.5)
                eng["n2"] += (target_n2 - eng["n2"]) * min(1.0, dt / 4.5)
                eng["rpm"] = eng["n2"] * 100.0
            else:
                eng["combustion"] = False
        if self.propulsion != "electric" and self.fuel_capacity_gal > 0.0 \
                and self.fuel_flow_pph > 0.0 and self.any_engines_running():
            # Total type fuel flow at cruise power, derated linearly toward
            # a nonzero idle. This is campaign evidence fuel, not a thermodynamic
            # model: it makes range planning and exhaustion real without
            # pretending to reproduce a specific engine deck.
            lever = max(0.0, min(1.0, self.lever))
            flow = self.fuel_flow_pph * (0.30 + 0.70 * lever)
            self.est_fuel_flow_pph = flow
            density = max(1.0, float(self.fuel_density_lb_per_gal or 6.0))
            self.fuel_total_gal = max(
                0.0, self.fuel_total_gal - flow / density * dt / 3600.0)
            if self.fuel_total_gal <= 0.0:
                for eng in self.engines:
                    eng["combustion"] = False
        else:
            self.est_fuel_flow_pph = 0.0
        self.engines_running = bool(self.engines and self.engines[0]["combustion"])
        apu_target = 100.0 if self.systems.get("apu_on") and self.systems.get("battery_master") else 0.0
        apu_pct = float(self.systems.get("apu_pct", 0.0) or 0.0)
        self.systems["apu_pct"] = apu_pct + (apu_target - apu_pct) * min(1.0, dt / 12.0)
        hydraulic_power = self.systems.get("battery_master") or self.any_engines_running()
        target_pressure = 3000.0 if self.systems.get("hydraulic_pump_on") and hydraulic_power else 0.0
        pressure = float(self.systems.get("hydraulic_pressure", 0.0) or 0.0)
        self.systems["hydraulic_pressure"] = pressure + (target_pressure - pressure) * min(1.0, dt / 4.0)

    # -- the state the FO reads ------------------------------------------

    def ground_vector(self):
        """(north kt, east kt) over the ground."""
        h = math.radians(self.hdg)
        if self.on_ground:
            # Wheels on the ground: it goes where it points.
            return (self.ias * math.cos(h), self.ias * math.sin(h))
        w = math.radians(self.wind_from)
        return (self.ias * math.cos(h) - self.wind_kt * math.cos(w),
                self.ias * math.sin(h) - self.wind_kt * math.sin(w))

    def state(self) -> AircraftState:
        n, e = self.ground_vector()
        gs = math.hypot(n, e)
        airspeed_fps = max(1.0, self.ias * 1.68781)
        flight_path_deg = math.degrees(math.asin(
            max(-1.0, min(1.0, (self.vs / 60.0) / airspeed_fps))))
        pitch_deg = 0.0 if self.on_ground else max(
            -12.0, min(18.0, flight_path_deg + 2.5))
        first = self.engines[0] if self.engines else {}

        def prop_value(engine):
            value = engine.get("prop", 100.0)
            return 100.0 if value is None else float(value)

        values = dict(
            latitude=self.lat, longitude=self.lon, altitude_ft=self.alt,
            indicated_altitude_ft=self.alt,
            altitude_agl_ft=max(0.0, self.alt - self.elev),
            radio_altitude_ft=max(0.0, self.alt - self.elev),
            heading_true=self.hdg % 360.0,
            heading_magnetic=to_magnetic(self.hdg, self.var) % 360.0,
            track_true=math.degrees(math.atan2(e, n)) % 360.0,
            ground_speed_kt=gs, indicated_airspeed_kt=self.ias,
            true_airspeed_kt=self.ias, vertical_speed_fpm=self.vs,
            last_touchdown_vertical_speed_fpm=self.touchdown_fpm,
            on_ground=self.on_ground, gear_down=self.gear,
            flaps_index=self.flaps, flaps_detents=4, autopilot=self.ap,
            pitch_deg=pitch_deg, bank_deg=self.bank,
            engines_running=bool(first.get("combustion", False)),
            engine_count=self.engine_count,
            throttle_pct=self.lever * 100.0,
            mixture_pct=float(first.get("mixture", 0.0) or 0.0),
            prop_pct=prop_value(first),
            condition_pct=float(first.get("condition", 0.0) or 0.0),
            eng_cowl_pct=float(first.get("cowl", 0.0) or 0.0),
            eng_n1_pct=float(first.get("n1", 0.0) or 0.0),
            eng_n2_pct=float(first.get("n2", 0.0) or 0.0),
            eng_rpm=float(first.get("rpm", 0.0) or 0.0),
            starter_active=any(eng.get("starter") for eng in self.engines),
            parking_brake=bool(getattr(self, "parking", False)),
            retractable_gear=True,
            ap_altitude_ft=float(self.alt_bug or 0.0),
            ap_heading_deg=float(self.hdg_bug or 0.0),
            ap_airspeed_kt=float(self.spd_bug or 0.0),
            left_aileron_deflection_deg=self.aileron_cmd * 20.0,
            right_aileron_deflection_deg=-self.aileron_cmd * 20.0,
            elevator_deflection_deg=-self.elev_cmd * 20.0,
            rudder_deflection_deg=self.rudder_cmd * 20.0,
            collective_position=float(getattr(self, "collective", 0.0) or 0.0),
            thrust_vector_ratio=float(getattr(self, "vector_ratio", 0.0) or 0.0),
            brake_left_pct=max(self.brake * 100.0, self.brake_left),
            brake_right_pct=max(self.brake * 100.0, self.brake_right),
            control_roll_ratio=self.aileron_cmd,
            control_pitch_ratio=self.elev_cmd,
            control_yaw_ratio=self.rudder_cmd,
            g_force=1.0,
            type_code=getattr(self, "type_code", ""),
            title=getattr(self, "title", ""),
            engine_type={"piston": 0, "jet": 1, "electric": 2,
                         "glider": 2, "turboprop": 5,
                         "turboshaft": 3}.get(self.propulsion, -1),
            is_electric=self.propulsion == "electric",
            is_vtol=bool(getattr(self, "powered_lift", False)),
            category="Airplane",
            source=self.source_name,
            connected=True,
        )
        values.update(self.systems)
        charging = bool(first.get("combustion")) and (
            bool(first.get("generator")) or bool(first.get("alternator")))
        pos = int(first.get("magneto_pos", 0) or 0)
        values.update(
            magneto1_left=pos in (1, 3, 4),
            magneto1_right=pos in (2, 3, 4),
        )
        values.update(
            fuel_total_gal=float(self.fuel_total_gal),
            fuel_left_gal=float(self.fuel_total_gal) * 0.5,
            fuel_right_gal=float(self.fuel_total_gal) * 0.5,
            fuel_total_lb=float(self.fuel_total_gal) * float(self.fuel_density_lb_per_gal or 6.0),
            fuel_capacity_gal=float(self.fuel_capacity_gal),
            est_fuel_flow_pph=float(self.est_fuel_flow_pph),
            oil_pressure_psi=(35.0 if first.get("combustion") else 0.0),
            battery_amps=(8.0 if self.systems.get("battery_master") else 0.0),
            main_bus_volts=(28.0 if charging else
                            24.0 if self.systems.get("battery_master") else 0.0),
            suction_inhg=(4.5 if first.get("combustion") else 0.0),
            generator_on=bool(first.get("generator")),
            alternator_on=bool(first.get("alternator")),
            fuel_pump_on=bool(first.get("fuel_pump")),
            ignition_on=bool(first.get("ignition")),
            magneto_pos=int(first.get("magneto_pos", 0) or 0),
            fuel_selector=int(first.get("fuel_selector", 1) or 0),
        )
        for index, eng in enumerate(self.engines[1:], start=2):
            prefix = f"eng{index}_"
            values[prefix + "combustion"] = bool(eng.get("combustion"))
            values[prefix + "n1_pct"] = float(eng.get("n1", 0.0) or 0.0)
            values[prefix + "n2_pct"] = float(eng.get("n2", 0.0) or 0.0)
            values[prefix + "rpm"] = float(eng.get("rpm", 0.0) or 0.0)
            values[prefix + "throttle_pct"] = float(eng.get("throttle", 0.0) or 0.0)
            values[prefix + "mixture_pct"] = float(eng.get("mixture", 0.0) or 0.0)
            values[prefix + "prop_pct"] = prop_value(eng)
            values[prefix + "condition_pct"] = float(eng.get("condition", 0.0) or 0.0)
            epos = int(eng.get("magneto_pos", 0) or 0)
            if index == 2:
                values["magneto2_left"] = epos in (1, 3, 4)
                values["magneto2_right"] = epos in (2, 3, 4)
            values[prefix + "fuel_pump_on"] = bool(eng.get("fuel_pump"))
            values[prefix + "magneto_pos"] = int(eng.get("magneto_pos", 0) or 0)
            values[prefix + "ignition_on"] = bool(eng.get("ignition"))
            values[prefix + "oil_pressure_psi"] = 35.0 if eng.get("combustion") else 0.0
            values[prefix + "generator_on"] = bool(eng.get("generator"))
            values[prefix + "alternator_on"] = bool(eng.get("alternator"))
            values[prefix + "fuel_selector"] = int(eng.get("fuel_selector", 1) or 0)
        # AircraftState carries per-engine slots only through its documented
        # maximum; a multicopter with more lift motors than the type model
        # has slots still simulates every motor here, but publishes what the
        # state surface can hold rather than crashing the harness.
        try:
            fields = AircraftState.__dataclass_fields__
            values = {k: v for k, v in values.items() if k in fields}
        except Exception:
            pass
        return AircraftState(**values)

    # -- physics ---------------------------------------------------------

    def step(self, dt: float) -> None:
        self.t += dt
        self.step_powerplant(dt)
        if self.on_ground:
            self.yaw_rate += (self.rudder_cmd * 30.0 - self.yaw_rate) \
                * min(1.0, dt * 3.0)
            self.hdg += self.yaw_rate * dt
            # Rolling resistance is much lower than the takeoff drag term:
            # a tyre on pavement does not cost a knot a second once the
            # airframe is moving, and 16-18 percent taxi thrust must be
            # enough to break away instead of ratcheting in place.
            decel = 0.4 + self.brake * 8.0 - self.lever * 6.0
            self.ias = max(0.0, self.ias - decel * dt)
            self.vs = 0.0
        else:
            if self.ap:
                err = (self.hdg_bug - to_magnetic(self.hdg, self.var)
                       + 540.0) % 360.0 - 180.0
                want_bank = max(-25.0, min(25.0, err * 1.5))
                self.bank += (want_bank - self.bank) * min(1.0, dt * 1.0)
                tas_ms = max(20.0, self.ias * 0.5144)
                self.hdg += math.degrees(
                    9.81 * math.tan(math.radians(self.bank)) / tas_ms) * dt
                want_vs = self.vs_bug if self.vs_mode else 0.0
                if self.alt_bug is not None and want_vs:
                    # Altitude capture: the rate washes out into the
                    # selected altitude instead of flying through it.
                    to_go = self.alt_bug - self.alt
                    if to_go * want_vs > 0.0:
                        want_vs = math.copysign(
                            min(abs(want_vs), abs(to_go) * 6.0), want_vs)
                self.vs += (want_vs - self.vs) * min(1.0, dt * 0.5)
            else:
                self.bank *= max(0.0, 1.0 - dt)
                self.hdg += self.rudder_cmd * 10.0 * dt
                # Back pressure arrests the sink; released, the nose
                # drops toward the approach's descent again. The pitch
                # rate is a first-order answer rather than an instant
                # acceleration step: otherwise accelerated test time makes
                # the hand-flown climb porpoise around its target.
                target_vs = self.elev_cmd * 2500.0 - 250.0
                self.vs += (target_vs - self.vs) * min(1.0, dt / 1.5)
                self.vs = max(-1500.0, min(self.vs, 1500.0))
            vector = float(getattr(self, "vector_ratio", 0.0) or 0.0)
            if getattr(self, "powered_lift", False) and vector > 0.02 and not self.ap:
                # Vectored thrust is lift before it is speed. Around a 52%
                # collective the type hovers; above it the controller gets
                # climb, below it descent, with the wing's elevator answer
                # blended back in as the nacelles rotate forward.
                if getattr(self, "collective_used", False):
                    vertical = float(getattr(self, "collective", 0.0) or 0.0) / 100.0
                else:
                    vertical = max(0.0, min(1.0, float(self.lever or 0.0)))
                vectored_vs = max(-1200.0, min(1400.0,
                                               (vertical - 0.52) * 4200.0))
                wing_vs = self.elev_cmd * 2500.0 - 250.0
                target_vs = (1.0 - vector) * wing_vs + vector * vectored_vs
                self.vs += (target_vs - self.vs) * min(1.0, dt / 1.4)
                self.vs = max(-1500.0, min(self.vs, 1500.0))
            # A wing flying below its stall speed cannot hold the vertical
            # path the point-mass control law asks for. The autopilot/manual
            # branches still own normal flight; this is the aerodynamic floor
            # that keeps a failed climb from hovering unrealistically at
            # twenty knots while validation logic waits forever. Vectored
            # lift, when present, is what supports the slow end of the
            # conversion corridor rather than the wing.
            stall = max(1.0, self.stall_kt * (0.88 if self.flaps else 1.0))
            if self.ias < stall and vector < 0.5:
                stall_sink = -700.0 - 1800.0 * (stall - self.ias) / stall
                if self.vs > stall_sink:
                    self.vs += (stall_sink - self.vs) * min(1.0, dt / 0.8)
            # Thrust against drag, and the energy the path trades.
            lever = self.lever
            if self.autothrottle and self.ap:
                lever = max(0.0, min(1.0, 0.45 + (self.spd_bug - self.ias)
                                     * 0.05))
                # The simple servos move the lever they own. Leaving the
                # lever at the FO's last manual hundred percent while the
                # autothrottle secretly flies idle made validation logs
                # claim full power through a stall.
                self.lever = lever
            drag = 1.5 * (self.ias / self.vref) ** 2 * (
                1.0 + 0.25 * self.flaps + (0.1 if self.gear else 0.0))
            power_scale = getattr(self, "power_scale", 1.0)
            forward_factor = 1.0
            if getattr(self, "powered_lift", False):
                forward_factor = max(0.12, 1.0 - 0.88 * vector)
            accel = (4.0 * lever * power_scale * self.power_ratio()
                     * forward_factor - drag - self.vs / 600.0)
            if getattr(self, "powered_lift", False) and vector > 0.3                     and not self.on_ground:
                # In the vertical mode the rotors are the lift and the
                # attitude is the horizontal control: nose-down tilts the
                # thrust forward, nose-up is the brake. Without this the
                # landing controller's flare has no authority at all and
                # the conversion's last knots carry past the pad.
                accel += -self.elev_cmd * 6.0 * vector
            self.ias = max(0.0, self.ias + accel * dt)
            self.alt += self.vs / 60.0 * dt
            agl = self.alt - self.elev
            if agl <= 0.0:
                self.alt = self.elev
                self.on_ground = True
                self.touchdown_fpm = self.vs
                if self.systems.get("spoilers_armed"):
                    self.systems["speedbrake_pct"] = 100.0
                self.vs = 0.0
            else:
                self.min_agl_airborne = min(self.min_agl_airborne, agl)
                # The approach-margin figure is taken outside the flare:
                # the last hundred feet are supposed to trade speed for
                # the touchdown, so counting them fails a correct
                # landing as a stall.
                if agl > 100.0:
                    self.min_ias_airborne = min(self.min_ias_airborne,
                                                self.ias)
        n, e = self.ground_vector()
        gs = math.hypot(n, e)
        if gs > 0.01:
            track = math.degrees(math.atan2(e, n)) % 360.0
            self.lat, self.lon = project(self.lat, self.lon, track,
                                         gs * dt / 3600.0)


class PlantDirector:
    """The FlightDirector's surface, wired to the plant. Anything the
    plant has no use for is accepted and ignored."""

    mode = "direct"
    sim = None

    def __init__(self, plant: Plant):
        self.p = plant

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        return lambda *a, **k: True

    def autopilot(self, on=True):
        was_on = self.p.ap
        self.p.ap = bool(on)
        if on and not was_on:
            # Engagement captures the state the crew hands over. Without a
            # later mode write, a fixture born with a zero speed/vertical-speed
            # bug otherwise interprets the first AP click as "stop climbing
            # and slow to zero" -- an artifact no transport autopilot has.
            if float(getattr(self.p, "spd_bug", 0.0) or 0.0) <= 1.0:
                self.p.spd_bug = max(float(self.p.ias or 0.0),
                                     float(self.p.stall_kt or 0.0) * 1.2)
            if self.p.alt_bug is None and not self.p.vs_mode \
                    and abs(float(self.p.vs or 0.0)) > 100.0:
                self.p.vs_bug = float(self.p.vs)
                self.p.vs_mode = True
        return True

    def heading(self, degrees):
        self.p.hdg_bug = float(degrees)
        return True

    def altitude(self, feet):
        self.p.alt_bug = float(feet)
        return True

    def vertical_speed(self, fpm):
        self.p.vs_bug = float(fpm)
        return True

    def thrust_vector(self, ratio):
        self.p.vector_ratio = max(0.0, min(1.0, float(ratio)))
        return True

    def collective(self, position_pct):
        self.p.collective = max(0.0, min(100.0, float(position_pct)))
        return True

    def send(self, event, value=0):
        """Map the small event vocabulary the powered-lift controller owns."""
        try:
            name = bytes(event).decode("ascii", "ignore").upper()
        except Exception:
            name = str(event).upper()
        try:
            v = float(value)
        except (TypeError, ValueError):
            v = 0.0
        if "COLLECTIVE" in name:
            if v < 0.0 or (v > 100.0
                           and str(getattr(self.p, "source_name", "")) == "xplane"):
                pct = (v + 16383.0) / 32766.0 * 100.0
            elif v > 100.0:
                pct = v / 16384.0 * 100.0
            else:
                pct = v
            self.p.collective = max(0.0, min(100.0, pct))
            self.p.collective_used = True
            return True
        if "THRUST_VECTOR" in name or "NACELLE_TILT" in name:
            ratio = v / 100.0 if v > 1.0 else v
            self.p.vector_ratio = max(0.0, min(1.0, ratio))
            return True
        return True

    def vs_hold(self, on=True):
        self.p.vs_mode = bool(on)
        return True

    def speed(self, knots):
        self.p.spd_bug = float(knots)
        return True

    def throttle(self, position):
        self.p.lever = max(0.0, min(1.0, float(position)))
        return True

    def throttle_idle(self):
        return self.throttle(0.0)

    def elevator(self, position):
        self.p.elev_cmd = float(position)
        return True

    def rudder(self, position):
        self.p.rudder_cmd = float(position)
        return True

    def brakes(self, position):
        self.p.brake = float(position)
        return True

    def flaps(self, position):
        self.p.flaps = int(round(float(position) * 3))
        return True

    def gear(self, down):
        self.p.gear = bool(down)
        return True
