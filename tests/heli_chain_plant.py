"""Cold-start capable helicopter fixture for chained no-sim flights.

The base HeliPlant is deliberately small: enough for the rotorcraft control
loop. This subclass adds the cockpit systems and per-engine state that the
checklist-gated chain driver verifies, without changing the isolated control
loop tests' plant.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tests"))

from heli_plant import HeliPlant  # noqa: E402


class HeliChainPlant(HeliPlant):
    def __init__(self, *args, engine_count=1, propulsion="piston",
                 source_name="simconnect", **kwargs):
        super().__init__(*args, engine=False, **kwargs)
        self.source_name = source_name
        self.governed_rotor_pct = 102.0
        self.propulsion = propulsion
        self.engine_count = engine_count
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
            "rotor_brake_active": True,
            "rotor_governor_on": False,
            "rotor_clutch_active": False,
            "rotor_cyclic_friction_ratio": 1.0,
            "carb_heat_pct": 0.0,
            "generator_on": False,
            "alternator_on": False,
            "window_heat_on": False,
            "hydraulic_pump_on": False,
            "hydraulic_pressure": 0.0,
        }
        self.engines = []
        self.configure_powerplant(engine_count, propulsion)
        self.lever = 0.0
        self.parking = False
        self.pushing = False
        self.aileron_cmd = 0.0
        self.elev_cmd = 0.0
        self.rudder_cmd = 0.0
        self.steer_cmd = 0.0
        self.brake = 0.0
        self.brake_left = 0.0
        self.brake_right = 0.0
        self.flaps = 0
        self.gear = True
        self.ap = False
        self.vref = 65.0
        self.power_scale = 1.0
        self.type_code = ""
        self.fuel_total_gal = 0.0
        self.fuel_capacity_gal = 0.0
        self.fuel_flow_pph = 0.0
        self.fuel_density_lb_per_gal = 6.0
        self.est_fuel_flow_pph = 0.0
        self.min_agl_airborne = 999999.0
        self.min_ias_airborne = 999999.0

    @property
    def engines_running(self) -> bool:
        return self.any_engines_running()

    @property
    def ias(self) -> float:
        return self.u

    @ias.setter
    def ias(self, value: float) -> None:
        self.u = float(value)

    @property
    def touchdown_fpm(self) -> float:
        td = getattr(self, "touchdown", None)
        return float(td.get("vs", 0.0)) if td else 0.0

    def configure_powerplant(self, count: int, propulsion: str):
        self.engine_count = max(1, min(16, int(count or 1)))
        self.propulsion = propulsion or "piston"
        self.engines = []
        for _i in range(self.engine_count):
            self.engines.append({
                "combustion": False,
                "starter": False,
                "ignition": False,
                "magneto_pos": 0,
                "fuel_valve": False,
                "fuel_pump": False,
                "fuel_selector": 1,
                "throttle": 0.0,
                "mixture": 0.0 if self.propulsion == "jet" else 100.0,
                "prop": 100.0,
                "condition": 0.0,
                "n1": 0.0,
                "n2": 0.0,
                "rpm": 0.0,
                "generator": False,
                "alternator": False,
                "torque": 0.0,
                "itt": 0.0,
            })

    def engine_slot(self, index: int) -> dict:
        index = max(1, min(int(index or 1), len(self.engines)))
        return self.engines[index - 1]

    def any_engines_running(self) -> bool:
        return any(eng.get("combustion") for eng in self.engines)

    def power_ratio(self) -> float:
        if not self.engines:
            return 1.0
        ratios = []
        for eng in self.engines:
            if self.propulsion == "piston":
                ratios.append(min(1.0, float(eng.get("rpm", 0.0) or 0.0) / 2200.0))
            elif self.propulsion in ("turboprop", "turboshaft"):
                ratios.append(min(1.0, float(eng.get("n2", 0.0) or 0.0) / 55.0))
            else:
                ratios.append(min(1.0, float(eng.get("n1", 0.0) or 0.0) / 55.0))
        return sum(ratios) / len(ratios)

    def step_powerplant(self, dt: float):
        for eng in self.engines:
            fuel = (bool(eng.get("fuel_valve")) or float(eng.get("mixture", 0.0) or 0.0) > 5.0) \
                and (self.fuel_capacity_gal <= 0.0 or self.fuel_total_gal > 0.0)
            ignition = bool(eng.get("ignition")) or int(eng.get("magneto_pos", 0) or 0) >= 3
            throttle = max(0.0, min(1.0, float(eng.get("throttle", 0.0) or 0.0) / 100.0))
            if eng.get("starter") and fuel and ignition:
                eng["rpm"] = min(1200.0, float(eng.get("rpm", 0.0) or 0.0) + 850.0 * dt)
                eng["n2"] = min(62.0, float(eng.get("n2", 0.0) or 0.0) + 20.0 * dt)
                eng["n1"] = min(45.0, float(eng.get("n1", 0.0) or 0.0) + 12.0 * dt)
                if (self.propulsion == "piston" and eng["rpm"] >= 500.0) or eng["n2"] >= 18.0:
                    eng["combustion"] = True
            if eng.get("combustion") and fuel:
                target_rpm = 650.0 + throttle * 1900.0
                target_n2 = 45.0 + throttle * 55.0
                target_n1 = 20.0 + throttle * 75.0
                eng["rpm"] += (target_rpm - float(eng.get("rpm", 0.0) or 0.0)) * min(1.0, dt / 2.0)
                eng["n2"] += (target_n2 - float(eng.get("n2", 0.0) or 0.0)) * min(1.0, dt / 4.0)
                eng["n1"] += (target_n1 - float(eng.get("n1", 0.0) or 0.0)) * min(1.0, dt / 4.0)
            else:
                eng["combustion"] = False
                eng["rpm"] = max(0.0, float(eng.get("rpm", 0.0) or 0.0) - 500.0 * dt)
                eng["n1"] = max(0.0, float(eng.get("n1", 0.0) or 0.0) - 4.0 * dt)
                eng["n2"] = max(0.0, float(eng.get("n2", 0.0) or 0.0) - 5.0 * dt)
            eng["torque"] = self.coll * self.power_ratio() if eng.get("combustion") else 0.0
        if self.propulsion != "electric" and self.fuel_capacity_gal > 0.0 \
                and self.fuel_flow_pph > 0.0 and self.any_engines_running():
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
        # The flight model reads the rotor, not engine RPM. A running engine
        # and engaged clutch bring the rotor up; brake or clutch drag pulls it down.
        running = self.any_engines_running()
        # Most type green bands bracket 100%, but the Robinson R22/R44
        # validated by this fixture start at 101%. Govern inside that band,
        # not asymptotically at its edge: a first-order approach to exactly
        # 101.0 never quite reaches the minimum the powerplant gate tests.
        target = (float(getattr(self, "governed_rotor_pct", 102.0) or 102.0)
                  if running and self.systems.get("rotor_clutch_active") else 0.0)
        if self.systems.get("rotor_brake_active"):
            target = 0.0
        self.rpm += (target - self.rpm) * min(1.0, dt / 8.0)
        self.engine = running and self.rpm > 1.0

    def state(self):
        st = super().state()
        first = self.engines[0] if self.engines else {}
        for key, value in self.systems.items():
            if hasattr(st, key):
                setattr(st, key, value)
        st.source = self.source_name
        st.type_code = self.type_code
        st.title = getattr(self, "title", "")
        st.engine_type = 3 if self.propulsion == "turboshaft" else (
            2 if self.propulsion == "electric" else 0)
        st.is_electric = self.propulsion == "electric"
        st.category = "Helicopter"
        st.engine_count = self.engine_count
        st.engines_running = self.any_engines_running()
        st.throttle_pct = self.lever * 100.0
        st.mixture_pct = float(first.get("mixture", 0.0) or 0.0)
        st.prop_pct = float(first.get("prop", 100.0) or 100.0)
        st.condition_pct = float(first.get("condition", 0.0) or 0.0)
        st.eng_n1_pct = float(first.get("n1", 0.0) or 0.0)
        st.eng_n2_pct = float(first.get("n2", 0.0) or 0.0)
        st.eng_rpm = float(first.get("rpm", 0.0) or 0.0)
        st.eng_torque_pct = float(first.get("torque", 0.0) or 0.0)
        st.fuel_total_gal = float(self.fuel_total_gal)
        st.fuel_left_gal = float(self.fuel_total_gal) * 0.5
        st.fuel_right_gal = float(self.fuel_total_gal) * 0.5
        st.fuel_total_lb = float(self.fuel_total_gal) * float(self.fuel_density_lb_per_gal or 6.0)
        st.fuel_capacity_gal = float(self.fuel_capacity_gal)
        st.est_fuel_flow_pph = float(self.est_fuel_flow_pph)
        st.oil_pressure_psi = 35.0 if first.get("combustion") else 0.0
        charging = bool(first.get("combustion")) and (
            bool(first.get("generator")) or bool(first.get("alternator")))
        st.main_bus_volts = (28.0 if charging else
                             24.0 if self.systems.get("battery_master") else 0.0)
        st.generator_on = bool(first.get("generator"))
        st.alternator_on = bool(first.get("alternator"))
        st.ignition_on = bool(first.get("ignition"))
        st.magneto_pos = int(first.get("magneto_pos", 0) or 0)
        st.starter_active = any(eng.get("starter") for eng in self.engines)
        st.collective_position = self.coll
        st.rotor_collective_ratio = max(0.0, min(1.0, self.coll / 100.0))
        st.rotor_rpm_pct = self.rpm
        st.rotor_cyclic_friction_ratio = self.systems.get("rotor_cyclic_friction_ratio")
        # The scripted plant implements the brake control it exposes; type
        # files that do not trust the real model mark the variable no_check
        # rather than relying on the harness to hide it here.
        st.rotor_brake_available = True
        st.control_roll_ratio = self.cyc_lat / 16384.0
        st.control_pitch_ratio = self.cyc_long / 16384.0
        st.control_yaw_ratio = self.pedal / 16384.0
        st.parking_brake = self.parking
        st.brake_left_pct = max(self.brake * 100.0, self.brake_left)
        st.brake_right_pct = max(self.brake * 100.0, self.brake_right)
        st.gear_down = True
        st.flaps_index = 0
        st.autopilot = False
        st.on_ground = self.on_ground
        st.connected = True
        st.indicated_airspeed_kt = max(0.0, self.u)
        st.true_airspeed_kt = max(0.0, self.u)
        for index, eng in enumerate(self.engines[1:], start=2):
            prefix = f"eng{index}_"
            for suffix, value in {
                "combustion": bool(eng.get("combustion")),
                "n1_pct": float(eng.get("n1", 0.0) or 0.0),
                "n2_pct": float(eng.get("n2", 0.0) or 0.0),
                "rpm": float(eng.get("rpm", 0.0) or 0.0),
                "torque_pct": float(eng.get("torque", 0.0) or 0.0),
                "throttle_pct": float(eng.get("throttle", 0.0) or 0.0),
                "mixture_pct": float(eng.get("mixture", 0.0) or 0.0),
                "prop_pct": float(eng.get("prop", 100.0) or 100.0),
                "condition_pct": float(eng.get("condition", 0.0) or 0.0),
                "fuel_pump_on": bool(eng.get("fuel_pump")),
                "magneto_pos": int(eng.get("magneto_pos", 0) or 0),
                "ignition_on": bool(eng.get("ignition")),
                "oil_pressure_psi": 35.0 if eng.get("combustion") else 0.0,
                "generator_on": bool(eng.get("generator")),
                "alternator_on": bool(eng.get("alternator")),
                "fuel_selector": int(eng.get("fuel_selector", 1) or 0),
            }.items():
                if hasattr(st, prefix + suffix):
                    setattr(st, prefix + suffix, value)
        return st
