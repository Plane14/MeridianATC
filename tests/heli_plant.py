"""A small helicopter the rotorcraft controller can actually fly in a test.

Not a flight model: a point mass whose climb answers the collective,
whose speed along and across the nose answers the cyclic, and whose
heading answers the pedals -- enough to ask where the helicopter ends up
rather than which events were sent. Positive longitudinal cyclic is aft,
positive lateral cyclic is right, positive pedal is right: the yoke
conventions the X-Plane bridge lands these axes on.
"""
from __future__ import annotations

import math

from meridianatc.navdata.build import project
from meridianatc.sim.state import AircraftState

HOVER_COLLECTIVE_PCT = 55.0
HOVER_COLLECTIVE_BY_TYPE = {
    "R22": 18.0, "R44": 22.0, "R66": 35.0,
    "B47J": 32.0, "B47G": 32.0, "CBRI": 35.0,
    "SCOU": 45.0, "WASP": 45.0,
    "H125": 50.0, "B407": 50.0, "AS50": 50.0, "AS55": 52.0,
    "EC30": 52.0, "EC35": 55.0, "EC45": 55.0,
    "H145": 55.0, "H160": 55.0, "A109": 58.0,
    "EH10": 60.0, "AW10": 60.0, "S97": 60.0,
    "S64": 65.0, "S76": 65.0, "H225": 65.0, "EC25": 65.0,
    "H47": 65.0, "S61": 65.0, "CH53": 65.0, "H53": 65.0,
    "H53S": 65.0, "A139": 65.0, "B412": 65.0, "AS32": 65.0,
}


class HeliPlant:
    def __init__(self, lat, lon, agl_ft, heading, speed_kt=0.0,
                 field_elev_ft=0.0, engine=True):
        self.lat, self.lon = lat, lon
        self.elev = field_elev_ft
        self.alt = field_elev_ft + agl_ft
        self.hdg = heading
        self.u, self.v, self.vs = speed_kt, 0.0, 0.0   # along, right, fpm
        self.coll = HOVER_COLLECTIVE_PCT
        self.cyc_long = self.cyc_lat = self.pedal = 0
        self.engine = engine
        self.rpm = 100.0
        self.yaw_rate = 0.0
        self.bank = 0.0
        self.roll_rate = 0.0
        # The pedal polarity the airframe's anti-torque requires. The
        # controller feedforward uses the opposite main-rotor reaction;
        # omitting that reaction would make correct anti-torque pedal
        # itself spin the no-sim airframe.
        self.anti_torque_pedal_sign = -1.0
        self.on_ground = agl_ft <= 0.0
        self.touchdown = None
        self.t = 0.0
        self.sent: list = []

    def hover_collective(self) -> float:
        type_code = str(getattr(self, "type_code", "") or "").upper()
        return HOVER_COLLECTIVE_BY_TYPE.get(type_code, HOVER_COLLECTIVE_PCT)

    def required_collective(self) -> float:
        """Collective needed at the present height and forward speed.

        The type figure is the low in-ground-effect hover. Rotorcraft need
        more lever once that cushion is gone, and translational lift returns
        part of it as forward speed builds. The controller carries the same
        IGE/OGE schedule; omitting it here made correct feedforward itself a
        positive-feedback climb.
        """
        base = self.hover_collective()
        margin = max(2.0, min(8.0, base * 0.10))
        agl = max(0.0, self.alt - self.elev)
        height_frac = max(0.0, min(1.0, (25.0 - agl) / 15.0))
        trans_frac = max(0.0, min(1.0, (self.u - 10.0) / 40.0))
        exposed = (1.0 - height_frac) * (1.0 - 0.35 * trans_frac)
        return base + margin * exposed

    # -- what the controller writes ---------------------------------------

    def send(self, name: bytes, value: int = 0) -> bool:
        self.sent.append((name, value))
        if name in (b"AXIS_COLLECTIVE_SET", b"HELICOPTER_COLLECTIVE_SET",
                    b"COLLECTIVE_SET"):
            # This plant reports source="simconnect", whose collective axis is
            # the documented unipolar 0..16384 range (MSFS wire contract).
            self.coll = max(0.0, min(100.0,
                                     value / 16384.0 * 100.0))
        elif name == b"AXIS_CYCLIC_LONGITUDINAL_SET":
            self.cyc_long = value
        elif name == b"AXIS_CYCLIC_LATERAL_SET":
            self.cyc_lat = value
        elif name in (b"AXIS_RUDDER_SET", b"ROTOR_AXIS_TAIL_ROTOR_SET",
                      b"AXIS_TAIL_ROTOR_SET"):
            self.pedal = value
        return True

    # -- what it reads -----------------------------------------------------

    def ground_vector(self):
        h = math.radians(self.hdg)
        w = math.radians(getattr(self, "wind_from", 0.0))
        wind_kt = float(getattr(self, "wind_kt", 0.0) or 0.0)
        return (self.u * math.cos(h) - self.v * math.sin(h)
                - wind_kt * math.cos(w),
                self.u * math.sin(h) + self.v * math.cos(h)
                - wind_kt * math.sin(w))

    def state(self) -> AircraftState:
        n, e = self.ground_vector()
        gs = math.hypot(n, e)
        return AircraftState(
            latitude=self.lat, longitude=self.lon, altitude_ft=self.alt,
            indicated_altitude_ft=self.alt,
            altitude_agl_ft=max(0.0, self.alt - self.elev),
            heading_true=self.hdg % 360.0, heading_magnetic=self.hdg % 360.0,
            track_true=(math.degrees(math.atan2(e, n)) % 360.0
                        if gs > 0.5 else self.hdg % 360.0),
            ground_speed_kt=gs, indicated_airspeed_kt=max(0.0, self.u),
            true_airspeed_kt=max(0.0, self.u), vertical_speed_fpm=self.vs,
            last_touchdown_vertical_speed_fpm=(
                self.touchdown.get("vs") if self.touchdown else None),
            bank_deg=self.bank, roll_rate_degs=self.roll_rate,
            on_ground=self.on_ground, engines_running=self.engine,
            engine_count=1, collective_position=self.coll,
            rotor_rpm_pct=self.rpm, num_main_rotors=1,
            eng_torque_pct=self.coll, yaw_rate_degs=self.yaw_rate,
            connected=True,
            source="simconnect")

    # -- physics -----------------------------------------------------------

    def step(self, dt: float) -> None:
        self.t += dt
        if self.on_ground:
            self.vs = 0.0
            self.u *= max(0.0, 1.0 - 2.0 * dt)
            self.v *= max(0.0, 1.0 - 2.0 * dt)
            if self.engine and self.coll > self.hover_collective() + 2.0:
                self.on_ground = False
            else:
                self._move(dt)
                return
        if self.engine:
            governed = float(getattr(self, "governed_rotor_pct", 100.0) or 100.0)
            self.rpm += (governed - self.rpm) * min(1.0, dt)
            want_vs = (self.coll - self.required_collective()) * 60.0
        else:
            # Power off: the lever is the rotor's brake. Down, the rotor
            # is driven by the descent; up, it spends what it has.
            self.rpm += ((30.0 - self.coll) * 0.5
                         + max(0.0, -self.vs) / 600.0) * dt
            self.rpm = max(0.0, min(110.0, self.rpm))
            lift = self.rpm / 100.0
            want_vs = -1800.0 + (self.coll * 30.0) * lift * lift
        self.vs += (want_vs - self.vs) * min(1.0, dt / 1.2)
        self.u += (-self.cyc_long / 6000.0 * 6.0 - 0.03 * self.u) * dt
        self.v += (self.cyc_lat / 6000.0 * 6.0 - 0.25 * self.v) * dt
        pedal_rate = self.pedal / 5000.0 * 20.0
        if self.engine:
            hover = self.hover_collective()
            if str(getattr(self, "type_code", "") or "").upper() in ("R22", "R44"):
                load = max(0.0, min(1.0, (self.coll - 6.0) / 20.0))
                torque_fraction = 0.35
            else:
                load = max(0.0, min(1.0, (self.coll - 6.0) / max(12.0, hover - 6.0)))
                torque_fraction = 0.18
            full_pedal_rate = 16384.0 / 5000.0 * 20.0
            type_code = str(getattr(self, "type_code", "") or "").upper()
            anti_sign = {
                "H125": 1.0, "AS50": 1.0, "AS55": 1.0, "EC30": 1.0,
                "H160": 1.0, "CBRI": 1.0, "AS32": 1.0, "EC25": 1.0,
                "H225": 1.0, "H47": 1.0, "EH10": 1.0, "AW10": 1.0,
            }.get(type_code, self.anti_torque_pedal_sign)
            reaction = (-anti_sign) * full_pedal_rate \
                * torque_fraction * load * max(0.0, self.rpm / 100.0)
        else:
            reaction = 0.0
        self.yaw_rate = pedal_rate + reaction
        # Forward cyclic is not the turn effector in cruise: lateral cyclic
        # banks the disc, and the bank makes the coordinated turn. Without
        # that coupling the scripted aircraft can only pivot on the tail
        # rotor, so ordinary course corrections take minutes and the arrival
        # is orbited rather than flown.
        bank_want = max(-25.0, min(25.0, self.cyc_lat / 6000.0 * 20.0))
        old_bank = self.bank
        self.bank += (bank_want - self.bank) * min(1.0, dt / 1.2)
        self.roll_rate = (self.bank - old_bank) / max(0.001, dt)
        coord_rate = 0.0
        if self.u > 10.0:
            tas_ms = max(10.0, self.u * 0.514444)
            coord_rate = math.degrees(
                9.81 * math.tan(math.radians(self.bank)) / tas_ms)
        self.hdg = (self.hdg + (self.yaw_rate + coord_rate) * dt) % 360.0
        self._move(dt)
        self.alt += self.vs / 60.0 * dt
        if self.alt <= self.elev:
            self.alt = self.elev
            if self.touchdown is None:
                self.touchdown = dict(
                    vs=self.vs, u=self.u, v=self.v, lat=self.lat,
                    lon=self.lon, t=self.t)
            self.on_ground = True
            self.vs = 0.0

    def _move(self, dt: float) -> None:
        n, e = self.ground_vector()
        gs = math.hypot(n, e)
        if gs > 0.01:
            self.lat, self.lon = project(
                self.lat, self.lon, math.degrees(math.atan2(e, n)) % 360.0,
                gs * dt / 3600.0)
