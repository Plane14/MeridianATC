"""Exercise the actual UDP wire format without a simulator or plugin."""

from __future__ import annotations

import socket
import struct
import threading
import time
from unittest.mock import Mock

import pytest

from meridianatc.config import Config, SimConfig
from meridianatc.sim import source as sources
from meridianatc.sim.state import AircraftState
from meridianatc.sim.xplane import (
    DATAREFS,
    EXTRA,
    FT,
    KT,
    LB,
    RADIOS,
    XPlaneSource,
    acf_service_ceiling,
)


def eventually(predicate, timeout=2):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        threading.Event().wait(.01)
    assert predicate()


class FakeXPlane:
    def __init__(self):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024 * 1024)
        self.socket.bind(("127.0.0.1", 0))
        self.socket.settimeout(.01)
        self.port = self.socket.getsockname()[1]
        self.values = {}
        self.subscriptions = {}
        self.writes = []
        self.commands = []
        self.unsubscribed = set()
        # Paths X-Plane does not know answer nothing, so a read that falls
        # back on a second dataref can be exercised by listing it here.
        self.missing = set()
        # Writes to these paths are received but never applied -- a radio
        # that ignores the write, so its readback stays different.
        self.rejected = set()
        self.respond = True
        self.stop = threading.Event()
        self.client = None
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def string(self, path, value):
        for i, byte in enumerate(value.encode() + b"\0"):
            self.values[f"{path}[{i}]"] = byte

    def run(self):
        last = 0
        while not self.stop.is_set():
            try:
                packet, self.client = self.socket.recvfrom(2048)
                if packet[:5] == b"RREF\0":
                    freq, index, raw = struct.unpack("<ii400s", packet[5:])
                    path = raw.split(b"\0", 1)[0].decode()
                    if freq:
                        self.subscriptions[index] = path
                    else:
                        self.subscriptions.pop(index, None)
                        self.unsubscribed.add(path)
                elif packet[:5] == b"DREF\0":
                    value, raw = struct.unpack("<f500s", packet[5:])
                    path = raw.split(b"\0", 1)[0].decode()
                    self.writes.append((path, value))
                    # X-Plane applies the write and the next RREF tick
                    # answers it -- the readback the setters confirm on.
                    if path not in self.rejected:
                        self.values[path] = value
                elif packet[:5] == b"CMND\0":
                    self.commands.append(packet[5:].rstrip(b"\0").decode())
            except (TimeoutError, OSError):
                # Windows UDP answers a send to a since-closed peer with a
                # connection-reset exception on the next receive; that is a
                # client restart, not the fake simulator dying.
                pass
            if self.respond and self.client and time.monotonic() - last > .02:
                pairs = [(i, p) for i, p in self.subscriptions.items()
                         if p not in self.missing]
                for start in range(0, len(pairs), 100):
                    payload = b"".join(struct.pack("<if", i, self.values.get(path, 0))
                                       for i, path in pairs[start:start + 100])
                    self.socket.sendto(b"RREF," + payload, self.client)
                last = time.monotonic()

    def close(self):
        self.stop.set()
        self.thread.join(1)
        self.socket.close()


@pytest.fixture
def xp():
    server = FakeXPlane()
    link = XPlaneSource(port=server.port, discovery_s=0, timeout_s=.2, disconnect_s=.15)
    try:
        yield server, link
    finally:
        link.close()
        server.close()


def test_connect_converts_state_and_strings(xp):
    server, link = xp
    raw = {
        "latitude": 51.5, "longitude": -.1, "altitude_ft": 1000,
        "altitude_agl_ft": 100, "indicated_altitude_ft": 3400,
        "heading_true": 3, "heading_magnetic": 358, "track_true": 2,
        "ground_speed_kt": 50, "true_airspeed_kt": 60,
        "indicated_airspeed_kt": 110, "vertical_speed_fpm": -700,
        "on_ground": 0, "parking_brake": 1, "gear_down": 1,
        "engine_count": 2, "beacon_light": 1, "seatbelt_sign": 1,
        "com1_active": 123805, "com2_standby": 132010,
        "nav1_freq": 11030, "paused": 1, "fuel_total_lb": 100,
        "ambient_wind_velocity": 10, "ambient_visibility_m": 5,
        "sea_level_pressure_hpa": 101325, "ambient_temperature_c": 12,
    }
    server.values.update({DATAREFS[key][0]: value for key, value in raw.items()})
    server.values.update({EXTRA[key]: value for key, value in {
        "xp_engine_type": 9, "running0": 1, "running1": 1,
        "squawk": 42, "flaps": .5, "flap_detents": 5,
        "transmit": 6, "nav_type": 4, "control:autothrottle": 1,
    }.items()})
    server.string("sim/aircraft/view/acf_ICAO", "BE20")
    server.string("sim/aircraft/view/acf_tailnum", "N123AB")
    server.string("sim/aircraft/view/acf_ui_name", "King Air – test")
    assert link.connect()
    eventually(lambda: link.read().title == "King Air – test")
    state = link.read()
    assert state.connected and state.source == "xplane"
    assert state.latitude == 51.5
    assert state.longitude == pytest.approx(-.1)
    assert state.altitude_ft == pytest.approx(1000 * FT)
    assert state.altitude_agl_ft == pytest.approx(100 * FT)
    assert state.indicated_altitude_ft == 3400
    assert (state.heading_true, state.heading_magnetic, state.track_true) == (3, 358, 2)
    assert state.ground_speed_kt == pytest.approx(50 * KT)
    assert state.true_airspeed_kt == pytest.approx(60 * KT)
    assert state.indicated_airspeed_kt == 110
    assert state.vertical_speed_fpm == -700
    assert not state.on_ground and state.parking_brake and state.gear_down
    assert state.com1_active == pytest.approx(123.805)
    assert state.com2_standby == pytest.approx(132.010)
    assert state.nav1_freq == pytest.approx(110.30)
    assert state.callsign == state.tail_number == "N123AB" and state.type_code == "BE20"
    assert state.engines_running and state.engine_type == 5 and state.engine_count == 2
    assert state.autothrottle_enabled == 1.0
    assert state.eng2_combustion and state.eng3_combustion is None
    assert state.transponder_code == "0042" and state.flaps_index == 3
    assert state.flaps_detents == 6
    assert state.beacon_light and state.seatbelt_sign and state.paused
    assert state.fuel_total_lb == pytest.approx(100 * LB)
    # xp_engine_type 9 is a turboprop; Jet-A is 6.7 lb to the gallon.
    assert state.fuel_total_gal == pytest.approx(100 * LB / 6.7)
    assert state.ambient_wind_velocity == pytest.approx(10 * KT)
    assert state.ambient_visibility_m == pytest.approx(5 * 1609.344)
    assert state.sea_level_pressure_hpa == pytest.approx(1013.25)
    assert not state.nav1_has_localizer
    assert link.read_now("latitude") == 51.5
    assert link.read_now("not_a_field") is None


def test_hydraulic_toe_brake_pressure_is_not_the_parking_brake(xp):
    """X-Plane 12.2's master-cylinder ratio answers toe braking too: the
    live Baron's sharp-turn braking left it at a few tenths and the old
    boolean read called that the parking brake. On a trapped-pressure
    system the valve is the control being asked about."""
    server, link = xp
    ratio = DATAREFS["parking_brake"][0]
    valve = DATAREFS["parking_brake_valve"][0]
    trap = DATAREFS["parking_brake_trap"][0]
    server.values.update({ratio: 0.16, valve: 0, trap: 1})
    assert link.connect()
    eventually(lambda: "parking_brake_valve" in link._values)
    state = link.read()
    assert not state.parking_brake
    assert state.parking_brake_trap and not state.parking_brake_valve
    server.values[valve] = 1
    eventually(lambda: link.read().parking_brake)



@pytest.mark.parametrize("xp_mode,expected", [(0, 0), (1, 1), (2, 3), (3, 4),
                                              (4, 1), (5, 4), (6, 4), (7, 4)])
def test_transponder_modes(xp, xp_mode, expected):
    server, link = xp
    server.values[EXTRA["xp_transponder"]] = xp_mode
    assert link.connect()
    eventually(lambda: "xp_transponder" in link._values)
    assert link.read().transponder_mode == expected
    server.values[EXTRA["ident"]] = 1
    eventually(lambda: link.read().transponder_mode == 5)


def test_transponder_ground_state_is_not_altitude(xp):
    """X-Plane's GND knob is SimConnect state 5, however the legacy
    transponder_mode compatibility field has to fold it onto ALT."""
    server, link = xp
    server.values[EXTRA["xp_transponder"]] = 5
    assert link.connect()
    eventually(lambda: link.read().transponder_state == 5)
    assert link.read().transponder_mode == 4


@pytest.mark.parametrize("engine,helo,expected", [(0, 0, 0), (1, 0, 0), (2, 0, 5),
                                                 (3, 0, 2), (4, 0, 1), (5, 0, 1),
                                                 (6, 0, 4), (7, 0, 1), (8, 0, 5),
                                                 (9, 1, 3), (10, 0, 5), (99, 0, -1)])
def test_engine_types(xp, engine, helo, expected):
    server, link = xp
    server.values.update({EXTRA["xp_engine_type"]: engine, EXTRA["helicopter"]: helo})
    assert link.connect()
    eventually(lambda: "helicopter" in link._values)
    assert link.read().engine_type == expected
    assert (link.read().category == "Helicopter") == bool(helo)


@pytest.mark.parametrize("engine,helo,prop,unavailable", [
    (1, 0, 97.0, False),   # injected piston: the blue lever is the prop channel
    (9, 0, 97.0, False),   # free turboprop: the blue lever is the prop channel
    (5, 0, 0.0, True),     # jet: no lever lives on the prop channel
    (9, 1, 0.0, True),     # helicopter: that channel is the collective
])
def test_the_prop_lever_is_only_named_on_fixed_wing_props(
        xp, engine, helo, prop, unavailable):
    server, link = xp
    server.values.update({EXTRA["xp_engine_type"]: engine,
                          EXTRA["helicopter"]: helo,
                          DATAREFS["collective_position"][0]: 0.97})
    assert link.connect()
    eventually(lambda: "collective_position" in link._values)
    state = link.read()
    assert state.prop_pct == pytest.approx(prop)
    assert ("prop_pct" in state.unavailable) == unavailable


def test_constant_speed_prop_percent_reads_the_requested_speed_channel(xp):
    # On XP's constant-speed props prop_ratio can stay zero even with the
    # blue lever full; prop_rotation_speed_rad_sec is the lever input the
    # governor consumes and therefore the channel checklist verification needs.
    server, link = xp
    server.values[DATAREFS["engine_count"][0]] = 2
    server.values.update({
        EXTRA["xp_engine_type"]: 9,
        EXTRA["helicopter"]: 0,
        DATAREFS["collective_position"][0]: 0.0,
        EXTRA["prop_type0"]: 1.0,
        EXTRA["prop_type1"]: 1.0,
        EXTRA["rsc0"]: 230.0,
        EXTRA["rsc1"]: 172.5,
        EXTRA["acf_rsc_mingov"]: 115.0,
        EXTRA["acf_rsc_redline"]: 230.0,
        EXTRA["prop1"]: 0.0,
    })
    assert link.connect()
    eventually(lambda: "acf_rsc_redline" in link._values
               and "prop_type1" in link._values)
    state = link.read()
    assert state.prop_pct == pytest.approx(100.0)
    assert state.eng2_prop_pct == pytest.approx(50.0)


def test_c90b_ignition_readback_prefers_xlua_switch_detents(xp):
    # The stock ignition channel can stay in its start position after the
    # physical C90 switch is OFF. Verification uses the model-owned detents.
    server, link = xp
    server.values[DATAREFS["engine_count"][0]] = 2
    server.string("sim/aircraft/view/acf_relative_path",
                  "Aircraft/Laminar Research/Beechcraft King Air C90B/C90B.acf")
    server.string("sim/aircraft/view/acf_ui_name", "Beechcraft King Air C90B")
    server.values.update({
        EXTRA["ignition_on0"]: 1.0,
        EXTRA["ignition_on1"]: 1.0,
        "laminar/c90/powerplant/switch/ign_start_pos_L": 0.0,
        "laminar/c90/powerplant/switch/ign_start_pos_R": 1.0,
    })
    assert link.connect()
    link.read()
    eventually(lambda: "alias:ignition_on" in link._values
               and "alias:eng2_ignition_on" in link._values)
    state = link.read()
    assert state.ignition_on is False
    assert state.eng2_ignition_on is True


def test_c90b_generator_readback_uses_xlua_detents_not_stock_writes(xp):
    server, link = xp
    server.values[DATAREFS["engine_count"][0]] = 2
    server.string("sim/aircraft/view/acf_relative_path",
                  "Aircraft/Laminar Research/Beechcraft King Air C90B/C90B.acf")
    server.string("sim/aircraft/view/acf_ui_name", "Beechcraft King Air C90B")
    server.values.update({
        EXTRA["gen0"]: 1.0,
        EXTRA["gen1"]: 1.0,
        "laminar/c90/electrical/switch/gen1_switch_pos": -1.0,
        "laminar/c90/electrical/switch/gen2_switch_pos": 0.0,
    })
    assert link.connect()
    link.read()
    eventually(lambda: "alias:generator_on" in link._values
               and "alias:eng2_generator_on" in link._values)
    state = link.read()
    # Stock generator writes can read ON while the physical selectors are
    # still OFF; -1 is OFF even though a plain nonzero boolean would be true.
    assert state.generator_on is False
    assert state.eng2_generator_on is True


def test_the_fcu_windows_are_read(xp):
    server, link = xp
    server.values.update({DATAREFS["ap_altitude_ft"][0]: 4000.0,
                          DATAREFS["ap_heading_deg"][0]: 210.0})
    assert link.connect()
    eventually(lambda: "ap_altitude_ft" in link._values)
    state = link.read()
    assert state.ap_altitude_ft == pytest.approx(4000.0)
    assert state.ap_heading_deg == pytest.approx(210.0)


def test_the_models_own_engine_limits_are_read(xp):
    server, link = xp
    server.values.update({EXTRA["trq_nm"]: 2500.0,
                          EXTRA["acf_max_trq_nm"]: 0.0,
                          EXTRA["trq_grn_hi_ftpds"]: 1.0,
                          EXTRA["trq_red_hi_ftpds"]: 1.0,
                          EXTRA["itt_red_hi_c"]: 700.0,
                          EXTRA["itt_grn_hi_c"]: 695.0})
    assert link.connect()
    eventually(lambda: "itt_red_hi_c" in link._values)
    state = link.read()
    assert state.eng_torque_nm == pytest.approx(2500.0)
    # The C90's torque red line is paint: 1.0 ft-lb is not a ceiling,
    # and neither is the same number on the green arc.
    assert state.eng_tq_limit_nm == 0.0
    assert state.eng_tq_takeoff_nm == 0.0
    assert "eng_tq_limit_nm" in state.unavailable
    # The ITT red line is real, and the green top under it is the
    # continuous figure.
    assert state.eng_itt_takeoff_c == pytest.approx(700.0)
    assert state.eng_itt_limit_c == pytest.approx(695.0)
    assert "eng_itt_limit_c" not in state.unavailable


def test_a_published_green_arc_is_a_torque_ceiling(xp):
    server, link = xp
    server.values.update({EXTRA["trq_nm"]: 1200.0,
                          EXTRA["trq_grn_hi_ftpds"]: 1315.0})
    assert link.connect()
    eventually(lambda: "trq_grn_hi_ftpds" in link._values)
    state = link.read()
    assert state.eng_tq_limit_nm == pytest.approx(1315.0 * 1.35582)
    assert "eng_tq_limit_nm" not in state.unavailable


def test_a_twin_reports_its_second_engines_own_gauges(xp):
    """The King Air's number two: the same gauges and levers engine
    one's scalars carry, under the eng2_ names, gated on the count the
    airframe reports -- a phantom index is no engine."""
    server, link = xp
    server.values[DATAREFS["engine_count"][0]] = 2
    server.values.update({
        EXTRA["xp_engine_type"]: 9,
        EXTRA["thr1"]: .82, EXTRA["mix1"]: .95,
        EXTRA["prop1"]: .9, EXTRA["trq_nm1"]: 1700.0,
        EXTRA["itt1"]: 705.0, EXTRA["n1_1"]: 99.0,
        EXTRA["n2_1"]: 95.0, EXTRA["rpm1"]: 2200.0,
        # The ghosts: indexes past the count still answer zeros.
        EXTRA["thr2"]: 0.0, EXTRA["itt2"]: 0.0, EXTRA["trq_nm2"]: 0.0,
    })
    assert link.connect()
    eventually(lambda: "itt1" in link._values)
    state = link.read()
    assert state.eng2_throttle_pct == pytest.approx(82.0)
    assert state.eng2_mixture_pct == pytest.approx(95.0)
    # The turboprop's mixture channel is the condition lever, per engine.
    assert state.eng2_condition_pct == pytest.approx(95.0)
    assert state.eng2_prop_pct == pytest.approx(90.0)
    assert state.eng2_torque_nm == pytest.approx(1700.0)
    assert state.eng2_itt_c == pytest.approx(705.0)
    assert state.eng2_n1_pct == pytest.approx(99.0)
    assert state.eng2_n2_pct == pytest.approx(95.0)
    assert state.eng2_rpm == pytest.approx(2200.0)
    # The answering index past the count is not a third engine.
    assert state.eng3_throttle_pct is None
    assert state.eng3_itt_c is None
    assert state.eng4_torque_nm is None
    assert "eng2_itt_c" not in state.unavailable
    assert "eng3_itt_c" in state.unavailable


def test_a_single_reports_no_second_engine(xp):
    server, link = xp
    server.values[DATAREFS["engine_count"][0]] = 1
    server.values.update({EXTRA["thr1"]: .5, EXTRA["itt1"]: 800.0})
    assert link.connect()
    eventually(lambda: "itt1" in link._values)
    state = link.read()
    assert state.eng2_throttle_pct is None
    assert state.eng2_itt_c is None


def test_engine_one_combustion_is_not_masked_by_engine_two(xp):
    """The scalar combustion flag is engine one's own. Treating it as an
    any-engine summary hides a number-one failure on every twin."""
    server, link = xp
    server.values[DATAREFS["engine_count"][0]] = 2
    server.values.update({
        EXTRA["running0"]: 0, EXTRA["power0"]: 0.0,
        EXTRA["running1"]: 1, EXTRA["power1"]: 12000.0,
    })
    assert link.connect()
    eventually(lambda: "power1" in link._values)
    state = link.read()
    assert state.engines_running is False
    assert state.eng2_combustion is True


def test_positive_engine_power_cross_checks_a_stale_combustion_flag(xp):
    """A stopped or windmilling engine does not make positive power. When
    X-Plane's boolean lags or drops out, the physical output is the evidence."""
    server, link = xp
    server.values[DATAREFS["engine_count"][0]] = 1
    server.values.update({EXTRA["running0"]: 0, EXTRA["power0"]: 9000.0})
    assert link.connect()
    eventually(lambda: "power0" in link._values)
    assert link.read().engines_running is True
    server.values[EXTRA["power0"]] = 0.0
    eventually(lambda: link._values.get("power0") == 0.0)
    assert link.read().engines_running is False


def test_radio_and_command_writes_and_safe_noops(xp):
    server, link = xp
    assert not link.set_com(123.805)
    assert link.connect()
    for radio in (1, 2):
        for standby in (False, True):
            assert link.set_com(123.805, radio, standby)
    assert link.swap_com(1) and link.swap_com(2)
    assert link.set_nav(110.3, 2) and link.set_squawk("0042") and link.pushback()
    eventually(lambda: len(server.writes) == 6 and len(server.commands) == 3)
    for radio in (1, 2):
        for standby in (False, True):
            path = f"com{radio}_" + ("standby_" if standby else "") + "frequency_hz_833"
            assert (RADIOS + path, 123805) in server.writes
    assert (RADIOS + "nav2_frequency_hz", 11030) in server.writes
    assert (RADIOS + "transponder_code", 42) in server.writes
    assert server.commands == ["sim/radios/com1_standy_flip", "sim/radios/com2_standy_flip",
                               "sim/ground_ops/pushback_straight"]
    for value in (None, "bad", float("nan"), 117, 137):
        assert not link.set_com(value)
    assert not link.set_com(123.8, 3) and not link.swap_com(3)
    assert not link.set_nav(None) and not link.set_nav(123)
    assert not link.set_squawk("8888") and not link.set_squawk("42")
    assert not link.set_variable("L:GSX", 1) and not link._send(b"TEST", 1)
    assert link.loaded_flight_plan() is None and link.flight_plan_reply() is None
    assert not link.request_flight_plan() and not link.set_fuel(100)
    assert link.fuel_tanks() == []


def test_adf_frequency_is_read_in_khz(xp):
    server, link = xp
    server.values[RADIOS + "adf1_frequency_hz"] = 356
    assert link.connect()
    eventually(lambda: link.read().adf1_freq_khz == 356)


def test_adf_write_uses_xplane_khz_units_and_second_receiver(xp):
    """X-Plane 12.4's DataRefs.txt labels this int ``10kHz``, but the
    running sim clamps 36 to its 190 kHz minimum and tunes 356 as
    356 kHz: the wire value is whole kHz whatever the label says."""
    server, link = xp
    assert link.connect()
    assert link.set_adf(356.5, 1) and link.set_adf(530.0, 2)
    eventually(lambda: len(server.writes) == 2)
    assert (RADIOS + "adf1_frequency_hz", 356) in server.writes
    assert (RADIOS + "adf2_frequency_hz", 530) in server.writes
    assert not link.set_adf(356.5, 3)
    assert not link.set_adf(180, 1) and not link.set_adf(1800, 1)


@pytest.mark.parametrize("xp_value,msfs", [(0, 0), (1, 2), (2, 6), (3, 3),
                                           (4, 1), (5, 8), (9, -1)])
def test_fuel_selector_enum(xp, xp_value, msfs):
    # X-Plane's tank enum differs from the SimConnect one the state carries
    # (0 none/left/centre/right/all/aft vs 0 off, 1 all, 2 left, 3 right,
    # 6 centre, 8 centre3): left was reaching consumers as "all" and
    # centre as "left".
    server, link = xp
    server.values[DATAREFS["fuel_selector"][0]] = xp_value
    assert link.connect()
    eventually(lambda: "fuel_selector" in link._values)
    assert link.read().fuel_selector == msfs


def test_twin_fuel_selectors_read_their_own_side_positions(xp):
    """On a twin the scalar selector must not masquerade as either side:
    the left/right actuators are the real per-engine positions."""
    server, link = xp
    server.values[DATAREFS["engine_count"][0]] = 2
    server.values["sim/cockpit2/fuel/fuel_tank_selector_left"] = 1    # XP left
    server.values["sim/cockpit2/fuel/fuel_tank_selector_right"] = 3   # XP right
    assert link.connect()
    eventually(lambda: "control:fuel_selector_left" in link._values
               and "control:fuel_selector_right" in link._values)
    state = link.read()
    assert state.fuel_selector == 2                   # SimConnect left
    assert state.eng2_fuel_selector == 3              # SimConnect right


def test_fuel_selector_write_translates(xp):
    # The cockpit2 selector datarefs are re-derived by the fuel system
    # every frame, so writes vanish: the translation is the panel
    # commands, which move the physical lever.
    server, link = xp
    assert link.connect()
    assert link.set_variable("FUEL TANK SELECTOR:1", 2)   # SimConnect left
    eventually(lambda: "sim/fuel/fuel_selector_lft" in server.commands)
    assert link.set_variable("FUEL TANK SELECTOR:1", 1)   # SimConnect all
    eventually(lambda: "sim/fuel/fuel_selector_all" in server.commands)


def test_autopilot_falls_back_to_servos(xp):
    # With the cockpit2 autopilot_on read absent, the built-in servos_on
    # boolean is the answer -- and a boolean is never == 2.
    from meridianatc.sim.xpcontrols import READS

    server, link = xp
    server.missing.add(READS["control:ap_on"])
    server.values[EXTRA["autopilot_mode"]] = 1
    assert link.connect()
    eventually(lambda: "autopilot_mode" in link._values)
    assert link.read().autopilot
    server.values[EXTRA["autopilot_mode"]] = 0
    eventually(lambda: not link.read().autopilot)


def test_load_factor_and_pitch_datarefs(xp):
    # The envelope protection's reads: the normal load factor and the
    # pitch attitude land on the same AircraftState fields MSFS fills
    # from G FORCE and PLANE PITCH DEGREES.
    server, link = xp
    server.values[DATAREFS["g_force"][0]] = 1.42
    server.values[DATAREFS["pitch_deg"][0]] = 8.5
    assert link.connect()
    eventually(lambda: link.read().g_force == pytest.approx(1.42))
    assert link.read().pitch_deg == pytest.approx(8.5)
    assert link.read().ap_max_bank_deg == 0.0


def test_load_datarefs_report_unavailable_when_unanswered(xp):
    server, link = xp
    server.missing.add(DATAREFS["g_force"][0])
    assert link.connect()
    eventually(lambda: link.read().connected)
    assert "g_force" in link.read().unavailable


def test_fuel_distribution(xp):
    server, link = xp
    server.values.update({EXTRA["fuel_capacity_kg"]: 100,
                          EXTRA["tank_ratio0"]: .4, EXTRA["tank_ratio1"]: .6,
                          EXTRA["tank0"]: 20, EXTRA["tank1"]: 30})
    assert link.connect()
    eventually(lambda: len(link.fuel_tanks()) == 2)
    assert sum(cap for _, cap, _ in link.fuel_tanks()) == pytest.approx(100 * LB / 6)
    assert link.set_fuel(50 * LB / 6)
    eventually(lambda: len(server.writes) == 2)
    assert server.writes[0] == ("sim/flightmodel/weight/m_fuel[0]", pytest.approx(20))
    assert server.writes[1] == ("sim/flightmodel/weight/m_fuel[1]", pytest.approx(30))
    assert not link.set_fuel(float("nan")) and not link.set_fuel(-1)


def test_an_injected_piston_fuel_tank_uses_avgas_density(xp):
    """The Baron's ``acf_en_type`` is 1 (recip injected): it is not
    a jet, however the raw enum is ordered, so the tank conversion
    has to follow the source's normalised engine type."""
    server, link = xp
    server.values.update({EXTRA["xp_engine_type"]: 1,
                          EXTRA["fuel_capacity_kg"]: 100,
                          EXTRA["tank_ratio0"]: 1.0,
                          EXTRA["tank0"]: 50})
    assert link.connect()
    eventually(lambda: len(link.fuel_tanks()) == 1)
    assert link.fuel_tanks()[0][1] == pytest.approx(100 * LB / 6.0)


def test_writes_are_confirmed_by_readback(xp):
    # The setters wait for the subscribed value to answer their write.
    server, link = xp
    server.missing.add(RADIOS + "com2_standby_frequency_hz_833")
    assert link.connect()
    eventually(lambda: link.connected)
    assert link.set_com(121.725, 1, standby=True)
    assert link.set_nav(109.5, 1) and link.set_squawk("4567")
    # A radio that ignores the write: refused, not silently accepted.
    server.rejected.add(RADIOS + "com1_frequency_hz_833")
    assert not link.set_com(118.6, 1)
    # A dataref the sim never answers cannot be verified; the packet
    # went out, so True stands (older installs keep working).
    assert link.set_com(127.4, 2, standby=True)


def test_fuel_writes_tolerate_a_refused_tank_and_missing_capacity(xp):
    server, link = xp
    server.values.update({EXTRA["tank0"]: 20, EXTRA["tank1"]: 30,
                          EXTRA["tank2"]: 10})
    assert link.connect()
    eventually(lambda: link._values.get("tank2") == 10)
    # No acf_m_fuel_tot: the fallback splits the request across the
    # tanks the model does describe.
    assert link.set_fuel(30 * LB / 6)
    eventually(lambda: len(server.writes) == 3)
    # One tank refusing the write does not void the rest.
    real = link._dref
    link._dref = lambda path, v: (not path.endswith("[0]")) and real(path, v)
    server.writes.clear()
    assert link.set_fuel(30 * LB / 6)
    eventually(lambda: len(server.writes) == 2)
    # Nothing writable at all: refused.
    link._dref = lambda path, v: False
    assert not link.set_fuel(30 * LB / 6)


@pytest.mark.parametrize("selection,expected", [(0, True), (1, False)])
def test_com1_transmit_enum(xp, selection, expected):
    # audio_com_selection is 0 for COM1, 1 for COM2 -- never the 6 the
    # old comparison assumed.
    server, link = xp
    server.values[EXTRA["transmit"]] = selection
    assert link.connect()
    eventually(lambda: "transmit" in link._values)
    assert link.read().com1_transmit == expected


def test_ap_max_bank_deg_from_mode(xp):
    server, link = xp
    # The mode dataref is an enum: 0 is automatic and 1-6 select
    # bank_angles_values[0..5], the same indexing the writer sends.
    server.values.update({EXTRA["bank_mode"]: 2, EXTRA["bank_angle1"]: 25})
    assert link.connect()
    eventually(lambda: "bank_mode" in link._values)
    assert link.read().ap_max_bank_deg == 25
    # The highest preset is mode 6; automatic (0) and out-of-range leave
    # the field at the unknown default.
    server.values.update({EXTRA["bank_mode"]: 6, EXTRA["bank_angle5"]: 30})
    eventually(lambda: link.read().ap_max_bank_deg == 30)
    server.values[EXTRA["bank_mode"]] = 9
    eventually(lambda: link.read().ap_max_bank_deg == 0.0)


def test_freezing_precipitation_reports_snow_without_a_snow_dataref():
    assert not any("snow_percent" in path for path in EXTRA.values())


def test_snow_and_rain_report_precipitation_intensity(xp):
    server, link = xp
    server.values[EXTRA["rain_rate"]] = .7
    server.values[DATAREFS["ambient_temperature_c"][0]] = -2.0
    assert link.connect()
    eventually(lambda: link.read().ambient_precip_state == 2)
    snow = link.read()
    assert snow.snow is True
    assert snow.ambient_precip_rate_mmh == pytest.approx(.7 * 20.0)
    assert "ambient_precip_rate_mmh" not in snow.unavailable
    server.values[DATAREFS["ambient_temperature_c"][0]] = 8.0
    eventually(lambda: link.read().ambient_precip_state == 4)
    rain = link.read()
    assert rain.snow is False
    assert rain.ambient_precip_rate_mmh == pytest.approx(.7 * 20.0)
    server.values[EXTRA["rain_rate"]] = 0.0
    server.values[EXTRA["rain"]] = .5
    eventually(lambda: link.read().ambient_precip_rate_mmh
               == pytest.approx(.5 * 20.0))
    fallback = link.read()
    assert fallback.ambient_precip_state == 4
    assert fallback.snow is False
    assert fallback.ambient_precip_rate_mmh == pytest.approx(.5 * 20.0)


def test_position_jump_marks_relocated(xp):
    server, link = xp
    server.values.update({DATAREFS["latitude"][0]: 48.0,
                          DATAREFS["longitude"][0]: 11.0})
    assert link.connect()
    eventually(lambda: "latitude" in link._values)
    link.read()
    server.values[DATAREFS["latitude"][0]] = 50.0
    eventually(lambda: link.read().relocated)
    link._relocated_until = 0
    assert not link.read().relocated


def test_fms_reader_hooks(xp):
    server, link = xp
    assert link.connect()
    assert not link.request_flight_plan() and link.flight_plan_reply() is None
    entries = [{"i": 0, "t": 1, "id": "EDDM", "alt": 0,
                "lat": 48.35, "lon": 11.79, "active": False}]
    link.fms_reader = lambda: list(entries)
    assert link.request_flight_plan()
    assert link.flight_plan_reply() == entries


def test_foreign_senders_values_are_ignored(xp):
    server, link = xp
    server.values[DATAREFS["latitude"][0]] = 48.0
    assert link.connect()
    eventually(lambda: link._values.get("latitude") == 48.0)
    assert link._sender == ("127.0.0.1", server.port)
    # A packet that arrives from another port is not ours to trust.
    index = [i for i, (k, _) in enumerate(link._subscriptions)
             if k == "latitude"][0]
    rogue = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        rogue.sendto(b"RREF," + struct.pack("<if", index, 99.0), server.client)
    finally:
        rogue.close()
    time.sleep(.3)
    assert link._values.get("latitude") == 48.0


def test_connect_paces_the_subscription_burst(xp, monkeypatch):
    """The live sim drops most of a 1,426-datagram burst; the initial
    subscriptions therefore go out in paced chunks instead of one flood."""
    server, link = xp
    sent_at = {}
    real = link._subscribe

    def recording(index, path, frequency):
        if frequency and index not in sent_at:
            sent_at[index] = time.monotonic()
        return real(index, path, frequency)

    monkeypatch.setattr(link, "_subscribe", recording)
    assert link.connect()
    assert len(sent_at) == len(link._subscriptions)
    times = list(sent_at.values())
    assert max(times) - min(times) >= .2


def test_disconnect_and_unsubscribe(xp):
    server, link = xp
    assert link.connect()
    eventually(lambda: len(server.subscriptions) == len(link._subscriptions))
    server.respond = False
    eventually(lambda: not link.connected)
    assert not link.read().connected and link.read_now("latitude") is None
    assert not link.pushback()
    link.close()
    eventually(lambda: len(server.unsubscribed) == len(link._subscriptions))
    assert not server.subscriptions
    link.close()


def test_silent_or_malformed_server_is_not_connected(xp):
    server, link = xp
    server.respond = False
    assert not link.connect()
    assert not link.connected
    assert link.read().type_code == ""
    assert link.read_now("latitude") is None


def test_malformed_and_unknown_values_do_not_refresh_connection(xp):
    server, link = xp
    assert link.connect()
    server.respond = False
    # UDP packets already in flight can arrive after the first silence
    # deadline and legitimately refresh the connection once. Wait until it
    # remains silent for another disconnect interval before sending junk.
    for _attempt in range(20):
        eventually(lambda: not link.connected)
        time.sleep(link.disconnect_s + .05)
        if not link.connected:
            break
    else:
        raise AssertionError("valid queued packets kept refreshing the link")
    for packet in (b"RREF\0", b"RREF\0x", b"WRONG" + struct.pack("<if", 0, 1),
                   b"RREF\0" + struct.pack("<if", 999999, 1),
                   b"RREF\0" + struct.pack("<if", 0, float("nan"))):
        server.socket.sendto(packet, server.client)
    assert not link.connected


def test_beacon_and_discovered_endpoint_fallback(xp, monkeypatch):
    server, link = xp
    packet = b"BECN\0" + struct.pack("<BBiiIH", 1, 2, 1, 120100, 1, server.port) + b"sim\0"
    assert link.parse_beacon(packet, ("127.0.0.1", 99)) == ("127.0.0.1", server.port, 120100)
    assert link.parse_beacon(b"BECN\0", ("127.0.0.1", 99)) is None
    assert link.parse_beacon(packet.replace(b"BECN", b"TEST"), ("127.0.0.1", 99)) is None
    monkeypatch.setattr(link, "_discover", lambda: ("127.0.0.1", 1, 120100))
    assert link.connect()
    assert link.version == 120100


@pytest.mark.parametrize("setting,msfs_ok,xp_ok,expected,calls", [
    ("auto", True, True, "msfs", ["msfs"]),
    ("auto", False, True, "xplane", ["msfs", "xplane"]),
    ("auto", False, False, "manual", ["msfs", "xplane"]),
    ("msfs", False, True, "manual", ["msfs"]),
    ("xplane", True, True, "xplane", ["xplane"]),
    ("xplane", True, False, "manual", ["xplane"]),
])
def test_selection(monkeypatch, setting, msfs_ok, xp_ok, expected, calls):
    from meridianatc.sim import xplane

    attempted = []
    msfs, xp = Mock(), Mock()
    msfs.connect.side_effect = lambda: attempted.append("msfs") or msfs_ok
    xp.connect.side_effect = lambda: attempted.append("xplane") or xp_ok
    msfs_factory, xp_factory = Mock(return_value=msfs), Mock(return_value=xp)
    monkeypatch.setattr(sources, "SimConnectSource", msfs_factory)
    monkeypatch.setattr(xplane, "XPlaneSource", xp_factory)
    result = sources.open_source(simulator=setting, xplane_host="192.0.2.1", xplane_port=49001)
    assert attempted == calls
    if expected == "manual":
        assert isinstance(result, sources.ManualSource)
    else:
        assert result is {"msfs": msfs, "xplane": xp}[expected]
    if "xplane" in calls:
        xp_factory.assert_called_once_with(host="192.0.2.1", port=49001,
                                           web_port=8086, poll_interval=.25)
    if "msfs" in calls and not msfs_ok:
        msfs.close.assert_called_once()


def test_offline_selection_and_defaults():
    assert isinstance(sources.open_source(prefer_sim=False), sources.ManualSource)
    assert SimConfig().simulator == "auto"
    assert (SimConfig().xplane_host, SimConfig().xplane_port) == ("127.0.0.1", 49000)


def test_engine_attachment_and_msfs_only_guards(monkeypatch, xp):
    pytest.importorskip("scipy")
    from meridianatc import engine as module

    attach = Mock(return_value=False)
    monkeypatch.setattr(module.XPlaneTraffic, "attach", attach)
    server, link = xp
    server.values[DATAREFS["on_ground"][0]] = 0
    assert link.connect()
    eventually(lambda: not link.read().on_ground)
    engine = module.Engine.__new__(module.Engine)
    engine.config = Config()
    engine.config.sim.simulator = "xplane"
    engine.config.immersion.autonomous_flight = True
    previous = Mock()
    engine.source = previous
    engine.state = link.read()
    engine.refresh_state = Mock()
    engine.autonomous_flight = Mock()
    engine._facilities_done = set()
    engine.emit = Mock()
    for name in ("simvehicles", "simdoors", "simsystems", "servicepoints", "simtraffic",
                 "simwatch", "facilities", "gsx", "traffic"):
        setattr(engine, name, Mock())
    factory = Mock(return_value=link)
    monkeypatch.setattr(module.sim_link, "open_source", factory)
    assert engine.attach_simulator()
    assert engine.source is link and engine.autonomous_flight.sim is link
    engine.autonomous_flight.enable.assert_called_once()
    assert engine._sim_source is link
    previous.close.assert_called_once()
    assert factory.call_args.kwargs["simulator"] == "xplane"
    assert isinstance(engine.simtraffic, module.XPlaneTraffic)
    assert not engine.open_simulator_frequencies()
    assert engine.attach_lvar_bridge() == ""
    engine.simwatch.attach.assert_not_called()
    attach.assert_called_once_with()
    engine.facilities.open.assert_not_called()
    engine.gsx.attach.assert_called_once_with(None)
    assert any("Connected to X-Plane 12" in call.args[1]
               for call in engine.emit.call_args_list)


def test_failed_engine_attachment_keeps_previous_source(monkeypatch):
    pytest.importorskip("scipy")
    from meridianatc import engine as module

    engine = module.Engine.__new__(module.Engine)
    engine.config = Config()
    engine.source = previous = Mock()
    monkeypatch.setattr(module.sim_link, "open_source", lambda **kwargs: sources.ManualSource())
    assert not engine.attach_simulator()
    assert engine.source is previous
    previous.close.assert_not_called()


def test_parity_derived_instruments(xp):
    """The reads MSFS has and X-Plane now derives: Mmo and its barber
    pole, COM1 status, the side tanks, torque per cent, the body-axes
    wind, and the FAA heavy line."""
    server, link = xp
    server.values.update({EXTRA[key]: value for key, value in {
        "com1_powered": 1, "fuel_left_kg": 90.0, "fuel_right_kg": 60.0,
        "trq_nm": 2000.0, "trq_red_hi_ftpds": 2000.0,
        "wind_x_ms": 10.0, "wind_y_ms": 5.0, "wind_z_ms": 0.0,
    }.items()})
    server.values[DATAREFS["mach_max_operate"][0]] = 0.82
    server.values[DATAREFS["heading_true"][0]] = 0.0
    # acf_m_max is kilograms; 300,000 lb puts it over the FAA line.
    server.values[DATAREFS["max_gross_weight_lb"][0]] = 300000.0 / LB
    assert link.connect()
    eventually(lambda: "wind_x_ms" in link._values)
    state = link.read()
    assert state.mach_max_operate == pytest.approx(0.82)
    assert state.barber_pole_mach == pytest.approx(0.82)
    assert state.com1_status == 0
    assert state.fuel_left_gal == pytest.approx(90.0 * LB / 6)
    assert state.fuel_right_gal == pytest.approx(60.0 * LB / 6)
    # 2,000 N-m against a 2,000 ft-lb red line: 1,475.6 ft-lbs, ~74%.
    assert state.eng_torque_pct == pytest.approx(
        2000.0 / (2000.0 * 1.35582) * 100.0)
    # Facing north with the wind blowing east: all across, none along.
    assert state.aircraft_wind_x_kt == pytest.approx(10.0 * KT, rel=1e-3)
    assert state.aircraft_wind_z_kt == pytest.approx(0.0, abs=1e-6)
    assert state.aircraft_wind_y_kt == pytest.approx(5.0 * KT, rel=1e-3)
    assert state.atc_heavy
    assert "mach_max_operate" not in state.unavailable
    assert "aircraft_wind_x_kt" not in state.unavailable
    assert "eng_torque_pct" not in state.unavailable


def test_parity_instruments_absent_when_the_model_is_silent(xp):
    """No torque red line: the per cent cannot be computed, so it joins
    unavailable rather than being invented. The figures that always
    answer -- acf_Mmo, the wind -- read 0 on a silent model, which the
    consumers' ">0" gates read as unpublished."""
    server, link = xp
    server.values[EXTRA["trq_nm"]] = 2000.0          # no red line
    assert link.connect()
    eventually(lambda: "trq_nm" in link._values)
    state = link.read()
    assert state.eng_torque_pct == 0.0
    assert "eng_torque_pct" in state.unavailable
    assert state.mach_max_operate == 0.0
    assert state.barber_pole_mach == 0.0


def test_a_one_foot_pound_red_line_is_not_a_limit(xp):
    """The King Air's acf_TRQ read 1.0 ft-lbs -- a field the model never
    filled, not an engine's ceiling: against it a healthy torque read
    seventeen hundred times the line and the collective limiter flapped
    every tick. An implausible red line is the same "unpublished" the
    absent one is."""
    server, link = xp
    server.values.update({EXTRA["trq_nm"]: 2500.0,
                          EXTRA["trq_red_hi_ftpds"]: 1.0})
    assert link.connect()
    eventually(lambda: "trq_nm" in link._values)
    state = link.read()
    assert state.eng_torque_pct == 0.0
    assert "eng_torque_pct" in state.unavailable


def test_the_condition_lever_is_the_mixture_on_a_turboprop(xp):
    """X-Plane has no condition-lever dataref: on its turboprops the
    model wires that lever to the mixture channel -- the parked C90's
    props forward, mixture zero is the condition levers at cut-off.
    Half a lever is the low-idle detent."""
    server, link = xp
    server.values.update({EXTRA["xp_engine_type"]: 2,   # turboprop
                          DATAREFS["mixture_pct"][0]: .5})
    assert link.connect()
    eventually(lambda: "mixture_pct" in link._values)
    state = link.read()
    assert state.engine_type == 5
    assert state.mixture_pct == pytest.approx(50.0)
    assert state.condition_pct == pytest.approx(50.0)
    assert "condition_pct" not in state.unavailable


def test_a_piston_has_no_condition_lever_to_publish(xp):
    """A piston's red knob is a mixture, not a fuel cock and governor
    floor in one: the lever stays unpublished rather than reading its
    mixture as a detent."""
    server, link = xp
    server.values.update({EXTRA["xp_engine_type"]: 0,   # piston
                          DATAREFS["mixture_pct"][0]: .9})
    assert link.connect()
    eventually(lambda: "mixture_pct" in link._values)
    state = link.read()
    assert state.engine_type == 0
    assert state.condition_pct == 0.0
    assert "condition_pct" in state.unavailable


def test_xplane_radio_power():
    from meridianatc.atc.radio_power import decide

    state = AircraftState(source="xplane", connected=True, main_bus_volts=0)
    assert not decide(state)[0]
    state.main_bus_volts = 28
    assert decide(state)[0]


def test_xplane_torque_limit_uses_published_dataref():
    """X-Plane publishes the engine torque ceiling as
    sim/aircraft/controls/acf_trq_max_eng. The invented
    sim/aircraft/engine/acf_max_TRQ path never answers, which took the
    over-torque watch's model-specific ceiling away."""
    assert EXTRA["acf_max_trq_nm"] == "sim/aircraft/controls/acf_trq_max_eng"


def test_xplane_service_ceiling_reads_plane_makers_acf_key(tmp_path):
    """X-Plane 12.1 added ``P acf/_max_atc_alt_ft`` for its own ATC.
    The value is written in Plane Maker's scientific notation, and a
    zero/unset one is not a ceiling at all."""
    acf = tmp_path / "Aircraft" / "Test" / "test.acf"
    acf.parent.mkdir(parents=True)
    acf.write_text("I\n1200 Version\nACF\n\n"
                   "P acf/_Vso_kts 73.000000000\n"
                   "P acf/_max_atc_alt_ft 2.0688E4\n",
                   encoding="utf-8")
    rel = "Aircraft/Test/test.acf"
    assert acf_service_ceiling(rel, roots=[tmp_path]) == pytest.approx(20688.0)
    acf.write_text("P acf/_max_atc_alt_ft 0.000000000\n", encoding="utf-8")
    assert acf_service_ceiling(rel, roots=[tmp_path]) == 0.0


def test_xplane_acf_reads_oxygen_and_pressurization_design(tmp_path):
    """Plane Maker's own equipment keys decide whether altitude is an
    oxygen problem: the bottle capacity is litres of compressed oxygen,
    and a zero maximum pressure differential is an unpressurised hull."""
    from meridianatc.sim.xplane import acf_design_values

    acf = tmp_path / "Aircraft" / "Test" / "test.acf"
    acf.parent.mkdir(parents=True)
    acf.write_text("P acf/_o2_bottle_liter 1870.000000000\n"
                   "P acf/_max_press_diff 0.000000000\n",
                   encoding="utf-8")
    values = acf_design_values("Aircraft/Test/test.acf", roots=[tmp_path])
    assert values["oxygen_capacity_liters"] == pytest.approx(1870.0)
    assert values["pressurization_capable"] is False
    acf.write_text("P acf/_o2_bottle_liter 0.000000000\n"
                   "P acf/_max_press_diff 4.500000000\n",
                   encoding="utf-8")
    values = acf_design_values("Aircraft/Test/test.acf", roots=[tmp_path])
    assert values["oxygen_capacity_liters"] == 0.0
    assert values["pressurization_capable"] is True


def test_xplane_acf_castoring_checkbox_outranks_steering_travel(tmp_path):
    """The corrected stock SF50 carries nonzero nosewheel steering angles
    while gear zero is still flagged as free-castering. Plane Maker's
    checkbox is the behaviour: the travel numbers are not a steerable
    nosewheel on their own."""
    from meridianatc.sim.xplane import acf_design_values

    acf = tmp_path / "Aircraft" / "Test" / "test.acf"
    acf.parent.mkdir(parents=True)
    acf.write_text("P _gear/0/_gear_castors 1\n"
                   "P _gear/0/_steerdeg_lospeed 40.000000000\n",
                   encoding="utf-8")
    values = acf_design_values("Aircraft/Test/test.acf", roots=[tmp_path])
    assert values["castoring_wheel"] is True
    acf.write_text("P _gear/0/_gear_castors 0\n"
                   "P _gear/0/_steerdeg_lospeed 40.000000000\n",
                   encoding="utf-8")
    values = acf_design_values("Aircraft/Test/test.acf", roots=[tmp_path])
    assert values["castoring_wheel"] is False


def test_helicopter_nr_uses_the_main_rotor_speed_not_the_free_turbine(xp):
    """Stock S76 live: prop/design RPM is 313/313 on a healthy rotor.
    N2 is the free turbine, surging and drooping with fuel metering while
    rotor inertia keeps Nr stable; governing Nr to N2 oscillated power."""
    server, link = xp
    server.values[DATAREFS["engine_count"][0]] = 2
    server.values.update({
        EXTRA["helicopter"]: 1.0,
        EXTRA["prop_type0"]: 3.0,
        EXTRA["prop_type1"]: 5.0,
        EXTRA["prop_rpm0"]: 322.5,
        EXTRA["acf_des_rpm0"]: 313.0,
        EXTRA["prop_rpm1"]: 1897.0,
        EXTRA["acf_des_rpm1"]: 100.0,
        EXTRA["n2_0"]: 91.0,
        EXTRA["trq_nm"]: 6200.0,
        EXTRA["trq_nm1"]: 6200.0,
        EXTRA["trq_red_hi_ftpds"]: 110.0,
        EXTRA["acf_max_trq_nm"]: 20557.0,
    })
    assert link.connect()
    eventually(lambda: "n2_0" in link._values)
    state = link.read()
    assert state.rotor_rpm_pct == pytest.approx(322.5 / 313.0 * 100.0)
    assert state.eng_torque_pct == pytest.approx(6200.0 / 20557.0 * 100.0)
    assert state.eng2_torque_pct == pytest.approx(6200.0 / 20557.0 * 100.0)

def test_a_turbine_helicopter_uses_jet_fuel_weight(xp):
    """The helicopter override renumbers a free turbine as helo-turbine;
    it does not make the fuel avgas."""
    server, link = xp
    server.values.update({
        DATAREFS["fuel_total_lb"][0]: 100,
        EXTRA["xp_engine_type"]: 9,
        EXTRA["helicopter"]: 1,
    })
    assert link.connect()
    eventually(lambda: "helicopter" in link._values)
    state = link.read()
    assert state.engine_type == 3
    assert state.fuel_total_gal == pytest.approx(100 * LB / 6.7)


def test_float_detection_follows_the_sim_seaplane_metadata(xp):
    """acf_gear_type is not a float flag: an A320 reports 3 and a float
    C172 reports a wheel type. 12.4.5 classifies seaplanes explicitly."""
    server, link = xp
    assert EXTRA["is_seaplane"] == "sim/aircraft2/metadata/is_seaplane"
    assert "tail_dragger" not in EXTRA
    for index in range(10):
        server.values[EXTRA[f"gear_type{index}"]] = 3
    server.values[EXTRA["is_seaplane"]] = 0
    assert link.connect()
    eventually(lambda: "is_seaplane" in link._values
               and "gear_type0" in link._values)
    eventually(lambda: link.read().on_floats is False)
    assert "on_floats" not in link.read().unavailable
    server.values[EXTRA["is_seaplane"]] = 1
    eventually(lambda: link.read().on_floats is True)
    server.values[EXTRA["is_seaplane"]] = 0


def test_pressurization_differential_uses_the_registered_dataref(xp):
    server, link = xp
    path = DATAREFS["pressurization_diff_psi"][0]
    assert path == (
        "sim/cockpit2/pressurization/indicators/pressure_diffential_psi")
    assert "rotor_lateral_trim_pct" not in DATAREFS
    server.values[path] = 7.5
    assert link.connect()
    eventually(lambda: "pressurization_diff_psi" in link._values)
    assert link.read().pressurization_diff_psi == pytest.approx(7.5)


class _WebReply:
    def __init__(self, status_code, body=None):
        self.status_code = status_code
        self._body = body if body is not None else {}

    def json(self):
        return self._body


class _WebStubSession:
    def __init__(self, versions):
        self.versions = versions
        self.requests = []
        self.posts = []

    def get(self, url, params=None, timeout=None):
        self.requests.append(("GET", url))
        if url.endswith("/api/capabilities"):
            return _WebReply(200, {"api": {"versions": self.versions}})
        if "/api/v2/commands" in url:
            return _WebReply(200, {"data": [{
                "id": 41, "name": "sim/ground_ops/pushback_stop"}]})
        return _WebReply(404, {})

    def post(self, url, json=None, timeout=None):
        self.requests.append(("POST", url))
        self.posts.append((url, json))
        return _WebReply(200)


def test_web_command_fallback_negotiates_the_served_api_version():
    source = XPlaneSource(discovery_s=0, timeout_s=.2, web_port=8086)
    source._http.close()
    source._http = _WebStubSession(["v1", "v2"])
    try:
        assert source._web_command("sim/ground_ops/pushback_stop")
        assert source._web_command("sim/ground_ops/pushback_stop")
        assert sum(url.endswith("/api/capabilities")
                   for _, url in source._http.requests) == 1
        api_calls = [url for _, url in source._http.requests
                     if "/api/" in url and not url.endswith("/capabilities")]
        assert api_calls and all("/api/v2/" in url for url in api_calls)
        assert not any("/api/v3/" in url for _, url in source._http.requests)
    finally:
        source._web_api = ""


def test_timed_xplane_command_uses_web_activation_duration():
    source = XPlaneSource(discovery_s=0, timeout_s=.2, web_port=8086)
    source._http.close()
    source._http = _WebStubSession(["v2"])
    source._socket = object()
    source._answered.set()
    source._last_packet = time.monotonic()
    try:
        assert source._command("sim/ground_ops/pushback_stop", 0.3)
        assert source._http.posts
        assert source._http.posts[-1][1] == {"duration": 0.3}
    finally:
        source._socket = None
        source._web_api = ""


def test_web_api_clients_send_the_documented_json_headers():
    from meridianatc.sim.xpweb import XPlaneWebSource

    source = XPlaneSource(discovery_s=0)
    web = XPlaneWebSource(timeout_s=.1)
    try:
        for session in (source._http, web._http):
            assert session.headers["Accept"] == "application/json"
            assert session.headers["Content-Type"] == "application/json"
    finally:
        source._http.close()
        web._http.close()
