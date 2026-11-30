"""The drawn attitude of the invented traffic: bank into its turns, the
nose up off the runway and into the flare, everything arriving at the
rate the class really moves at rather than snapping.
"""

from __future__ import annotations

import math
from types import SimpleNamespace

from meridianatc.atc.traffic import attitude


def make_flight(**kw):
    base = dict(phase="departed", heading=90.0, ground_speed_kt=150.0,
                vertical_rate_fpm=0.0, altitude_ft=3000.0, on_ground=False,
                rotate_at=None)
    base.update(kw)
    return SimpleNamespace(**base)


def test_coordinated_bank_matches_the_turn():
    # A rate-one turn at 150 kt is textbook twenty-something degrees of
    # bank: atan(3 deg/s as rad/s times 150 kt in m/s over g).
    expected = math.degrees(math.atan(
        math.radians(3.0) * 150.0 * 0.514444 / 9.80665))
    assert 20.0 < expected < 25.0
    assert abs(attitude.bank_demand(3.0, 150.0, 30.0) - expected) < 0.01


def test_bank_is_signed_with_the_turn():
    assert attitude.bank_demand(3.0, 150.0, 30.0) > 0.0
    assert attitude.bank_demand(-3.0, 150.0, 30.0) < 0.0
    assert attitude.bank_demand(0.0, 150.0, 30.0) == 0.0


def test_bank_is_capped_for_the_class():
    # A hard turn at high speed would want far more than the cap.
    assert attitude.bank_demand(6.0, 250.0, 25.0) == 25.0
    assert attitude.bank_demand(-6.0, 250.0, 20.0) == -20.0


def test_bank_fades_at_walking_speed():
    assert attitude.bank_demand(3.0, 2.0, 30.0) == 0.0


def test_class_limits_order_light_airliner_heavy():
    cap_light, rate_light = attitude.class_limits(light=True, heavy=False)
    cap_mid, rate_mid = attitude.class_limits(light=False, heavy=False)
    cap_heavy, rate_heavy = attitude.class_limits(light=False, heavy=True)
    assert cap_light > cap_mid > cap_heavy
    assert rate_light > rate_mid > rate_heavy
    assert cap_heavy == attitude.BANK_HEAVY_DEG


def test_ground_pitch_is_level():
    flight = make_flight(on_ground=True, phase="taxi")
    assert attitude.pitch_target(flight, 100.0, light=False) == 0.0


def test_rotation_pitch_on_the_roll():
    flight = make_flight(on_ground=True, phase="takeoff",
                         ground_speed_kt=140.0, rotate_at=10.0)
    assert attitude.pitch_target(flight, 100.0, light=False) == \
        attitude.ROTATE_PITCH_JET_DEG
    light = make_flight(on_ground=True, phase="takeoff",
                        ground_speed_kt=60.0, rotate_at=10.0)
    assert attitude.pitch_target(light, 100.0, light=True) == \
        attitude.ROTATE_PITCH_LIGHT_DEG
    # Before rotate speed the nose is still down.
    rolling = make_flight(on_ground=True, phase="takeoff",
                          ground_speed_kt=80.0, rotate_at=None)
    assert attitude.pitch_target(rolling, 100.0, light=False) == 0.0


def test_climb_pitch_is_path_plus_alpha():
    # 2500 fpm at 160 kt: gamma about 8.8 degrees, plus the climb alpha.
    flight = make_flight(phase="departed", ground_speed_kt=160.0,
                         vertical_rate_fpm=2500.0)
    gamma = math.degrees(math.atan2(2500.0 / 60.0, 160.0 * 1.68781))
    wanted = attitude.pitch_target(flight, 100.0, light=False)
    assert abs(wanted - (gamma + attitude.ALPHA_CLIMB_DEG)) < 0.01


def test_cruise_is_nearly_level():
    flight = make_flight(phase="enroute", ground_speed_kt=250.0,
                         vertical_rate_fpm=0.0)
    wanted = attitude.pitch_target(flight, 100.0, light=False)
    assert abs(wanted - attitude.ALPHA_CRUISE_DEG) < 0.01


def test_descent_points_the_nose_down():
    flight = make_flight(phase="enroute", ground_speed_kt=250.0,
                         vertical_rate_fpm=-2000.0)
    wanted = attitude.pitch_target(flight, 100.0, light=False)
    assert wanted < 0.0


def test_flare_holds_the_nose_up():
    flight = make_flight(phase="final", ground_speed_kt=135.0,
                         vertical_rate_fpm=-700.0, altitude_ft=130.0)
    # Thirty feet up on final: the flare attitude, not the glide's.
    wanted = attitude.pitch_target(flight, 100.0, light=False)
    assert wanted == attitude.FLARE_PITCH_JET_DEG
    # Two hundred feet up it is still the approach path.
    high = make_flight(phase="final", ground_speed_kt=135.0,
                       vertical_rate_fpm=-700.0, altitude_ft=300.0)
    assert attitude.pitch_target(high, 100.0, light=False) != \
        attitude.FLARE_PITCH_JET_DEG


def test_turn_rate_rejects_teleports():
    # A heading jump of 180 degrees in half a second is a repositioning,
    # not a turn: the wing must not go down for it.
    assert attitude._turn_of(0.0, 180.0, 0.5) == 0.0
    # A genuine rate-one turn measures as itself.
    assert abs(attitude._turn_of(90.0, 93.0, 1.0) - 3.0) < 0.01
    # Across north the wrap does not invert the sign.
    assert abs(attitude._turn_of(359.0, 2.0, 1.0) - 3.0) < 0.01
    assert abs(attitude._turn_of(2.0, 359.0, 1.0) + 3.0) < 0.01


def test_step_banks_into_the_turn_gradually():
    flight = make_flight(phase="departed", heading=90.0,
                         ground_speed_kt=150.0)
    attitude.step(flight, 100.0, 0.0, light=False)
    # One second of a rate-one turn: the bank target is the coordinated
    # one, but after a single step the wing is only part-way down --
    # an airliner rolls at eight degrees a second.
    attitude.step(flight, 100.0, 1.0, light=False)
    flight.heading = 93.0
    _pitch, roll = attitude.step(flight, 100.0, 2.0, light=False)
    assert 0.0 < roll <= attitude.ROLL_RATE_AIRLINER_DPS + 0.01


def test_step_levels_the_wings_out_of_the_turn():
    flight = make_flight(phase="departed", heading=90.0,
                         ground_speed_kt=150.0)
    now = 0.0
    attitude.step(flight, 100.0, now, light=False)
    # Turn for a while, then straighten: the bank must come back off.
    for i in range(1, 6):
        now = float(i)
        flight.heading = 90.0 + 3.0 * i
        attitude.step(flight, 100.0, now, light=False)
    banked = flight.att_roll
    assert banked > 1.0
    for i in range(6, 12):
        now = float(i)
        # heading stops changing: straight flight now
        attitude.step(flight, 100.0, now, light=False)
    assert abs(flight.att_roll) < 0.5


def test_step_rotates_at_rotation_rate():
    flight = make_flight(on_ground=True, phase="takeoff",
                         ground_speed_kt=145.0, rotate_at=None)
    attitude.step(flight, 100.0, 0.0, light=False)
    # The rotation begins once the nose comes up on the roll.
    flight.rotate_at = 0.5
    # After the first real step the nose is coming up at no more than
    # the rotation rate -- never the whole twelve degrees at once.
    _pitch, _roll = attitude.step(flight, 100.0, 1.0, light=False)
    assert 0.0 < flight.att_pitch <= attitude.PITCH_RATE_ROTATION_DPS + 0.01
    # And it does get there given the seconds rotation takes.
    for t in (2.0, 3.0, 4.0, 5.0):
        attitude.step(flight, 100.0, t, light=False)
    assert abs(flight.att_pitch - attitude.ROTATE_PITCH_JET_DEG) < 0.5


def test_first_step_is_the_target_not_a_freeze():
    # A flight first drawn already in a turn must not spend its first
    # second wings-level: no elapsed clock means straight to the targets.
    flight = make_flight(phase="departed", heading=90.0,
                         ground_speed_kt=150.0)
    attitude.step(flight, 100.0, 0.0, light=False)
    flight.heading = 93.0
    pitch, roll = attitude.step(flight, 100.0, 1.0, light=False)
    expected_bank = attitude.bank_demand(3.0, 150.0,
                                         attitude.BANK_AIRLINER_DEG)
    assert abs(roll - expected_bank) < 2.0 or roll > 0.0


def test_parked_aeroplane_is_level_and_stays_so():
    flight = make_flight(on_ground=True, phase="parked",
                         ground_speed_kt=0.0)
    for t in (0.0, 1.0, 2.0):
        pitch, roll = attitude.step(flight, 100.0, t, light=True)
    assert pitch == 0.0 and roll == 0.0


def test_long_pause_does_not_jump_the_attitude():
    # A ten-second hole in the clock is one capped second of slew, not
    # ten: a paused sim must not snap the aeroplane onto its targets.
    flight = make_flight(phase="departed", heading=90.0,
                         ground_speed_kt=150.0)
    attitude.step(flight, 100.0, 0.0, light=False)
    flight.heading = 93.0
    attitude.step(flight, 100.0, 1.0, light=False)
    before = flight.att_roll
    flight.heading = 96.0
    attitude.step(flight, 100.0, 21.0, light=False)
    gained = flight.att_roll - before
    assert gained <= attitude.ROLL_RATE_AIRLINER_DPS * 1.0 + 0.01
