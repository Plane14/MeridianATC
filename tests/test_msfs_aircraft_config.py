"""The MSFS package's own static envelope feeds the shared state."""

from meridianatc.sim.msfsconfig import aircraft_config, propeller_rotation


def _package(tmp_path):
    package = (tmp_path / "Packages" / "Community" / "test-single" /
               "SimObjects" / "Airplanes" / "TestSingle")
    package.mkdir(parents=True)
    return package


def test_reference_speeds_ceiling_and_rated_rpm_are_read_from_the_cfgs(tmp_path):
    package = _package(tmp_path)
    (package / "aircraft.cfg").write_text(
        "[fltsim.0]\ntitle = Test Single\nui_certified_ceiling = 18000\n",
        encoding="utf-8")
    (package / "flight_model.cfg").write_text(
        "[REFERENCE SPEEDS]\n"
        "cruise_alt = 14000\n"
        "max_indicated_speed = 205\n"
        "max_flaps_extended = 110\n"
        "max_gear_extended = 130\n"
        "max_mach = 0.0\n",
        encoding="utf-8")
    (package / "engines.cfg").write_text(
        "[PISTON_ENGINE]\nmax_rated_rpm = 2700\n", encoding="utf-8")

    cfg = aircraft_config("Test Single", folders=[tmp_path / "Packages"])

    assert cfg.certified_ceiling_ft == 18000.0
    assert cfg.cruise_alt_ft == 14000.0
    assert cfg.max_indicated_kt == 205.0
    assert cfg.flap_max_kt == 110.0
    assert cfg.gear_max_kt == 130.0
    assert cfg.max_rated_rpm == 2700.0


def test_the_matching_fltsim_title_does_not_inherit_another_variants_ceiling(tmp_path):
    package = _package(tmp_path)
    (package / "aircraft.cfg").write_text(
        "[fltsim.0]\ntitle = Test Low\nui_certified_ceiling = 12000\n"
        "[fltsim.1]\ntitle = Test High\nui_certified_ceiling = 18000\n",
        encoding="utf-8")

    low = aircraft_config("Test Low", folders=[tmp_path / "Packages"])
    high = aircraft_config("Test High", folders=[tmp_path / "Packages"])

    assert low.certified_ceiling_ft == 12000.0
    assert high.certified_ceiling_ft == 18000.0


def test_a_modular_preset_overrides_then_inherits_common_reference_speeds(tmp_path):
    root = (tmp_path / "Packages" / "Community" / "test-modular" /
            "SimObjects" / "Airplanes" / "TestTwin")
    preset = root / "Presets" / "standard" / "config"
    common = root / "Common" / "config"
    preset.mkdir(parents=True)
    common.mkdir(parents=True)
    (preset / "aircraft.cfg").write_text(
        "[fltsim.0]\ntitle = Modular Test\nui_certified_ceiling = 25000\n",
        encoding="utf-8")
    (preset / "flight_model.cfg").write_text(
        "[REFERENCE SPEEDS]\nmax_flaps_extended = 180\n", encoding="utf-8")
    (common / "flight_model.cfg").write_text(
        "[REFERENCE SPEEDS]\n"
        "cruise_alt = 22000\n"
        "max_flaps_extended = 200\n"
        "max_gear_extended = 195\n"
        "max_indicated_speed = 240\n",
        encoding="utf-8")

    cfg = aircraft_config("Modular Test", folders=[tmp_path / "Packages"])

    assert cfg.certified_ceiling_ft == 25000.0
    assert cfg.cruise_alt_ft == 22000.0
    assert cfg.flap_max_kt == 180.0
    assert cfg.gear_max_kt == 195.0
    assert cfg.max_indicated_kt == 240.0


def test_msfs_2024_community2024_packages_are_searched(tmp_path):
    package = (tmp_path / "Packages" / "Community2024" / "test-2024" /
               "SimObjects" / "Airplanes" / "Test2024")
    package.mkdir(parents=True)
    (package / "aircraft.cfg").write_text(
        "[fltsim.0]\ntitle = Test 2024\nui_certified_ceiling = 16000\n",
        encoding="utf-8")
    (package / "engines.cfg").write_text(
        "[PROPELLER]\nrotation = -1\n", encoding="utf-8")

    cfg = aircraft_config("Test 2024", folders=[tmp_path / "Packages"])
    rotation = propeller_rotation("Test 2024", 1,
                                  folders=[tmp_path / "Packages"])

    assert cfg.certified_ceiling_ft == 16000.0
    assert rotation == (-1.0,)
