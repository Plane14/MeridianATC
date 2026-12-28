"""Targeted regression tests from the checklist and subsystem audit."""

from __future__ import annotations

import gzip
import json
from pathlib import Path
from types import SimpleNamespace

from meridianatc.atc import (
    checklist_files,
    intents,
    intents_fr,
    intents_local,
    interphone,
    procedure_legs,
)
from meridianatc.atc.autonomous.approach_exec import ApproachExecMixin
from meridianatc.atc.control import Pid, PidTerms
from meridianatc.atc.cpdlc import CpdlcLink
from meridianatc.atc.phrasebook import LocalisedPhraseology
from meridianatc.atc.phrasebooks import SPANISH
from meridianatc.atc.phraseology_fr import FrenchPhraseology
from meridianatc.atc.traffic.attitude import pitch_target
from meridianatc.atc.traffic.live_tracker import LiveTrackerMixin
from meridianatc.logs import RingHandler
from meridianatc.navdata.approach_areas import ApproachAreas
from meridianatc.navdata.terrain import highest_ft
from meridianatc.weather import metar


def test_checklist_type_matching_audit_fixes() -> None:
    def names(title: str, code: str = "", sim: str = "msfs") -> list[str]:
        return [p.name for p in checklist_files._add_ons(title, code, sim)]

    assert "a310" not in " ".join(names("Cessna 310R", "C310", "msfs"))
    assert "blacksquare-turbine-duke.json" not in names("Black Square Beechcraft Duke B60", "BE60", "msfs")
    assert "blacksquare-tbm-850.json" in names("Black Square TBM 850", "TBM8", "msfs")
    assert "ifly-737-max.json" in names("iFly 737 MAX 8", "B38M", "msfs")
    assert "ifly-737-800.json" in names("iFly 737-800", "B738", "msfs")
    assert "global-jet.json" in names("Bombardier Global 6000", "GL6T", "msfs")
    assert "a330-900neo.json" not in names("Airbus A330-300", "A333", "xplane")
    assert "a340-600.json" not in names("Aerosoft A340-600", "A346", "xplane")
    assert "a340-600.json" in names("ToLiss A340-600", "A346", "xplane")
    zibo = names("Zibo Boeing 737-800", "B738", "xplane")
    assert zibo and zibo[-1] == "xplane-zibo-738.json"
    assert names("Boeing 737-800X", "B738", "xplane")[-1] == "xplane-zibo-738.json"
    assert names("Boeing 737-800 (Zibo Mod)", "B738", "xplane")[-1] == "xplane-zibo-738.json"


def test_interphone_checklist_parsing_audit_fixes() -> None:
    assert interphone.fold("28.5 volts") == "28.5 volts"
    assert interphone._figure(["28", "decimal", "5", "volts"], "en") == (28.5, ["volts"])
    parsed_num = interphone.parse("28 decimal 5", expecting=True)
    assert parsed_num is not None and parsed_num.value == 28.5

    standby_ans = interphone.parse("standby", expecting=True)
    assert standby_ans is not None and standby_ans.what == interphone.ANSWER
    assert interphone.parse("standby", expecting=False) is None
    stop_ans = interphone.parse("stop", expecting=True)
    assert stop_ans is not None and stop_ans.what == interphone.ANSWER


def test_vpa_vertical_pid_derivative_sign() -> None:
    class _Dummy(ApproachExecMixin):
        def __init__(self) -> None:
            self._use_pids = True
            self._p = Pid(PidTerms(kp=1.0, ki=0.0, kd=10.0), clock=self._clock)
            self._t = 0.0

        def _clock(self) -> float:
            return self._t

        def _pid(self, channel: str) -> Pid:
            assert channel == "vertical"
            return self._p

    dummy = _Dummy()
    recipe = SimpleNamespace(
        threshold_lat=1.0,
        threshold_lon=0.0,
        threshold_alt_ft=0.0,
        final_course=360.0,
        glide_angle_deg=3.0,
        faf_alt_ft=0.0,
        leg_path=[(1.0 - 5.0 / 60.0, 0.0, 1700.0, 0.0), (1.0, 0.0, 100.0, 0.0)],
        leg_barriers=(),
        vpa_lat=1.0,
        vpa_lon=0.0,
        vpa_alt_ft=100.0,
    )
    steer = {"remaining_m": 3.14 * 1852.0}
    state1 = SimpleNamespace(
        has_position=True,
        latitude=1.0 - 3.14 / 60.0,
        longitude=0.0,
        altitude_ft=1100.0,
        ground_speed_kt=120.0,
        distance_to=lambda _lat, _lon: 3.14,
    )
    state2 = SimpleNamespace(**{**state1.__dict__, "altitude_ft": 1150.0})
    dummy._t = 1.0
    vs1 = dummy._vpa_vertical(state1, recipe, steer)
    dummy._t = 2.0
    vs2 = dummy._vpa_vertical(state2, recipe, steer)
    assert vs1 is not None and vs2 is not None
    # Climbing above slope must command a steeper descent (more negative VS).
    assert vs2 < vs1


def test_intents_audit_fixes() -> None:
    parser = intents.IntentParser()
    assert intents.extract_emergency_nature("student training flight") == ""
    assert intents.extract_emergency_nature("engine failure") == "engine"
    assert parser.parse("leaving the pattern").intent is intents.Intent.REPORT_LEAVING

    assert intents_fr.extract_heading_fr("cap 000") == 360
    assert intents_fr.extract_atis_letter_fr("j'ai alpha") == "A"
    assert parser.parse("repoussage approuvé", language="fr").intent is not intents.Intent.REQUEST_PUSHBACK

    assert intents_local.extract_heading("rumbo 000", intents_local.SPANISH) == 360
    assert parser.parse("verlasse die platzrunde", language="de").intent is intents.Intent.REPORT_LEAVING
    assert parser.parse("lascio il circuito", language="it").intent is intents.Intent.REPORT_LEAVING
    assert parser.parse("deixo o circuito", language="pt").intent is intents.Intent.REPORT_LEAVING


def test_phraseology_fr_and_localized_audit_fixes() -> None:
    ac = SimpleNamespace(spoken=lambda _short=False: "F-GXYZ", language="fr")
    fr = FrenchPhraseology()
    assert "trois minutes" in fr.hold_clearance(ac, "MEL", "R", 90, 5000, 3, "1200")
    assert "carburant minimum" in fr.minimum_fuel_acknowledged(ac)
    assert "évitement" in fr.traffic_alert(ac, 2, 1.5, "left", 180)
    assert "descendez" in fr.correction(ac, ["altitude_ft"], {"altitude_ft": 3000, "climbing": False})
    assert "un zéro un trois" in fr.correction(ac, ["altimeter"], {"altimeter": 1013})

    es = LocalisedPhraseology(SPANISH)
    assert "2.5" in es.hold_clearance(ac, "TOL", "R", 90, 5000, 2.5, "1200")
    assert "mínimo" in es.minimum_fuel_acknowledged(ac)
    assert "evasiva" in es.traffic_alert(ac, 2, 1.5, "left", 180)
    assert es.join_overhead(ac, "Barajas", "32L", 2500, 1013)


def test_cpdlc_unable_reverts_session_flags() -> None:
    link = CpdlcLink()
    session = SimpleNamespace(
        cleared_landing=True,
        cleared_takeoff=False,
        lined_up=False,
        crossing_granted="",
        pending=None,
        clear_pending=lambda: None,
    )
    instr = SimpleNamespace(
        text="CLEARED TO LAND",
        kind="landing_clearance",
        readback_required=True,
        delivery="",
        read_back=False,
    )
    session.pending = instr
    link.uplink(instr)
    link.respond("unable", session=session)
    assert session.cleared_landing is False


def test_metar_ignores_tempo_convective_for_active_flag() -> None:
    w = SimpleNamespace(cb=False, present="", raw="KLAX 121753Z 25008KT 10SM FEW030 TEMPO 1820 TSRA")
    assert metar.convective_weather(w) is False


def test_procedure_legs_wraps_longitude() -> None:
    _lat, lon = procedure_legs._offset(0.0, 179.9, 90.0, 20.0)
    assert -180.0 <= lon <= 180.0


def test_logs_ring_handler_ignores_unknown_level_strings() -> None:
    ring = RingHandler()
    ring.records.append({"level": "CUSTOM_UNKNOWN", "msg": "hi"})
    ring.records.append({"level": "ERROR", "msg": "boom"})
    out = ring.tail(10, level="WARNING")
    assert [r["msg"] for r in out] == ["boom"]


def test_navdata_corrupt_approach_areas_and_nonfinite_terrain(tmp_path) -> None:
    bad = tmp_path / "areas.json.gz"
    bad.write_bytes(gzip.compress(b'{"areas":')[:12])
    assert ApproachAreas.load(bad).areas == []
    assert highest_ft(float("nan"), 0.0) == 0.0
    assert highest_ft(0.0, 0.0, -5.0) == 0.0


def test_traffic_attitude_zero_altitude_msl_flares() -> None:
    flight = SimpleNamespace(
        phase="final",
        on_ground=False,
        altitude_ft=0.0,
        vertical_rate_fpm=-500.0,
        ground_speed_kt=120.0,
    )
    assert pitch_target(flight, surface_ft=0.0, light=True) > 0.0


def test_live_tracker_and_json_integrity() -> None:
    assert LiveTrackerMixin is not None
    sample = Path("meridianatc/atc/checklists/types/xplane-zibo-738.json")
    data = json.loads(sample.read_text(encoding="utf-8"))
    assert "zibo 737-800" in data["match"]
